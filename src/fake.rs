//! A stand-in CGR-101 that answers the real protocol, used by `--demo` and the tests.

use crate::protocol::*;
use std::collections::VecDeque;
use std::f64::consts::TAU;
use std::io::{self, Read, Write};
use std::time::{Duration, Instant};

/// What input A receives.
enum Input {
    Fifth,
    #[cfg_attr(not(test), allow(dead_code))]
    Tone(f64),
    /// A saw on A and a square on B.
    Pair(f64, f64),
    /// Steps up an octave every eight seconds, 6 cents sharp each time.
    Vco,
}

pub struct Fake {
    input: Input,
    epoch: Instant,
    line: Vec<u8>,
    out: VecDeque<u8>,
    last_read: Instant,
    range: [Range; 2],
    offsets: Offsets,
    level: u16,
    post: usize,
    reg: u8,
    armed: bool,
    /// Trigger time and completion time, in seconds since `epoch`.
    pending: Option<(f64, f64)>,
    memory: Vec<u8>,
    address: usize,
    seed: u32,
}

impl Fake {
    pub fn new() -> Self {
        let now = Instant::now();
        Fake {
            input: Input::Fifth,
            epoch: now,
            line: Vec::new(),
            out: VecDeque::new(),
            last_read: now,
            range: [Range::High; 2],
            offsets: Offsets::from_eeprom([125, 130, 132, 123]),
            level: 511,
            post: 512,
            reg: 0,
            armed: false,
            pending: None,
            memory: vec![0; DEPTH * 4],
            address: 0,
            seed: 1,
        }
    }

    #[cfg(test)]
    pub fn tone(hz: f64) -> Self {
        Fake { input: Input::Tone(hz), ..Self::new() }
    }

    pub fn pair(a: f64, b: f64) -> Self {
        Fake { input: Input::Pair(a, b), ..Self::new() }
    }

    pub fn vco() -> Self {
        Fake { input: Input::Vco, ..Self::new() }
    }

    /// Two oscillators a fifth apart, the upper one slightly sharp so the figure turns.
    fn signal(&self, channel: usize, t: f64) -> f64 {
        let hz = match self.input {
            Input::Pair(a, _) if channel == 0 => return 10.0 * (a * t).fract() - 5.0,
            Input::Pair(_, b) => return if (b * t).fract() < 0.5 { 5.0 } else { -5.0 },
            Input::Fifth => None,
            Input::Tone(hz) => Some(hz),
            Input::Vco => Some(65.406 * 2f64.powf((t / 8.0).floor().rem_euclid(6.0) * 1206.0 / 1200.0)),
        };
        if let (0, Some(hz)) = (channel, hz) {
            // Triangle, with up to 50 mV of repeatable pseudo-random noise.
            let noise = ((t * 1e7).sin() * 43758.5453).fract() * 0.05;
            let p = (hz * t).fract();
            return 5.0 * (1.0 - 4.0 * (p - 0.5).abs()) + noise;
        }
        if channel == 0 {
            5.0 * (TAU * 110.0 * t).sin()
        } else {
            4.5 * (TAU * 165.05 * t).sin() + 0.5 * (TAU * 330.1 * t).sin()
        }
    }

    fn raw(&self, channel: usize, t: f64) -> u16 {
        let r = self.range[channel];
        to_raw(self.signal(channel, t) as f32, r, self.offsets.get(channel, r))
    }

    fn rate(&self) -> f64 {
        sample_rate(self.reg & 0x0f)
    }

    fn now(&self) -> f64 {
        self.epoch.elapsed().as_secs_f64()
    }

    fn arm(&mut self) {
        self.armed = true;
        self.pending = None;
        if self.reg & (1 << 6) != 0 {
            return;
        }
        let dt = 1.0 / self.rate();
        let start = self.now() + (DEPTH - self.post) as f64 * dt;
        let ch = (self.reg >> 4 & 1) as usize;
        let falling = self.reg & (1 << 5) != 0;
        // Raw counts run opposite to voltage.
        let above = |r: u16| r <= self.level;
        let mut prev = above(self.raw(ch, start));
        for k in 1..400_000 {
            let t = start + k as f64 * dt;
            let cur = above(self.raw(ch, t));
            if cur != prev && cur != falling {
                self.pending = Some((t, t + self.post as f64 * dt));
                return;
            }
            prev = cur;
        }
    }

    fn finish(&mut self, trigger: f64) {
        let dt = 1.0 / self.rate();
        self.seed = self.seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
        self.address = (self.seed >> 8) as usize % DEPTH;
        for i in 0..DEPTH {
            let t = trigger + (i as f64 - (DEPTH - self.post) as f64) * dt;
            // Like the real instrument, the reported address holds the newest sample.
            let p = (self.address + 1 + i) % DEPTH * 4;
            for ch in 0..2 {
                let v = self.raw(ch, t).to_be_bytes();
                self.memory[p + ch * 2..p + ch * 2 + 2].copy_from_slice(&v);
            }
        }
        self.armed = false;
        self.pending = None;
        self.out.push_back(b'A');
        self.out.extend((self.address as u16).to_be_bytes());
    }

    fn execute(&mut self, line: &str) {
        let w: Vec<&str> = line.split_whitespace().collect();
        let n = |i: usize| w.get(i).and_then(|x| x.parse::<u16>().ok()).unwrap_or(0);
        match w.as_slice() {
            ["i"] => self.out.extend(b"Syscomp CircuitGear (simulated)\r\n"),
            ["S", "O"] => {
                self.out.push_back(b'O');
                for ch in 0..2 {
                    for r in [Range::High, Range::Low] {
                        self.out.push_back((128 - self.offsets.get(ch, r)) as u8);
                    }
                }
            }
            ["S", "P", p] => match *p {
                "A" => self.range[0] = Range::High,
                "a" => self.range[0] = Range::Low,
                "B" => self.range[1] = Range::High,
                _ => self.range[1] = Range::Low,
            },
            ["S", "T", ..] => self.level = n(2) << 8 | n(3),
            ["S", "C", ..] => self.post = (n(2) << 8 | n(3)) as usize,
            ["S", "R", ..] => self.reg = n(2) as u8,
            ["S", "G"] => self.arm(),
            ["S", "D", "5"] if self.armed && self.reg & (1 << 6) != 0 => {
                let t = self.now();
                self.pending = Some((t, t + self.post as f64 / self.rate()));
            }
            ["S", "B"] => {
                self.out.push_back(b'D');
                self.out.extend(self.memory.iter());
            }
            _ => {}
        }
    }
}

impl Write for Fake {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        for &b in data {
            if b == b'\n' {
                let line = String::from_utf8_lossy(&std::mem::take(&mut self.line)).into_owned();
                self.execute(&line);
            } else {
                self.line.push(b);
            }
        }
        Ok(data.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Read for Fake {
    fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
        if let Some((trigger, done)) = self.pending {
            if self.now() >= done {
                self.finish(trigger);
            }
        }
        if self.out.is_empty() {
            std::thread::sleep(Duration::from_millis(5));
            self.last_read = Instant::now();
            return Err(io::ErrorKind::TimedOut.into());
        }
        // Pace the output like a 230400 baud link so the demo refreshes at the real rate.
        std::thread::sleep(Duration::from_millis(5));
        let budget = self.last_read.elapsed().as_secs_f64() * BAUD as f64 / 10.0;
        self.last_read = Instant::now();
        let n = (budget.ceil() as usize).min(out.len()).min(self.out.len());
        for (slot, b) in out.iter_mut().zip(self.out.drain(..n)) {
            *slot = b;
        }
        Ok(n)
    }
}
