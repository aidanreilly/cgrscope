//! Capture sequencing on top of any byte transport.

use crate::generator::{frequency_cmd, level_cmd, Generator, Wave};
use crate::protocol::*;
use anyhow::{bail, Context, Result};
use std::io::{ErrorKind, Read, Write};
use std::time::{Duration, Instant};

pub trait Transport: Read + Write + Send {}
impl<T: Read + Write + Send> Transport for T {}

/// Seconds per division, with the clock divider used for each.
pub const TIMEBASES: [(f64, u8); 20] = [
    (50e-9, 0), (100e-9, 0), (200e-9, 0), (500e-9, 0), (1e-6, 0),
    (2e-6, 0), (5e-6, 0), (10e-6, 1), (20e-6, 2), (50e-6, 4),
    (100e-6, 5), (200e-6, 6), (500e-6, 7), (1e-3, 8), (2e-3, 9),
    (5e-3, 10), (10e-3, 11), (20e-3, 12), (50e-3, 14), (100e-3, 15),
];
pub const VDIVS: [f32; 9] = [0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 3.0, 5.0, 10.0];
/// Trigger position as a fraction of the screen, from the left.
pub const TRIGGER_POS: f64 = 0.1;
/// The original software places the trigger five samples early.
const TRIGGER_LATENCY: usize = 5;
/// Auto mode waits at least this long for a trigger, as the original software does. A shorter
/// wait gives up on slow signals and shows a slice from a random point in the cycle.
const AUTO_WAIT: Duration = Duration::from_millis(500);

#[derive(Clone, Debug, PartialEq)]
pub struct Settings {
    pub timebase: usize,
    pub vdiv: [usize; 2],
    pub source: Source,
    pub falling: bool,
    pub level: f32,
    /// Auto free-runs when no trigger arrives; otherwise wait for one.
    pub auto: bool,
    /// Changes each time a single shot is armed, so older captures can be told apart.
    pub shot: u32,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            timebase: 14,
            vdiv: [5, 5],
            source: Source::A,
            falling: false,
            level: 0.0,
            auto: true,
            shot: 0,
        }
    }
}

impl Settings {
    pub fn sec_per_div(&self) -> f64 {
        TIMEBASES[self.timebase].0
    }
    pub fn rate(&self) -> f64 {
        sample_rate(TIMEBASES[self.timebase].1)
    }
    /// Samples across the ten divisions of the screen.
    pub fn screen_samples(&self) -> f64 {
        self.sec_per_div() * 10.0 * self.rate()
    }
    pub fn range(&self, channel: usize) -> Range {
        if VDIVS[self.vdiv[channel]] < 1.0 {
            Range::Low
        } else {
            Range::High
        }
    }
    fn post_count(&self) -> u16 {
        let after = self.screen_samples() * (1.0 - TRIGGER_POS) + 16.0;
        after.min((DEPTH - 1) as f64) as u16
    }
}

#[derive(Clone, Debug)]
pub struct Frame {
    pub volts: [Vec<f32>; 2],
    pub clipped: [bool; 2],
    pub settings: Settings,
    /// Fractional index of the trigger.
    pub trigger: f64,
    pub triggered: bool,
}

pub struct Device {
    io: Box<dyn Transport>,
    buf: Vec<u8>,
    pace: Duration,
    offsets: Offsets,
    pub ident: String,
    sent: Vec<(&'static str, String)>,
    /// The waveform stored in the generator.
    stored: Option<Wave>,
}

impl Device {
    pub fn open(io: Box<dyn Transport>, pace: Duration) -> Result<Self> {
        let mut d = Device {
            io,
            buf: Vec::new(),
            pace,
            offsets: Offsets::default(),
            ident: String::new(),
            sent: Vec::new(),
            stored: None,
        };
        // Blank lines flush any half-typed command out of the instrument.
        d.command("")?;
        d.command("")?;
        d.drain(Duration::from_millis(300))?;
        d.command("i")?;
        let end = Instant::now() + Duration::from_millis(1500);
        while Instant::now() < end {
            if let Some(Msg::Text(t)) = d.read_msg(Duration::from_millis(100))? {
                if t.contains("Syscomp") || t.contains("CircuitGear") {
                    d.ident = t;
                    break;
                }
            }
        }
        if d.ident.is_empty() {
            bail!("no CircuitGear identity reply");
        }
        d.command("D a")?;
        d.command("S O")?;
        let end = Instant::now() + Duration::from_secs(1);
        while Instant::now() < end {
            if let Some(Msg::Offsets(b)) = d.read_msg(Duration::from_millis(100))? {
                d.offsets = Offsets::from_eeprom(b);
                return Ok(d);
            }
        }
        bail!("no reply to the calibration query")
    }

    pub fn offsets(&self) -> Offsets {
        self.offsets
    }

    fn command(&mut self, cmd: &str) -> Result<()> {
        self.io.write_all(format!("{cmd}\n").as_bytes()).context("write failed")?;
        self.io.flush()?;
        std::thread::sleep(self.pace);
        Ok(())
    }

    /// Sends a register setting only when it differs from the last one sent.
    fn set(&mut self, key: &'static str, cmd: String) -> Result<()> {
        if self.sent.iter().any(|(k, c)| *k == key && *c == cmd) {
            return Ok(());
        }
        self.command(&cmd)?;
        self.sent.retain(|(k, _)| *k != key);
        self.sent.push((key, cmd));
        Ok(())
    }

    fn fill(&mut self) -> Result<usize> {
        let mut chunk = [0u8; 4200];
        match self.io.read(&mut chunk) {
            Ok(n) => {
                self.buf.extend_from_slice(&chunk[..n]);
                Ok(n)
            }
            Err(e) if matches!(e.kind(), ErrorKind::TimedOut | ErrorKind::WouldBlock | ErrorKind::Interrupted) => Ok(0),
            Err(e) => Err(e).context("read failed"),
        }
    }

    fn read_msg(&mut self, wait: Duration) -> Result<Option<Msg>> {
        let end = Instant::now() + wait;
        loop {
            if let Some(m) = parse(&mut self.buf) {
                return Ok(Some(m));
            }
            if Instant::now() >= end {
                return Ok(None);
            }
            self.fill()?;
        }
    }

    fn drain(&mut self, quiet: Duration) -> Result<()> {
        let mut end = Instant::now() + quiet;
        while Instant::now() < end {
            if self.fill()? > 0 {
                end = Instant::now() + quiet;
            }
            self.buf.clear();
        }
        Ok(())
    }

    /// Sets the generator up, sending only what changed.
    pub fn generate(&mut self, g: &Generator) -> Result<()> {
        if !g.on {
            return self.silence();
        }
        if g.wave == Wave::Noise {
            self.set("output", "W N".into())?;
        } else {
            if self.stored != Some(g.wave) {
                self.stored = None;
                for (i, v) in g.wave.table().into_iter().enumerate() {
                    self.command(&format!("W S {i} {v}"))?;
                }
                self.command("W P")?;
                self.stored = Some(g.wave);
            }
            self.set("frequency", frequency_cmd(g.hz))?;
            self.set("output", "W W".into())?;
        }
        self.set("amplitude", level_cmd(g.vpp))
    }

    /// Turns the generator down to nothing.
    pub fn silence(&mut self) -> Result<()> {
        self.set("amplitude", level_cmd(0.0))
    }

    /// Clears stale input and resends every register on the next capture.
    pub fn resync(&mut self) -> Result<()> {
        self.sent.clear();
        self.stored = None;
        self.drain(Duration::from_millis(300))
    }

    /// Runs one capture. Returns `None` if `interrupted` asked to abandon it.
    pub fn capture(&mut self, s: &Settings, interrupted: &mut dyn FnMut() -> bool) -> Result<Option<Frame>> {
        self.set("pa", preamp_cmd(0, s.range(0)).into())?;
        self.set("pb", preamp_cmd(1, s.range(1)).into())?;
        let post = s.post_count();
        self.set("post", word_cmd("S C", post))?;
        let ch = (s.source == Source::B) as usize;
        let level = to_raw(s.level, s.range(ch), self.offsets.get(ch, s.range(ch)));
        self.set("level", word_cmd("S T", level))?;
        let reg = control(TIMEBASES[s.timebase].1, s.source, s.falling);
        self.command(&format!("S R {reg}"))?;
        self.command("S G")?;

        let window = Duration::from_secs_f64(DEPTH as f64 / s.rate());
        let auto_at = Instant::now() + (window.mul_f64(1.2) + Duration::from_millis(100)).max(AUTO_WAIT);
        let mut forced: Option<Instant> = None;
        let mut abandoned = false;
        let address = loop {
            if let Some(Msg::Address(a)) = self.read_msg(Duration::from_millis(20))? {
                break a;
            }
            if !abandoned && interrupted() {
                abandoned = true;
            }
            match forced {
                None if abandoned || (s.auto && Instant::now() > auto_at) => {
                    self.command(&format!("S R {}", with_external(reg)))?;
                    self.command("S D 5")?;
                    self.command("S D 4")?;
                    forced = Some(Instant::now());
                }
                Some(t) if t.elapsed() > window.mul_f64(1.5) + Duration::from_secs(1) => {
                    bail!("capture never completed")
                }
                _ => {}
            }
        };
        if abandoned {
            return Ok(None);
        }

        self.command("S B")?;
        let end = Instant::now() + Duration::from_secs(1);
        let data = loop {
            if let Some(Msg::Data(d)) = self.read_msg(Duration::from_millis(100))? {
                break d;
            }
            if Instant::now() > end {
                bail!("sample data was cut short");
            }
        };
        let raw = unroll(&data, address);
        let clipped = [0, 1].map(|c| raw[c].iter().any(|&r| r == 0 || r >= 1023));
        let volts = [0, 1].map(|c| {
            let (r, o) = (s.range(c), self.offsets.get(c, s.range(c)));
            raw[c].iter().map(|&x| to_volts(x, r, o)).collect::<Vec<f32>>()
        });
        let nominal = DEPTH - TRIGGER_LATENCY - (post as usize).min(DEPTH - TRIGGER_LATENCY);
        let trigger = if forced.is_none() && s.source != Source::External {
            refine(&volts[ch], nominal, s.level, s.falling)
        } else {
            nominal as f64
        };
        Ok(Some(Frame {
            volts,
            clipped,
            settings: s.clone(),
            trigger,
            triggered: forced.is_none(),
        }))
    }
}

/// Finds the level crossing nearest `at`, interpolated between samples, to steady the trace.
fn refine(v: &[f32], at: usize, level: f32, falling: bool) -> f64 {
    let sign = if falling { -1.0 } else { 1.0 };
    (at.saturating_sub(12)..(at + 12).min(v.len() - 1))
        .filter_map(|i| {
            let (a, b) = ((v[i] - level) * sign, (v[i + 1] - level) * sign);
            (a < 0.0 && b >= 0.0).then(|| i as f64 + (a / (a - b)) as f64)
        })
        .min_by(|x, y| (x - at as f64).abs().total_cmp(&(y - at as f64).abs()))
        .unwrap_or(at as f64)
}

/// Opens a named port, or tries each FTDI serial adapter in turn.
pub fn connect(port: Option<&str>, pace: Duration) -> Result<(String, Device)> {
    let names: Vec<String> = match port {
        Some(p) => vec![p.into()],
        None => serialport::available_ports()?
            .into_iter()
            .filter(|p| matches!(&p.port_type, serialport::SerialPortType::UsbPort(u) if u.vid == 0x0403))
            .map(|p| p.port_name)
            .collect(),
    };
    if names.is_empty() {
        bail!("no FTDI serial adapter found. Is the CGR-101 plugged in? Check `sudo dmesg | tail`, or try --demo");
    }
    let mut errors = Vec::new();
    for name in names {
        let opened = serialport::new(&name, BAUD)
            .flow_control(serialport::FlowControl::Hardware)
            .timeout(Duration::from_millis(20))
            .open_native();
        let result = match opened {
            Ok(p) => {
                // Best effort: without it, captures still work, just a little slower.
                let _ = set_low_latency(std::os::fd::AsRawFd::as_raw_fd(&p));
                Device::open(Box::new(p), pace)
            }
            Err(e) => Err(e.into()),
        };
        match result {
            Ok(d) => return Ok((name, d)),
            Err(e) => errors.push(format!("{name}: {e:#}")),
        }
    }
    bail!(
        "could not connect\n  {}\nFor a permission error, add yourself to the group that owns the port (dialout or uucp).",
        errors.join("\n  ")
    )
}

/// The FTDI adapter's latency timer for `port`, such as /dev/ttyUSB0, if it has one.
pub fn latency_timer_ms(port: &str) -> Option<u32> {
    let tty = std::path::Path::new(port).file_name()?.to_str()?;
    let text = std::fs::read_to_string(format!("/sys/class/tty/{tty}/device/latency_timer")).ok()?;
    text.trim().parse().ok()
}

/// `struct serial_struct` from linux/serial.h, for TIOCGSERIAL and TIOCSSERIAL.
#[repr(C)]
#[derive(Default)]
struct SerialStruct {
    kind: libc::c_int,
    line: libc::c_int,
    port: libc::c_uint,
    irq: libc::c_int,
    flags: libc::c_int,
    xmit_fifo_size: libc::c_int,
    custom_divisor: libc::c_int,
    baud_base: libc::c_int,
    close_delay: libc::c_ushort,
    io_type: libc::c_char,
    reserved_char: [libc::c_char; 1],
    hub6: libc::c_int,
    closing_wait: libc::c_ushort,
    closing_wait2: libc::c_ushort,
    iomem_base: usize,
    iomem_reg_shift: libc::c_ushort,
    port_high: libc::c_uint,
    iomap_base: libc::c_ulong,
}

/// ASYNC_LOW_LATENCY from linux/tty_flags.h.
const ASYNC_LOW_LATENCY: libc::c_int = 1 << 13;

/// Asks the serial driver for low latency. The FTDI adapter otherwise holds short replies,
/// like the capture's address, for its 16 ms latency timer; `ftdi_sio` drops that to 1 ms.
/// Any user who can open the port may set this flag.
fn set_low_latency(fd: std::os::fd::RawFd) -> std::io::Result<()> {
    let mut ss = SerialStruct::default();
    // SAFETY: TIOCGSERIAL fills a serial_struct, which SerialStruct matches.
    if unsafe { libc::ioctl(fd, libc::TIOCGSERIAL, &mut ss) } != 0 {
        return Err(std::io::Error::last_os_error());
    }
    ss.flags |= ASYNC_LOW_LATENCY;
    // SAFETY: as above; TIOCSSERIAL only reads the struct.
    if unsafe { libc::ioctl(fd, libc::TIOCSSERIAL, &ss) } != 0 {
        return Err(std::io::Error::last_os_error());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn latency_is_unknown_for_a_port_without_a_timer() {
        assert_eq!(latency_timer_ms("/dev/null"), None);
        assert_eq!(latency_timer_ms("demo"), None);
    }

    #[test]
    fn low_latency_fails_cleanly_on_something_that_is_not_a_serial_port() {
        use std::os::fd::AsRawFd;
        let f = std::fs::File::open("/dev/null").unwrap();
        assert!(set_low_latency(f.as_raw_fd()).is_err());
    }
    use crate::{dsp, fake::Fake};

    fn device() -> Device {
        Device::open(Box::new(Fake::new()), Duration::ZERO).unwrap()
    }

    #[test]
    fn captures_known_signal() {
        let mut d = device();
        assert_eq!(d.offsets(), Offsets([[3, -2], [-4, 5]]));
        let s = Settings::default();
        let f = d.capture(&s, &mut || false).unwrap().unwrap();
        assert!(f.triggered);
        let a = dsp::measure(&f.volts[0], s.rate(), s.range(0).step());
        assert!((a.freq.unwrap() - 110.0).abs() < 1.0, "{a:?}");
        assert!((a.vpp - 10.0).abs() < 0.4, "{a:?}");
        // The trace must rise through the trigger level at the trigger index.
        let i = f.trigger as usize;
        assert!(f.volts[0][i] <= 0.0 && f.volts[0][i + 1] >= 0.0);
        // The first sample must carry on into the second, not jump in from the end of the capture.
        for v in &f.volts {
            assert!(((v[1] - v[0]) - (v[2] - v[1])).abs() < 0.5, "{:?}", &v[..3]);
        }
    }

    #[test]
    fn triggers_on_falling_edge_of_b_above_zero() {
        let s = Settings { source: Source::B, falling: true, level: 2.0, ..Default::default() };
        let f = device().capture(&s, &mut || false).unwrap().unwrap();
        let i = f.trigger as usize;
        assert!(f.volts[1][i] > 2.0 && f.volts[1][i + 1] <= 2.0);
    }

    #[test]
    fn auto_mode_free_runs() {
        let s = Settings { level: 20.0, ..Default::default() };
        let f = device().capture(&s, &mut || false).unwrap().unwrap();
        assert!(!f.triggered);
    }

    #[test]
    fn normal_mode_can_be_interrupted_then_reused() {
        let mut d = device();
        let mut s = Settings { level: 20.0, auto: false, ..Default::default() };
        let start = Instant::now();
        let mut stop = || start.elapsed() > Duration::from_millis(200);
        assert!(d.capture(&s, &mut stop).unwrap().is_none());
        s.level = 0.0;
        assert!(d.capture(&s, &mut || false).unwrap().unwrap().triggered);
    }

    #[test]
    fn generator_plays_every_wave_and_stops() {
        let mut d = device();
        let s = Settings::default();
        let mut peak = |g: Generator| {
            d.generate(&g).unwrap();
            let f = d.capture(&s, &mut || false).unwrap().unwrap();
            dsp::measure(&f.volts[0], s.rate(), s.range(0).step())
        };
        for wave in [Wave::Sine, Wave::Triangle, Wave::Saw, Wave::Square] {
            let m = peak(Generator { wave, hz: 200.0, vpp: 4.0, on: true });
            assert!((m.vpp - 4.0).abs() < 0.2 && (m.freq.unwrap() - 200.0).abs() < 1.0, "{wave:?} {m:?}");
        }
        assert!(peak(Generator { wave: Wave::Noise, hz: 200.0, vpp: 6.0, on: true }).vpp > 4.0);
        // The stored wave comes back after noise, and off goes back to the demo signal.
        let m = peak(Generator { wave: Wave::Square, hz: 300.0, vpp: 6.0, on: true });
        assert!((m.freq.unwrap() - 300.0).abs() < 1.0);
        assert!((peak(Generator::default()).vpp - 10.0).abs() < 0.4);
    }

    #[test]
    fn low_range_reports_clipping() {
        let s = Settings { vdiv: [3, 5], ..Default::default() };
        let f = device().capture(&s, &mut || false).unwrap().unwrap();
        assert_eq!(f.clipped, [true, false]);
    }
}
