//! Wire protocol for the CGR-101: ASCII commands out, tagged binary replies in.
//!
//! Follows the command reference in the Syscomp CircuitGear manual.

pub const BAUD: u32 = 230_400;
/// Samples per channel in one capture.
pub const DEPTH: usize = 1024;
/// Volts per ADC count with the preamp on its ±25 V range.
pub const STEP_HIGH: f32 = 0.0521;
/// Volts per ADC count with the preamp on its ±2.5 V range.
pub const STEP_LOW: f32 = 0.00592;

const CTRL_SRC_B: u8 = 1 << 4;
const CTRL_FALLING: u8 = 1 << 5;
const CTRL_EXTERNAL: u8 = 1 << 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Range {
    High,
    Low,
}

impl Range {
    pub fn step(self) -> f32 {
        match self {
            Range::High => STEP_HIGH,
            Range::Low => STEP_LOW,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    A,
    B,
    External,
}

/// Offsets in ADC counts, indexed `[channel][range]` with High = 0, Low = 1.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Offsets(pub [[i32; 2]; 2]);

impl Offsets {
    /// Bytes arrive as A-high, A-low, B-high, B-low, each stored as `128 - offset`.
    /// A first byte of 255 means the EEPROM was never programmed.
    pub fn from_eeprom(b: [u8; 4]) -> Self {
        if b[0] == 255 {
            return Self::default();
        }
        let o = |x: u8| 128 - x as i32;
        Offsets([[o(b[0]), o(b[1])], [o(b[2]), o(b[3])]])
    }

    pub fn get(&self, channel: usize, range: Range) -> i32 {
        self.0[channel][range as usize]
    }
}

pub fn sample_rate(divider: u8) -> f64 {
    20.0e6 / f64::from(1u32 << divider)
}

pub fn control(divider: u8, source: Source, falling: bool) -> u8 {
    let mut reg = divider & 0x0f;
    match source {
        Source::A => {}
        Source::B => reg |= CTRL_SRC_B,
        Source::External => reg |= CTRL_EXTERNAL,
    }
    if falling {
        reg |= CTRL_FALLING;
    }
    reg
}

/// The manual trigger only fires while the external source is selected.
pub fn with_external(reg: u8) -> u8 {
    reg | CTRL_EXTERNAL
}

pub fn to_volts(raw: u16, range: Range, offset: i32) -> f32 {
    (511 - (raw as i32 + offset)) as f32 * range.step()
}

pub fn to_raw(volts: f32, range: Range, offset: i32) -> u16 {
    (511.0 - volts / range.step() - offset as f32)
        .round()
        .clamp(0.0, 1023.0) as u16
}

pub fn preamp_cmd(channel: usize, range: Range) -> &'static str {
    match (channel, range) {
        (0, Range::High) => "S P A",
        (0, Range::Low) => "S P a",
        (_, Range::High) => "S P B",
        (_, Range::Low) => "S P b",
    }
}

/// `S T` and `S C` both take a 10-bit value split into two decimal bytes.
pub fn word_cmd(prefix: &str, value: u16) -> String {
    format!("{prefix} {} {}", value >> 8, value & 0xff)
}

#[derive(Debug, PartialEq)]
pub enum Msg {
    /// Capture finished; address of the newest sample in the ring buffer.
    Address(u16),
    /// Raw 4096-byte ring buffer.
    Data(Vec<u8>),
    Offsets([u8; 4]),
    Digital(u8),
    /// Identity, state and error replies.
    Text(String),
}

/// Takes one message off the front of `buf`, or returns `None` if more bytes are needed.
pub fn parse(buf: &mut Vec<u8>) -> Option<Msg> {
    loop {
        let need = match *buf.first()? {
            b'A' => 3,
            b'D' => 1 + DEPTH * 4,
            b'O' => 5,
            b'I' => 2,
            b'S' | b'E' | b'!' => {
                let end = buf.iter().position(|&b| b == b'\n')?;
                let line: Vec<u8> = buf.drain(..=end).collect();
                return Some(Msg::Text(String::from_utf8_lossy(&line).trim().into()));
            }
            // Line endings, or noise left over from a previous session.
            _ => {
                buf.remove(0);
                continue;
            }
        };
        if buf.len() < need {
            return None;
        }
        let m: Vec<u8> = buf.drain(..need).collect();
        return Some(match m[0] {
            b'A' => Msg::Address(u16::from_be_bytes([m[1], m[2]]) & 0x3ff),
            b'D' => Msg::Data(m[1..].to_vec()),
            b'O' => Msg::Offsets([m[1], m[2], m[3], m[4]]),
            _ => Msg::Digital(m[1]),
        });
    }
}

/// Splits the ring buffer into channels A and B, oldest sample first.
///
/// `address` holds the newest sample, so the oldest is the one after it. A real CGR-101
/// shows this: read from `address` itself, the first sample carries on from the last.
pub fn unroll(data: &[u8], address: u16) -> [Vec<u16>; 2] {
    let mut out = [Vec::with_capacity(DEPTH), Vec::with_capacity(DEPTH)];
    for i in 0..DEPTH {
        let p = ((address as usize + 1 + i) % DEPTH) * 4;
        out[0].push(u16::from_be_bytes([data[p], data[p + 1]]));
        out[1].push(u16::from_be_bytes([data[p + 2], data[p + 3]]));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn manual_trigger_example() {
        // The manual works 1 V on the high range out to `S T 1 236`.
        let raw = to_raw(1.0, Range::High, 0);
        assert_eq!(word_cmd("S T", raw), "S T 1 236");
    }

    #[test]
    fn manual_post_count_example() {
        assert_eq!(word_cmd("S C", 276), "S C 1 20");
    }

    #[test]
    fn volts_round_trip() {
        for r in [Range::High, Range::Low] {
            for raw in [0, 200, 511, 800, 1000] {
                assert_eq!(to_raw(to_volts(raw, r, 7), r, 7), raw);
            }
        }
    }

    #[test]
    fn parser_waits_for_whole_messages() {
        let mut b = b"\r\nA\x01".to_vec();
        assert_eq!(parse(&mut b), None);
        b.extend([0x05, b'O', 130, 128, 126, 128]);
        assert_eq!(parse(&mut b), Some(Msg::Address(261)));
        assert_eq!(parse(&mut b), Some(Msg::Offsets([130, 128, 126, 128])));
        assert!(b.is_empty());
    }

    #[test]
    fn unroll_starts_after_the_newest_sample() {
        // The reported address holds the newest sample, as captures from a real CGR-101 show.
        let mut d = vec![0u8; DEPTH * 4];
        d[40..44].copy_from_slice(&[1, 2, 3, 4]);
        d[44..48].copy_from_slice(&[0, 9, 0, 8]);
        let [a, b] = unroll(&d, 10);
        assert_eq!((a[0], b[0]), (9, 8));
        assert_eq!((a[DEPTH - 1], b[DEPTH - 1]), (258, 772));
    }
}
