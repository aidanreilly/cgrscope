//! The built-in signal generator: what it can play, and the commands that set it up.

use std::f64::consts::TAU;

/// Peak to peak output at full level, with nothing loading it.
pub const MAX_VPP: f64 = 6.0;
pub const MIN_HZ: f64 = 0.1;
pub const MAX_HZ: f64 = 2e6;
/// Smallest frequency step, from the manual.
const RESOLUTION: f64 = 0.09313225746;
/// Points in one cycle of the stored waveform.
pub const POINTS: usize = 256;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Wave {
    Sine,
    Triangle,
    Saw,
    Square,
    Noise,
}

impl Wave {
    pub fn name(self) -> &'static str {
        match self {
            Wave::Sine => "sine",
            Wave::Triangle => "triangle",
            Wave::Saw => "saw",
            Wave::Square => "square",
            Wave::Noise => "noise",
        }
    }

    pub fn next(self) -> Wave {
        match self {
            Wave::Sine => Wave::Triangle,
            Wave::Triangle => Wave::Saw,
            Wave::Saw => Wave::Square,
            Wave::Square => Wave::Noise,
            Wave::Noise => Wave::Sine,
        }
    }

    /// One cycle as converter values. The output is inverted, so 0 is the positive peak,
    /// as in the waveform files that came with the original software.
    pub fn table(self) -> [u8; POINTS] {
        std::array::from_fn(|i| {
            let t = i as f64 / POINTS as f64;
            let y = match self {
                Wave::Sine => (TAU * t).sin(),
                Wave::Triangle => 1.0 - 4.0 * ((t + 0.25).fract() - 0.5).abs(),
                Wave::Saw => 2.0 * i as f64 / (POINTS - 1) as f64 - 1.0,
                Wave::Square if t < 0.5 => 1.0,
                Wave::Square => -1.0,
                Wave::Noise => 0.0,
            };
            (127.5 - 127.5 * y).round() as u8
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Generator {
    pub wave: Wave,
    pub hz: f64,
    pub vpp: f64,
    pub on: bool,
}

impl Default for Generator {
    fn default() -> Self {
        Generator { wave: Wave::Sine, hz: 440.0, vpp: MAX_VPP, on: false }
    }
}

fn steps(hz: f64) -> u32 {
    (hz.clamp(MIN_HZ, MAX_HZ) / RESOLUTION).round() as u32
}

/// The frequency the hardware really plays when asked for `hz`.
pub fn actual_hz(hz: f64) -> f64 {
    steps(hz) as f64 * RESOLUTION
}

pub fn frequency_cmd(hz: f64) -> String {
    let [a, b, c, d] = steps(hz).to_be_bytes();
    format!("W F {a} {b} {c} {d}")
}

pub fn level_cmd(vpp: f64) -> String {
    format!("W A {}", (vpp / MAX_VPP * 255.0).round().clamp(0.0, 255.0) as u8)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn manual_frequency_example() {
        assert_eq!(frequency_cmd(1000.0), "W F 0 0 41 241");
        assert!((actual_hz(1000.0) - 1000.0).abs() < 0.05);
    }

    #[test]
    fn levels_cover_the_whole_range() {
        assert_eq!(level_cmd(0.0), "W A 0");
        assert_eq!(level_cmd(MAX_VPP / 2.0), "W A 128");
        assert_eq!(level_cmd(MAX_VPP), "W A 255");
    }

    #[test]
    fn waves_rise_from_the_middle_and_use_every_step() {
        // The original sine starts 128 124 121 118 and reaches 0 a quarter of the way in.
        let sine = Wave::Sine.table();
        assert_eq!((sine[0], sine[1], sine[64], sine[192]), (128, 124, 0, 255));
        for w in [Wave::Sine, Wave::Triangle, Wave::Saw, Wave::Square] {
            let t = w.table();
            assert_eq!((t.iter().min(), t.iter().max()), (Some(&0), Some(&255)), "{w:?}");
        }
        assert_eq!((Wave::Saw.table()[0], Wave::Square.table()[0]), (255, 0));
    }
}
