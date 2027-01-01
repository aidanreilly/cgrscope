//! Frequency response: plays a sine at each frequency in turn and compares the two inputs.
//!
//! Input A hears the generator and input B hears the circuit under test, so the generator's
//! own level and timing cancel out.

use crate::device::{Device, Frame, Settings, TIMEBASES};
use crate::dsp;
use crate::generator::{actual_hz, Generator, Wave};
use crate::protocol::{sample_rate, Range, Source, DEPTH};
use anyhow::Result;
use std::f64::consts::TAU;
use std::time::Duration;

/// Lowest and highest frequency to choose from, in Hz.
pub const SPANS: [(f64, f64); 5] = [(20.0, 20e3), (100.0, 10e3), (20.0, 2e3), (2.0, 200.0), (1e3, 1e6)];
const PER_DECADE: f64 = 20.0;
/// Cycles that have to fit in a capture.
const CYCLES: f64 = 3.0;
/// The first timebase that fills most of a capture after the trigger.
const FASTEST: usize = 6;
/// Volts per division that select the wide and the narrow input range.
const WIDE: usize = 5;
const NARROW: usize = 3;
/// Inputs that peak below this switch to the narrow range, in volts.
const SMALL: f32 = 2.2;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plan {
    /// Tells sweeps apart, so late results from an old one can be ignored.
    pub id: u32,
    pub span: (f64, f64),
    pub vpp: f64,
}

impl Plan {
    fn steps(&self) -> usize {
        ((self.span.1 / self.span.0).log10() * PER_DECADE).round() as usize
    }

    pub fn len(&self) -> usize {
        self.steps() + 1
    }

    pub fn hz(&self, i: usize) -> f64 {
        actual_hz(self.span.0 * (self.span.1 / self.span.0).powf(i as f64 / self.steps() as f64))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    pub hz: f64,
    pub db: f64,
    pub degrees: f64,
    /// The output is too small for the converter to measure properly.
    pub faint: bool,
}

/// Peak voltage and phase, in radians, of the part of `v` at `hz`, and the RMS voltage of
/// whatever else is there.
///
/// Fits a sine, a cosine and a constant, which copes with a capture that does not hold a
/// whole number of cycles. Cutting to whole cycles first keeps harmonics out of the result.
fn tone(v: &[f32], hz: f64, rate: f64) -> (f64, f64, f64) {
    let per_cycle = rate / hz;
    let whole = (v.len() as f64 / per_cycle).floor() * per_cycle;
    let n = if whole >= 1.0 { (whole.round() as usize).min(v.len()) } else { v.len() };
    // Normal equations, with the right-hand side as a fourth column.
    let mut m = [[0f64; 4]; 3];
    for (i, &y) in v[..n].iter().enumerate() {
        let (s, c) = (TAU * hz * i as f64 / rate).sin_cos();
        let row = [s, c, 1.0, y as f64];
        for a in 0..3 {
            for b in 0..4 {
                m[a][b] += row[a] * row[b];
            }
        }
    }
    for p in 0..3 {
        for r in 0..3 {
            if r != p {
                let k = m[r][p] / m[p][p];
                for c in 0..4 {
                    m[r][c] -= k * m[p][c];
                }
            }
        }
    }
    let (a, b) = (m[0][3] / m[0][0], m[1][3] / m[1][1]);
    let dc = m[2][3] / m[2][2];
    let rest: f64 = v[..n]
        .iter()
        .enumerate()
        .map(|(i, &y)| {
            let (s, c) = (TAU * hz * i as f64 / rate).sin_cos();
            (y as f64 - a * s - b * c - dc).powi(2)
        })
        .sum();
    (a.hypot(b), b.atan2(a), (rest / n as f64).sqrt())
}

/// The fastest timebase that fits in enough cycles.
fn timebase(hz: f64) -> usize {
    (FASTEST..TIMEBASES.len())
        .find(|&t| DEPTH as f64 / sample_rate(TIMEBASES[t].1) >= CYCLES / hz)
        .unwrap_or(TIMEBASES.len() - 1)
}

fn compare(f: &Frame, hz: f64) -> (f64, Point) {
    let rate = f.settings.rate();
    let (a, pa, rest) = tone(&f.volts[0], hz, rate);
    let (b, pb, _) = tone(&f.volts[1], hz, rate);
    let degrees = ((pb - pa).to_degrees() + 180.0).rem_euclid(360.0) - 180.0;
    let db = 20.0 * (b.max(1e-6) / a.max(1e-6)).log10();
    // Some other signal can look a little like the tone, but leaves plenty over.
    let heard = if rest < a * 0.2 { a } else { 0.0 };
    (heard, Point { hz, db, degrees, faint: b < f.settings.range(1).step() as f64 })
}

/// Measures one point. `vdiv` carries the input ranges over from the point before.
/// Returns the peak voltage of the generator on input A as well, or 0 if something else is there.
pub fn measure(
    dev: &mut Device,
    plan: &Plan,
    i: usize,
    vdiv: &mut [usize; 2],
    interrupted: &mut dyn FnMut() -> bool,
) -> Result<Option<(f64, Point, Frame)>> {
    let hz = plan.hz(i);
    dev.generate(&Generator { wave: Wave::Sine, hz, vpp: plan.vpp, on: true })?;
    // Let the circuit settle. A resonant filter rings for a number of cycles.
    std::thread::sleep(Duration::from_secs_f64((10.0 / hz).clamp(0.02, 0.5)));
    let mut tries = 0;
    loop {
        let s = Settings { timebase: timebase(hz), vdiv: *vdiv, source: Source::A, ..Default::default() };
        let Some(f) = dev.capture(&s, interrupted)? else { return Ok(None) };
        let mut moved = false;
        for c in 0..2 {
            let best = match s.range(c) {
                Range::Low if f.clipped[c] => WIDE,
                Range::High if dsp::robust_peak(&f.volts[c]) < SMALL => NARROW,
                _ => continue,
            };
            vdiv[c] = best;
            moved = true;
        }
        tries += 1;
        if !moved || tries == 4 {
            let (a, point) = compare(&f, hz);
            return Ok(Some((a, point, f)));
        }
    }
}

/// Input ranges to start a sweep with.
pub const START: [usize; 2] = [WIDE; 2];

/// The loudest point, and where the response crosses 3 dB below it on each side.
#[derive(Debug, PartialEq)]
pub struct Shape {
    pub peak: Point,
    pub below: Option<f64>,
    pub above: Option<f64>,
}

pub fn shape(points: &[Point]) -> Option<Shape> {
    let top = (0..points.len()).filter(|&i| !points[i].faint).max_by(|&a, &b| points[a].db.total_cmp(&points[b].db))?;
    let line = points[top].db - 20.0 * 2f64.sqrt().log10();
    // `near` is above the line and `far` below it.
    let cross = |near: Point, far: Point| {
        let t = (near.db - line) / (near.db - far.db);
        near.hz * (far.hz / near.hz).powf(t)
    };
    let below = (1..=top).rev().find(|&i| points[i - 1].db < line).map(|i| cross(points[i], points[i - 1]));
    let above = (top + 1..points.len()).find(|&i| points[i].db < line).map(|i| cross(points[i - 1], points[i]));
    Some(Shape { peak: points[top], below, above })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fake::{self, Fake};

    #[test]
    fn tone_copes_with_part_cycles_offset_and_harmonics() {
        for hz in [30.0, 47.3, 111.0] {
            let v: Vec<f32> = (0..DEPTH)
                .map(|i| {
                    let p = TAU * hz * i as f64 / 9765.6;
                    (1.5 + 2.0 * (p + 0.7).sin() + 0.3 * (3.0 * p).sin()) as f32
                })
                .collect();
            let (a, p, _) = tone(&v, hz, 9765.6);
            assert!((a - 2.0).abs() < 0.01 && (p - 0.7).abs() < 0.01, "{hz} {a} {p}");
        }
    }

    #[test]
    fn plans_cover_their_span() {
        for span in SPANS {
            let p = Plan { id: 0, span, vpp: 6.0 };
            assert!((p.hz(0) / span.0 - 1.0).abs() < 0.03 && (p.hz(p.len() - 1) / span.1 - 1.0).abs() < 0.03);
            for i in 0..p.len() {
                let t = timebase(p.hz(i));
                let cycles = DEPTH as f64 / sample_rate(TIMEBASES[t].1) * p.hz(i);
                assert!((CYCLES..200.0).contains(&cycles), "{} Hz {cycles}", p.hz(i));
            }
        }
        assert_eq!(Plan { id: 0, span: SPANS[0], vpp: 6.0 }.len(), 61);
    }

    #[test]
    fn a_sweep_finds_the_simulated_filter() {
        let mut d = Device::open(Box::new(Fake::new()), Duration::ZERO).unwrap();
        for vpp in [6.0, 1.0] {
            let plan = Plan { id: 0, span: (20.0, 20e3), vpp };
            let mut vdiv = START;
            for i in (0..plan.len()).step_by(5) {
                let (a, p, _) = measure(&mut d, &plan, i, &mut vdiv, &mut || false).unwrap().unwrap();
                let (gain, radians) = fake::filter(p.hz);
                assert!((a - vpp / 2.0).abs() < 0.05, "{a}");
                let db = 20.0 * gain.log10();
                if !p.faint {
                    let off = (p.degrees - radians.to_degrees() + 180.0).rem_euclid(360.0) - 180.0;
                    // Close to one converter step, rounding costs some accuracy.
                    let slack = if db < -40.0 { 1.0 } else { 0.5 };
                    assert!((p.db - db).abs() < slack && off.abs() < 4.0, "{p:?} should be {db} {}", radians.to_degrees());
                }
            }
        }
    }

    #[test]
    fn shape_finds_the_edges_of_a_band() {
        let p = |hz, db| Point { hz, db, degrees: 0.0, faint: false };
        let s = shape(&[p(10.0, -12.0), p(100.0, 0.0), p(1000.0, -6.0206)]).unwrap();
        assert_eq!(s.peak.hz, 100.0);
        assert!((s.above.unwrap() - 316.2).abs() < 0.5 && s.below.unwrap() < 100.0);
        let low = shape(&[p(10.0, 0.0), p(100.0, -1.0)]).unwrap();
        assert_eq!((low.below, low.above), (None, None));
        assert_eq!(shape(&[]), None);
    }
}
