//! Averaged pitch readings and octave tracking for calibrating oscillators.

use crate::device::TIMEBASES;
use crate::protocol::sample_rate;
use std::collections::VecDeque;

/// Readings averaged together.
pub const AVERAGE: usize = 8;
/// A reading this far from the average, in cents, means the pitch was changed.
const JUMP: f64 = 8.0;
/// Search for a new pitch from 78 kS/s, fast enough that audio pitches cannot alias.
const SEARCH: usize = 13;
const SLOWEST: usize = 18;

pub fn cents(f: f64, reference: f64) -> f64 {
    1200.0 * (f / reference).log2()
}

#[derive(Default)]
pub struct Tuner {
    readings: VecDeque<f64>,
    /// Octave above the first recorded pitch, and frequency. Kept in octave order.
    pub rows: Vec<(i32, f64)>,
    base: Option<f64>,
}

fn rate(timebase: usize) -> f64 {
    sample_rate(TIMEBASES[timebase].1)
}

/// The slowest timebase that still gives 20 samples per cycle, to fit in the most cycles.
fn best_timebase(freq: f64) -> usize {
    (0..=SLOWEST).rev().find(|&t| rate(t) >= 20.0 * freq).unwrap_or(0)
}

impl Tuner {
    /// Takes a reading made at `timebase` and returns the timebase to use next.
    pub fn push(&mut self, freq: Option<f64>, timebase: usize) -> usize {
        let Some(f) = freq else {
            self.readings.clear();
            return if (SEARCH..SLOWEST).contains(&timebase) { timebase + 1 } else { SEARCH };
        };
        if self.average().is_some_and(|a| cents(f, a).abs() > JUMP) {
            self.readings.clear();
            return SEARCH;
        }
        let best = best_timebase(f);
        // The second case stops a pitch near a boundary from switching back and forth.
        let settled = timebase == best || (timebase == best + 1 && rate(timebase) >= 16.0 * f);
        if !settled {
            self.readings.clear();
            return best;
        }
        self.readings.push_back(f);
        if self.readings.len() > AVERAGE {
            self.readings.pop_front();
        }
        timebase
    }

    pub fn reset(&mut self) {
        self.readings.clear();
    }

    pub fn clear_rows(&mut self) {
        self.rows.clear();
        self.base = None;
    }

    pub fn count(&self) -> usize {
        self.readings.len()
    }

    pub fn average(&self) -> Option<f64> {
        let n = self.readings.len();
        (n > 0).then(|| self.readings.iter().sum::<f64>() / n as f64)
    }

    /// Spread of the individual readings, in cents.
    pub fn spread(&self) -> Option<f64> {
        let a = self.average()?;
        let n = self.readings.len();
        (n > 1).then(|| (self.readings.iter().map(|&f| cents(f, a).powi(2)).sum::<f64>() / (n - 1) as f64).sqrt())
    }

    /// Octave nearest to `f`, and the error in cents. Needs a recorded base pitch.
    pub fn octave(&self, f: f64) -> Option<(i32, f64)> {
        let c = cents(f, self.base?);
        let n = (c / 1200.0).round();
        Some((n as i32, c - n * 1200.0))
    }

    /// Records the averaged pitch. The first one becomes the base; repeating an octave replaces it.
    pub fn record(&mut self) -> Result<i32, &'static str> {
        if self.count() < AVERAGE {
            return Err("still averaging, try again in a moment");
        }
        let f = self.average().ok_or("no pitch")?;
        self.base.get_or_insert(f);
        let (n, _) = self.octave(f).ok_or("no pitch")?;
        if n == 0 {
            self.base = Some(f);
        }
        self.rows.retain(|r| r.0 != n);
        self.rows.push((n, f));
        self.rows.sort_by_key(|r| r.0);
        Ok(n)
    }

    /// Best-fit cents per octave across the recorded rows. Perfect tracking is 1200.
    pub fn scale(&self) -> Option<f64> {
        let base = self.base?;
        let n = self.rows.len() as f64;
        if self.rows.len() < 2 {
            return None;
        }
        let pts: Vec<(f64, f64)> = self.rows.iter().map(|&(o, f)| (o as f64, cents(f, base))).collect();
        let (mx, my) = (pts.iter().map(|p| p.0).sum::<f64>() / n, pts.iter().map(|p| p.1).sum::<f64>() / n);
        let top: f64 = pts.iter().map(|p| (p.0 - mx) * (p.1 - my)).sum();
        let bottom: f64 = pts.iter().map(|p| (p.0 - mx).powi(2)).sum();
        Some(top / bottom)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{device::{Device, Settings}, dsp, fake::Fake};
    use std::time::Duration;

    /// Runs the tuner against the simulated instrument until the average fills.
    fn settle(t: &mut Tuner, d: &mut Device, s: &mut Settings) -> f64 {
        for _ in 0..60 {
            let f = d.capture(s, &mut || false).unwrap().unwrap();
            s.timebase = t.push(dsp::measure(&f.volts[0], s.rate(), s.range(0).step()).freq, s.timebase);
            if t.count() == AVERAGE {
                return t.average().unwrap();
            }
        }
        panic!("never settled at timebase {}", s.timebase);
    }

    #[test]
    fn measures_known_tracking_error() {
        let mut t = Tuner::default();
        let mut s = Settings::default();
        for octave in 0..7 {
            // 6 cents sharp per octave, across C1 to C7.
            let hz = 32.703 * 2f64.powf(octave as f64 * 1206.0 / 1200.0);
            let mut d = Device::open(Box::new(Fake::tone(hz)), Duration::ZERO).unwrap();
            t.reset();
            let got = settle(&mut t, &mut d, &mut s);
            assert!(cents(got, hz).abs() < 0.3, "{hz} Hz read {got}, {:.2}c", cents(got, hz));
            assert_eq!(t.record(), Ok(octave));
        }
        assert!((t.scale().unwrap() - 1206.0).abs() < 0.1, "{:?}", t.scale());
    }

    #[test]
    fn large_jump_restarts_the_search() {
        let mut t = Tuner::default();
        let tb = best_timebase(110.0);
        assert_eq!(t.push(Some(110.0), tb), tb);
        assert_eq!(t.push(Some(1760.0), tb), SEARCH);
        assert_eq!(t.count(), 0);
    }

    #[test]
    fn remeasuring_replaces_a_row() {
        let mut t = Tuner::default();
        for f in [100.0, 201.0, 200.0] {
            t.reset();
            while t.count() < AVERAGE {
                t.push(Some(f), best_timebase(f));
            }
            t.record().unwrap();
        }
        assert_eq!(t.rows, vec![(0, 100.0), (1, 200.0)]);
        assert!((t.scale().unwrap() - 1200.0).abs() < 1e-9);
    }

    #[test]
    fn silence_searches_and_wraps() {
        let mut t = Tuner::default();
        assert_eq!(t.push(None, SEARCH), SEARCH + 1);
        assert_eq!(t.push(None, SLOWEST), SEARCH);
        assert_eq!(t.push(None, 3), SEARCH);
    }
}
