//! Needle meters: how loud a signal is, and how a mechanical needle would follow it.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

/// Peak voltage of the sine that reads 0 VU, which makes it 10 V peak to peak.
pub const REFERENCE: f64 = 5.0;
/// Marks on the scale, in VU.
pub const MARKS: [i32; 11] = [-20, -10, -7, -5, -3, -2, -1, 0, 1, 2, 3];
/// How far the needle leans at either end of the scale.
const LEAN: f64 = FRAC_PI_4 * 1.1;
/// Natural frequency and damping that reach 99% in 300 ms and overshoot by about 1%.
const OMEGA: f64 = 13.0;
const DAMPING: f64 = 0.82;

/// Loudness relative to 0 VU, from the average size of the signal around its mean.
/// Like a real VU meter, it ignores DC and is set up to read correctly on a sine.
pub fn loudness(v: &[f32], mean: f32) -> f64 {
    let average = v.iter().map(|x| (x - mean).abs() as f64).sum::<f64>() / v.len().max(1) as f64;
    average * FRAC_PI_2 / REFERENCE
}

pub fn to_vu(loudness: f64) -> f64 {
    20.0 * loudness.max(1e-6).log10()
}

/// Place on the scale for a loudness, where 0 is the left end and 1 is +3 VU.
pub fn place(loudness: f64) -> f64 {
    loudness / 10f64.powf(3.0 / 20.0)
}

/// Direction from the pivot for a place on the scale: across, then up.
pub fn direction(place: f64) -> (f64, f64) {
    (LEAN * (2.0 * place - 1.0)).sin_cos()
}

/// A needle on a damped spring.
#[derive(Clone, Copy, Default)]
pub struct Needle {
    /// Where the needle points, as a loudness.
    pub at: f64,
    speed: f64,
    pub target: f64,
}

impl Needle {
    /// Moves the needle on by `seconds`. Returns true if it moved enough to see.
    pub fn step(&mut self, seconds: f64) -> bool {
        const TICK: f64 = 0.001;
        let from = self.at;
        // Stops at the pegs, a little beyond each end of the scale.
        let pegs = (0.0, 1.5);
        for _ in 0..(seconds.min(1.0) / TICK).round() as usize {
            let force = OMEGA * OMEGA * (self.target.min(3.0) - self.at) - 2.0 * DAMPING * OMEGA * self.speed;
            self.speed += force * TICK;
            self.at += self.speed * TICK;
            if self.at < pegs.0 || self.at > pegs.1 {
                self.at = self.at.clamp(pegs.0, pegs.1);
                self.speed = 0.0;
            }
        }
        (self.at - from).abs() > 2e-4
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ten_volt_sine_reads_zero_whatever_its_offset() {
        for dc in [0.0f32, 3.0] {
            let v: Vec<f32> = (0..1000).map(|i| dc + 5.0 * (i as f32 * std::f32::consts::TAU / 100.0).sin()).collect();
            assert!(to_vu(loudness(&v, dc)).abs() < 0.05);
        }
        assert!((to_vu(loudness(&[2.5; 64], 2.5))) < -100.0);
    }

    #[test]
    fn needle_takes_300_ms_with_a_slight_overshoot() {
        let mut n = Needle { target: 1.0, ..Default::default() };
        let mut reached = None;
        let mut top = 0f64;
        for ms in 1..=1500 {
            n.step(0.001);
            top = top.max(n.at);
            if n.at >= 0.99 {
                reached.get_or_insert(ms);
            }
        }
        let ms = reached.unwrap();
        assert!((270..=330).contains(&ms), "{ms} ms");
        assert!((1.005..1.02).contains(&top), "{top}");
        assert!((n.at - 1.0).abs() < 1e-3);
    }

    #[test]
    fn needle_stops_at_the_pegs() {
        let mut n = Needle { target: 50.0, ..Default::default() };
        n.step(1.0);
        assert!(n.at <= 1.5);
        n.target = 0.0;
        n.step(1.0);
        n.step(1.0);
        assert!(n.at.abs() < 0.01);
        assert!(!n.step(0.03));
    }
}
