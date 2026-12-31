//! Measurements on captured waveforms.

use std::f32::consts::PI;

#[derive(Clone, Copy, Debug, Default)]
pub struct Measure {
    pub min: f32,
    pub max: f32,
    pub mean: f32,
    pub vpp: f32,
    pub freq: Option<f64>,
    /// Fractional index of the first rising crossing.
    first: f64,
}

/// Swings smaller than this many ADC counts have no frequency.
const NOISE_COUNTS: f32 = 4.0;

/// Frequency comes from rising crossings of the midpoint, with hysteresis to reject noise.
/// `step` is volts per ADC count on the range the capture was taken with.
pub fn measure(v: &[f32], rate: f64, step: f32) -> Measure {
    let min = v.iter().copied().fold(f32::INFINITY, f32::min);
    let max = v.iter().copied().fold(f32::NEG_INFINITY, f32::max);
    let mean = v.iter().sum::<f32>() / v.len() as f32;
    let vpp = max - min;
    let mut m = Measure { min, max, mean, vpp, ..Default::default() };
    // A few ADC counts of wobble is noise, whatever the input range.
    if vpp < NOISE_COUNTS * step {
        return m;
    }
    let (mid, hyst) = ((max + min) / 2.0, vpp * 0.15);
    let mut low = false;
    let mut cross = None;
    let mut hits = Vec::new();
    for i in 1..v.len() {
        if v[i] < mid - hyst {
            low = true;
            cross = None;
        }
        if low && cross.is_none() && v[i - 1] < mid && v[i] >= mid {
            cross = Some((i - 1) as f64 + ((mid - v[i - 1]) / (v[i] - v[i - 1])) as f64);
        }
        if low && v[i] > mid + hyst {
            hits.extend(cross.take());
            low = false;
        }
    }
    if let [first, _, ..] = hits[..] {
        m.first = first;
        // A line fitted through every crossing averages out noise on the individual edges.
        let n = hits.len() as f64;
        let (mk, mt) = ((n - 1.0) / 2.0, hits.iter().sum::<f64>() / n);
        let top: f64 = hits.iter().enumerate().map(|(k, t)| (k as f64 - mk) * (t - mt)).sum();
        let period = top / (n * (n * n - 1.0) / 12.0);
        m.freq = Some(rate / period);
    }
    m
}

/// Degrees by which `b` lags `a`. Meaningful when both share a frequency.
pub fn phase(a: &Measure, b: &Measure, rate: f64) -> Option<f64> {
    let period = rate / a.freq?;
    b.freq?;
    Some(((b.first - a.first) / period * 360.0).rem_euclid(360.0))
}

/// Nearest small whole-number ratio `b:a`, with the error in cents.
pub fn ratio(a: f64, b: f64) -> (u32, u32, f64) {
    let mut best = (1, 1, f64::INFINITY);
    for q in 1..=8u32 {
        for p in 1..=8u32 {
            let cents = 1200.0 * (b / a * q as f64 / p as f64).log2();
            if cents.abs() < best.2.abs() - 1e-6 {
                best = (p, q, cents);
            }
        }
    }
    best
}

/// Nearest equal-tempered note, with the error in cents from A440.
pub fn note(freq: f64) -> Option<(String, f64)> {
    if !(16.0..=20_000.0).contains(&freq) {
        return None;
    }
    const NAMES: [&str; 12] = ["C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"];
    let midi = 69.0 + 12.0 * (freq / 440.0).log2();
    let n = midi.round();
    let name = format!("{}{}", NAMES[n as usize % 12], n as i32 / 12 - 1);
    Some((name, (midi - n) * 100.0))
}

/// The level that all but the largest 0.5% of samples stay within, ignoring sign.
/// A few wild samples cannot move it, while a real change in level does.
pub fn robust_peak(v: &[f32]) -> f32 {
    let mut a: Vec<f32> = v.iter().map(|x| x.abs()).collect();
    if a.is_empty() {
        return 0.0;
    }
    let k = ((a.len() as f32 * 0.995).ceil() as usize).clamp(1, a.len()) - 1;
    *a.select_nth_unstable_by(k, f32::total_cmp).1
}

/// Smooths the steps between ADC counts for drawing, and leaves real edges alone.
/// Neighbors are averaged in pairs, and only when both are within a few counts.
pub fn smooth(v: &[f32], step: f32) -> Vec<f32> {
    const REACH: usize = 6;
    let near = step * 3.5;
    (0..v.len())
        .map(|i| {
            let (mut sum, mut n) = (v[i], 1.0);
            for d in 1..=REACH.min(i).min(v.len() - 1 - i) {
                let (a, b) = (v[i - d], v[i + d]);
                if (a - v[i]).abs() > near || (b - v[i]).abs() > near {
                    break;
                }
                sum += a + b;
                n += 2.0;
            }
            sum / n
        })
        .collect()
}

/// Hann-windowed amplitude spectrum in dB relative to 1 V peak. Bin 0 is DC.
/// The input length must be a power of two.
pub fn spectrum(v: &[f32]) -> Vec<f32> {
    let n = v.len();
    let mean = v.iter().sum::<f32>() / n as f32;
    let bits = n.trailing_zeros();
    let mut re = vec![0.0f32; n];
    let mut im = vec![0.0f32; n];
    for (i, x) in v.iter().enumerate() {
        let w = 0.5 - 0.5 * (2.0 * PI * i as f32 / n as f32).cos();
        re[i.reverse_bits() >> (usize::BITS - bits)] = (x - mean) * w;
    }
    let mut len = 2;
    while len <= n {
        for k in 0..len / 2 {
            let (s, c) = (-2.0 * PI * k as f32 / len as f32).sin_cos();
            for i in (k..n).step_by(len) {
                let j = i + len / 2;
                let (tr, ti) = (re[j] * c - im[j] * s, re[j] * s + im[j] * c);
                (re[j], im[j]) = (re[i] - tr, im[i] - ti);
                re[i] += tr;
                im[i] += ti;
            }
        }
        len *= 2;
    }
    (0..n / 2)
        .map(|i| 20.0 * (re[i].hypot(im[i]) * 4.0 / n as f32).max(1e-6).log10())
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sine(freq: f32, amp: f32, phase: f32) -> Vec<f32> {
        (0..1024).map(|i| amp * (2.0 * PI * freq * i as f32 / 1024.0 + phase).sin()).collect()
    }

    #[test]
    fn frequency_and_phase() {
        let (a, b) = (measure(&sine(5.3, 2.0, 0.0), 1024.0, 0.05), measure(&sine(5.3, 1.0, -PI / 2.0), 1024.0, 0.05));
        assert!((a.freq.unwrap() - 5.3).abs() < 0.01);
        assert!((phase(&a, &b, 1024.0).unwrap() - 90.0).abs() < 1.0);
    }

    #[test]
    fn dc_has_no_frequency() {
        assert!(measure(&[5.0, 5.05].repeat(512), 1024.0, 0.05).freq.is_none());
    }

    #[test]
    fn noise_near_zero_has_no_frequency() {
        // What an unplugged high-range input reads: two counts of wobble around 0 V.
        let noise: Vec<f32> = (0..1024).map(|i| [0.0, -0.05, -0.1, -0.05][i % 4]).collect();
        assert!(measure(&noise, 1024.0, 0.05).freq.is_none());
    }

    #[test]
    fn small_signal_on_low_range_is_measured() {
        let m = measure(&sine(5.3, 0.1, 0.0), 1024.0, 0.006);
        assert!((m.freq.unwrap() - 5.3).abs() < 0.01, "{m:?}");
    }

    #[test]
    fn ratios_and_notes() {
        let (p, q, c) = ratio(110.0, 165.0);
        assert_eq!((p, q), (3, 2));
        assert!(c.abs() < 0.01);
        assert_eq!(note(440.0).unwrap().0, "A4");
        assert_eq!(note(261.63).unwrap().0, "C4");
    }

    #[test]
    fn robust_peak_ignores_a_few_wild_samples() {
        let mut v = sine(5.3, 5.0, 0.0);
        v[100] = -6.41;
        v[700] = 6.1;
        assert!((robust_peak(&v) - 5.0).abs() < 0.01, "{}", robust_peak(&v));
        // A real change in level still moves it.
        assert!((robust_peak(&sine(5.3, 7.0, 0.0)) - 7.0).abs() < 0.01);
    }

    #[test]
    fn smoothing_removes_steps_and_keeps_edges() {
        let ideal: Vec<f32> = (0..200).map(|i| i as f32 * 0.015).collect();
        let coarse: Vec<f32> = ideal.iter().map(|v| (v / 0.05).round() * 0.05).collect();
        let worst = |v: &[f32]| v.iter().zip(&ideal).skip(6).take(188).map(|(a, b)| (a - b).abs()).fold(0.0, f32::max);
        assert!(worst(&smooth(&coarse, 0.05)) < worst(&coarse) * 0.6);
        let square = [[-5.0f32; 8], [5.0; 8]].concat().repeat(4);
        assert_eq!(smooth(&square, 0.05), square);
    }

    #[test]
    fn spectrum_peak() {
        let s = spectrum(&sine(32.0, 1.0, 0.0));
        let peak = (0..s.len()).max_by(|&a, &b| s[a].total_cmp(&s[b])).unwrap();
        assert_eq!(peak, 32);
        assert!(s[32].abs() < 0.1, "{}", s[32]);
    }
}
