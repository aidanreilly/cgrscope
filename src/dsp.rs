//! Measurements on captured waveforms.

use std::f32::consts::PI;

#[derive(Clone, Copy, Debug, Default)]
pub struct Measure {
    pub min: f32,
    pub max: f32,
    /// Missing when the signal moves but the capture holds no whole cycle to average.
    pub mean: Option<f32>,
    pub vpp: f32,
    pub freq: Option<f64>,
    /// Fractional index of the first rising crossing.
    pub first: f64,
}

/// Swings smaller than this many ADC counts have no frequency.
const NOISE_COUNTS: f32 = 4.0;

/// Samples ignored at each end of the voltage range, so a stray one or two cannot move it.
const STRAYS: usize = 2;

/// The lowest and highest voltage, leaving out `STRAYS` samples at each end.
fn extremes(v: &[f32]) -> (f32, f32) {
    let mut s = v.to_vec();
    let k = STRAYS.min(s.len().saturating_sub(1) / 2);
    let last = s.len() - 1;
    let min = *s.select_nth_unstable_by(k, f32::total_cmp).1;
    let max = *s.select_nth_unstable_by(last - k, f32::total_cmp).1;
    (min, max)
}

/// Replaces each sample with the middle one of itself and its neighbors, which removes lone
/// strays that would otherwise count as crossings. Returns `None` if the signal is too fast
/// for that, with peaks so narrow that they would be cut down as well.
fn without_strays(v: &[f32], vpp: f32) -> Option<Vec<f32>> {
    let mut out = v.to_vec();
    for i in 1..v.len().saturating_sub(1) {
        let (a, b, c) = (v[i - 1], v[i], v[i + 1]);
        out[i] = a.min(b).max(a.max(b).min(c));
    }
    let (min, max) = extremes(&out);
    (max - min > vpp * 0.95).then_some(out)
}

/// The mean between two fractional sample positions, taking the trace as straight lines.
fn mean_between(v: &[f32], from: f64, to: f64) -> f32 {
    let at = |t: f64| {
        let i = (t as usize).min(v.len() - 2);
        v[i] as f64 + (v[i + 1] - v[i]) as f64 * (t - i as f64)
    };
    let (mut area, mut t) = (0.0, from);
    while t < to {
        let next = (t.floor() + 1.0).min(to);
        area += (at(t) + at(next)) / 2.0 * (next - t);
        t = next;
    }
    (area / (to - from)) as f32
}

/// Fractional indexes where `v` rises through `mid`. It has to swing `hyst` past `mid` on both
/// sides to count, which rejects noise.
fn rising(v: &[f32], mid: f32, hyst: f32) -> Vec<f64> {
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
    hits
}

/// The mean covers whole cycles, because a part cycle at the end of the capture would pull it
/// up or down depending on where the capture started. A cycle can run between rising or falling
/// crossings, whichever pair is further apart. A still voltage uses every sample.
/// Frequency comes from rising crossings of the midpoint, with hysteresis to reject noise.
/// `step` is volts per ADC count on the range the capture was taken with.
pub fn measure(v: &[f32], rate: f64, step: f32) -> Measure {
    let (min, max) = extremes(v);
    let vpp = max - min;
    let mut m = Measure { min, max, vpp, ..Default::default() };
    // A few ADC counts of wobble is noise, whatever the input range.
    if vpp < NOISE_COUNTS * step {
        m.mean = Some(v.iter().sum::<f32>() / v.len() as f32);
        return m;
    }
    let cleaned = without_strays(v, vpp);
    let v = cleaned.as_deref().unwrap_or(v);
    let (mid, hyst) = ((max + min) / 2.0, vpp * 0.15);
    let hits = rising(v, mid, hyst);
    // Falling crossings are the rising ones of the signal turned upside down.
    let falls = rising(&v.iter().map(|x| -x).collect::<Vec<_>>(), -mid, hyst);
    let span = |h: &[f64]| h.last().zip(h.first()).map_or(0.0, |(b, a)| b - a);
    let longest = if span(&falls) > span(&hits) { &falls } else { &hits };
    if let [from, .., to] = longest[..] {
        m.mean = Some(mean_between(v, from, to));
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

/// Where `v` next rises through its middle at or after sample `start`, as samples after
/// `start` within one `period`. The wave must dip a tenth of the way to its lowest point
/// first, so noise near the middle doesn't count as a crossing. None for a flat signal.
pub fn crossing_phase(v: &[f32], start: f64, period: f64) -> Option<f64> {
    let (lo, hi) = v.iter().fold((f32::MAX, f32::MIN), |(lo, hi), &x| (lo.min(x), hi.max(x)));
    let (mid, hysteresis) = ((lo + hi) / 2.0, (hi - lo) / 20.0);
    if hi - lo < 1e-6 {
        return None;
    }
    let mut armed = false;
    for (i, w) in v.windows(2).enumerate() {
        armed |= w[0] < mid - hysteresis;
        if armed && w[0] < mid && w[1] >= mid {
            let x = i as f64 + ((mid - w[0]) / (w[1] - w[0])) as f64;
            if x >= start {
                return Some((x - start).rem_euclid(period));
            }
            armed = false;
        }
    }
    None
}

/// `d` moved into the half period either side of zero.
pub fn wrap_half(d: f64, period: f64) -> f64 {
    let w = d.rem_euclid(period);
    if w > period / 2.0 { w - period } else { w }
}

/// The move from phase `from` to phase `to` that comes nearest `expected`. Phases only say
/// where a wave is within one period, so the whole periods come from the expected slip.
pub fn unwrap_drift(from: f64, to: f64, period: f64, expected: f64) -> f64 {
    let d = to - from;
    d + ((expected - d) / period).round() * period
}

/// `v` moved `d` samples later, read between samples where needed. Samples moved past
/// either end come from one `period` further in, so a steady wave stays whole.
pub fn shift_periodic(v: &[f32], d: f64, period: f64) -> Vec<f32> {
    let last = v.len().saturating_sub(1) as f64;
    (0..v.len())
        .map(|i| {
            let mut x = i as f64 - d;
            while x < 0.0 && period > 0.0 {
                x += period;
            }
            while x > last && period > 0.0 {
                x -= period;
            }
            let x = x.clamp(0.0, last);
            let (j, t) = (x.floor() as usize, (x - x.floor()) as f32);
            let next = v[(j + 1).min(v.len() - 1)];
            v[j] + (next - v[j]) * t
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

    /// A sine with a 20-sample period that rises through zero at 3.25, 23.25 and so on.
    fn rising_sine() -> Vec<f32> {
        (0..200).map(|i| (2.0 * PI * (i as f32 - 3.25) / 20.0).sin() * 4.0).collect()
    }

    #[test]
    fn the_crossing_phase_is_where_the_wave_rises_through_its_middle() {
        let v = rising_sine();
        assert!((crossing_phase(&v, 0.0, 20.0).unwrap() - 3.25).abs() < 0.05);
        // From sample 10, the next rising crossing is 23.25, which is 13.25 later.
        assert!((crossing_phase(&v, 10.0, 20.0).unwrap() - 13.25).abs() < 0.05);
        assert_eq!(crossing_phase(&[1.0; 100], 0.0, 20.0), None);
    }

    #[test]
    fn drift_follows_the_expected_slip_past_half_a_period() {
        // Measured 0 then 10.72 in a 20-sample period, while the frequencies say about -10.7:
        // the wave slipped back 0.54 of a period, not forward 0.46.
        assert!((unwrap_drift(0.0, 10.72, 20.0, -10.7) - -9.28).abs() < 1e-9);
        assert!((unwrap_drift(0.0, 10.72, 20.0, 30.0) - 30.72).abs() < 1e-9);
        assert!((unwrap_drift(5.0, 7.0, 20.0, 0.0) - 2.0).abs() < 1e-9);
    }

    #[test]
    fn drift_wraps_to_the_nearest_half_period() {
        assert_eq!(wrap_half(3.0, 20.0), 3.0);
        assert_eq!(wrap_half(15.0, 20.0), -5.0);
        assert_eq!(wrap_half(-12.0, 20.0), 8.0);
    }

    #[test]
    fn a_shifted_wave_stays_whole_to_both_edges() {
        let v = rising_sine();
        let out = shift_periodic(&v, 2.5, 20.0);
        assert_eq!(out.len(), v.len());
        for (i, &y) in out.iter().enumerate() {
            let want = (2.0 * PI * (i as f32 - 2.5 - 3.25) / 20.0).sin() * 4.0;
            assert!((y - want).abs() < 0.2, "sample {i}: {y} against {want}");
        }
    }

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
    fn mean_does_not_depend_on_where_the_capture_starts() {
        for k in 0..20 {
            let v: Vec<f32> = (0..1024).map(|i| 1.0 + 5.0 * (2.0 * PI * (i as f32 / 355.0 + k as f32 / 20.0)).sin()).collect();
            let m = measure(&v, 39062.5, 0.0521);
            assert!((m.mean.unwrap() - 1.0).abs() < 0.02, "{m:?}");
        }
    }

    #[test]
    fn one_and_a_half_cycles_always_give_a_mean() {
        for k in 0..50 {
            let v: Vec<f32> = (0..1024).map(|i| 1.0 + 5.0 * (2.0 * PI * (i as f32 * 1.65 / 1024.0 + k as f32 / 50.0)).sin()).collect();
            let m = measure(&v, 39062.5, 0.0521);
            assert!((m.mean.unwrap() - 1.0).abs() < 0.02, "{k} {m:?}");
        }
    }

    #[test]
    fn mean_is_missing_without_a_whole_cycle_but_not_for_dc() {
        let ramp: Vec<f32> = (0..1024).map(|i| i as f32 * 0.005).collect();
        assert_eq!(measure(&ramp, 39062.5, 0.0521).mean, None);
        assert_eq!(measure(&[2.5; 1024], 39062.5, 0.0521).mean, Some(2.5));
    }

    #[test]
    fn stray_samples_do_not_move_the_range() {
        let mut v: Vec<f32> = (0..1024).map(|i| 5.0 * (i as f32 * 0.02).sin()).collect();
        let clean = measure(&v, 39062.5, 0.0521);
        v[300] = -6.41;
        v[700] = 7.0;
        let m = measure(&v, 39062.5, 0.0521);
        assert!((m.vpp - clean.vpp).abs() < 0.02 && (m.min - clean.min).abs() < 0.02, "{m:?}");
    }

    #[test]
    fn a_stray_sample_is_not_a_crossing() {
        let mut v: Vec<f32> = (0..1024).map(|i| 5.0 * (2.0 * PI * i as f32 / 355.0).sin()).collect();
        v[90] = -6.41;
        let m = measure(&v, 39062.5, 0.0521);
        assert!((m.freq.unwrap() - 39062.5 / 355.0).abs() < 0.5 && m.mean.unwrap().abs() < 0.05, "{m:?}");
    }

    #[test]
    fn fast_signals_keep_their_frequency() {
        for period in [2.7f32, 3.3, 5.1, 9.7] {
            let v: Vec<f32> = (0..1024).map(|i| 5.0 * (2.0 * PI * i as f32 / period).sin()).collect();
            let f = measure(&v, 1000.0, 0.0521).freq.unwrap();
            assert!((f - 1000.0 / period as f64).abs() < 1.0, "{period} {f}");
        }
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
