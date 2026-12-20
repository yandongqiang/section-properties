//! PP2a: time-history signal post-processing (GUI-free, zero new
//! dependencies): a hand-written radix-2 FFT amplitude spectrum,
//! per-channel peak statistics and an SDOF floor response spectrum.
//!
//! Locked defaults (PP2 scope check decision 3/4): Hann window and
//! demeaning **on** (both GUI toggles), zero-padding to the next power
//! of two, single-sided **amplitude** spectrum (not PSD).  The padded
//! length only interpolates the frequency grid — bin amplitudes are
//! scaled by the window sum, so a bin-centred tone reads its true
//! amplitude with or without padding; leakage / scalloping of
//! off-bin tones remains and is labelled partial in the UI.  Samples
//! are assumed uniformly spaced (the integrators guarantee it; a
//! file record's dt is the whole-record average — inherited partial).

use std::f64::consts::PI;

/// FFT options (GUI-editable; defaults per the scope check).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FftOptions {
    /// Hann window (leakage suppression; coherent-gain corrected).
    pub hann: bool,
    /// Subtract the mean before windowing.
    pub demean: bool,
}

impl Default for FftOptions {
    fn default() -> Self {
        Self {
            hann: true,
            demean: true,
        }
    }
}

/// Single-sided amplitude spectrum of a uniformly sampled channel.
#[derive(Debug, Clone, PartialEq)]
pub struct AmplitudeSpectrum {
    /// Bin frequencies (Hz), `0..=Nyquist`.
    pub freqs: Vec<f64>,
    /// Bin amplitudes (channel unit): a bin-centred cosine of
    /// amplitude `A` reads `A` at its bin (DC / Nyquist not doubled).
    pub amps: Vec<f64>,
    /// Input sample count.
    pub n_samples: usize,
    /// FFT length after zero-padding (power of two).
    pub n_fft: usize,
    /// Sampling interval (s).
    pub dt: f64,
    pub hann: bool,
    pub demeaned: bool,
}

impl AmplitudeSpectrum {
    /// True when zero-padding interpolated the frequency grid
    /// (partial labelling in the UI).
    pub fn padded(&self) -> bool {
        self.n_fft > self.n_samples
    }

    /// Frequency resolution of the *record* (Hz), `1/(n·dt)` — the
    /// padded grid is finer but carries no extra information.
    pub fn record_resolution(&self) -> f64 {
        if self.n_samples > 0 && self.dt > 0.0 {
            1.0 / (self.n_samples as f64 * self.dt)
        } else {
            0.0
        }
    }

    /// Largest bin above DC: `(frequency Hz, amplitude)`.
    pub fn peak(&self) -> Option<(f64, f64)> {
        self.freqs.iter().zip(&self.amps).skip(1).fold(
            None,
            |best: Option<(f64, f64)>, (&f, &a)| {
                if best.is_none_or(|(_, ba)| a > ba) {
                    Some((f, a))
                } else {
                    best
                }
            },
        )
    }
}

/// In-place iterative radix-2 FFT (decimation in time, bit-reversal
/// permutation).  `re` / `im` must have equal power-of-two length.
fn fft_radix2(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    debug_assert!(n.is_power_of_two() && im.len() == n);
    if n < 2 {
        return;
    }
    // Bit-reversal permutation.
    let bits = n.trailing_zeros();
    for i in 0..n {
        let j = (i as u32).reverse_bits() >> (32 - bits);
        let j = j as usize;
        if j > i {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let ang = -2.0 * PI / len as f64;
        let (wr, wi) = (ang.cos(), ang.sin());
        for chunk in (0..n).step_by(len) {
            let (mut cwr, mut cwi) = (1.0f64, 0.0f64);
            for k in 0..len / 2 {
                let (a, b) = (chunk + k, chunk + k + len / 2);
                let (tr, ti) = (re[b] * cwr - im[b] * cwi, re[b] * cwi + im[b] * cwr);
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
                let next = cwr * wr - cwi * wi;
                cwi = cwr * wi + cwi * wr;
                cwr = next;
            }
        }
        len *= 2;
    }
}

/// Amplitude spectrum of `samples` taken every `dt` seconds.
/// `None` for fewer than 2 samples or a non-positive `dt`.
pub fn amplitude_spectrum(samples: &[f64], dt: f64, opts: FftOptions) -> Option<AmplitudeSpectrum> {
    let n = samples.len();
    if n < 2 || dt <= 0.0 || !dt.is_finite() {
        return None;
    }
    let mean = if opts.demean {
        samples.iter().sum::<f64>() / n as f64
    } else {
        0.0
    };
    let n_fft = n.next_power_of_two();
    let mut re = vec![0.0; n_fft];
    let mut im = vec![0.0; n_fft];
    let mut window_sum = 0.0;
    for (i, &x) in samples.iter().enumerate() {
        let w = if opts.hann {
            // Periodic Hann (denominator n, not n-1): exact coherent
            // gain 0.5 for bin-centred tones.
            0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()
        } else {
            1.0
        };
        window_sum += w;
        re[i] = (x - mean) * w;
    }
    if window_sum <= 0.0 {
        return None;
    }
    fft_radix2(&mut re, &mut im);
    let half = n_fft / 2;
    let mut freqs = Vec::with_capacity(half + 1);
    let mut amps = Vec::with_capacity(half + 1);
    for k in 0..=half {
        freqs.push(k as f64 / (n_fft as f64 * dt));
        let mag = re[k].hypot(im[k]) / window_sum;
        // Single-sided: double every bin except DC and Nyquist.
        amps.push(if k == 0 || k == half { mag } else { 2.0 * mag });
    }
    Some(AmplitudeSpectrum {
        freqs,
        amps,
        n_samples: n,
        n_fft,
        dt,
        hann: opts.hann,
        demeaned: opts.demean,
    })
}

/// Per-channel peak statistics of a time-history channel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PeakStats {
    pub max: f64,
    pub min: f64,
    /// Sample index of `max` / `min` (first occurrence).
    pub argmax: usize,
    pub argmin: usize,
    pub mean: f64,
    /// Root mean square about zero (not about the mean).
    pub rms: f64,
    /// `max(|max|, |min|)`.
    pub peak_abs: f64,
    /// Crest factor `peak_abs / rms` (0 when `rms` is 0).
    pub crest_factor: f64,
}

/// Peak statistics of `samples`; `None` when empty.
pub fn peak_stats(samples: &[f64]) -> Option<PeakStats> {
    if samples.is_empty() {
        return None;
    }
    let (mut max, mut min, mut argmax, mut argmin) = (f64::NEG_INFINITY, f64::INFINITY, 0, 0);
    let (mut sum, mut sq) = (0.0, 0.0);
    for (i, &x) in samples.iter().enumerate() {
        if x > max {
            max = x;
            argmax = i;
        }
        if x < min {
            min = x;
            argmin = i;
        }
        sum += x;
        sq += x * x;
    }
    let n = samples.len() as f64;
    let rms = (sq / n).sqrt();
    let peak_abs = max.abs().max(min.abs());
    Some(PeakStats {
        max,
        min,
        argmax,
        argmin,
        mean: sum / n,
        rms,
        peak_abs,
        crest_factor: if rms > 0.0 { peak_abs / rms } else { 0.0 },
    })
}

/// One point of an SDOF response spectrum.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpectrumPoint {
    /// SDOF period (s).
    pub period: f64,
    /// Peak absolute acceleration of the SDOF mass (m/s²) — the
    /// floor-spectrum ordinate for equipment on that floor.
    pub sa_abs: f64,
    /// Peak relative displacement (m).
    pub sd: f64,
    /// Peak relative velocity (m/s).
    pub sv: f64,
}

/// Elastic SDOF response spectrum of a base-acceleration record
/// (typically a floor absolute-acceleration channel): for every
/// period, integrate `ü + 2ζωu̇ + ω²u = -a_base(t)` with Newmark
/// average acceleration (γ=1/2, β=1/4, the same scheme as the modal
/// time-history integrator) at the record's own `dt`.
///
/// Partial labelling: periods below ~10·dt are integrated coarsely
/// (the caller chooses the grid; defaults start at 0.02 s for
/// dt = 0.01 s records is already coarse — the UI warns), and the
/// spectrum is elastic / single-component.
pub fn sdof_response_spectrum(
    base_accel: &[f64],
    dt: f64,
    periods: &[f64],
    zeta: f64,
) -> Vec<SpectrumPoint> {
    if base_accel.len() < 2 || dt <= 0.0 || dt.is_nan() {
        return Vec::new();
    }
    periods
        .iter()
        .filter(|&&t| t > 0.0 && t.is_finite())
        .map(|&period| {
            let w = 2.0 * PI / period;
            let (c, k) = (2.0 * zeta * w, w * w);
            // Newmark average acceleration, unit mass.
            let k_hat = k + 4.0 / (dt * dt) + 2.0 * c / dt;
            let (mut u, mut v) = (0.0f64, 0.0f64);
            let mut a = -base_accel[0];
            let (mut sd, mut sv, mut sa) = (0.0f64, 0.0f64, a.abs());
            for &ag in &base_accel[1..] {
                let f_hat = -ag + (4.0 / (dt * dt) + 2.0 * c / dt) * u + (4.0 / dt + c) * v + a;
                let u_new = f_hat / k_hat;
                let a_new = 4.0 / (dt * dt) * (u_new - u) - 4.0 / dt * v - a;
                let v_new = v + 0.5 * dt * (a + a_new);
                u = u_new;
                v = v_new;
                a = a_new;
                sd = sd.max(u.abs());
                sv = sv.max(v.abs());
                // Absolute acceleration = a_rel + a_base = -(2ζωu̇+ω²u).
                sa = sa.max((c * v + k * u).abs());
            }
            SpectrumPoint {
                period,
                sa_abs: sa,
                sd,
                sv,
            }
        })
        .collect()
}

/// Log-spaced period grid for the floor-spectrum scan (GUI-editable
/// bounds / count, clamped to sane ranges).
pub fn period_grid(t_min: f64, t_max: f64, count: usize) -> Vec<f64> {
    let count = count.clamp(2, 1000);
    let lo = t_min.clamp(0.001, 100.0);
    let hi = t_max.clamp(lo * 1.01, 1000.0);
    (0..count)
        .map(|i| lo * (hi / lo).powf(i as f64 / (count - 1) as f64))
        .collect()
}

// ── Time-history channels ────────────────────────────────────────────

/// A selectable time-history channel at one node / direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThChannel {
    /// Relative displacement (m).
    Disp,
    /// Relative velocity (m/s).
    Vel,
    /// Relative acceleration (m/s²) — what the solver stores.
    AccelRel,
    /// Absolute acceleration (m/s²): relative + ground (PP2a; needs
    /// the stored excitation sequence).
    AccelAbs,
    /// Ground (excitation) acceleration along the direction (m/s²).
    Ground,
    /// Base shear along the direction (N).
    BaseShear,
}

impl ThChannel {
    pub const ALL: [ThChannel; 6] = [
        ThChannel::Disp,
        ThChannel::Vel,
        ThChannel::AccelRel,
        ThChannel::AccelAbs,
        ThChannel::Ground,
        ThChannel::BaseShear,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            ThChannel::Disp => "Displacement (relative)",
            ThChannel::Vel => "Velocity (relative)",
            ThChannel::AccelRel => "Acceleration (relative)",
            ThChannel::AccelAbs => "Acceleration (absolute)",
            ThChannel::Ground => "Ground acceleration",
            ThChannel::BaseShear => "Base shear",
        }
    }

    pub const fn unit(self) -> &'static str {
        match self {
            ThChannel::Disp => "m",
            ThChannel::Vel => "m/s",
            ThChannel::AccelRel | ThChannel::AccelAbs | ThChannel::Ground => "m/s²",
            ThChannel::BaseShear => "N",
        }
    }
}

/// Borrowed histories of one time-history run (linear or nonlinear —
/// both store the same shapes since PP2a added the excitation).
pub struct ThHistories<'a> {
    pub times: &'a [f64],
    pub disp: &'a [Vec<f64>],
    pub vel: &'a [Vec<f64>],
    pub accel: &'a [Vec<f64>],
    /// Ground acceleration vector per sample (zero for force
    /// excitation / pre-PP2a results).
    pub ground_accel: &'a [[f64; 3]],
    pub base_shear: &'a [[f64; 3]],
}

impl ThHistories<'_> {
    /// Uniform sampling interval (s) from the stored times.
    pub fn dt(&self) -> f64 {
        if self.times.len() > 1 {
            (self.times[self.times.len() - 1] - self.times[0]) / (self.times.len() - 1) as f64
        } else {
            0.0
        }
    }

    /// One channel at `node` (index) / `dir` (0..3).  Absolute
    /// acceleration adds the ground component along `dir`; when no
    /// excitation was stored it equals the relative channel (the UI
    /// labels that case).
    pub fn channel(&self, ch: ThChannel, node: usize, dir: usize) -> Vec<f64> {
        let dof = 6 * node + dir.min(2);
        let at = |rows: &[Vec<f64>]| -> Vec<f64> {
            rows.iter()
                .map(|r| r.get(dof).copied().unwrap_or(0.0))
                .collect()
        };
        match ch {
            ThChannel::Disp => at(self.disp),
            ThChannel::Vel => at(self.vel),
            ThChannel::AccelRel => at(self.accel),
            ThChannel::AccelAbs => self
                .accel
                .iter()
                .enumerate()
                .map(|(i, r)| {
                    r.get(dof).copied().unwrap_or(0.0)
                        + self.ground_accel.get(i).map_or(0.0, |g| g[dir.min(2)])
                })
                .collect(),
            ThChannel::Ground => (0..self.times.len())
                .map(|i| self.ground_accel.get(i).map_or(0.0, |g| g[dir.min(2)]))
                .collect(),
            ThChannel::BaseShear => self.base_shear.iter().map(|b| b[dir.min(2)]).collect(),
        }
    }

    /// True when a non-zero excitation sequence is stored (absolute
    /// acceleration / floor spectrum are meaningful).
    pub fn has_excitation(&self) -> bool {
        self.ground_accel
            .iter()
            .any(|g| g.iter().any(|v| *v != 0.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(freq: f64, amp: f64, phase: f64, dt: f64, n: usize) -> Vec<f64> {
        (0..n)
            .map(|i| amp * (2.0 * PI * freq * i as f64 * dt + phase).cos())
            .collect()
    }

    #[test]
    fn fft_bin_centred_tone_exact_amplitude() {
        // dt=0.01, n=1000 → record 10 s, resolution 0.1 Hz; 5 Hz is a
        // bin centre.  Hann + demean (defaults) and rectangular alike
        // must read the true amplitude 2.0 at 5 Hz.
        let dt = 0.01;
        let x: Vec<f64> = tone(5.0, 2.0, 0.3, dt, 1000)
            .iter()
            .zip(tone(13.0, 0.5, 0.0, dt, 1000))
            .map(|(a, b)| a + b + 1.25)
            .collect();
        for opts in [
            FftOptions::default(),
            FftOptions {
                hann: false,
                demean: true,
            },
        ] {
            let s = amplitude_spectrum(&x, dt, opts).unwrap();
            assert_eq!(s.n_fft, 1024, "zero-padded to a power of two");
            assert!(s.padded());
            let (f, a) = s.peak().unwrap();
            // Padded grid: bin spacing 1/(1024·0.01)=0.0977 Hz, the
            // 5 Hz tone falls between bins — peak within one grid
            // step, amplitude within scalloping loss (<12% Hann,
            // <37% rectangular worst case; here much closer).
            assert!((f - 5.0).abs() <= 0.1, "peak at {f} Hz");
            assert!((a - 2.0).abs() < 0.25, "peak amp {a}");
            // DC removed by demeaning.
            assert!(s.amps[0] < 1e-9, "DC {}", s.amps[0]);
        }
        // Power-of-two record: exact bin, exact amplitude.
        let x = tone(6.25, 3.0, 0.0, 0.01, 1024); // bin 64 of 1024
        for hann in [true, false] {
            let s = amplitude_spectrum(&x, 0.01, FftOptions { hann, demean: true }).unwrap();
            assert!(!s.padded());
            let (f, a) = s.peak().unwrap();
            assert!((f - 6.25).abs() < 1e-12, "{f}");
            assert!((a - 3.0).abs() < 1e-9, "hann={hann} amp {a}");
        }
        // Without demeaning the offset reads at DC.
        let x: Vec<f64> = tone(6.25, 1.0, 0.0, 0.01, 1024)
            .iter()
            .map(|v| v + 2.5)
            .collect();
        let s = amplitude_spectrum(
            &x,
            0.01,
            FftOptions {
                hann: false,
                demean: false,
            },
        )
        .unwrap();
        assert!((s.amps[0] - 2.5).abs() < 1e-9);
    }

    #[test]
    fn fft_parseval_and_known_signal() {
        // Rectangular, no demean: Σx²/n = A0² + ½Σ Ak² (single-sided,
        // Nyquist term unhalved — zero here).
        let dt = 0.005;
        let n = 2048;
        let x: Vec<f64> = (0..n)
            .map(|i| {
                let t = i as f64 * dt;
                0.7 + 1.3 * (2.0 * PI * 3.0 * t).sin() + 0.4 * (2.0 * PI * 17.0 * t + 1.0).cos()
            })
            .collect();
        // 3 Hz / 17 Hz are not bin centres of the 10.24 s record
        // (resolution 0.0977) — Parseval still holds exactly.
        let s = amplitude_spectrum(
            &x,
            dt,
            FftOptions {
                hann: false,
                demean: false,
            },
        )
        .unwrap();
        let mean_sq = x.iter().map(|v| v * v).sum::<f64>() / n as f64;
        let spec_sq = s.amps[0] * s.amps[0]
            + 0.5
                * s.amps[1..s.amps.len() - 1]
                    .iter()
                    .map(|a| a * a)
                    .sum::<f64>()
            + s.amps[s.amps.len() - 1].powi(2);
        assert!(
            (mean_sq - spec_sq).abs() < 1e-9 * mean_sq,
            "Parseval: {mean_sq} vs {spec_sq}"
        );
        assert!(amplitude_spectrum(&[1.0], dt, FftOptions::default()).is_none());
        assert!(amplitude_spectrum(&x, 0.0, FftOptions::default()).is_none());
    }

    #[test]
    fn peak_stats_known_channel() {
        let x = vec![1.0, -2.0, 3.0, -4.0];
        let s = peak_stats(&x).unwrap();
        assert_eq!((s.max, s.min, s.argmax, s.argmin), (3.0, -4.0, 2, 3));
        assert!((s.mean + 0.5).abs() < 1e-15);
        assert!((s.rms - (30.0f64 / 4.0).sqrt()).abs() < 1e-15);
        assert!((s.crest_factor - 4.0 / s.rms).abs() < 1e-15);
        // Sine: crest factor √2.
        let x = tone(2.0, 5.0, 0.0, 0.001, 10000);
        let s = peak_stats(&x).unwrap();
        assert!((s.crest_factor - 2.0f64.sqrt()).abs() < 0.01);
        assert!(peak_stats(&[]).is_none());
    }

    #[test]
    fn sdof_spectrum_step_and_resonance() {
        // Undamped SDOF under a step base acceleration a0: relative
        // displacement peaks at 2·a0/ω², absolute acceleration at 2·a0.
        let dt = 0.001;
        let a0 = 3.0;
        let record = vec![a0; 4000];
        let period = 0.5;
        let w = 2.0 * PI / period;
        let pts = sdof_response_spectrum(&record, dt, &[period], 0.0);
        assert_eq!(pts.len(), 1);
        assert!(
            (pts[0].sd - 2.0 * a0 / (w * w)).abs() < 0.01 * 2.0 * a0 / (w * w),
            "sd {} vs {}",
            pts[0].sd,
            2.0 * a0 / (w * w)
        );
        assert!(
            (pts[0].sa_abs - 2.0 * a0).abs() < 0.06,
            "sa {}",
            pts[0].sa_abs
        );
        // Rigid limit: a very short period follows a smooth ground
        // motion (a step would still overshoot to ~2·a0 on the first
        // swing, whatever the period).
        let smooth = tone(0.5, a0, -std::f64::consts::FRAC_PI_2, dt, 4000);
        let pts = sdof_response_spectrum(&smooth, dt, &[0.01], 0.05);
        assert!(
            (pts[0].sa_abs - a0).abs() < 0.05 * a0,
            "rigid sa {}",
            pts[0].sa_abs
        );
        // Resonance: harmonic base accel at the SDOF frequency,
        // steady-state absolute-acceleration amplification ≈ 1/(2ζ)
        // for small ζ (transmissibility at r=1 is √(1+(2ζ)²)/(2ζ)).
        let zeta = 0.02;
        let f0 = 2.0;
        let record = tone(f0, 1.0, 0.0, 0.002, 20000); // 40 s
        let pts = sdof_response_spectrum(&record, 0.002, &[1.0 / f0], zeta);
        let expect = (1.0 + (2.0 * zeta).powi(2)).sqrt() / (2.0 * zeta);
        assert!(
            (pts[0].sa_abs - expect).abs() < 0.03 * expect,
            "resonant sa {} vs {expect}",
            pts[0].sa_abs
        );
        // Off-resonance period amplifies far less.
        let pts = sdof_response_spectrum(&record, 0.002, &[0.1], zeta);
        assert!(pts[0].sa_abs < 2.0, "off-resonance sa {}", pts[0].sa_abs);
        // Grid helper.
        let g = period_grid(0.02, 5.0, 100);
        assert_eq!(g.len(), 100);
        assert!((g[0] - 0.02).abs() < 1e-12 && (g[99] - 5.0).abs() < 1e-9);
        assert!(g.windows(2).all(|w| w[1] > w[0]));
    }

    #[test]
    fn channels_absolute_acceleration() {
        let times = vec![0.0, 0.01, 0.02];
        let disp = vec![vec![0.0; 6]; 3];
        let vel = vec![vec![0.0; 6]; 3];
        let accel = vec![vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0]; 3];
        let ground = vec![[2.0, 0.0, 0.0], [3.0, 0.0, 0.0], [4.0, 0.0, 0.0]];
        let shear = vec![[10.0, 0.0, 0.0]; 3];
        let h = ThHistories {
            times: &times,
            disp: &disp,
            vel: &vel,
            accel: &accel,
            ground_accel: &ground,
            base_shear: &shear,
        };
        assert!(h.has_excitation());
        assert_eq!(h.channel(ThChannel::AccelAbs, 0, 0), vec![3.0, 4.0, 5.0]);
        assert_eq!(h.channel(ThChannel::Ground, 0, 0), vec![2.0, 3.0, 4.0]);
        assert_eq!(h.channel(ThChannel::BaseShear, 0, 0), vec![10.0; 3]);
        assert!((h.dt() - 0.01).abs() < 1e-15);
    }
}
