// LPC analysis for the LHDC v5 lossless path: Hann taper, autocorrelation,
// Levinson-Durbin, 9-bit quantisation and the fixed-point residual filter.
//
// 16-bit streams run the analysis in f32 and 24-bit streams in f64, as in the
// reference encoder. Quantised coefficients and residuals are integer-only, so
// the decoder never depends on the float rounding chosen here.

use core::ops::{Add, Div, Mul, Neg, Sub};

/// Highest LPC order the bitstream can carry (`P - 5` is a 2-bit field).
pub const MAX_ORDER: usize = 8;
/// Lowest LPC order the bitstream can carry.
pub const MIN_ORDER: usize = 5;

/// Minimal float abstraction so one analysis routine serves f32 and f64.
pub trait LpcFloat:
    Copy
    + PartialOrd
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Neg<Output = Self>
{
    const ZERO: Self;
    const ONE: Self;
    const HALF: Self;
    const TWO_PI: Self;
    const COEF_FALLBACK: Self;
    fn from_i32(v: i32) -> Self;
    fn from_usize(v: usize) -> Self;
    fn cos(self) -> Self;
    fn abs(self) -> Self;
    fn is_finite(self) -> bool;
    /// Round half away from zero, saturating at the i32 range.
    fn round_to_i32(self) -> i32;
}

macro_rules! impl_lpc_float {
    ($t:ty, $pi:expr) => {
        impl LpcFloat for $t {
            const ZERO: Self = 0.0;
            const ONE: Self = 1.0;
            const HALF: Self = 0.5;
            const TWO_PI: Self = 2.0 * $pi;
            // 0x3f7f0000 as f32
            const COEF_FALLBACK: Self = 0.996_093_75;
            #[inline]
            fn from_i32(v: i32) -> Self {
                v as $t
            }
            #[inline]
            fn from_usize(v: usize) -> Self {
                v as $t
            }
            #[inline]
            fn cos(self) -> Self {
                <$t>::cos(self)
            }
            #[inline]
            fn abs(self) -> Self {
                <$t>::abs(self)
            }
            #[inline]
            fn is_finite(self) -> bool {
                <$t>::is_finite(self)
            }
            #[inline]
            fn round_to_i32(self) -> i32 {
                self.round() as i32
            }
        }
    };
}

impl_lpc_float!(f32, core::f32::consts::PI);
impl_lpc_float!(f64, core::f64::consts::PI);

/// Number of taper samples at each end of a block of `len` samples.
#[inline]
pub fn taper_half(len: usize) -> usize {
    (len / 2) / 2
}

/// Fills `win` (length `taper_half(len)`) with `0.5 * (1 - cos(2*pi*i/(half-1)))`.
pub fn build_taper<F: LpcFloat>(win: &mut [F]) {
    let half = win.len();
    if half < 2 {
        for w in win.iter_mut() {
            *w = F::ONE;
        }
        return;
    }
    let denom = F::from_usize(half - 1);
    for (i, w) in win.iter_mut().enumerate() {
        let arg = F::TWO_PI * F::from_usize(i) / denom;
        *w = F::HALF * (F::ONE - arg.cos());
    }
}

/// Applies the taper to both ends of `x`, writing the result to `xw`.
pub fn apply_taper<F: LpcFloat>(x: &[i32], win: &[F], xw: &mut [F]) {
    let len = x.len();
    let half = win.len();
    for (o, &s) in xw[..len].iter_mut().zip(x) {
        *o = F::from_i32(s);
    }
    for (i, &w) in win.iter().enumerate() {
        xw[i] = xw[i] * w;
        xw[len - 1 - i] = xw[len - 1 - i] * w;
    }
    debug_assert!(2 * half <= len);
}

/// Lags `0..=MAX_ORDER` of the autocorrelation of `xw`.
pub fn autocorrelation<F: LpcFloat>(xw: &[F]) -> [F; MAX_ORDER + 1] {
    let mut r = [F::ZERO; MAX_ORDER + 1];
    for (lag, slot) in r.iter_mut().enumerate() {
        let mut acc = F::ZERO;
        for n in lag..xw.len() {
            acc = acc + xw[n] * xw[n - lag];
        }
        *slot = acc;
    }
    r
}

/// Predictor coefficients of every order computed by Levinson-Durbin.
///
/// `sets[o - 1][j - 1]` is the weight of the sample `j` steps back in the
/// order-`o` predictor `x[n] ~ sum_j sets[o-1][j-1] * x[n-j]`.
pub struct LevinsonOut<F: LpcFloat> {
    pub sets: [[F; MAX_ORDER]; MAX_ORDER],
    /// Highest order that was computed (`MIN_ORDER..=MAX_ORDER`).
    pub max_order: usize,
    /// Order picked by the reference stop rule.
    pub order: usize,
}

/// Levinson-Durbin for orders `1..=8`. Records `order` using the reference
/// stop rule (first order >= 5 where prediction error stops falling), while
/// continuing up to `MAX_ORDER` as long as prediction error stays positive and
/// finite so high-effort search can evaluate all valid orders `5..=max_order`.
pub fn levinson<F: LpcFloat>(r: &[F; MAX_ORDER + 1]) -> LevinsonOut<F> {
    let mut out = LevinsonOut {
        sets: [[F::ZERO; MAX_ORDER]; MAX_ORDER],
        max_order: MIN_ORDER,
        order: MAX_ORDER,
    };
    let mut c = [F::ZERO; MAX_ORDER];
    let mut err = r[0];
    let mut prev_err = err;
    let mut stopped_early = false;
    for m in 0..MAX_ORDER {
        let mut acc = r[m + 1];
        for j in 1..=m {
            acc = acc - c[j - 1] * r[m + 1 - j];
        }
        let k = if err > F::ZERO { acc / err } else { F::ZERO };
        let mut next = c;
        for j in 1..=m {
            next[j - 1] = c[j - 1] - k * c[m - j];
        }
        next[m] = k;
        c = next;
        err = err * (F::ONE - k * k);
        if !err.is_finite() {
            if !stopped_early {
                out.order = (m + 1).max(MIN_ORDER);
            }
            out.max_order = m.max(MIN_ORDER);
            return out;
        }
        out.sets[m] = c;
        out.max_order = (m + 1).max(MIN_ORDER);
        if !stopped_early && m >= MIN_ORDER - 1 && (!err.is_finite() || err >= prev_err) {
            out.order = m + 1;
            stopped_early = true;
        }
        if (!err.is_finite() || err <= F::ZERO) && m + 1 >= MIN_ORDER {
            if !stopped_early {
                out.order = m + 1;
            }
            return out;
        }
        prev_err = err;
    }
    out
}

/// Populates TDAC overlap crossfade weights `w_a` and `w_b` of length `m`
/// matching `lhdc_enc_lossy_frequency_overlap`.
pub fn build_overlap_weights(w_a: &mut [f64], w_b: &mut [f64]) {
    let m = w_a.len();
    debug_assert_eq!(m, w_b.len());
    if m == 0 {
        return;
    }
    let half_pi = 0.5 * core::f64::consts::PI;
    let m_f = m as f64;
    for i in 0..m {
        let sin_inner = (half_pi * (i as f64 + 0.5) / m_f).sin();
        let s_i = (half_pi * sin_inner * sin_inner).sin();
        let sin_opp = (half_pi * ((m - 1 - i) as f64 + 0.5) / m_f).sin();
        let s_opp = (half_pi * sin_opp * sin_opp).sin();
        w_a[i] = s_i * s_i;
        w_b[i] = s_i * s_opp;
    }
}

/// Applies the `lpc_mode = 1` overlap prefix crossfade from `x_hist[0..m]`
/// into `x_prefix[0..m]`.
pub fn apply_overlap_crossfade(x_hist: &[i32], w_a: &[f64], w_b: &[f64], x_prefix: &mut [i32]) {
    let m = w_a.len();
    debug_assert!(x_hist.len() >= m && w_b.len() >= m && x_prefix.len() >= m);
    for i in 0..m {
        let val = w_a[i] * (x_hist[i] as f64) - w_b[i] * (x_hist[m - 1 - i] as f64);
        x_prefix[i] = val.round() as i32;
    }
}

/// A quantised predictor: 9-bit weights and the right shift applied to the sum.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct QuantLpc {
    pub order: usize,
    pub shift: u32,
    /// `q[0]` weights the oldest tap `x[n - order]`, `q[order-1]` weights `x[n-1]`.
    pub q: [i32; MAX_ORDER],
}

impl QuantLpc {
    /// The constant-signal predictor: `x[n] ~ x[n - 5]`.
    pub const CONSTANT: QuantLpc = QuantLpc {
        order: MIN_ORDER,
        shift: 0,
        q: [1, 0, 0, 0, 0, 0, 0, 0],
    };
}

/// Quantises the order-`order` predictor `c[0..order]` (lag 1 first).
pub fn quantize<F: LpcFloat>(c: &[F; MAX_ORDER], order: usize) -> QuantLpc {
    let mut a_max = F::ZERO;
    for &v in &c[..order] {
        let a = v.abs();
        if a > a_max {
            a_max = a;
        }
    }
    if !a_max.is_finite() || a_max <= F::ZERO {
        a_max = F::COEF_FALLBACK;
    }
    let limit = F::from_i32(255);
    let scale_idx = (limit / a_max).round_to_i32().clamp(0, 256);
    let mut shift = if scale_idx == 0 {
        -1
    } else {
        scale_idx.ilog2() as i32 - 1
    };
    // Weights larger than the 9-bit range cannot use a negative shift:
    // pin it to 0 and divide the weights down instead.
    let mut norm = F::ONE;
    if shift < 0 {
        shift = 0;
        if a_max > limit {
            norm = a_max / limit;
        }
    }
    let mul = F::from_i32(1 << shift);
    let mut out = QuantLpc {
        order,
        shift: shift as u32,
        q: [0; MAX_ORDER],
    };
    for i in 0..order {
        let w = c[order - 1 - i] / norm * mul;
        out.q[i] = w.round_to_i32().clamp(-256, 255);
    }
    out
}

/// Computes zigzag-mapped residuals `zz[j]` for `x[order + j]` and returns
/// their sum. Sums use wrapping i32 arithmetic like the reference.
pub fn residuals(x: &[i32], lpc: &QuantLpc, zz: &mut [u32]) -> u64 {
    let p = lpc.order;
    let mut total = 0u64;
    for n in p..x.len() {
        let taps = &x[n - p..n];
        let mut sum = 0i32;
        for (&w, &s) in lpc.q[..p].iter().zip(taps) {
            sum = sum.wrapping_add(w.wrapping_mul(s));
        }
        let pred = sum >> lpc.shift;
        let res = x[n].wrapping_sub(pred);
        let z = (res.wrapping_shl(1) ^ (res >> 31)) as u32;
        zz[n - p] = z;
        total += u64::from(z);
    }
    total
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn taper_half_matches_spec_lengths() {
        assert_eq!(taper_half(240), 60);
        assert_eq!(taper_half(336), 84);
        assert_eq!(taper_half(480), 120);
    }

    #[test]
    fn taper_endpoints() {
        let mut w = [0f64; 60];
        build_taper(&mut w);
        assert_eq!(w[0], 0.0);
        assert!(w[59].abs() < 1e-12);
        // Peak of the raised cosine sits at (half-1)/2 = 29.5.
        let expect = 0.5 * (1.0 - (2.0 * core::f64::consts::PI * 29.0 / 59.0).cos());
        assert!((w[29] - expect).abs() < 1e-12);
        assert!(w[29] > 0.99);
    }

    #[test]
    fn quantize_shift_and_rounding() {
        // a_max = 1.9 -> round(255/1.9) = 134 -> floor(log2)=7 -> shift 6.
        let c = [1.9f64, -0.5, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0];
        let q = quantize(&c, 5);
        assert_eq!(q.shift, 6);
        // Weights are stored oldest-first: c[4] ends up at q[0], c[0] at q[4].
        assert_eq!(q.q[4], 122); // 1.9 * 64 = 121.6
        assert_eq!(q.q[3], -32);
        assert_eq!(q.q[2], 16);
        assert_eq!(q.q[0], 0);
    }

    #[test]
    fn quantize_half_away_from_zero_and_clamp() {
        // 0.5 * 2^shift with shift 7 (a_max tiny): 0.00390625*128 = 0.5 -> 1, negative -> -1.
        let c = [0.003_906_25f64, -0.003_906_25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let q = quantize(&c, 5);
        assert_eq!(q.shift, 7);
        assert_eq!(q.q[4], 1);
        assert_eq!(q.q[3], -1);
        // Oversized weights: shift pinned to 0, weights scaled so max is 255.
        let big = [306.0f64, -600.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let q = quantize(&big, 5);
        assert_eq!(q.shift, 0);
        assert_eq!(q.q[3], -255);
        assert_eq!(q.q[4], 130); // 306/(600/255) = 130.05
    }

    #[test]
    fn residual_of_constant_is_zero_and_ramp_is_exact() {
        let x = [7i32; 20];
        let mut zz = [1u32; 15];
        let sum = residuals(&x, &QuantLpc::CONSTANT, &mut zz);
        assert_eq!(sum, 0);
        assert!(zz.iter().all(|&z| z == 0));

        // x[n]-x[n-5] for a ramp of slope 3 is 15 -> zigzag 30.
        let ramp: [i32; 12] = core::array::from_fn(|i| 3 * i as i32);
        let mut zz = [0u32; 7];
        let sum = residuals(&ramp, &QuantLpc::CONSTANT, &mut zz);
        assert_eq!(zz, [30; 7]);
        assert_eq!(sum, 210);
    }

    #[test]
    fn residual_negative_zigzag_and_shift() {
        // q = [0,0,0,0,64] shift 6 -> pred = x[n-1]; x[n] = x[n-1] - 2 -> res -2 -> zz 3.
        let lpc = QuantLpc {
            order: 5,
            shift: 6,
            q: [0, 0, 0, 0, 64, 0, 0, 0],
        };
        let x: [i32; 8] = core::array::from_fn(|i| 100 - 2 * i as i32);
        let mut zz = [0u32; 3];
        residuals(&x, &lpc, &mut zz);
        assert_eq!(zz, [3, 3, 3]);
    }

    #[test]
    fn levinson_recovers_ar1() {
        // R[k] = rho^k for an AR(1) process: order-1 predictor is rho.
        let rho = 0.9f64;
        let mut r = [0f64; MAX_ORDER + 1];
        for (k, v) in r.iter_mut().enumerate() {
            *v = rho.powi(k as i32);
        }
        let out = levinson(&r);
        assert!((out.sets[0][0] - rho).abs() < 1e-12);
        for j in 1..MAX_ORDER {
            assert!(out.sets[MAX_ORDER - 1][j].abs() < 1e-9);
        }
    }
}
