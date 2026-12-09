//! Bit/byte budget estimation and Rice parameter selection for lossless frames.

use crate::lhdc_enc::lossless::arith::{base4_digit_count, INIT_FREQS_PART1, INIT_FREQS_PART2};

pub const WARMUP_WIDTHS_16B: [u8; 8] = [3, 6, 7, 8, 9, 10, 10, 10];
pub const WARMUP_WIDTHS_24B: [u8; 8] = [11, 14, 15, 16, 17, 18, 18, 18];

/// Returns the Rice parameter `k_rice` from `floor(log2(mean(zz)))`, clamped to
/// the bitstream field width (`4` bits for 16-bit, `5` bits for 24-bit).
#[inline]
pub fn select_k_rice(sum_zz: u64, num_res: usize, bps: u8) -> u8 {
    if num_res == 0 {
        return 0;
    }
    let k_max = if bps == 24 { 31 } else { 15 };
    let mean = sum_zz / num_res as u64;
    if mean == 0 {
        0
    } else {
        (63 - mean.leading_zeros() as u8).min(k_max)
    }
}

/// Returns the per-sample warmup bit widths for `lpc_mode = 1`.
#[inline]
pub fn warmup_widths_mode1(bps: u8) -> &'static [u8; 8] {
    if bps == 24 {
        &WARMUP_WIDTHS_24B
    } else {
        &WARMUP_WIDTHS_16B
    }
}

/// Checks whether all `order` prefix samples fit inside the `lpc_mode = 1`
/// reduced signed two's-complement warmup widths.
pub fn warmup_fits_mode1(warmup: &[i32], order: usize, bps: u8) -> bool {
    let widths = warmup_widths_mode1(bps);
    for i in 0..order {
        let w = widths[i];
        let min_v = -(1i32 << (w - 1));
        let max_v = (1i32 << (w - 1)) - 1;
        if warmup[i] < min_v || warmup[i] > max_v {
            return false;
        }
    }
    true
}

/// Exact non-range-coder bit overhead of a compressed lossless channel:
/// `lossless(1) + lpc_mode(1) + (P-5)(2) + lpc_shift(8) + 9*P + k_width + num_res*k_rice + warmup`.
pub fn fixed_bit_overhead(
    order: usize,
    num_res: usize,
    k_rice: u8,
    lpc_mode: u8,
    bps: u8,
) -> usize {
    let k_width = if bps == 24 { 5usize } else { 4usize };
    let warmup_bits: usize = if lpc_mode == 0 {
        order * bps as usize
    } else {
        warmup_widths_mode1(bps)[..order]
            .iter()
            .map(|&w| w as usize)
            .sum()
    };
    4 + 8 + 9 * order + k_width + num_res * (k_rice as usize) + warmup_bits
}

/// Fast empirical entropy estimate (in bits) of the range-coded Part 1 + Part 2
/// base-4 quotient stream, including worst-case 2-byte flush margin.
pub fn estimate_arith_bits(zz: &[u32], k_rice: u8) -> usize {
    let mut c1 = [0u32; 5];
    let mut c2 = [0u32; 4];

    for &z in zz {
        let q = z >> k_rice;
        let m = base4_digit_count(q);
        c1[4] += u32::from(m - 1);
        let msb = ((q >> (2 * (m - 1))) & 3) as usize;
        c1[msb] += 1;
        for t in 1..m {
            let shift = 2 * (m - 1 - t);
            let d = ((q >> shift) & 3) as usize;
            c2[d] += 1;
        }
    }

    let bits_p1 = model_entropy_bits(&c1, &INIT_FREQS_PART1);
    let bits_p2 = model_entropy_bits(&c2, &INIT_FREQS_PART2);
    // Add 16 bits for the 1..2 byte range coder flush tail.
    (bits_p1 + bits_p2).ceil() as usize + 16
}

#[inline]
fn model_entropy_bits(counts: &[u32], init: &[u32]) -> f64 {
    let total_counts: u32 = counts.iter().sum();
    if total_counts == 0 {
        return 0.0;
    }
    let total_init: u32 = init.iter().sum();
    // Blend initial model priors at half-weight to approximate early adaptation.
    let denom = total_counts as f64 + 0.5 * (total_init as f64);
    let mut bits = 0.0;
    for (&c, &f0) in counts.iter().zip(init.iter()) {
        if c > 0 {
            let num = c as f64 + 0.5 * (f0 as f64);
            bits += (c as f64) * (denom / num).log2();
        }
    }
    bits
}

/// Estimates total channel bits (`fixed_bit_overhead + estimate_arith_bits`).
pub fn estimate_total_bits(zz: &[u32], order: usize, k_rice: u8, lpc_mode: u8, bps: u8) -> usize {
    fixed_bit_overhead(order, zz.len(), k_rice, lpc_mode, bps) + estimate_arith_bits(zz, k_rice)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lhdc_enc::lossless::arith::encode_quotients;

    #[test]
    fn k_rice_selection_and_clamping() {
        assert_eq!(select_k_rice(0, 235, 16), 0);
        assert_eq!(select_k_rice(235, 235, 16), 0); // mean = 1 -> log2 = 0
        assert_eq!(select_k_rice(235 * 4, 235, 16), 2);
        // Clamp to 15 for 16-bit and 31 for 24-bit.
        assert_eq!(select_k_rice(u64::MAX / 2, 10, 16), 15);
        assert_eq!(select_k_rice(u64::MAX / 2, 10, 24), 31);
    }

    #[test]
    fn estimate_tracks_actual_arith_size_closely() {
        let zz: Vec<u32> = (0..233).map(|i| ((i * 37) % 500) as u32).collect();
        let k = select_k_rice(zz.iter().map(|&v| u64::from(v)).sum(), zz.len(), 16);
        let est = estimate_arith_bits(&zz, k);
        let mut buf = [0u8; 1024];
        let actual_bits = encode_quotients(&zz, k, &mut buf).unwrap() * 8;
        // Estimator should be within a few bytes of actual range coder output.
        assert!(
            est.abs_diff(actual_bits) <= 48,
            "est={est}, actual={actual_bits}"
        );
    }
}
