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

/// Strict lower bound on arithmetic bits plus any remainders above `min_k`.
///
/// With fixed models each quotient has a prefix code (escapes, leading
/// digit, then one digit per escape). Its probabilities sum to at most one.
/// Incrementing symbol counts by one gives a Dirichlet mixture of those
/// models, which can't beat the empirical entropy of the quotients.
pub(super) fn min_quotient_bits(zz: &[u32], min_k: u8) -> usize {
    let mut counts = [0u32; 32];
    let mut extra = 0u32;
    for &z in zz {
        let q = z >> min_k;
        counts[q.min(31) as usize] += 1;
        extra += u32::from(base4_digit_count(q) - 1);
    }

    // A larger k appends a uniform low-bit suffix to the coded quotient.
    // Merging values >= 31 can only lower the entropy of z >> min_k.
    let n = zz.len() as u32;
    let mut bits = 0;
    for c in counts {
        if let Some(ratio) = n.checked_div(c) {
            // log2 lies above the chord joining adjacent powers of two.
            let shift = ratio.ilog2();
            bits += c * shift + (n >> shift) - c;
        }
    }

    // Before a CDF refresh, total counts grow by at most 1/32. Flooring
    // the reciprocal only shrinks each interval, but rounding endpoints
    // can add 1/32768. Each ideal probability is at least 1/total, so
    // charge log2(1 + 1/32 + total/32768) using log2(1+x) <= 1.5x.
    let slack = |symbols: u32, init: &[u32]| {
        let total = symbols + init.iter().sum::<u32>();
        // At most 16 base-4 digits per sample in a 1200-sample block.
        (3 * symbols * (1024 + total)).div_ceil(65536)
    };
    // Increasing k can only reduce both symbol counts. Range truncation
    // only shrinks the interval. Renormalization leaves at least 2^24
    // out of an initial 2^32 - 1, and finish writes at least one byte.
    let loss = slack(n + extra, &INIT_FREQS_PART1) + slack(extra, &INIT_FREQS_PART2);
    bits.saturating_sub(loss) as usize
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
    fn quotient_bound_applies_to_every_larger_rice_parameter() {
        let balanced: Vec<_> = (0..240).map(|i| i % 4).collect();
        // 480 bits at two bits per quotient, less 15 for CDF rounding and lag.
        assert_eq!(min_quotient_bits(&balanced, 0), 465);
        // One escape each: the same 480 bits, with 34 and 15 bits of slack.
        let escaped: Vec<_> = balanced.iter().map(|q| (q + 4) << 3).collect();
        assert_eq!(min_quotient_bits(&escaped, 3), 431);

        let mut buf = [0; 16384];
        let mut seed = 7u32;
        for n in [1, 31, 32, 63, 64, 240, 336, 960, 1200] {
            let mut zz = vec![0; n];
            for mask in [0, 3, 15, 31, 255, 65535, u32::MAX] {
                for z in &mut zz {
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    *z = seed & mask;
                }
                for min_k in [0, 1, 3, 7, 15, 23, 31] {
                    let bound = min_quotient_bits(&zz, min_k);
                    for k in min_k..=(min_k + 5).min(31) {
                        let bits = encode_quotients(&zz, k, &mut buf).unwrap() * 8;
                        let cost = bits + usize::from(k - min_k) * n;
                        assert!(bound < cost, "{n} {mask} {k}: {bound} >= {cost}");
                    }
                }
            }
        }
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
