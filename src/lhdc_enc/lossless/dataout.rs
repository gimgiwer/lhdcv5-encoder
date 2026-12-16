//! MSB-first lossless channel bitstream packer (`lhdc_enc_lossless_dataout_1`)
//! and per-channel byte scrambling (`encoded_data_encrypt`).

use crate::lhdc_enc::lossless::lpc::QuantLpc;
use crate::lhdc_enc::lossless::nbyte_esti::{warmup_fits_mode1, warmup_widths_mode1};
use crate::lhdc_enc::lossless::LosslessError;

const XOR_MASK: [u8; 8] = [0xff, 0xe7, 0x7a, 0xb3, 0xda, 0xe5, 0xcd, 0x73];
const PERM: [[usize; 8]; 2] = [[4, 0, 1, 5, 7, 3, 2, 6], [6, 3, 7, 0, 2, 1, 4, 5]];

/// Scrambles the first 8 bytes of a channel payload using bit 0 of byte 8.
pub fn encoded_data_encrypt(buf: &mut [u8]) {
    if buf.len() < 9 {
        return;
    }
    let idx = (buf[8] & 1) as usize;
    let mut tmp = [0u8; 8];
    for i in 0..8 {
        tmp[i] = buf[i] ^ XOR_MASK[i];
    }
    let perm = &PERM[idx];
    for j in 0..8 {
        buf[j] = tmp[perm[j]];
    }
}

/// Unscrambles the first 8 bytes of a channel payload (`encoded_data_encrypt` inverse).
pub fn encoded_data_decrypt(buf: &mut [u8]) {
    if buf.len() < 9 {
        return;
    }
    let idx = (buf[8] & 1) as usize;
    let perm = &PERM[idx];
    let mut tmp = [0u8; 8];
    for j in 0..8 {
        tmp[perm[j]] = buf[j];
    }
    for i in 0..8 {
        buf[i] = tmp[i] ^ XOR_MASK[i];
    }
}

struct BitWriter<'a> {
    out: &'a mut [u8],
    byte_pos: usize,
    bit_buf: u64,
    bit_cnt: u8,
}

impl<'a> BitWriter<'a> {
    fn new(out: &'a mut [u8]) -> Self {
        Self {
            out,
            byte_pos: 0,
            bit_buf: 0,
            bit_cnt: 0,
        }
    }

    #[inline]
    fn write_bits(&mut self, val: u32, nbits: u8) -> Result<(), LosslessError> {
        if nbits == 0 {
            return Ok(());
        }
        debug_assert!(nbits <= 32);
        let mask = if nbits == 32 {
            u64::from(u32::MAX)
        } else {
            (1u64 << nbits) - 1
        };
        self.bit_buf = (self.bit_buf << nbits) | (u64::from(val) & mask);
        self.bit_cnt += nbits;

        while self.bit_cnt >= 8 {
            if self.byte_pos >= self.out.len() {
                return Err(LosslessError::BudgetOverflow {
                    budget_bytes: self.out.len(),
                });
            }
            self.bit_cnt -= 8;
            self.out[self.byte_pos] = (self.bit_buf >> self.bit_cnt) as u8;
            self.byte_pos += 1;
        }
        if self.bit_cnt == 0 {
            self.bit_buf = 0;
        } else {
            self.bit_buf &= (1u64 << self.bit_cnt) - 1;
        }
        Ok(())
    }

    #[inline]
    fn write_sbits(&mut self, val: i32, nbits: u8) -> Result<(), LosslessError> {
        self.write_bits(val as u32, nbits)
    }

    #[inline]
    fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), LosslessError> {
        for &b in bytes {
            self.write_bits(u32::from(b), 8)?;
        }
        Ok(())
    }

    fn finish_zero_padded(mut self) -> Result<usize, LosslessError> {
        if self.bit_cnt > 0 {
            if self.byte_pos >= self.out.len() {
                return Err(LosslessError::BudgetOverflow {
                    budget_bytes: self.out.len(),
                });
            }
            let shift = 8 - self.bit_cnt;
            self.out[self.byte_pos] = (self.bit_buf << shift) as u8;
            self.byte_pos += 1;
        }
        let used = self.byte_pos;
        self.out[used..].fill(0);
        Ok(used)
    }
}

/// Packs one compressed lossless channel, zero-pads the remainder of `out`, scrambles the first eight bytes, and returns the byte count before trailing padding.
///
/// # Caller contract
///
/// `out` is the entire negotiated per-channel payload, excluding the outer frame header. Use mode 0 for a block of `L = N` current samples or mode 1 for `L = M + N`, with `M` crossfaded overlap samples followed by the `N` current samples. Write the matching outer header separately.
///
/// Use `bps` of 16 or 24, LPC order `P` of 5 through 8, and a shift of 0 through 31. The first `P` taps are signed nine-bit coefficients in oldest-first order. Rice `k_rice` is 0 through 15 for 16-bit input and 0 through 31 for 24-bit input.
///
/// Supply at least `P` warmup samples. The first `P` must fit the configured signed PCM depth in mode 0 or the [reduced mode-1 widths](warmup_widths_mode1) in mode 1.
///
/// `arith_bytes` must contain the complete Part 1 and Part 2 range stream from [`encode_quotients`](super::arith::encode_quotients) or equivalent, for the `L - P` residuals of the same block length `L` and the same `k_rice`. When `k_rice` is nonzero, `zz` supplies those same `L - P` zigzag residuals; at zero it is ignored. This serializer does not validate the range stream or residual geometry.
///
/// # Errors
///
/// Mode-1 warmup overflow returns [`LosslessError::WarmupOverflow`] before writing. Insufficient output space returns [`LosslessError::BudgetOverflow`] and may leave an unscrambled partial payload in `out`.
///
/// # Panics
///
/// Violating the caller contract can panic, for example on an out-of-range order, a short warmup slice, or an unsupported bit width. Other invalid fields may be masked or truncated rather than rejected, producing an invalid or unintended bitstream.
#[allow(clippy::too_many_arguments)]
pub fn pack_lossless_channel(
    lpc_mode: u8,
    lpc: &QuantLpc,
    arith_bytes: &[u8],
    k_rice: u8,
    zz: &[u32],
    warmup: &[i32],
    bps: u8,
    out: &mut [u8],
) -> Result<usize, LosslessError> {
    if lpc_mode == 1 && !warmup_fits_mode1(warmup, lpc.order, bps) {
        return Err(LosslessError::WarmupOverflow);
    }

    let mut bw = BitWriter::new(out);
    // 1. Lossless flag (1), lpc_mode (1), P - 5 (2)
    bw.write_bits(1, 1)?;
    bw.write_bits(u32::from(lpc_mode & 1), 1)?;
    bw.write_bits((lpc.order - 5) as u32, 2)?;
    // 2. Range-coded Part 1 + Part 2 stream
    bw.write_bytes(arith_bytes)?;
    // 3. lpc_shift (u8) and P * q_lpc (i9)
    bw.write_bits(lpc.shift & 0xff, 8)?;
    for &q in &lpc.q[..lpc.order] {
        bw.write_sbits(q, 9)?;
    }
    // 4. Rice k (u4/u5) and num_res * k LSBs
    let k_width = if bps == 24 { 5 } else { 4 };
    bw.write_bits(u32::from(k_rice), k_width)?;
    if k_rice > 0 {
        for &z in zz {
            bw.write_bits(z, k_rice)?;
        }
    }
    // 5. Warmup samples
    if lpc_mode == 0 {
        for &w in &warmup[..lpc.order] {
            bw.write_sbits(w, bps)?;
        }
    } else {
        let widths = warmup_widths_mode1(bps);
        for (&w, &width) in warmup[..lpc.order].iter().zip(widths[..lpc.order].iter()) {
            bw.write_sbits(w, width)?;
        }
    }

    let used = bw.finish_zero_padded()?;
    encoded_data_encrypt(out);
    Ok(used)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scramble_roundtrip_both_parity_bits() {
        for b8 in [0x00u8, 0x01, 0xfe, 0xff] {
            let orig = [0x81, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef, b8, 0x42];
            let mut buf = orig;
            encoded_data_encrypt(&mut buf);
            assert_ne!(&buf[..8], &orig[..8]);
            encoded_data_decrypt(&mut buf);
            assert_eq!(buf, orig);
        }
    }

    #[test]
    fn pack_fails_cleanly_on_tight_budget() {
        let lpc = QuantLpc::CONSTANT;
        let arith = [0x11u8; 4];
        let zz = [0u32; 20];
        let warmup = [0i32; 5];
        let mut small = [0u8; 10];
        let err = pack_lossless_channel(0, &lpc, &arith, 0, &zz, &warmup, 16, &mut small);
        assert_eq!(err, Err(LosslessError::BudgetOverflow { budget_bytes: 10 }));
    }
}
