//! Adaptive 32-bit unsigned range coder and base-4 MSB-first quotient coding
//! for the LHDC v5 lossless bitstream.

pub const INIT_FREQS_PART1: [u32; 5] = [11, 9, 5, 2, 1];
pub const INIT_FREQS_PART2: [u32; 4] = [40, 12, 4, 1];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ArithOverflow;

#[inline]
pub fn base4_digit_count(q: u32) -> u8 {
    if q < 4 {
        1
    } else {
        ((32 - q.leading_zeros() + 1) >> 1) as u8
    }
}

/// Adaptive 32-bit unsigned range encoder matching `lhdc_enc_arith_*`.
pub struct RangeEncoder {
    low: u32,
    range: u32,
    write_head: usize,
    num_syms: usize,
    freq: [u32; 5],
    max_freq: [u32; 5],
    cdf: [u32; 6],
}

impl Default for RangeEncoder {
    fn default() -> Self {
        Self::new()
    }
}

impl RangeEncoder {
    pub fn new() -> Self {
        let mut enc = Self {
            low: 0,
            range: u32::MAX,
            write_head: 0,
            num_syms: 0,
            freq: [0; 5],
            max_freq: [0; 5],
            cdf: [0; 6],
        };
        enc.set_model(&INIT_FREQS_PART1);
        enc
    }

    pub fn set_model(&mut self, init_freqs: &[u32]) {
        debug_assert!(init_freqs.len() <= 5 && !init_freqs.is_empty());
        self.num_syms = init_freqs.len();
        self.freq[..self.num_syms].copy_from_slice(init_freqs);
        self.recompute_cdf();
    }

    #[inline]
    fn recompute_cdf(&mut self) {
        let n = self.num_syms;
        let total: u32 = self.freq[..n].iter().sum();
        let inv = 0x8000_0000u32 / total;
        self.cdf[0] = 0;
        let mut acc = 0u32;
        for s in 0..n {
            acc += self.freq[s];
            self.cdf[s + 1] = inv.wrapping_mul(acc) >> 16;
            self.max_freq[s] = self.freq[s] + (self.freq[s] >> 5);
        }
    }

    #[inline]
    fn propagate_carry(out: &mut [u8], write_head: usize) -> Result<(), ArithOverflow> {
        let mut idx = write_head;
        while idx > 0 {
            idx -= 1;
            if out[idx] == u8::MAX {
                out[idx] = 0;
            } else {
                out[idx] += 1;
                return Ok(());
            }
        }
        Err(ArithOverflow)
    }

    #[inline]
    pub fn encode_symbol(&mut self, sym: usize, out: &mut [u8]) -> Result<(), ArithOverflow> {
        debug_assert!(sym < self.num_syms);
        let r_hi = self.range >> 15;
        let off = r_hi.wrapping_mul(self.cdf[sym]);
        self.range = r_hi.wrapping_mul(self.cdf[sym + 1]).wrapping_sub(off);

        let (new_low, carry) = self.low.overflowing_add(off);
        if carry {
            Self::propagate_carry(out, self.write_head)?;
        }
        self.low = new_low;

        while (self.range >> 24) == 0 {
            if self.write_head >= out.len() {
                return Err(ArithOverflow);
            }
            out[self.write_head] = (self.low >> 24) as u8;
            self.write_head += 1;
            self.low <<= 8;
            self.range <<= 8;
        }

        self.freq[sym] += 1;
        if self.freq[sym] >= self.max_freq[sym] {
            self.recompute_cdf();
        }
        Ok(())
    }

    /// Flushes the range coder (`lhdc_enc_arith_clear`), emitting 2 bytes when
    /// `range < 0x0200_0000` or 1 byte otherwise. Returns total bytes written.
    pub fn finish(&mut self, out: &mut [u8]) -> Result<usize, ArithOverflow> {
        let (add_val, new_range) = if self.range < 0x0200_0000 {
            (0x0080_0000u32, 0x0000_8000u32)
        } else {
            (0x0100_0000u32, 0x0080_0000u32)
        };
        let (new_low, carry) = self.low.overflowing_add(add_val);
        if carry {
            Self::propagate_carry(out, self.write_head)?;
        }
        self.low = new_low;
        self.range = new_range;

        while (self.range >> 24) == 0 {
            if self.write_head >= out.len() {
                return Err(ArithOverflow);
            }
            out[self.write_head] = (self.low >> 24) as u8;
            self.write_head += 1;
            self.low <<= 8;
            self.range <<= 8;
        }
        Ok(self.write_head)
    }
}

/// Encodes all Rice quotients `zz[j] >> k_rice` into `out` via Part 1 (5-symbol
/// escape + MSB 2-bit digit) followed by Part 2 (horizontal 2-bit digit passes).
pub fn encode_quotients(zz: &[u32], k_rice: u8, out: &mut [u8]) -> Result<usize, ArithOverflow> {
    let mut enc = RangeEncoder::new();
    let mut max_m = 1u8;

    for &z in zz {
        let q = z >> k_rice;
        let m = base4_digit_count(q);
        if m > max_m {
            max_m = m;
        }
        for _ in 1..m {
            enc.encode_symbol(4, out)?;
        }
        let msb_digit = ((q >> (2 * (m - 1))) & 3) as usize;
        enc.encode_symbol(msb_digit, out)?;
    }

    enc.set_model(&INIT_FREQS_PART2);
    for pass in 1..max_m {
        for &z in zz {
            let q = z >> k_rice;
            let m = base4_digit_count(q);
            if m > pass {
                let shift = 2 * (m - 1 - pass);
                let digit = ((q >> shift) & 3) as usize;
                enc.encode_symbol(digit, out)?;
            }
        }
    }

    enc.finish(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    struct RangeDecoder<'a> {
        data: &'a [u8],
        pos: usize,
        low: u32,
        range: u32,
        code: u32,
        num_syms: usize,
        freq: [u32; 5],
        max_freq: [u32; 5],
        cdf: [u32; 6],
    }

    impl<'a> RangeDecoder<'a> {
        fn new(data: &'a [u8]) -> Self {
            let mut code = 0u32;
            let mut pos = 0;
            for _ in 0..4 {
                let b = data.get(pos).copied().unwrap_or(0);
                pos += 1;
                code = (code << 8) | u32::from(b);
            }
            let mut dec = Self {
                data,
                pos,
                low: 0,
                range: u32::MAX,
                code,
                num_syms: 0,
                freq: [0; 5],
                max_freq: [0; 5],
                cdf: [0; 6],
            };
            dec.set_model(&INIT_FREQS_PART1);
            dec
        }

        fn set_model(&mut self, init: &[u32]) {
            self.num_syms = init.len();
            self.freq[..self.num_syms].copy_from_slice(init);
            self.recompute_cdf();
        }

        fn recompute_cdf(&mut self) {
            let n = self.num_syms;
            let total: u32 = self.freq[..n].iter().sum();
            let inv = 0x8000_0000u32 / total;
            self.cdf[0] = 0;
            let mut acc = 0u32;
            for s in 0..n {
                acc += self.freq[s];
                self.cdf[s + 1] = inv.wrapping_mul(acc) >> 16;
                self.max_freq[s] = self.freq[s] + (self.freq[s] >> 5);
            }
        }

        fn decode_symbol(&mut self) -> usize {
            let r_hi = self.range >> 15;
            let rel = self.code.wrapping_sub(self.low);
            let mut sym = self.num_syms - 1;
            for i in 0..self.num_syms {
                let hi = r_hi.wrapping_mul(self.cdf[i + 1]);
                if rel < hi {
                    sym = i;
                    break;
                }
            }
            let off = r_hi.wrapping_mul(self.cdf[sym]);
            let new_range = r_hi.wrapping_mul(self.cdf[sym + 1]).wrapping_sub(off);
            self.low = self.low.wrapping_add(off);
            self.range = new_range;

            while (self.range >> 24) == 0 {
                let next_b = self.data.get(self.pos).copied().unwrap_or(0);
                self.pos += 1;
                self.code = (self.code << 8) | u32::from(next_b);
                self.low <<= 8;
                self.range <<= 8;
            }

            self.freq[sym] += 1;
            if self.freq[sym] >= self.max_freq[sym] {
                self.recompute_cdf();
            }
            sym
        }

        fn consumed_bytes(&self) -> usize {
            let flush_bytes = if self.range < 0x0200_0000 { 2 } else { 1 };
            self.pos - (4 - flush_bytes)
        }
    }

    fn decode_quotients(stream: &[u8], num_res: usize, k_rice: u8) -> (Vec<u32>, usize) {
        let mut dec = RangeDecoder::new(stream);
        let mut q = vec![0u32; num_res];
        let mut rem = vec![0u8; num_res];

        for j in 0..num_res {
            let mut esc = 0u8;
            loop {
                let s = dec.decode_symbol();
                if s == 4 {
                    esc += 1;
                } else {
                    q[j] = s as u32;
                    rem[j] = esc;
                    break;
                }
            }
        }

        dec.set_model(&INIT_FREQS_PART2);
        while rem.iter().any(|&r| r > 0) {
            for j in 0..num_res {
                if rem[j] > 0 {
                    let s = dec.decode_symbol() as u32;
                    q[j] = (q[j] << 2) | s;
                    rem[j] -= 1;
                }
            }
        }

        let used = dec.consumed_bytes();
        let zz = q.into_iter().map(|v| v << k_rice).collect();
        (zz, used)
    }

    #[test]
    fn quotients_roundtrip_mixed_magnitudes_and_carry() {
        let zz: Vec<u32> = (0..240)
            .map(|i| match i % 7 {
                0 => 0,
                1 => 3,
                2 => 15,
                3 => 255,
                4 => 4095,
                5 => 65535,
                _ => (i as u32) * 1973 + 17,
            })
            .collect();
        for k_rice in [0u8, 2, 5, 11] {
            let mut buf = [0xAAu8; 1024];
            let used = encode_quotients(&zz, k_rice, &mut buf).unwrap();
            assert!((1..=1024).contains(&used));
            let (dec_zz, consumed) = decode_quotients(&buf[..used], zz.len(), k_rice);
            assert_eq!(consumed, used);
            let expected: Vec<u32> = zz.iter().map(|&z| (z >> k_rice) << k_rice).collect();
            assert_eq!(dec_zz, expected);
        }
    }

    #[test]
    fn range_coder_flush_1_and_2_byte_sync() {
        // Exercise high-probability symbol 0 runs and rare escape sequences so
        // both flush_bytes == 1 and flush_bytes == 2 paths synchronize cleanly.
        for pattern in [vec![0u32; 235], vec![0x00ff_ffffu32; 120], vec![12u32; 331]] {
            let mut out = [0u8; 2048];
            let used = encode_quotients(&pattern, 0, &mut out).unwrap();
            // Append arbitrary trailing bytes (simulating lpc_shift/q_lpc following stream).
            let mut padded = out[..used].to_vec();
            padded.extend_from_slice(&[0xde, 0xad, 0xbe, 0xef]);
            let (dec, consumed) = decode_quotients(&padded, pattern.len(), 0);
            assert_eq!(consumed, used);
            assert_eq!(dec, pattern);
        }
    }

    #[test]
    fn overflow_returns_err_instead_of_panicking() {
        let zz = vec![0x0012_3456u32; 200];
        let mut tiny = [0u8; 8];
        assert_eq!(encode_quotients(&zz, 0, &mut tiny), Err(ArithOverflow));
    }
}
