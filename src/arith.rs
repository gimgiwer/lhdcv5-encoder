// Copyright (C) 2025, The Android Open Source Project
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

use crate::bits::output::BitOutputter;
use thiserror::Error;

// Both LHDC symbol streams use three outcomes. Preserve the decoder's
// integer division before scaling the cumulative counts to 15 bits.
static WEIGHTS: [u32; 257] = {
    let mut table = [0; 257];
    let mut i = 1;
    while i < table.len() {
        table[i] = (1 << 31) / i as u32;
        i += 1;
    }
    table
};

#[derive(Default)]
struct SymbolModel {
    cdf: [u32; 4],
    input: [u32; 3],
    thresholds: [u32; 3],
}

impl SymbolModel {
    #[inline(never)]
    fn refresh(&mut self) {
        let [a, b, c] = self.input;
        let sum = a + b + c;
        let weight = WEIGHTS[sum as usize];
        self.cdf = [
            0,
            (a * weight) >> 16,
            ((a + b) * weight) >> 16,
            (sum * weight) >> 16,
        ];
        self.thresholds = self.input.map(|n| n + (n >> 5));
    }
}

pub struct Encoder<'a> {
    base: &'a mut EncoderBase,
    out: &'a mut [u8],
}

#[derive(Default)]
pub struct EncoderBase {
    // Logical digit
    big_digit: u32,
    // Bits set-in-stone, 0 means ready
    valid_bits: u32,
    write_head: usize,
    arith: SymbolModel,
}

const HIGH_BYTE_ONE: u32 = 0x01_00_00_00;

#[derive(Error, Debug)]
pub enum Error {
    #[error("Invalid arithmetic coding model or symbol")]
    InvalidModel,
    #[error("Output buffer was not large enough")]
    OutBufOverflow,
    #[error(transparent)]
    BitOutputter(#[from] crate::bits::output::Error),
}

pub type Result<T> = std::result::Result<T, Error>;

impl<'a> Encoder<'a> {
    pub fn new(base: &'a mut EncoderBase, out: &'a mut [u8]) -> Self {
        base.valid_bits = 0xffffffff;
        base.big_digit = 0;
        base.arith = Default::default();
        base.write_head = 0;

        Self { base, out }
    }
    fn write(&mut self, val: u8) -> Result<()> {
        if self.base.write_head >= self.out.len() {
            Err(Error::OutBufOverflow)
        } else {
            self.out[self.base.write_head] = val;
            self.base.write_head += 1;
            Ok(())
        }
    }
    fn advance_lower_bound(&mut self, increment: u32) -> Result<()> {
        let (low, carry) = self.base.big_digit.overflowing_add(increment);
        if carry {
            let prefix = &mut self.out[..self.base.write_head];
            let index = prefix
                .iter()
                .rposition(|&b| b != u8::MAX)
                .ok_or(Error::InvalidModel)?;
            prefix[index] += 1;
            prefix[index + 1..].fill(0);
        }
        self.base.big_digit = low;
        Ok(())
    }

    fn flush(&mut self) -> Result<()> {
        while self.base.valid_bits < HIGH_BYTE_ONE {
            self.write((self.base.big_digit >> 24) as u8)?;
            self.base.valid_bits <<= 8;
            self.base.big_digit <<= 8;
        }
        Ok(())
    }

    pub fn encode_symbols(&mut self, symbols: &[u8], counts: &[u32; 3], window: i32) -> Result<()> {
        self.process::<true>(symbols, counts, window)
    }

    pub(crate) fn count_symbols(
        &mut self,
        symbols: &[u8],
        counts: &[u32; 3],
        window: i32,
    ) -> Option<()> {
        self.process::<false>(symbols, counts, window).ok()
    }

    fn process<const EMIT: bool>(
        &mut self,
        symbols: &[u8],
        counts: &[u32; 3],
        window: i32,
    ) -> Result<()> {
        if !(1..=128).contains(&window)
            || counts.contains(&0)
            || counts.iter().copied().map(u64::from).sum::<u64>() + window as u64
                >= WEIGHTS.len() as u64
        {
            return Err(Error::InvalidModel);
        }
        let window = window as usize;
        self.base.arith.input = *counts;
        self.base.arith.refresh();
        let mut range = self.base.valid_bits;
        let mut count = 0;
        for (pos, &symbol) in symbols.iter().enumerate() {
            let i = usize::from(symbol);
            if i >= 3 {
                return Err(Error::InvalidModel);
            }
            let cdf = &self.base.arith.cdf;
            let unit = range >> 15;
            let width = unit * (cdf[i + 1] - cdf[i]);
            if EMIT {
                if width == 0 {
                    return Err(Error::InvalidModel);
                }
                self.advance_lower_bound(unit * cdf[i])?;
                self.base.valid_bits = width;
                self.flush()?;
                range = self.base.valid_bits;
            } else {
                // Carries can change emitted bytes, but never their count.
                let bytes = width.leading_zeros() / 8;
                range = width.checked_shl(8 * bytes).ok_or(Error::InvalidModel)?;
                count += bytes as usize;
            }
            // Each stream starts a fresh window, so the input already holds its history.
            let model = &mut self.base.arith;
            if pos >= window {
                model.input[usize::from(symbols[pos - window])] -= 1;
            }
            model.input[i] += 1;
            if model.input[i] >= model.thresholds[i] {
                model.refresh();
            }
        }
        self.base.valid_bits = range;
        self.base.write_head += count;
        Ok(())
    }

    pub(crate) fn counted_bytes(&self) -> usize {
        self.base.write_head + 1 + usize::from(self.base.valid_bits <= 2 * HIGH_BYTE_ONE)
    }

    pub fn clear(&mut self, bit_outputter: &mut BitOutputter) -> Result<i32> {
        if self.base.valid_bits <= 2 * HIGH_BYTE_ONE {
            self.advance_lower_bound(HIGH_BYTE_ONE >> 1)?;
            self.base.valid_bits = HIGH_BYTE_ONE >> 9;
        } else {
            self.advance_lower_bound(HIGH_BYTE_ONE)?;
            self.base.valid_bits = HIGH_BYTE_ONE >> 1;
        };
        self.flush()?;
        bit_outputter.write_bytes(&self.out[..self.base.write_head])?;
        Ok(self.base.write_head as i32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn probability_model_matches_a_sliding_histogram() {
        let symbols: Vec<u8> = (0..640).map(|i| ((i * 13 + i / 17) % 3) as u8).collect();
        let mut base = EncoderBase::default();
        for (prior, window) in [
            ([54, 12, 1], 57),
            ([90, 16, 1], 63),
            ([90, 16, 1], 96),
            ([126, 1, 1], 128),
        ] {
            let mut probe = Encoder::new(&mut base, &mut []);
            let mut snapshot = prior;
            for end in 1..=symbols.len() {
                let mut histogram = prior;
                for &symbol in &symbols[end.saturating_sub(window)..end] {
                    histogram[usize::from(symbol)] += 1;
                }
                let index = usize::from(symbols[end - 1]);
                if histogram[index] >= snapshot[index] + snapshot[index] / 32 {
                    snapshot = histogram;
                }
                probe
                    .count_symbols(&symbols[..end], &prior, window as i32)
                    .unwrap();
                assert_eq!(probe.base.arith.input, histogram);
                let scale = (1_u64 << 31) / u64::from(snapshot.iter().sum::<u32>());
                let mut cumulative = 0;
                for (&n, &boundary) in snapshot.iter().zip(&probe.base.arith.cdf[1..]) {
                    cumulative += u64::from(n);
                    assert_eq!(u64::from(boundary), (cumulative * scale) >> 16);
                }
            }
        }
    }

    #[test]
    fn model_limits_cover_the_window_and_priors() {
        let mut base = EncoderBase::default();
        let mut encoder = Encoder::new(&mut base, &mut []);
        for (prior, window) in [
            ([0, 1, 1], 64),
            ([1, 1, 1], 0),
            ([1, 1, 1], 129),
            ([127, 1, 1], 128),
            ([u32::MAX, 1, 1], 1),
        ] {
            assert!(encoder.encode_symbols(&[], &prior, window).is_err());
        }
        encoder.count_symbols(&[2; 512], &[126, 1, 1], 128).unwrap();
        assert_eq!(encoder.base.arith.input, [126, 1, 129]);
    }

    #[test]
    fn carry_propagates_across_trailing_full_bytes() {
        let mut base = EncoderBase::default();
        let mut bytes = [17, 0xff, 0xff, 0x46];
        let mut encoder = Encoder::new(&mut base, &mut bytes);
        encoder.base.big_digit = u32::MAX;
        encoder.base.write_head = 3;
        encoder.advance_lower_bound(11).unwrap();
        assert_eq!(encoder.base.big_digit, 10);
        assert_eq!(bytes, [18, 0, 0, 0x46]);
    }

    #[test]
    fn carry_stays_inside_the_emitted_prefix() {
        let mut base = EncoderBase::default();
        let mut bytes = [0xff, 0xff, 0x46];
        let mut words = [0; 2];
        let mut writer = BitOutputter::new(&mut words);
        let mut encoder = Encoder::new(&mut base, &mut bytes);
        encoder.base.big_digit = u32::MAX;
        encoder.base.write_head = 2;
        assert!(encoder.clear(&mut writer).is_err());
        assert_eq!(bytes, [0xff, 0xff, 0x46]);
    }

    #[test]
    fn invalid_symbols_do_not_advance_the_model() {
        let mut base = EncoderBase::default();
        let mut bytes = [0; 8];
        let mut encoder = Encoder::new(&mut base, &mut bytes);
        let width = encoder.base.valid_bits;
        assert!(encoder.encode_symbols(&[5], &[54, 12, 1], 57).is_err());
        assert!(encoder.count_symbols(&[5], &[54, 12, 1], 57).is_none());
        assert_eq!(encoder.base.valid_bits, width);
        assert_eq!(encoder.base.write_head, 0);
        assert_eq!(encoder.base.arith.input[..3], [54, 12, 1]);
    }

    #[test]
    fn counting_evicts_old_symbols_from_the_probability_model() {
        let mut base = EncoderBase::default();
        let mut probe = Encoder::new(&mut base, &mut []);
        probe
            .count_symbols(&[0, 1, 2, 2], &[10, 10, 10], 2)
            .unwrap();
        assert_eq!(probe.base.arith.input[..3], [10, 10, 12]);
    }

    #[test]
    fn count_matches_flush_at_final_interval_boundary() {
        for width in [HIGH_BYTE_ONE, 2 * HIGH_BYTE_ONE, 2 * HIGH_BYTE_ONE + 1] {
            let mut base = EncoderBase::default();
            let mut bytes = [0; 2];
            let mut words = [0; 1];
            let mut encoder = Encoder::new(&mut base, &mut bytes);
            encoder.base.valid_bits = width;
            let expected = encoder.counted_bytes();
            let written = encoder.clear(&mut BitOutputter::new(&mut words)).unwrap();
            assert_eq!(expected, written as usize);
        }
    }

    #[test]
    fn counted_lengths_match_emitted_bytes_across_model_changes() {
        let mut seed = 1u32;
        let symbols: Vec<_> = (0..2048)
            .map(|_| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed % 3) as u8
            })
            .collect();
        for len in (0..=128).chain([239, 240, 480, 960, 2048]) {
            let mut bytes = [0; 4096];
            let mut words = [0; 1024];
            let mut writer_base = EncoderBase::default();
            let mut probe_base = EncoderBase::default();
            let mut writer = Encoder::new(&mut writer_base, &mut bytes);
            let mut probe = Encoder::new(&mut probe_base, &mut []);
            let (first, second) = symbols[..len].split_at(len / 3);
            for (part, counts, window) in [(first, [40, 8, 1], 32), (second, [1, 3, 12], 64)] {
                writer.encode_symbols(part, &counts, window).unwrap();
                probe.count_symbols(part, &counts, window).unwrap();
                assert_eq!(probe.base.valid_bits, writer.base.valid_bits);
                assert_eq!(probe.base.write_head, writer.base.write_head);
            }
            let written = writer.clear(&mut BitOutputter::new(&mut words)).unwrap();
            assert_eq!(probe.counted_bytes(), written as usize);
        }
    }
}
