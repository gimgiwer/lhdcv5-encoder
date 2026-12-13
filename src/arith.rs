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

mod ring_buf;

use crate::bits::output::BitOutputter;
use ring_buf::RingBuf;
use thiserror::Error;

#[derive(Copy, Clone, Default)]
// TODO(b/454096420) name this better when we know what it is
struct SymbolData {
    symbol_num: u8,
    // First symbol appears never-touched?
    cdf: [u32; 6],
    input: [u32; 5],
    buf_3: [u32; 5],
}

impl SymbolData {
    fn load(&mut self, count: &[u32]) {
        self.input[..count.len()].copy_from_slice(count);
        self.symbol_num = count.len() as u8;
        debug_assert!(self.symbol_num >= 3);
        // Should be impossible to violate due to copy_from_slice
        debug_assert!(self.symbol_num <= 5);
    }
    fn calc(&mut self) {
        let symbol_num = self.symbol_num as usize;
        let mut sum = 0;
        for i in 0..symbol_num {
            sum += self.input[i];
            self.cdf[i + 1] = sum;
        }

        for i in 0..symbol_num {
            self.buf_3[i] = self.input[i] + (self.input[i] >> 5);
        }

        // Put sum of counts through scaler
        let weight = scale_of_probility(sum);
        for i in 0..symbol_num {
            self.cdf[i + 1] *= weight;
            self.cdf[i + 1] >>= 31 - 15;
        }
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
    ring: RingBuf,
    arith: SymbolData,
}

const HIGH_BYTE_ONE: u32 = 0x01_00_00_00;

#[derive(Error, Debug)]
pub enum Error {
    #[error("Output buffer was not large enough")]
    OutBufOverflow,
    #[error(transparent)]
    BitOutputter(#[from] crate::bits::output::Error),
}

pub type Result<T> = std::result::Result<T, Error>;

impl<'a> Encoder<'a> {
    fn symbol_frequency(&mut self, c: u32) {
        let i = self.base.ring.peek() as usize;
        if self.base.arith.input[i] > 1 {
            self.base.arith.input[i] -= 1;
        }
        self.base.arith.input[c as usize] += 1;
        if self.base.arith.input[c as usize] >= self.base.arith.buf_3[c as usize] {
            self.base.arith.calc()
        }
        self.base.ring.push(c as u8);
    }
    pub fn new(base: &'a mut EncoderBase, out: &'a mut [u8]) -> Self {
        base.valid_bits = 0xffffffff;
        base.big_digit = 0;
        base.arith = Default::default();
        base.ring = Default::default();
        base.write_head = 0;

        Self { base, out }
    }
    /// True means the write went through, false means it failed
    fn write(&mut self, val: u8) -> Result<()> {
        if self.base.write_head >= self.out.len() {
            Err(Error::OutBufOverflow)
        } else {
            self.out[self.base.write_head] = val;
            self.base.write_head += 1;
            Ok(())
        }
    }
    fn add_with_overflow(&mut self, val: u32) {
        let (acc, overflow) = self.base.big_digit.overflowing_add(val);
        if overflow {
            let mut carry_idx = self.base.write_head - 1;
            while self.out[carry_idx] == u8::MAX {
                self.out[carry_idx] = 0;
                carry_idx -= 1;
            }
            self.out[carry_idx] += 1;
        }
        self.base.big_digit = acc;
    }
    fn flush(&mut self) -> Result<()> {
        while self.base.valid_bits < HIGH_BYTE_ONE {
            self.write((self.base.big_digit >> 24) as u8)?;
            self.base.valid_bits <<= 8;
            self.base.big_digit <<= 8;
        }
        Ok(())
    }

    fn symbol_1(&mut self, symbol: u32) -> Result<()> {
        // len will always only go from 1 to 0 once
        let len: u32 = self.base.valid_bits >> 15;
        // TODO(b/454096420) figure out why this multiplication is happening.
        // Not safety critical, but weird
        let lower = len.wrapping_mul(self.base.arith.cdf[symbol as usize]);
        self.add_with_overflow(lower);
        self.base.valid_bits = len
            .wrapping_mul(self.base.arith.cdf[(symbol + 1) as usize])
            .wrapping_sub(lower);
        self.flush()
    }

    fn symbol_2(&mut self, symbol: u32) {
        self.base.arith.input[symbol as usize] += 1;
        if self.base.arith.buf_3[symbol as usize] <= self.base.arith.input[symbol as usize] {
            self.base.arith.calc();
        }
    }

    pub fn program(&mut self, count: &[u32], shifting_num: i32) {
        self.base.arith.load(count);
        self.base.arith.calc();
        self.base.ring.reset(shifting_num);
    }

    pub fn symbol_3(&mut self, symbol: u32) -> Result<()> {
        self.symbol_1(symbol)?;
        self.update_model(symbol);
        Ok(())
    }

    #[inline]
    fn update_model(&mut self, symbol: u32) {
        if self.base.ring.shift(symbol as u8) {
            self.symbol_2(symbol)
        } else {
            self.symbol_frequency(symbol)
        }
    }

    // Probe only the interval width. Carry propagation changes bytes, never their count.
    pub(crate) fn count_symbols(&mut self, symbols: &[u8]) -> Option<()> {
        for &symbol in symbols {
            let i = usize::from(symbol);
            let cdf = &self.base.arith.cdf;
            let width = (self.base.valid_bits >> 15).wrapping_mul(cdf[i + 1].wrapping_sub(cdf[i]));
            let bytes = width.leading_zeros() / 8;
            self.base.valid_bits = width.checked_shl(8 * bytes)?;
            self.base.write_head += bytes as usize;
            self.update_model(u32::from(symbol));
        }
        Some(())
    }

    pub(crate) fn counted_bytes(&self) -> usize {
        self.base.write_head + 1 + usize::from(self.base.valid_bits <= 2 * HIGH_BYTE_ONE)
    }

    // TODO(b/454096420): This function is not well-tested by the current suite.
    pub fn clear(&mut self, bit_outputter: &mut BitOutputter) -> Result<i32> {
        if self.base.valid_bits <= 2 * HIGH_BYTE_ONE {
            self.add_with_overflow(HIGH_BYTE_ONE >> 1);
            self.base.valid_bits = HIGH_BYTE_ONE >> 9;
        } else {
            self.add_with_overflow(HIGH_BYTE_ONE);
            self.base.valid_bits = HIGH_BYTE_ONE >> 1;
        };
        self.flush()?;
        bit_outputter.write_bytes(&self.out[..self.base.write_head])?;
        Ok(self.base.write_head as i32)
    }
}

fn scale_of_probility(deno: u32) -> u32 {
    0x80000000 / deno
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counting_evicts_old_symbols_from_the_probability_model() {
        let mut base = EncoderBase::default();
        let mut probe = Encoder::new(&mut base, &mut []);
        probe.program(&[10, 10, 10], 2);
        probe.count_symbols(&[0, 1, 2, 2]).unwrap();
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
                writer.program(&counts, window);
                probe.program(&counts, window);
                for &symbol in part {
                    writer.symbol_3(symbol.into()).unwrap();
                }
                probe.count_symbols(part).unwrap();
                assert_eq!(probe.base.valid_bits, writer.base.valid_bits);
                assert_eq!(probe.base.write_head, writer.base.write_head);
            }
            let written = writer.clear(&mut BitOutputter::new(&mut words)).unwrap();
            assert_eq!(probe.counted_bytes(), written as usize);
        }
    }
}
