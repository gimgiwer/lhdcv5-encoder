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

use thiserror::Error;
use zerocopy::IntoBytes;

pub struct BitOutputter<'a> {
    out: &'a mut [u32],
    write_head: usize,
    pending: u64,
    pending_bits: u32,
}

#[derive(Error, Debug)]
pub enum Error {
    #[error("Tried to write more bits than fit in the argument (>32)")]
    TooManyBits,
    #[error("Not enough space in output buffer")]
    OutBufOverflow,
}

pub type Result<T> = std::result::Result<T, Error>;

impl<'a> BitOutputter<'a> {
    pub fn new(out: &'a mut [u32]) -> Self {
        Self {
            out,
            write_head: 0,
            pending: 0,
            pending_bits: 0,
        }
    }

    pub fn zero_pad(&mut self) -> Result<()> {
        self.write_bits(0, (8 - self.pending_bits % 8) % 8)
    }

    pub fn write_bits(&mut self, data: u32, bit_len: u32) -> Result<()> {
        if bit_len > 32 {
            return Err(Error::TooManyBits);
        }
        if bit_len == 0 {
            return Ok(());
        }

        // Up to 31 pending bits and a full 32-bit field fit in one accumulator.
        let mask = (1_u64 << bit_len) - 1;
        let pending = (self.pending << bit_len) | (u64::from(data) & mask);
        let bits = self.pending_bits + bit_len;
        if bits.div_ceil(32) as usize > self.out.len() - self.write_head {
            return Err(Error::OutBufOverflow);
        }
        if bits >= 32 {
            let word = self
                .out
                .get_mut(self.write_head)
                .ok_or(Error::OutBufOverflow)?;
            *word = ((pending >> (bits - 32)) as u32).to_be();
            self.write_head += 1;
        }
        self.pending = pending;
        self.pending_bits = bits % 32;
        Ok(())
    }

    pub fn write_bytes(&mut self, mut data: &[u8]) -> Result<()> {
        let room = (self.out.len() - self.write_head) * 4;
        if data.len() > room - self.pending_bits.div_ceil(8) as usize {
            return Err(Error::OutBufOverflow);
        }
        while let Some((chunk, rest)) = data.split_first_chunk::<4>() {
            self.write_bits(u32::from_be_bytes(*chunk), 32)?;
            data = rest;
        }
        for &byte in data {
            self.write_bits(u32::from(byte), 8)?;
        }
        Ok(())
    }

    pub fn clear(&mut self) -> Result<usize> {
        let bytes = self.pending_bits.div_ceil(8) as usize;
        if bytes != 0 {
            let tail = self.out[self.write_head..]
                .as_mut_bytes()
                .get_mut(..bytes)
                .ok_or(Error::OutBufOverflow)?;
            let word = (self.pending as u32) << (32 - self.pending_bits);
            tail.copy_from_slice(&word.to_be_bytes()[..bytes]);
        }
        Ok(self.write_head * 4 + bytes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fields_ignore_high_bits_and_failed_bulk_writes_commit_no_prefix() {
        let mut out = [0; 3];
        let mut writer = BitOutputter::new(&mut out);
        writer.write_bits(0, 4).unwrap();
        writer.write_bits(u32::MAX, 4).unwrap();
        writer.write_bytes(&[1, 2, 3]).unwrap();
        assert!(matches!(
            writer.write_bytes(&[9; 9]),
            Err(Error::OutBufOverflow)
        ));
        writer.write_bytes(&[4, 5, 6, 7]).unwrap();
        assert_eq!(writer.clear().unwrap(), 8);
        assert_eq!(&out.as_bytes()[..8], &[15, 1, 2, 3, 4, 5, 6, 7]);
    }

    #[test]
    fn rejected_fields_leave_the_partial_word_intact() {
        let mut out = [0; 2];
        let mut writer = BitOutputter::new(&mut out);
        writer.write_bits(5, 3).unwrap();
        assert!(matches!(writer.write_bits(0, 33), Err(Error::TooManyBits)));
        assert!(matches!(
            writer.write_bytes(&[0; 8]),
            Err(Error::OutBufOverflow)
        ));
        writer.write_bytes(&[0xff; 7]).unwrap();
        assert!(matches!(
            writer.write_bits(0, 6),
            Err(Error::OutBufOverflow)
        ));
        writer.write_bits(0x11, 5).unwrap();
        writer.write_bits(0, 0).unwrap();
        assert!(matches!(
            writer.write_bits(1, 1),
            Err(Error::OutBufOverflow)
        ));
        assert_eq!(writer.clear().unwrap(), 8);
        assert_eq!(
            out.as_bytes(),
            &[0xbf, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xf1]
        );
    }

    #[test]
    fn padding_reaches_the_next_byte_boundary_once() {
        for bits in 0..32 {
            let mut words = [u32::MAX; 2];
            let mut writer = BitOutputter::new(&mut words);
            writer.write_bits(u32::MAX, bits).unwrap();
            writer.zero_pad().unwrap();
            writer.zero_pad().unwrap();
            writer.write_bytes(&[0x59]).unwrap();
            let len = writer.clear().unwrap();
            let prefix = bits.div_ceil(8) as usize;
            assert_eq!(len, prefix + 1);
            assert_eq!(words.as_bytes()[prefix], 0x59);
            if bits % 8 != 0 {
                assert_eq!(words.as_bytes()[prefix - 1], 0xff << (8 - bits % 8));
            }
        }
    }

    #[test]
    fn byte_slices_match_individual_bits_at_every_alignment() {
        let data = [0x1234_5678_u32, 0x9abc_def0, 0x1234_0000, 0xfedc_9876];
        for offset in 0..4 {
            for bits in 0..32 {
                let bytes = &data.as_bytes()[offset..offset + 11];
                let mut actual = [0; 5];
                let mut expected = [0u32; 5];
                let mut writer = BitOutputter::new(&mut actual);
                writer.write_bits(0xa91b_57dc, bits).unwrap();
                writer.write_bytes(bytes).unwrap();
                writer.write_bits(0x1234_5678, 32).unwrap();
                let len = writer.clear().unwrap();
                let mut pos: usize = 0;
                for (value, width) in [(0xa91b_57dc_u32, bits)]
                    .into_iter()
                    .chain(bytes.iter().map(|&byte| (u32::from(byte), 8)))
                    .chain([(0x1234_5678, 32)])
                {
                    for shift in (0..width).rev() {
                        expected.as_mut_bytes()[pos / 8] |=
                            (((value >> shift) & 1) as u8) << (7 - pos % 8);
                        pos += 1;
                    }
                }
                assert_eq!(len, pos.div_ceil(8));
                assert_eq!(actual, expected, "offset={offset}, bits={bits}");
            }
        }
    }
}
