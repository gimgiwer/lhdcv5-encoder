//! `LLESS_RAW` per-channel PCM packing and unpacking (`480 B`/ch @48k/16b,
//! `720 B`/ch @48k/24b) with first-8-byte channel scrambling.

use crate::lhdc_enc::lossless::dataout::{encoded_data_decrypt, encoded_data_encrypt};
use crate::lhdc_enc::lossless::LosslessError;

/// Returns the `LLESS_RAW` per-channel byte length `((bps + 7) >> 3) * n_samples`.
#[inline]
pub fn raw_channel_bytes(n_samples: usize, bps: u8) -> Result<usize, LosslessError> {
    let sample_bytes = match bps {
        16 => 2usize,
        24 => 3usize,
        _ => {
            return Err(LosslessError::InvalidConfig {
                sr: 0,
                bps,
                interval: 0,
            })
        }
    };
    Ok(sample_bytes * n_samples)
}

/// Packs `samples` into `out` as little-endian 16-bit or 24-bit signed PCM and
/// applies `encoded_data_encrypt` on `out[0..8]`. Returns bytes written.
pub fn pack_raw_channel(samples: &[i32], bps: u8, out: &mut [u8]) -> Result<usize, LosslessError> {
    let needed = raw_channel_bytes(samples.len(), bps)?;
    if out.len() < needed {
        return Err(LosslessError::BudgetOverflow {
            budget_bytes: out.len(),
        });
    }

    match bps {
        16 => {
            for (i, &s) in samples.iter().enumerate() {
                let bytes = (s as i16).to_le_bytes();
                let off = i * 2;
                out[off] = bytes[0];
                out[off + 1] = bytes[1];
            }
        }
        24 => {
            for (i, &s) in samples.iter().enumerate() {
                let bytes = s.to_le_bytes();
                let off = i * 3;
                out[off] = bytes[0];
                out[off + 1] = bytes[1];
                out[off + 2] = bytes[2];
            }
        }
        _ => unreachable!(),
    }

    encoded_data_encrypt(&mut out[..needed]);
    Ok(needed)
}

/// Unpacks a `LLESS_RAW` scrambled channel slice into signed `i32` PCM samples.
pub fn unpack_raw_channel(
    ch_bytes: &[u8],
    bps: u8,
    out_samples: &mut [i32],
) -> Result<usize, LosslessError> {
    let expected = raw_channel_bytes(out_samples.len(), bps)?;
    if ch_bytes.len() != expected {
        return Err(LosslessError::InvalidInputLen {
            got: ch_bytes.len(),
            expected,
        });
    }
    let mut head = [0u8; 9];
    let head_len = ch_bytes.len().min(9);
    head[..head_len].copy_from_slice(&ch_bytes[..head_len]);
    encoded_data_decrypt(&mut head[..head_len]);

    let byte_at = |idx: usize| -> u8 {
        if idx < 8 && head_len >= 9 {
            head[idx]
        } else {
            ch_bytes[idx]
        }
    };

    match bps {
        16 => {
            for (i, dst) in out_samples.iter_mut().enumerate() {
                let off = i * 2;
                *dst = i32::from(i16::from_le_bytes([byte_at(off), byte_at(off + 1)]));
            }
        }
        24 => {
            for (i, dst) in out_samples.iter_mut().enumerate() {
                let off = i * 3;
                let b0 = byte_at(off);
                let b1 = byte_at(off + 1);
                let b2 = byte_at(off + 2);
                // Sign-extend bit 23 into bits 24..31.
                let raw = i32::from_le_bytes([b0, b1, b2, 0]);
                *dst = (raw << 8) >> 8;
            }
        }
        _ => unreachable!(),
    }

    Ok(out_samples.len())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raw_16b_and_24b_roundtrip_and_sizes() {
        let pcm16: Vec<i32> = (0..240).map(|i| ((i * 271) % 65536) - 32768).collect();
        let mut raw16 = [0u8; 480];
        let n16 = pack_raw_channel(&pcm16, 16, &mut raw16).unwrap();
        assert_eq!(n16, 480);
        let mut dec16 = [0i32; 240];
        unpack_raw_channel(&raw16, 16, &mut dec16).unwrap();
        assert_eq!(dec16.as_slice(), pcm16.as_slice());

        let pcm24: Vec<i32> = (0..240)
            .map(|i| ((i * 69905) % 16_777_216) - 8_388_608)
            .collect();
        let mut raw24 = [0u8; 720];
        let n24 = pack_raw_channel(&pcm24, 24, &mut raw24).unwrap();
        assert_eq!(n24, 720);
        let mut dec24 = [0i32; 240];
        unpack_raw_channel(&raw24, 24, &mut dec24).unwrap();
        assert_eq!(dec24.as_slice(), pcm24.as_slice());
    }
}
