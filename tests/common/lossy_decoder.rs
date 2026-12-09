//! Standalone LHDC v5 lossy frame and stream decoder.
//!
//! Built directly from the Savitech/AOSP LHDC v5 lossy bitstream and MDCT
//! specification without sharing encoder code in `src/`. Supports 44.1/48/96/192 kHz,
//! 16/24-bit PCM, 3-symbol RingBuf range decoding, causal `reserved_bits` IIR,
//! DC-up refinement bits, inverse SNS envelope, and IMDCT + Vorbis TDAC OLA.
#![allow(dead_code)]

use std::f64::consts::PI;

use crate::common::ref_decoder::{parse_header, unscramble, StreamParams};

const INIT_FQ_01: [u32; 3] = [54, 12, 1];
const INIT_FQ_02: [u32; 3] = [90, 16, 1];

const JUMP_TABLE: [i32; 64] = [
    6, 13, 19, 26, 32, 38, 45, 51, 58, 64, 77, 90, 102, 115, 128, 141, 154, 166, 186, 205, 224,
    243, 262, 282, 301, 326, 352, 378, 403, 429, 461, 493, 525, 557, 595, 634, 672, 717, 762, 813,
    870, 934, 1005, 1082, 1165, 1254, 1350, 1453, 1562, 1677, 1798, 1926, 2061, 2202, 2349, 2502,
    2662, 2829, 3002, 3187, 3386, 3603, 3840, 4096,
];

const POWER_OF_TWO_OBF: [i32; 161] = [
    1523701852,
    1523737508,
    1523755460,
    1523576962,
    1523635718,
    1523649982,
    1524002082,
    1524072799,
    1523873766,
    1523939184,
    1523219457,
    1523258349,
    1523072999,
    1523437283,
    1523486820,
    1523348407,
    1520556124,
    1520615884,
    1520448396,
    1520805904,
    1520687880,
    1520790424,
    1520086225,
    1519945303,
    1520342856,
    1520212532,
    1521651474,
    1521573691,
    1521944391,
    1521084751,
    1520986189,
    1521393575,
    1526847580,
    1526727549,
    1527194108,
    1526347509,
    1526583556,
    1526510053,
    1527786867,
    1528069223,
    1527274117,
    1527534765,
    1524656369,
    1524943518,
    1524202118,
    1525790327,
    1526118523,
    1525172678,
    1514264668,
    1514635803,
    1513702173,
    1515395371,
    1514792204,
    1514939210,
    1512517166,
    1511952454,
    1513542667,
    1513021371,
    1518777650,
    1518072792,
    1519686664,
    1516379174,
    1515722782,
    1517745033,
    1505876060,
    1505264350,
    1507131611,
    1503745214,
    1504820476,
    1504658048,
    1509501625,
    1510500489,
    1507319550,
    1508362143,
    1496850096,
    1498259300,
    1495031557,
    1501777609,
    1503090393,
    1498915330,
    1556207708,
    1557430617,
    1553696095,
    1560599961,
    1558318365,
    1558774805,
    1549087138,
    1547089923,
    1553320216,
    1551235542,
    1540836276,
    1537886796,
    1544472843,
    1530980739,
    1528355171,
    1536574224,
    1455544412,
    1453229667,
    1460567639,
    1446759907,
    1451453658,
    1450540779,
    1436362193,
    1440225039,
    1427764453,
    1431933800,
    1486417836,
    1492317308,
    1479013630,
    1472443919,
    1477695055,
    1461387508,
    1656871004,
    1661500494,
    1646955622,
    1640885071,
    1631628641,
    1633454398,
    1695366002,
    1687640310,
    1678875979,
    1670537797,
    1595124157,
    1583325213,
    1576377624,
    1623071478,
    1612569718,
    1611629869,
    1254217820,
    1245089912,
    1240494152,
    1286189686,
    1271148114,
    1267496600,
    1177358897,
    1159255337,
    1210207870,
    1193460875,
    1377711002,
    1367754458,
    1415204069,
    1321947433,
    1309265960,
    1344699578,
    2059524188,
    2044225573,
    2087102596,
    1995580456,
    2025794672,
    1999543268,
    -2115149134,
    -2079073086,
    2114120728,
    2147483647,
    1779114464,
    1799027041,
    1704127818,
    1924195523,
    1949427397,
    1845136801,
    448911452,
];

const LOG2_256_TABLE: [u8; 256] = [
    0, 0, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4,
    5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5,
    6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6,
    6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6,
    7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7,
    7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7,
    7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7,
    7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7,
];

#[inline]
fn log_2(val: u32) -> u8 {
    let v = val as usize;
    if v == 0 {
        0
    } else if v <= 0xff {
        LOG2_256_TABLE[v] + 1
    } else if v <= 0xffff {
        LOG2_256_TABLE[v >> 8] + 9
    } else if v <= 0xffffff {
        LOG2_256_TABLE[v >> 16] + 17
    } else {
        LOG2_256_TABLE[v >> 24] + 25
    }
}

#[inline]
fn approx_power_of_2(x: f32) -> f32 {
    let offset = if x < 0.0 { 1.0 } else { 0.0 };
    let clip = if x < -126.0 { -126.0 } else { x };
    let w = clip as i32;
    let z = clip - w as f32 + offset;
    let bits = ((1u32 << 23) as f32
        * (clip + 121.274_055_f32 + 27.728_024_f32 / (4.842_525_5_f32 - z) - 1.490_129_1_f32 * z))
        as u32;
    f32::from_bits(bits)
}

#[inline]
fn div3(x: i32) -> i32 {
    let inverse: i64 = (i32::MAX as i64 + 1) / 3;
    ((x as i64 * inverse) >> 31) as i32
}

#[inline]
fn div_round(x: i32, y: i32) -> i32 {
    (x + (y / 2)).div_euclid(y)
}

fn moving_average(input: &[i32], output: &mut [i32]) {
    output[0] = input[0];
    let mut total: i32 = input[0..4].iter().sum();
    output[1] = div_round(total, 4);
    let mut i = 2;
    while i < input.len() - 2 {
        total += input[i + 2] - input[i - 2];
        output[i] = div_round(total, 4);
        i += 1;
    }
    total -= input[i - 2];
    output[i] = div3(total);
    i += 1;
    output[i] = input[i - 1];
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RefineMode {
    /// Standard LHDC v5 refinement: `r = 1 => |q| - 0.25`, `r = 0 => |q| + 0.25`.
    Standard,
    /// Ignore refinement bits (`|q|` integer center).
    Ignore,
    /// Inverted polarity (`r = 1 => |q| + 0.25`, `r = 0 => |q| - 0.25`) for verification.
    Invert,
}

#[derive(Clone, Copy)]
struct SegParams {
    segment_num: usize,
    segment_num_inv: i32,
    segment_scale_level: i32,
    coding_step_0: usize,
    arith_init_0: i32,
    arith_init_1: i32,
    offsets: [usize; 33],
}

fn segment_params(sr: u32, interval: u32, ch_len: usize) -> Result<SegParams, String> {
    let bit_rate = (ch_len as i32) * 8 * 10000 / (interval as i32);
    let idx = if (sr == 44100 || sr == 48000) && (interval == 50 || interval == 100) {
        if bit_rate > 119_999 {
            480
        } else if bit_rate > 95_999 {
            481
        } else {
            482
        }
    } else if sr == 96000 && interval == 50 {
        960
    } else if sr == 192000 && interval == 50 {
        1920
    } else {
        return Err(format!(
            "unsupported lossy config: sr={sr}, interval={interval}, ch_len={ch_len}"
        ));
    };

    Ok(match idx {
        480 => SegParams {
            segment_num: 32,
            segment_num_inv: 67_108_864,
            segment_scale_level: 773_094_113,
            coding_step_0: 80,
            arith_init_0: 57,
            arith_init_1: 63,
            offsets: [
                0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 28, 32, 37, 43, 50, 58, 68, 79, 92,
                107, 124, 144, 168, 195, 226, 263, 306, 355, 413, 480,
            ],
        },
        481 => SegParams {
            segment_num: 32,
            segment_num_inv: 67_108_864,
            segment_scale_level: 773_094_113,
            coding_step_0: 80,
            arith_init_0: 57,
            arith_init_1: 63,
            offsets: [
                0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 28, 32, 36, 42, 48, 56, 64, 74, 85,
                98, 112, 130, 149, 172, 198, 228, 262, 302, 348, 400,
            ],
        },
        482 => SegParams {
            segment_num: 24,
            segment_num_inv: 89_478_485,
            segment_scale_level: 773_094_113,
            coding_step_0: 80,
            arith_init_0: 57,
            arith_init_1: 63,
            offsets: [
                0, 3, 6, 9, 12, 15, 18, 21, 24, 28, 33, 39, 45, 54, 63, 74, 87, 103, 121, 142, 167,
                196, 231, 272, 320, 0, 0, 0, 0, 0, 0, 0, 0,
            ],
        },
        960 => SegParams {
            segment_num: 32,
            segment_num_inv: 67_108_864,
            segment_scale_level: 966_367_641,
            coding_step_0: 160,
            arith_init_0: 96,
            arith_init_1: 64,
            offsets: [
                0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 56, 64, 74, 86, 100, 116, 136,
                158, 184, 214, 248, 288, 336, 390, 452, 526, 612, 710, 826, 960,
            ],
        },
        1920 => SegParams {
            segment_num: 32,
            segment_num_inv: 67_108_864,
            segment_scale_level: 966_367_641,
            coding_step_0: 320,
            arith_init_0: 96,
            arith_init_1: 64,
            offsets: [
                0, 8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 112, 128, 148, 172, 200, 232,
                272, 316, 368, 428, 496, 576, 672, 780, 904, 1052, 1224, 1420, 1652, 1920,
            ],
        },
        _ => unreachable!(),
    })
}

struct LevelLut {
    start: i32,
    jump: f32,
}

impl LevelLut {
    fn new(size: usize, bps: u32, sr: u32, interval: u32) -> Self {
        const OFFSET_MAX: i32 = (1 << 9) - 8;
        let gmax = |a: f32, b: f32, c: f32, d: i32, len: i32, e: i32| -> f32 {
            a - (b - c) / d as f32 * (len - e) as f32
        };
        let mut start = 1i32;
        let mut offset_max = 30.0f32;
        let len = size as i32;
        if interval % 25 == 0 && interval <= 100 {
            match bps {
                24 => {
                    offset_max = match sr {
                        8000 | 16000 | 24000 | 32000 | 44100 | 48000 => {
                            gmax(26.2, 26.2, 16.4, 575, len, 50)
                        }
                        96000 => gmax(25.7, 25.7, 20.75, 575, len, 50),
                        192000 => gmax(25.7, 25.7, 24.42, 575, len, 50),
                        _ => offset_max,
                    };
                    start = (offset_max / 4.0) as i32;
                }
                16 => {
                    offset_max = match sr {
                        8000 | 16000 | 24000 | 32000 | 44100 => {
                            gmax(26.15, 26.15, 16.42, 575, len, 50)
                        }
                        48000 => gmax(26.18, 26.18, 16.32, 575, len, 50),
                        _ => offset_max,
                    };
                    start = (offset_max / 2.5) as i32;
                }
                _ => {}
            }
        }
        let deno = OFFSET_MAX - start - 1;
        let jump = (offset_max - start as f32) / deno as f32;
        Self { start, jump }
    }

    fn level(&self, offset_idx: i32) -> f32 {
        const OFFSET_MAX: i32 = (1 << 9) - 8;
        if offset_idx > self.start {
            let mut off =
                (offset_idx.min(OFFSET_MAX) - self.start) as f32 * self.jump + self.start as f32;
            off += (offset_idx.max(OFFSET_MAX) - OFFSET_MAX) as f32;
            1.0f32 / approx_power_of_2(off.min(30.0))
        } else {
            1.0f32 / (1i32 << offset_idx) as f32
        }
    }
}

struct BitReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> BitReader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    fn total(&self) -> usize {
        self.data.len() * 8
    }

    fn read_bits(&mut self, n: usize) -> Result<u32, String> {
        if n == 0 {
            return Ok(0);
        }
        if self.pos + n > self.total() {
            return Err(format!(
                "lossy bitstream underrun at bit {} (+{n} > {})",
                self.pos,
                self.total()
            ));
        }
        let mut val = 0u32;
        for _ in 0..n {
            let b = (self.data[self.pos >> 3] >> (7 - (self.pos & 7))) & 1;
            val = (val << 1) | u32::from(b);
            self.pos += 1;
        }
        Ok(val)
    }

    fn read_padded_byte_or_zero(&mut self) -> u32 {
        let mut val = 0u32;
        for _ in 0..8 {
            let b = if self.pos < self.total() {
                (self.data[self.pos >> 3] >> (7 - (self.pos & 7))) & 1
            } else {
                0
            };
            val = (val << 1) | u32::from(b);
            self.pos += 1;
        }
        val
    }
}

struct RingBuf {
    buf: [u8; 128],
    idx: usize,
    max_shifts: usize,
    shifts_done: usize,
}

impl RingBuf {
    fn new(max_shifts: usize) -> Self {
        Self {
            buf: [0; 128],
            idx: 0,
            max_shifts,
            shifts_done: 0,
        }
    }

    fn update(&mut self, sym: u8, input: &mut [u32; 3], buf3: &mut [u32; 3], cdf: &mut [u32; 4]) {
        if self.shifts_done < self.max_shifts {
            self.buf[self.shifts_done] = sym;
            self.shifts_done += 1;
            input[sym as usize] += 1;
            if buf3[sym as usize] <= input[sym as usize] {
                recompute_cdf(input, buf3, cdf);
            }
        } else {
            let old = self.buf[self.idx] as usize;
            if input[old] > 1 {
                input[old] -= 1;
            }
            input[sym as usize] += 1;
            if input[sym as usize] >= buf3[sym as usize] {
                recompute_cdf(input, buf3, cdf);
            }
            self.buf[self.idx] = sym;
            self.idx += 1;
            if self.idx >= self.max_shifts {
                self.idx = 0;
            }
        }
    }
}

fn recompute_cdf(input: &[u32; 3], buf3: &mut [u32; 3], cdf: &mut [u32; 4]) {
    let mut sum = 0u32;
    cdf[0] = 0;
    for i in 0..3 {
        sum += input[i];
        cdf[i + 1] = sum;
        buf3[i] = input[i] + (input[i] >> 5);
    }
    let weight = 0x8000_0000u32 / sum;
    for i in 0..3 {
        cdf[i + 1] = cdf[i + 1].wrapping_mul(weight) >> 16;
    }
}

struct LossyRangeDecoder {
    low: u32,
    range: u32,
    code: u32,
    input: [u32; 3],
    buf3: [u32; 3],
    cdf: [u32; 4],
    ring: RingBuf,
}

impl LossyRangeDecoder {
    fn start(br: &mut BitReader<'_>, init_freqs: [u32; 3], max_shifts: usize) -> Self {
        let mut code = 0u32;
        for _ in 0..4 {
            code = (code << 8) | br.read_padded_byte_or_zero();
        }
        let mut dec = Self {
            low: 0,
            range: u32::MAX,
            code,
            input: init_freqs,
            buf3: [0; 3],
            cdf: [0; 4],
            ring: RingBuf::new(max_shifts),
        };
        recompute_cdf(&dec.input, &mut dec.buf3, &mut dec.cdf);
        dec
    }

    fn program(&mut self, init_freqs: [u32; 3], max_shifts: usize) {
        self.input = init_freqs;
        recompute_cdf(&self.input, &mut self.buf3, &mut self.cdf);
        self.ring = RingBuf::new(max_shifts);
    }

    fn decode_sym(&mut self, br: &mut BitReader<'_>) -> Result<u8, String> {
        let len = self.range >> 15;
        let rel = self.code.wrapping_sub(self.low);
        let mut sym = 2u8;
        for s in 0..3 {
            let hi = len.wrapping_mul(self.cdf[s + 1]);
            if rel < hi {
                sym = s as u8;
                break;
            }
        }
        let lower = len.wrapping_mul(self.cdf[sym as usize]);
        let next_range = len
            .wrapping_mul(self.cdf[sym as usize + 1])
            .wrapping_sub(lower);
        if next_range == 0 {
            return Err("range coder collapsed to zero range".into());
        }
        self.low = self.low.wrapping_add(lower);
        self.range = next_range;

        while self.range < 0x0100_0000 {
            let next_b = br.read_padded_byte_or_zero();
            self.code = (self.code << 8) | next_b;
            self.low <<= 8;
            self.range <<= 8;
        }
        self.ring
            .update(sym, &mut self.input, &mut self.buf3, &mut self.cdf);
        Ok(sym)
    }

    fn finish(&self, br: &mut BitReader<'_>) -> Result<usize, String> {
        // Matches arith::Encoder::clear (`valid_bits <= 2 * 0x0100_0000` -> 2 flush bytes)
        let flush_bytes = if self.range <= 0x0200_0000 { 2 } else { 1 };
        let rewind_bits = (4 - flush_bytes) * 8;
        if br.pos < rewind_bits {
            return Err("range decoder rewind underflow".into());
        }
        br.pos -= rewind_bits;
        Ok(flush_bytes)
    }
}

fn decode_step2_value(rd: &mut LossyRangeDecoder, br: &mut BitReader<'_>) -> Result<u32, String> {
    let mut chunks = Vec::new();
    let ones: u32;
    loop {
        let s = rd.decode_sym(br)?;
        if s == 2 {
            if chunks.len() >= 16 {
                return Err("pass2 value exceeds 16 escape chunks".into());
            }
            let b1 = rd.decode_sym(br)?;
            let b0 = rd.decode_sym(br)?;
            if b1 > 1 || b0 > 1 {
                return Err(format!("invalid pass2 escape chunk bits ({b1}, {b0})"));
            }
            chunks.push(u32::from((b1 << 1) | b0));
        } else if s == 0 {
            ones = 0;
            break;
        } else {
            let s2 = rd.decode_sym(br)?;
            if s2 == 0 {
                ones = 1;
                break;
            }
            let s3 = rd.decode_sym(br)?;
            if s3 == 0 {
                ones = 2;
                break;
            }
            if !chunks.is_empty() {
                return Err("pass2 value has 3 ones after 2-bit chunks".into());
            }
            ones = 3;
            break;
        }
    }
    let mut tmp = if chunks.is_empty() { ones } else { ones + 1 };
    for &c in chunks.iter().rev() {
        if tmp > (u32::MAX >> 2) {
            return Err("pass2 decoded magnitude overflows u32".into());
        }
        tmp = (tmp << 2) | c;
    }
    Ok(tmp)
}

#[derive(Clone, Debug)]
pub struct DecodedLossyChannel {
    pub offset_size: i32,
    pub first_idx: i32,
    pub valid: usize,
    pub symbol_flag: u8,
    pub init_bn: i32,
    pub arith_bits: usize,
    pub refine_bits: usize,
    /// Reconstructed MDCT spectrum in Q30 units (`0..pixel_num`).
    pub spectrum_q30: Vec<f64>,
    /// Unwrapped IMDCT time-domain folding vector `fft_iv[0..pixel_num]` (Q30).
    pub fft_iv: Vec<f64>,
}

/// Decodes one unscrambled lossy channel slice (`ch[0] & 0x80 == 0`).
pub fn decode_lossy_channel(
    ch: &[u8],
    p: &StreamParams,
    refine_mode: RefineMode,
) -> Result<DecodedLossyChannel, String> {
    let n = p.n();
    let ch_len = ch.len();
    let seg = segment_params(p.sr, p.interval, ch_len)?;
    let valid_num = (log_2(n as u32) - 1) as usize;
    let init_bn_bits = if ch_len < 160 { 0usize } else { 4usize };
    let header_data_size = 1 + 1 + 9 + 4 + valid_num + (seg.segment_num - 1) + init_bn_bits;
    let target_range = (ch_len as i32) * 8 - (header_data_size as i32);

    let mut br = BitReader::new(ch);
    let flag = br.read_bits(1)?;
    if flag != 0 {
        return Err("expected lossy bit0 == 0, got lossless channel".into());
    }
    let offset_size = br.read_bits(9)? as i32;
    let first_idx = br.read_bits(4)? as i32 + 8;
    let mut jump = vec![0u8; seg.segment_num - 1];
    for j in &mut jump {
        *j = br.read_bits(1)? as u8;
    }
    let valid_wire = br.read_bits(valid_num)? as usize;
    let valid = ((valid_wire + 1) << 1).min(n);
    if valid < 4 || valid > n {
        return Err(format!("invalid decoded bin count {valid} (n={n})"));
    }
    let symbol_flag = br.read_bits(1)? as u8;
    let init_bn_wire = br.read_bits(init_bn_bits)? as i32;
    let init_bn = init_bn_wire << 7;

    let arith_start_bit = br.pos;
    let mut rd = LossyRangeDecoder::start(&mut br, INIT_FQ_01, seg.arith_init_0 as usize);
    let mut pass1 = Vec::with_capacity(valid);
    for _ in 0..valid {
        pass1.push(rd.decode_sym(&mut br)?);
    }

    rd.program(INIT_FQ_02, seg.arith_init_1 as usize);
    let c_step = seg.coding_step_0.min(valid);
    let mut data2_idx = pass1.iter().rposition(|&s| s == 2).unwrap_or(0);
    if data2_idx < valid - c_step {
        data2_idx = valid;
    }

    let mut queue1 = vec![0u32; valid];
    for i in 0..valid {
        if i > data2_idx {
            let tmp = decode_step2_value(&mut rd, &mut br)?;
            if tmp > (u32::MAX >> 1) {
                return Err("pass2 decoded magnitude overflows u32 on parity combine".into());
            }
            queue1[i] = (tmp << 1) | u32::from(pass1[i]);
        } else if pass1[i] == 2 {
            let tmp = decode_step2_value(&mut rd, &mut br)?;
            queue1[i] = tmp
                .checked_add(2)
                .ok_or_else(|| "pass2 decoded magnitude overflows u32 on +2".to_string())?;
        } else {
            queue1[i] = u32::from(pass1[i]);
        }
    }
    rd.finish(&mut br)?;
    let arith_bits = br.pos - arith_start_bit;

    // Causal reserved_bits IIR + raw remainders + sign bits
    let mut coef = init_bn;
    let mut real_mag = vec![0u32; valid];
    let mut signs = vec![false; valid];
    let mut read_rem_and_sign_bits = 0i32;

    for i in 0..valid {
        if i > 0 {
            let bits_num_i = (log_2(real_mag[i - 1]) as i32) << 7;
            coef = if symbol_flag == 1 {
                (coef * 7 + bits_num_i) >> 3
            } else {
                (coef * 3 + bits_num_i * 5) >> 3
            };
        }
        let reserved = ((coef + 64) >> 7).max(0) as usize;
        if reserved > 24 {
            return Err(format!("desync: reserved_bits={reserved} at bin {i}"));
        }
        let rem = br.read_bits(reserved)?;
        let mag = (queue1[i] << reserved) | rem;
        real_mag[i] = mag;
        read_rem_and_sign_bits += reserved as i32;
        if mag != 0 {
            signs[i] = br.read_bits(1)? != 0;
            read_rem_and_sign_bits += 1;
        }
    }

    if read_rem_and_sign_bits < 24 {
        let pad = (24 - read_rem_and_sign_bits) as usize;
        let z = br.read_bits(pad)?;
        if z != 0 {
            return Err(format!(
                "non-zero minimum-24b padding ({pad} bits): {z:#x} (off={offset_size}, fidx={first_idx}, valid={valid}, sf={symbol_flag}, arith={arith_bits}, rem_sign={read_rem_and_sign_bits}, tgt={target_range})"
            ));
        }
        read_rem_and_sign_bits = 24;
    }

    let mut nbyte = (arith_bits as i32) + read_rem_and_sign_bits;
    if nbyte > target_range {
        return Err(format!(
            "bitstream budget overrun: nbyte={nbyte} > target_range={target_range}"
        ));
    }

    // DC-up 1-bit refinement pass (visits k = 0 .. valid-1, i.e., real_mag[valid-1 .. 0])
    let mut refine_bits = 0usize;
    let mut refined_mag = real_mag.iter().map(|&m| m as f64).collect::<Vec<f64>>();
    for k in 0..valid {
        if nbyte >= target_range {
            break;
        }
        let idx = valid - 1 - k;
        if real_mag[idx] != 0 {
            let r = br.read_bits(1)?;
            nbyte += 1;
            refine_bits += 1;
            match refine_mode {
                RefineMode::Standard => {
                    refined_mag[idx] += if r == 1 { -0.25 } else { 0.25 };
                }
                RefineMode::Ignore => {}
                RefineMode::Invert => {
                    refined_mag[idx] += if r == 1 { 0.25 } else { -0.25 };
                }
            }
        }
    }

    let tail_rem = br.total().saturating_sub(br.pos);
    let mut left = tail_rem;
    while left > 0 {
        let take = left.min(32);
        if br.read_bits(take)? != 0 {
            return Err(format!(
                "non-zero trailing padding ({tail_rem} bits after nbyte={nbyte})"
            ));
        }
        left -= take;
    }

    // Dequantize (real_mag[valid - 1 - k] -> spectrum bin k)
    let lut = LevelLut::new(ch_len, p.bps, p.sr, p.interval);
    let step_inv = 1.0f64 / f64::from(lut.level(offset_size));
    let mut spectrum_q30 = vec![0.0f64; n];
    for (k, slot) in spectrum_q30.iter_mut().enumerate().take(valid) {
        let idx = valid - 1 - k;
        let signed = if signs[idx] {
            -refined_mag[idx]
        } else {
            refined_mag[idx]
        };
        *slot = signed * step_inv;
    }

    // Inverse SNS envelope when first_idx != 23
    if first_idx != 23 {
        let s_num = seg.segment_num;
        let mut se = vec![0i32; s_num];
        let mut index = first_idx.clamp(0, 63);
        let mut est_control = 1i32;
        let mut estimate = 0i32;
        se[0] = 0;
        for i in 0..(s_num - 1) {
            if i != 0 {
                let tmp = jump[i] as i32 - jump[i - 1] as i32;
                if tmp == 0 {
                    est_control += 1;
                    index = (index + est_control).min(63);
                } else {
                    index = ((index * 3 + 2) >> 2).max(0);
                    est_control = 1;
                }
            }
            let sign_step = if jump[i] != 0 {
                -JUMP_TABLE[index as usize]
            } else {
                JUMP_TABLE[index as usize]
            };
            estimate += sign_step;
            se[i + 1] = estimate;
        }

        let sum_rest: i32 = se[1..s_num].iter().sum();
        se[0] = ((-sum_rest as i64 * seg.segment_num_inv as i64) >> 31) as i32;
        for i in 1..s_num {
            se[i] += se[0];
        }

        let mut data_sft = vec![0i32; s_num];
        moving_average(&se, &mut data_sft);

        let mut pow2_tbl = [0i32; 161];
        for (dst, &src) in pow2_tbl.iter_mut().zip(POWER_OF_TWO_OBF.iter()) {
            *dst = src.wrapping_sub(85_426_866) ^ 1_437_226_410;
        }

        for (s, &raw_sft) in data_sft.iter().enumerate().take(s_num) {
            let sft = -raw_sft.clamp(-2560, 1024);
            let power2 = if sft >= 0 {
                pow2_tbl[(sft >> 4) as usize] as f32 * 0.000_000_953_674_3_f32
            } else {
                pow2_tbl[((2560 + 15 + sft) >> 4) as usize] as f32 * 0.000_000_000_931_322_6_f32
            };
            let fixed_power2 = (power2 * (1i64 << 26) as f32) as i32;
            let enc_gain = f64::from(fixed_power2) / ((1u64 << 26) as f64);
            if enc_gain > 0.0 {
                let lo = seg.offsets[s].min(valid);
                let hi = seg.offsets[s + 1].min(valid);
                for bin in &mut spectrum_q30[lo..hi] {
                    *bin /= enc_gain;
                }
            }
        }
    }

    let fft_iv = inverse_mdct_folding(&spectrum_q30);
    Ok(DecodedLossyChannel {
        offset_size,
        first_idx,
        valid,
        symbol_flag,
        init_bn,
        arith_bits,
        refine_bits,
        spectrum_q30,
        fft_iv,
    })
}

/// Exact inverse of the pre-twiddle + fixed-point 1/N FFT + post-twiddle in
/// `lhdc_enc_freq_process.rs`, recovering `fft_iv[0..num1]` from `spectrum_q30[0..num1]`.
pub fn inverse_mdct_folding(spectrum_q30: &[f64]) -> Vec<f64> {
    let num1 = spectrum_q30.len();
    let num2 = num1 / 2;
    let mut fft_iv = vec![0.0f64; num1];

    // X[k] = spectrum[2*k] - j * spectrum[num1 - 1 - 2*k]
    // z[m] = sum_{k=0}^{num2-1} X[k] * exp(+j * (PI / num1) * (2*k + 0.5) * (2*m + 0.5))
    let inv_num1 = PI / num1 as f64;
    for m in 0..num2 {
        let m_term = 2.0 * m as f64 + 0.5;
        let mut re_acc = 0.0f64;
        let mut im_acc = 0.0f64;
        for k in 0..num2 {
            let xr = spectrum_q30[2 * k];
            let xi = -spectrum_q30[num1 - 1 - 2 * k];
            if xr == 0.0 && xi == 0.0 {
                continue;
            }
            let angle = inv_num1 * (2.0 * k as f64 + 0.5) * m_term;
            let (s, c) = angle.sin_cos();
            re_acc += xr * c - xi * s;
            im_acc += xr * s + xi * c;
        }
        fft_iv[2 * m] = re_acc;
        fft_iv[num1 - 1 - 2 * m] = im_acc;
    }
    fft_iv
}

fn vorbis_window(repeating: usize) -> Vec<f64> {
    (0..repeating)
        .map(|i| {
            let sin_tmp = (0.5 * PI * (i as f64 + 0.5) / repeating as f64).sin();
            f64::from((0.5 * PI * sin_tmp * sin_tmp).sin() as f32)
        })
        .collect()
}

/// Stateful stereo LHDC v5 lossy stream decoder with TDAC overlap-add.
pub struct LossyStreamDecoder {
    params: StreamParams,
    win: Vec<f64>,
    prev_u0: [Vec<f64>; 2],
    has_prev: [bool; 2],
    pub refine_mode: RefineMode,
    pub total_refine_bits: usize,
    pub lossy_channels_decoded: usize,
}

impl LossyStreamDecoder {
    pub fn new(params: StreamParams, refine_mode: RefineMode) -> Self {
        let m = params.m();
        let num3 = m / 2;
        Self {
            params,
            win: vorbis_window(m),
            prev_u0: [vec![0.0; num3], vec![0.0; num3]],
            has_prev: [false; 2],
            refine_mode,
            total_refine_bits: 0,
            lossy_channels_decoded: 0,
        }
    }

    /// Decodes one stereo frame as unrounded floating-point PCM sample values.
    ///
    /// On `frame_idx == 0`, yields the first `N - M` samples of frame 0; on
    /// subsequent frames, yields `M` overlap-completed samples of frame `t-1`
    /// followed by `N - M` unwindowed samples of frame `t` (`N` samples total).
    pub fn decode_frame_f64(&mut self, frame: &[u8]) -> Result<[Vec<f64>; 2], String> {
        let (hdr, ch_len, _) = parse_header(frame, &self.params)?;
        if hdr + 2 * ch_len != frame.len() {
            return Err(format!(
                "frame len {} != hdr {} + 2*{}",
                frame.len(),
                hdr,
                ch_len
            ));
        }

        let n = self.params.n();
        let m = self.params.m();
        let num2 = n / 2;
        let num3 = m / 2;
        let num4 = (2 * n - n - m) / 2;
        let shift_scale = (1u64 << (31 - self.params.bps)) as f64;

        let mut out = [Vec::new(), Vec::new()];
        for c in 0..2 {
            let raw = unscramble(&frame[hdr + c * ch_len..hdr + (c + 1) * ch_len]);
            let dec = decode_lossy_channel(&raw, &self.params, self.refine_mode)
                .map_err(|e| format!("ch{c}: {e}"))?;
            self.total_refine_bits += dec.refine_bits;
            self.lossy_channels_decoded += 1;

            let fft_iv = &dec.fft_iv;
            let mut ch_pcm = Vec::with_capacity(n);

            if self.has_prev[c] {
                let mut tail = vec![0.0f64; m];
                let u1 = &fft_iv[num2 + num4..num2 + num4 + num3];
                let u0 = &self.prev_u0[c];
                for k in 0..num3 {
                    let wk = self.win[k];
                    let wo = self.win[m - 1 - k];
                    let denom = wk * wk + wo * wo;
                    let a_k = (u1[k] * wk - u0[num3 - 1 - k] * wo) / denom;
                    let a_opp = (-u1[k] * wo - u0[num3 - 1 - k] * wk) / denom;
                    tail[k] = a_k;
                    tail[m - 1 - k] = a_opp;
                }
                for &q30 in &tail {
                    ch_pcm.push(q30 / shift_scale);
                }
            }

            // First N - M = 2 * num4 samples of current frame (unwindowed regions)
            let mut head = vec![0.0f64; n - m];
            for i in 0..num4 {
                head[num4 - 1 - i] = -fft_iv[num2 + i];
                head[n - m - 1 - i] = -fft_iv[num3 + i];
            }
            for &q30 in &head {
                ch_pcm.push(q30 / shift_scale);
            }

            self.prev_u0[c].copy_from_slice(&fft_iv[..num3]);
            self.has_prev[c] = true;
            out[c] = ch_pcm;
        }
        Ok(out)
    }

    /// Decodes one stereo frame, rounding and clamping to `i32` PCM range.
    pub fn decode_frame(&mut self, frame: &[u8]) -> Result<[Vec<i32>; 2], String> {
        let [f0, f1] = self.decode_frame_f64(frame)?;
        let (lo, hi) = if self.params.bps == 16 {
            (-32768.0f64, 32767.0f64)
        } else {
            (-8_388_608.0f64, 8_388_607.0f64)
        };
        let quant = |v: Vec<f64>| -> Vec<i32> {
            v.into_iter()
                .map(|x| x.round().clamp(lo, hi) as i32)
                .collect()
        };
        Ok([quant(f0), quant(f1)])
    }

    pub fn decode_frames_f64(&mut self, frames: &[&[u8]]) -> Result<[Vec<f64>; 2], String> {
        let mut ch0 = Vec::new();
        let mut ch1 = Vec::new();
        for f in frames {
            let [d0, d1] = self.decode_frame_f64(f)?;
            ch0.extend_from_slice(&d0);
            ch1.extend_from_slice(&d1);
        }
        Ok([ch0, ch1])
    }

    pub fn decode_frames(&mut self, frames: &[&[u8]]) -> Result<[Vec<i32>; 2], String> {
        let mut ch0 = Vec::new();
        let mut ch1 = Vec::new();
        for f in frames {
            let [d0, d1] = self.decode_frame(f)?;
            ch0.extend_from_slice(&d0);
            ch1.extend_from_slice(&d1);
        }
        Ok([ch0, ch1])
    }
}
