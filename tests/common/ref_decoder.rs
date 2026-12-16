//! Independent LHDC v5 lossless / LLESS_RAW frame decoder.
//!
//! Written from `docs/LOSSLESS_SPEC.md` only. It shares no code with the
//! encoder in `src/` and is strict: any bit the spec leaves unspecified
//! (non-zero tail padding, stream underrun, wrong lengths) is an error.
#![allow(dead_code)]

pub const XOR_MASK: [u8; 8] = [0xff, 0xe7, 0x7a, 0xb3, 0xda, 0xe5, 0xcd, 0x73];
pub const PERM: [[usize; 8]; 2] = [[4, 0, 1, 5, 7, 3, 2, 6], [6, 3, 7, 0, 2, 1, 4, 5]];
pub const PART1_FREQS: [u32; 5] = [11, 9, 5, 2, 1];
pub const PART2_FREQS: [u32; 4] = [40, 12, 4, 1];
pub const WARMUP_BITS_16: [u32; 8] = [3, 6, 7, 8, 9, 10, 10, 10];
pub const WARMUP_BITS_24: [u32; 8] = [11, 14, 15, 16, 17, 18, 18, 18];

/// Stream configuration the decoder needs (negotiated out of band).
#[derive(Clone, Copy, Debug)]
pub struct StreamParams {
    pub sr: u32,
    pub bps: u32,
    /// Frame duration in 0.1 ms units (50 = 5 ms).
    pub interval: u32,
    /// `lossless_raw` enabled: length-based LLESS_RAW discrimination + v2 header.
    pub raw_mode: bool,
    /// Lossless negotiated (selects v2 header at 96 kHz).
    pub lossless_enable: bool,
}

impl StreamParams {
    pub fn new(sr: u32, bps: u32, raw_mode: bool) -> Self {
        Self {
            sr,
            bps,
            interval: 50,
            raw_mode,
            lossless_enable: true,
        }
    }

    fn sr_nom(&self) -> u32 {
        if self.sr == 44100 {
            48000
        } else {
            self.sr
        }
    }

    /// Samples per channel per frame.
    pub fn n(&self) -> usize {
        (self.sr_nom() * self.interval / 10000) as usize
    }

    /// Overlap length M for lpc_mode == 1.
    pub fn m(&self) -> usize {
        let tenth_ms = match self.interval {
            25 => 10,
            50 => 20,
            75 | 100 => 25,
            _ => 0,
        };
        (self.sr_nom() * tenth_ms / 10000) as usize
    }

    pub fn raw_ch_bytes(&self) -> usize {
        ((self.bps as usize + 7) >> 3) * self.n()
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ChannelKind {
    Raw,
    Lossy,
    Lossless {
        lpc_mode: u8,
        order: usize,
        lpc_shift: u8,
        k_rice: u32,
    },
}

impl ChannelKind {
    pub fn is_lossless(&self) -> bool {
        matches!(self, ChannelKind::Lossless { .. })
    }
}

#[derive(Clone, Debug)]
pub struct DecodedChannel {
    pub kind: ChannelKind,
    /// `N` output samples; `None` for lossy channels.
    pub pcm: Option<Vec<i32>>,
    /// Full reconstructed block (`M + N` when lpc_mode == 1, else `N`), used
    /// to check the crossfade prefix.
    pub block: Option<Vec<i32>>,
}

#[derive(Clone, Debug)]
pub struct DecodedFrame {
    pub header_len: usize,
    pub ch_len: usize,
    pub version: u8,
    pub channels: Vec<DecodedChannel>,
}

impl DecodedFrame {
    pub fn all_lossless(&self) -> bool {
        self.channels.iter().all(|c| c.kind.is_lossless())
    }
    pub fn all_raw(&self) -> bool {
        self.channels.iter().all(|c| c.kind == ChannelKind::Raw)
    }
    pub fn all_lossy(&self) -> bool {
        self.channels.iter().all(|c| c.kind == ChannelKind::Lossy)
    }
}

/// Parses the outer header; returns `(header_len, ch_len, version)`.
pub fn parse_header(frame: &[u8], p: &StreamParams) -> Result<(usize, usize, u8), String> {
    if frame.len() < 2 {
        return Err("frame shorter than 2-byte header".into());
    }
    let h = u16::from_le_bytes([frame[0], frame[1]]);
    let version = ((h >> 10) & 3) as u8;
    if p.raw_mode || (p.lossless_enable && p.sr == 96000) {
        let ch_len = ((h & 0x3ff) | (((h >> 12) & 7) << 10)) as usize;
        Ok((2, ch_len, version))
    } else {
        let ext = if (h >> 14) & 1 == 1 { 2 } else { 0 } + if (h >> 15) & 1 == 1 { 8 } else { 0 };
        Ok((2 + ext, (h & 0x3ff) as usize, version))
    }
}

/// Inverse of `encoded_data_encrypt`.
pub fn unscramble(ch: &[u8]) -> Vec<u8> {
    let mut out = ch.to_vec();
    if ch.len() < 9 {
        return out;
    }
    let perm = &PERM[(ch[8] & 1) as usize];
    let mut tmp = [0u8; 8];
    for j in 0..8 {
        tmp[perm[j]] = ch[j];
    }
    for i in 0..8 {
        out[i] = tmp[i] ^ XOR_MASK[i];
    }
    out
}

/// Forward scramble (needed by tests that hand-build frames).
pub fn scramble(ch: &mut [u8]) {
    if ch.len() < 9 {
        return;
    }
    let perm = &PERM[(ch[8] & 1) as usize];
    let mut tmp = [0u8; 8];
    for i in 0..8 {
        tmp[i] = ch[i] ^ XOR_MASK[i];
    }
    for j in 0..8 {
        ch[j] = tmp[perm[j]];
    }
}

struct Bits<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Bits<'a> {
    fn total(&self) -> usize {
        self.data.len() * 8
    }

    fn get(&mut self, n: u32) -> Result<u64, String> {
        if self.pos + n as usize > self.total() {
            return Err(format!(
                "bitstream underrun: pos {} + {} > {}",
                self.pos,
                n,
                self.total()
            ));
        }
        let mut v = 0u64;
        for _ in 0..n {
            let bit = (self.data[self.pos >> 3] >> (7 - (self.pos & 7))) & 1;
            v = (v << 1) | bit as u64;
            self.pos += 1;
        }
        Ok(v)
    }

    fn get_signed(&mut self, n: u32) -> Result<i32, String> {
        let v = self.get(n)? as i64;
        Ok(if v >> (n - 1) & 1 == 1 {
            (v - (1i64 << n)) as i32
        } else {
            v as i32
        })
    }
}

struct Model {
    freq: Vec<u32>,
    max_freq: Vec<u32>,
    cdf: Vec<u32>,
}

impl Model {
    fn new(init: &[u32]) -> Self {
        let mut m = Model {
            freq: init.to_vec(),
            max_freq: vec![],
            cdf: vec![],
        };
        m.rescale();
        m
    }

    fn rescale(&mut self) {
        self.max_freq = self.freq.iter().map(|&f| f + (f >> 5)).collect();
        let total: u32 = self.freq.iter().sum();
        let inv = 0x8000_0000u32 / total;
        self.cdf.clear();
        self.cdf.push(0);
        let mut acc = 0u32;
        for &f in &self.freq {
            acc += f;
            self.cdf.push(inv.wrapping_mul(acc) >> 16);
        }
    }
}

struct RangeDecoder {
    low: u32,
    range: u32,
    code: u32,
    model: Model,
}

impl RangeDecoder {
    fn start(b: &mut Bits, init: &[u32]) -> Result<Self, String> {
        Ok(Self {
            low: 0,
            range: 0xffff_ffff,
            code: b.get(32)? as u32,
            model: Model::new(init),
        })
    }

    fn switch_model(&mut self, init: &[u32]) {
        self.model = Model::new(init);
    }

    fn symbol(&mut self, b: &mut Bits) -> Result<usize, String> {
        let r_hi = self.range >> 15;
        let rel = self.code.wrapping_sub(self.low);
        let n = self.model.freq.len();
        let mut sym = n - 1;
        for s in 0..n {
            if rel < r_hi.wrapping_mul(self.model.cdf[s + 1]) {
                sym = s;
                break;
            }
        }
        let off = r_hi.wrapping_mul(self.model.cdf[sym]);
        self.range = r_hi.wrapping_mul(self.model.cdf[sym + 1]).wrapping_sub(off);
        self.low = self.low.wrapping_add(off);
        while self.range >> 24 == 0 {
            self.code = (self.code << 8) | b.get(8)? as u32;
            self.low <<= 8;
            self.range <<= 8;
        }
        self.model.freq[sym] += 1;
        if self.model.freq[sym] >= self.model.max_freq[sym] {
            self.model.rescale();
        }
        Ok(sym)
    }

    /// Un-reads the look-ahead bytes the encoder never emitted.
    fn finish(&self, b: &mut Bits) {
        let flush = if self.range < 0x0200_0000 { 2 } else { 1 };
        b.pos -= (4 - flush) * 8;
    }
}

/// Decodes one compressed lossless channel (`ch` already unscrambled).
/// Returns `Ok(None)` when the lossless flag (bit 0) is clear.
pub fn decode_lossless_channel(
    ch: &[u8],
    p: &StreamParams,
) -> Result<Option<DecodedChannel>, String> {
    let mut b = Bits { data: ch, pos: 0 };
    if b.get(1)? == 0 {
        return Ok(None);
    }
    let lpc_mode = b.get(1)? as u8;
    let order = b.get(2)? as usize + 5;
    let (n, m) = (p.n(), p.m());
    let len = if lpc_mode == 1 { n + m } else { n };
    if len <= order {
        return Err(format!("block length {len} <= order {order}"));
    }
    let num_res = len - order;

    let mut rc = RangeDecoder::start(&mut b, &PART1_FREQS)?;
    let mut quot = vec![0u32; num_res];
    let mut pending = vec![0u32; num_res];
    for j in 0..num_res {
        let mut esc = 0u32;
        loop {
            let s = rc.symbol(&mut b)?;
            if s == 4 {
                esc += 1;
                if esc > 16 {
                    return Err(format!("residual {j}: more than 16 escape symbols"));
                }
            } else {
                quot[j] = s as u32;
                pending[j] = esc;
                break;
            }
        }
    }
    rc.switch_model(&PART2_FREQS);
    while pending.iter().any(|&r| r > 0) {
        for j in 0..num_res {
            if pending[j] > 0 {
                let s = rc.symbol(&mut b)?;
                quot[j] = (quot[j] << 2) | s as u32;
                pending[j] -= 1;
            }
        }
    }
    rc.finish(&mut b);

    let lpc_shift = b.get(8)? as u8;
    if lpc_shift > 31 {
        return Err(format!("lpc_shift {lpc_shift} out of range"));
    }
    let mut q_lpc = Vec::with_capacity(order);
    for _ in 0..order {
        q_lpc.push(b.get_signed(9)?);
    }
    let k_rice = b.get(if p.bps == 24 { 5 } else { 4 })? as u32;
    let mut lsb = vec![0u32; num_res];
    if k_rice > 0 {
        for v in lsb.iter_mut() {
            *v = b.get(k_rice)? as u32;
        }
    }
    let mut x = Vec::with_capacity(len);
    for i in 0..order {
        let w = match (lpc_mode, p.bps) {
            (0, bps) => bps,
            (_, 24) => WARMUP_BITS_24[i],
            _ => WARMUP_BITS_16[i],
        };
        x.push(b.get_signed(w)?);
    }
    let rem = (b.total() - b.pos) as u32;
    let mut left = rem;
    while left > 0 {
        let take = left.min(32);
        if b.get(take)? != 0 {
            return Err(format!("non-zero tail padding ({rem} bits after payload)"));
        }
        left -= take;
    }

    for j in 0..num_res {
        let zz = (quot[j] << k_rice) | lsb[j];
        let res = ((zz >> 1) as i32) ^ -((zz & 1) as i32);
        let mut acc = 0i32;
        for i in 0..order {
            acc = acc.wrapping_add(q_lpc[i].wrapping_mul(x[j + i]));
        }
        x.push((acc >> lpc_shift).wrapping_add(res));
    }
    let pcm = if lpc_mode == 1 {
        x[m..].to_vec()
    } else {
        x.clone()
    };
    Ok(Some(DecodedChannel {
        kind: ChannelKind::Lossless {
            lpc_mode,
            order,
            lpc_shift,
            k_rice,
        },
        pcm: Some(pcm),
        block: Some(x),
    }))
}

pub fn decode_raw_channel(ch: &[u8], p: &StreamParams) -> Result<Vec<i32>, String> {
    if ch.len() != p.raw_ch_bytes() {
        return Err(format!(
            "raw channel length {} != {}",
            ch.len(),
            p.raw_ch_bytes()
        ));
    }
    let w = (p.bps as usize + 7) >> 3;
    Ok(ch
        .chunks_exact(w)
        .map(|c| {
            let mut v = 0u32;
            for (i, &byte) in c.iter().enumerate() {
                v |= (byte as u32) << (8 * i);
            }
            ((v << (32 - 8 * w as u32)) as i32) >> (32 - 8 * w as u32)
        })
        .collect())
}

/// Decodes a complete stereo frame `[hdr][ch0][ch1]`.
pub fn decode_frame(frame: &[u8], p: &StreamParams) -> Result<DecodedFrame, String> {
    let (hdr, ch_len, version) = parse_header(frame, p)?;
    if hdr + 2 * ch_len != frame.len() {
        return Err(format!(
            "frame length {} != {} + 2*{}",
            frame.len(),
            hdr,
            ch_len
        ));
    }
    let mut channels = Vec::new();
    for c in 0..2 {
        let raw = unscramble(&frame[hdr + c * ch_len..hdr + (c + 1) * ch_len]);
        if p.raw_mode && ch_len == p.raw_ch_bytes() {
            channels.push(DecodedChannel {
                kind: ChannelKind::Raw,
                pcm: Some(decode_raw_channel(&raw, p).map_err(|e| format!("ch{c}: {e}"))?),
                block: None,
            });
            continue;
        }
        if raw.is_empty() {
            return Err(format!("ch{c}: empty channel"));
        }
        match decode_lossless_channel(&raw, p).map_err(|e| format!("ch{c}: {e}"))? {
            Some(d) => channels.push(d),
            None => channels.push(DecodedChannel {
                kind: ChannelKind::Lossy,
                pcm: None,
                block: None,
            }),
        }
    }
    Ok(DecodedFrame {
        header_len: hdr,
        ch_len,
        version,
        channels,
    })
}

/// Decodes a packet containing `expected_frames` consecutive stereo frames.
pub fn decode_packet(
    packet: &[u8],
    expected_frames: usize,
    p: &StreamParams,
) -> Result<Vec<DecodedFrame>, String> {
    let mut frames = Vec::with_capacity(expected_frames);
    let mut off = 0usize;
    for idx in 0..expected_frames {
        if off >= packet.len() {
            return Err(format!(
                "packet truncated before frame {idx}/{expected_frames}"
            ));
        }
        let (hdr, ch_len, _) = parse_header(&packet[off..], p)?;
        let fsz = hdr + 2 * ch_len;
        if off + fsz > packet.len() {
            return Err(format!(
                "frame {idx} overruns packet: off={off} + fsz={fsz} > {}",
                packet.len()
            ));
        }
        frames.push(decode_frame(&packet[off..off + fsz], p)?);
        off += fsz;
    }
    if off != packet.len() {
        return Err(format!(
            "trailing bytes in packet: {} != {}",
            off,
            packet.len()
        ));
    }
    Ok(frames)
}

/// Expected crossfade prefix for lpc_mode == 1 (spec 5.1), from the last `M`
/// source samples of the previous (lossy-coded) frame.
pub fn expected_prefix(hist: &[i32]) -> Vec<i32> {
    let m = hist.len();
    let s: Vec<f64> = (0..m)
        .map(|i| {
            let t = std::f64::consts::FRAC_PI_2 * (i as f64 + 0.5) / m as f64;
            let inner = t.sin();
            // The product's f64 association matters at a half-sample boundary.
            (std::f64::consts::FRAC_PI_2 * inner * inner).sin()
        })
        .collect();
    (0..m)
        .map(|i| {
            let wa = s[i] * s[i];
            let wb = s[i] * s[m - 1 - i];
            (wa * hist[i] as f64 - wb * hist[m - 1 - i] as f64).round() as i32
        })
        .collect()
}
