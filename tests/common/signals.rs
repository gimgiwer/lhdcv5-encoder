//! Deterministic test signals (interleaved L/R `i32`).
#![allow(dead_code)]

pub struct XorShift(pub u64);

impl XorShift {
    pub fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
}

pub fn limits(bits: u32) -> (i32, i32) {
    (-(1 << (bits - 1)), (1 << (bits - 1)) - 1)
}

/// Builds `frames * n` stereo sample pairs from `f(frame_sample_index, ch)`.
pub fn gen(frames: usize, n: usize, mut f: impl FnMut(usize, usize) -> i32) -> Vec<i32> {
    let mut v = Vec::with_capacity(frames * n * 2);
    for i in 0..frames * n {
        v.push(f(i, 0));
        v.push(f(i, 1));
    }
    v
}

pub fn silence(frames: usize, n: usize) -> Vec<i32> {
    gen(frames, n, |_, _| 0)
}

pub fn dc(frames: usize, n: usize, l: i32, r: i32) -> Vec<i32> {
    gen(frames, n, |_, c| if c == 0 { l } else { r })
}

/// Same sine on both channels.
pub fn sine_mono(frames: usize, n: usize, bits: u32, hz: f64, amp_frac: f64) -> Vec<i32> {
    let amp = amp_frac * ((1u64 << (bits - 1)) - 1) as f64;
    gen(frames, n, |i, _| {
        (amp * (2.0 * std::f64::consts::PI * hz * i as f64 / 48000.0).sin()).round() as i32
    })
}

/// Different frequency per channel.
pub fn sine_stereo(
    frames: usize,
    n: usize,
    bits: u32,
    hz_l: f64,
    hz_r: f64,
    amp_frac: f64,
) -> Vec<i32> {
    let amp = amp_frac * ((1u64 << (bits - 1)) - 1) as f64;
    gen(frames, n, |i, c| {
        let hz = if c == 0 { hz_l } else { hz_r };
        (amp * (2.0 * std::f64::consts::PI * hz * i as f64 / 48000.0).sin()).round() as i32
    })
}

/// Uniform white noise over the full range of `bits`.
pub fn white_noise(frames: usize, n: usize, bits: u32, seed: u64) -> Vec<i32> {
    let mut rng = XorShift(seed);
    let (lo, hi) = limits(bits);
    let span = (hi as i64 - lo as i64 + 1) as u64;
    gen(frames, n, |_, _| {
        (lo as i64 + (rng.next() % span) as i64) as i32
    })
}

/// One full-scale impulse per channel at `pos` (L positive, R negative).
pub fn impulse(frames: usize, n: usize, bits: u32, pos: usize) -> Vec<i32> {
    let (lo, hi) = limits(bits);
    gen(frames, n, |i, c| {
        if i == pos {
            if c == 0 {
                hi
            } else {
                lo
            }
        } else {
            0
        }
    })
}

/// Channel `ch` samples of frame `f` out of interleaved `pcm`.
pub fn frame_ch(pcm: &[i32], n: usize, f: usize, ch: usize) -> Vec<i32> {
    (0..n).map(|i| pcm[(f * n + i) * 2 + ch]).collect()
}

/// Converts interleaved L/R `pcm` into planar `[ch0[0..n], ch1[0..n]]` for frame `f`.
pub fn frame_planar(pcm: &[i32], n: usize, f: usize) -> Vec<i32> {
    let mut out = Vec::with_capacity(n * 2);
    for i in 0..n {
        out.push(pcm[(f * n + i) * 2]);
    }
    for i in 0..n {
        out.push(pcm[(f * n + i) * 2 + 1]);
    }
    out
}

fn scale_amp(bits: u32, frac: f64) -> f64 {
    frac * ((1u64 << (bits - 1)) - 1) as f64
}

fn clamp_pcm(v: f64, bits: u32) -> i32 {
    let (lo, hi) = limits(bits);
    (v.round() as i64).clamp(lo as i64, hi as i64) as i32
}

/// 1 kHz stereo sine at 0.5 full-scale (-6 dBFS).
pub fn signal_sine_1k(frames: usize, n: usize, sr: u32, bits: u32) -> Vec<i32> {
    let amp = scale_amp(bits, 0.5);
    let sr_f = sr as f64;
    gen(frames, n, |i, c| {
        let phase = if c == 0 { 0.0 } else { 0.35 };
        clamp_pcm(
            amp * (2.0 * std::f64::consts::PI * 1000.0 * i as f64 / sr_f + phase).sin(),
            bits,
        )
    })
}

/// Harmonic stack (440 Hz fundamental + 2..6 harmonics with 1/k rolloff).
pub fn signal_multitone_harmonic(frames: usize, n: usize, sr: u32, bits: u32) -> Vec<i32> {
    let amp = scale_amp(bits, 0.35);
    let sr_f = sr as f64;
    gen(frames, n, |i, c| {
        let t = i as f64 / sr_f;
        let f0 = if c == 0 { 440.0 } else { 554.37 };
        let mut s = 0.0;
        for h in 1..=6 {
            s += (1.0 / h as f64)
                * (2.0 * std::f64::consts::PI * f0 * h as f64 * t + 0.1 * h as f64).sin();
        }
        clamp_pcm(amp * (s / 2.2), bits)
    })
}

/// Deterministic pink noise (-18 dBFS) plus a 2.5 kHz tone (-12 dBFS).
pub fn signal_pink_plus_tone(frames: usize, n: usize, sr: u32, bits: u32) -> Vec<i32> {
    let mut rng = XorShift(0x5049_4E4B_0000_0001);
    let full = ((1u64 << (bits - 1)) - 1) as f64;
    let sr_f = sr as f64;
    let mut b0 = [0.0f64; 2];
    let mut b1 = [0.0f64; 2];
    let mut b2 = [0.0f64; 2];
    let mut out = Vec::with_capacity(frames * n * 2);
    for i in 0..frames * n {
        let t = i as f64 / sr_f;
        for c in 0..2 {
            let u = ((rng.next() >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0;
            b0[c] = 0.997_65 * b0[c] + u * 0.099_046_0;
            b1[c] = 0.963_00 * b1[c] + u * 0.296_516_4;
            b2[c] = 0.570_00 * b2[c] + u * 1.052_691_3;
            let pink = (b0[c] + b1[c] + b2[c] + u * 0.1848) * 0.18;
            let tone = 0.25 * (2.0 * std::f64::consts::PI * 2500.0 * t + 0.5 * c as f64).sin();
            out.push(clamp_pcm(full * (0.125 * pink + tone), bits));
        }
    }
    out
}

/// Sharp percussive transients every 25 ms separated by quiet decays.
pub fn signal_transient_drums(frames: usize, n: usize, sr: u32, bits: u32) -> Vec<i32> {
    let mut rng = XorShift(0x4452_554D_0000_0002);
    let full = ((1u64 << (bits - 1)) - 1) as f64;
    let period = (sr as usize) / 40; // 25 ms
    let sr_f = sr as f64;
    let mut out = Vec::with_capacity(frames * n * 2);
    for i in 0..frames * n {
        let pos = i % period;
        let t = pos as f64 / sr_f;
        let kick_env = (-t * 160.0).exp();
        let hat_env = (-t * 450.0).exp();
        let kick_f = 55.0 + 180.0 * (-t * 220.0).exp();
        let kick = kick_env * (2.0 * std::f64::consts::PI * kick_f * t).sin();
        for c in 0..2 {
            let u = ((rng.next() >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0;
            let v = 0.6 * kick + 0.35 * hat_env * u + if c == 1 { 0.02 * kick } else { 0.0 };
            out.push(clamp_pcm(full * v, bits));
        }
    }
    out
}

/// Broadband music proxy: bass + FM midrange + chord + high shimmer.
pub fn signal_broadband_music_synth(frames: usize, n: usize, sr: u32, bits: u32) -> Vec<i32> {
    let mut rng = XorShift(0x4D55_5349_4300_0003);
    let full = ((1u64 << (bits - 1)) - 1) as f64;
    let sr_f = sr as f64;
    let mut out = Vec::with_capacity(frames * n * 2);
    for i in 0..frames * n {
        let t = i as f64 / sr_f;
        let bass = 0.25 * (2.0 * std::f64::consts::PI * 98.0 * t).sin();
        let mod_sig = 2.0 * (2.0 * std::f64::consts::PI * 220.0 * t).sin();
        let lead = 0.22 * (2.0 * std::f64::consts::PI * 660.0 * t + mod_sig).sin();
        let chord = 0.12 * (2.0 * std::f64::consts::PI * 1318.5 * t).sin()
            + 0.09 * (2.0 * std::f64::consts::PI * 3520.0 * t).sin()
            + 0.06 * (2.0 * std::f64::consts::PI * 7902.0 * t).sin()
            + 0.04 * (2.0 * std::f64::consts::PI * 14500.0 * t).sin();
        for c in 0..2 {
            let u = ((rng.next() >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0;
            let stereo = if c == 0 { lead } else { -0.8 * lead };
            let val = bass + stereo + chord + 0.025 * u;
            out.push(clamp_pcm(full * val, bits));
        }
    }
    out
}

/// Low-level -48 dBFS detailed harmonic signal for 24-bit dynamic range check.
pub fn signal_quiet_24bit_detail(frames: usize, n: usize, sr: u32, bits: u32) -> Vec<i32> {
    let amp = scale_amp(bits, 1.0 / 256.0); // ~ -48 dBFS
    let sr_f = sr as f64;
    gen(frames, n, |i, c| {
        let t = i as f64 / sr_f;
        let f1 = if c == 0 { 880.0 } else { 1320.0 };
        let v = 0.7 * (2.0 * std::f64::consts::PI * f1 * t).sin()
            + 0.3 * (2.0 * std::f64::consts::PI * 4186.0 * t).sin();
        clamp_pcm(amp * v, bits)
    })
}
