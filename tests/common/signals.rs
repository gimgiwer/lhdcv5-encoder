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
