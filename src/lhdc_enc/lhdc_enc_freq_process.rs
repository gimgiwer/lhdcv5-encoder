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

use crate::kiss_fft::*;
use zerocopy::{FromBytes, IntoBytes};

use std::f64::consts::PI;

// TODO(b/454096420) dedup
fn copybox<T: Copy>(v: T, count: usize) -> Box<[T]> {
    std::iter::repeat_n(v, count).collect()
}

pub struct FrequencyBuffers {
    pub freq_data: Box<[i32]>,
    pub fft_iv: Box<[i32]>,
    pub fft_coef_in: Box<[Complex]>,
    pub fft_coef_out: Box<[Complex]>,
}

impl FrequencyBuffers {
    pub fn new(max_frame_size: usize, max_frequency_repeating: usize) -> Self {
        Self {
            freq_data: copybox(0, max_frame_size + max_frequency_repeating),
            fft_iv: copybox(0, max_frame_size),
            fft_coef_in: copybox(Default::default(), max_frame_size / 2),
            fft_coef_out: copybox(Default::default(), max_frame_size / 2),
        }
    }
    pub fn reset(&mut self) {
        self.freq_data.fill(0);
        self.fft_iv.fill(0);
        self.fft_coef_in.fill(Default::default());
        self.fft_coef_out.fill(Default::default());
    }
}

pub struct RepeatingChannels {
    offset: usize,
    repeat_size_top: Box<[i32]>,
}

impl RepeatingChannels {
    pub fn new(max_frequency_repeating: usize, ch: usize) -> Self {
        Self {
            offset: 0,
            repeat_size_top: copybox(0, max_frequency_repeating * ch),
        }
    }
    pub fn reset(&mut self) {
        self.offset = 0;
        self.repeat_size_top.fill(0);
    }
    pub fn repeat_size_top(&mut self) -> &mut [i32] {
        &mut self.repeat_size_top[self.offset..]
    }
    pub fn set_offset(&mut self, offset: usize) {
        self.offset = offset
    }
}

pub struct Top {
    pub size: i32,
    pub repeating: i32,
    pub offset_num: i32,
    pub num1: i32,
    pub num2: i32,
    pub num3: i32,
    pub num4: i32,
    pub kiss_fft_cfg: State,
    pub freqency_win: Box<[i32]>,
    pub pre_twid: Box<[Complex]>,
    pub pos_twid: Box<[Complex]>,
    pub frequency_process_ch_num: RepeatingChannels,
    pub frequency_buffers: FrequencyBuffers,
    pub pos_twid_scalar_shift: i32,
}

impl Top {
    pub fn reset(&mut self, frequency_size: i32, repeating: i32, sft_num: i32) {
        self.repeating = repeating;
        self.size = frequency_size;
        self.num1 = frequency_size / 2;
        self.num2 = self.num1 / 2;
        self.num3 = repeating / 2;
        self.num4 = (frequency_size - self.num1 - repeating) / 2;
        self.offset_num = sft_num;
        self.frequency_process_ch_num.reset();
        self.frequency_buffers.reset();

        self.prepare_twiddles()
    }

    pub(crate) fn try_copy_scaled_input(&mut self, pcm: &[i32]) -> bool {
        let shift = self.offset_num;
        let repeat = &self.frequency_process_ch_num;
        if pcm.is_empty()
            || pcm.len() != self.num1 as usize
            || !(0..32).contains(&shift)
            || repeat.offset > repeat.repeat_size_top.len()
        {
            return false;
        }
        let Ok(input) = <[i32]>::mut_from_bytes(self.frequency_buffers.fft_coef_in.as_mut_bytes())
        else {
            return false;
        };
        let Some(input) = input.get_mut(..pcm.len()) else {
            return false;
        };
        for (dst, &sample) in input.iter_mut().zip(pcm) {
            *dst = sample << shift;
        }
        true
    }

    fn prepare_twiddles(&mut self) {
        self.pos_twid_scalar_shift = calc_pos_twid_scale_int_bits(self.num2);
        let scale = f64::from((1 << self.offset_num) as f32 / self.num2 as f32);
        let gain = (1_u64 << self.pos_twid_scalar_shift) as f32;
        // Keep the original f32 rounding before each fixed-point conversion.
        for (i, (pre, post)) in self
            .pre_twid
            .iter_mut()
            .zip(&mut self.pos_twid)
            .take(self.num2 as usize)
            .enumerate()
        {
            let angle = |k: f64| f64::from((-PI * k / f64::from(self.num1)) as f32);
            let (sin, cos) = angle(i as f64 + 0.25).sin_cos();
            pre.r = q31(cos as f32);
            pre.i = q31(sin as f32);
            let (sin, cos) = angle(i as f64).sin_cos();
            post.r = ((cos * scale) as f32 * gain) as i32;
            post.i = ((sin * scale) as f32 * gain) as i32;
        }
        lhdc_enc_lossy_frequency_overlap(self.repeating, &mut self.freqency_win);
        self.kiss_fft_cfg.reset(self.num2, 0);
    }

    pub fn new(max_frame_size: usize, max_frequency_repeating: usize, ch: usize) -> Self {
        Self {
            frequency_buffers: FrequencyBuffers::new(max_frame_size, max_frequency_repeating),
            pre_twid: copybox(Default::default(), max_frame_size / 2),
            pos_twid: copybox(Default::default(), max_frame_size / 2),
            freqency_win: copybox(0, max_frequency_repeating),
            frequency_process_ch_num: RepeatingChannels::new(max_frequency_repeating, ch),
            kiss_fft_cfg: State::new(max_frame_size),

            // TODO(b/454096420) To be populated in reset
            num1: 0,
            num2: 0,
            num3: 0,
            num4: 0,
            size: 0,
            repeating: 0,
            offset_num: 0,
            pos_twid_scalar_shift: 0,
        }
    }
}
fn q31(value: f32) -> i32 {
    (value * (1_u32 << 31) as f32) as i32
}

fn calc_pos_twid_scale_int_bits(n: i32) -> i32 {
    if n <= 0 {
        return 0;
    }
    ((1_u32 << 15) / n as u32).leading_zeros() as i32 - 1
}

pub fn lhdc_enc_lossy_frequency_operation(frequency: &mut Top, _c: i32, output: &mut [i32]) {
    lhdc_enc_lossy_frequency_operation_prepared(frequency, output, false);
}

pub(crate) fn lhdc_enc_lossy_frequency_operation_prepared(
    frequency: &mut Top,
    output: &mut [i32],
    input_scaled: bool,
) {
    let input =
        <[i32]>::mut_from_bytes(frequency.frequency_buffers.fft_coef_in.as_mut_bytes()).unwrap();

    let fft_coef_out: &mut [Complex] = &mut (frequency.frequency_buffers).fft_coef_out;
    let fft_iv: &mut [i32] = &mut (frequency.frequency_buffers).fft_iv;
    let scalar_shift = frequency.offset_num;
    let pos_twid_scalar_shift = frequency.pos_twid_scalar_shift;
    let num1 = frequency.num1 as usize;
    let num2 = frequency.num2 as usize;
    let num3 = frequency.num3 as usize;
    let num4 = frequency.num4 as usize;
    let freq_repeat = (frequency.frequency_process_ch_num).repeat_size_top();
    if !input_scaled {
        input
            .iter_mut()
            .take(num1)
            .for_each(|x| *x <<= scalar_shift);
    }
    for i in 0..num4 {
        fft_iv[num3 + i] = -input[num1 - frequency.repeating as usize - 1 - i];
        fft_iv[num2 + i] = -input[num4 - 1 - i];
    }
    for i in 0..num3 {
        let fresh20 = input[num1 - num3 - 1 - i] as i64;
        let fresh21 = frequency.freqency_win[num3 + i] as i64;
        let fresh22 = input[num1 - num3 + i] as i64;
        let fresh23 = frequency.freqency_win[num3 - 1 - i] as i64;
        let fresh24 = &mut fft_iv[i];
        *fresh24 = ((-fresh20 * fresh21 - fresh22 * fresh23) >> 31) as i32;
        let fresh40 = freq_repeat[i] as i64;
        let fresh41 = frequency.freqency_win[i] as i64;
        let fresh42 = freq_repeat[frequency.repeating as usize - 1 - i] as i64;
        let fresh43 = frequency.freqency_win[frequency.repeating as usize - 1 - i] as i64;
        let fresh44 = &mut fft_iv[num2 + num4 + i];
        *fresh44 = ((fresh40 * fresh41 - fresh42 * fresh43) >> 31) as i32;
    }
    for i in 0..frequency.repeating as usize {
        freq_repeat[i] = input[num1 - frequency.repeating as usize + i];
    }

    let fft_coef_in: &mut [Complex] = &mut (frequency.frequency_buffers).fft_coef_in;

    for i in 0..num2 {
        let pdr_tmp_0 = fft_iv[i * 2] as i64;
        let pdi_tmp_0 = fft_iv[num1 - 1 - i * 2] as i64;
        let freq_pre_twid_r_tmp_0 = frequency.pre_twid[i].r as i64;
        let freq_pre_twid_i_tmp_0 = frequency.pre_twid[i].i as i64;
        fft_coef_in[i].r =
            ((pdr_tmp_0 * freq_pre_twid_r_tmp_0 - pdi_tmp_0 * freq_pre_twid_i_tmp_0) >> 31) as i32;
        fft_coef_in[i].i =
            ((pdi_tmp_0 * freq_pre_twid_r_tmp_0 + pdr_tmp_0 * freq_pre_twid_i_tmp_0) >> 31) as i32;
    }

    lhdc_fft(&mut frequency.kiss_fft_cfg, fft_coef_in, fft_coef_out);

    for i in 0..num2 {
        let cout_r = fft_coef_out[i].r as i64;
        let cout_i = fft_coef_out[i].i as i64;
        let freq_pos_r = frequency.pos_twid[i].r as i64;
        let freq_pos_i = frequency.pos_twid[i].i as i64;
        output[2 * i] = ((((cout_r * freq_pos_r - cout_i * freq_pos_i) >> scalar_shift)
            * num2 as i64)
            >> pos_twid_scalar_shift) as i32;
        output[num1 - 1 - 2 * i] =
            ((((-(cout_i * freq_pos_r + cout_r * freq_pos_i)) >> scalar_shift) * num2 as i64)
                >> pos_twid_scalar_shift) as i32;
    }
}
pub fn lhdc_enc_lossy_frequency_overlap(repeating: i32, win_hann: &mut [i32]) {
    for (i, hann) in win_hann.iter_mut().take(repeating as usize).enumerate() {
        let sin_tmp = (0.5f64 * PI * (i as f64 + 0.5f64) / repeating as f64).sin();
        let win_data = (0.5f64 * PI * sin_tmp * sin_tmp).sin() as f32;
        *hann = q31(win_data);
    }
}
