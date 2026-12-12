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

use crate::arith;
use crate::bits::output::BitOutputter;
use crate::enc::context::Context;
use crate::lhdc_enc::lhdc_enc_freq_process::*;
use crate::lhdc_enc::lhdc_enc_header::{
    enc_modify_enc_frm_len_header_v2, enc_process_header, enc_process_header_v2, Header,
};
use crate::lhdc_enc::lhdc_enc_workspace::*;
use crate::lhdc_enc::lossless::{CompressionEffort, LosslessConfig, LosslessEncoder, MAX_CH_BYTES};
use crate::lhdc_enc::perceptual::{
    cal_avg_eng, encode_lossy_channel_perceptual, PerceptualWorkspace,
};
use zerocopy::{FromBytes, IntoBytes};

mod tables;
use tables::*;

use thiserror::Error;
#[derive(Debug, Error)]
pub enum Error {
    #[error(transparent)]
    Arith(#[from] crate::arith::Error),
    #[error(transparent)]
    BitOutputter(#[from] crate::bits::output::Error),
    #[error("Placeholder haven't grokked this file yet")]
    TargetRange,
    #[error("Input parameters out of range")]
    BadParams,
    // TODO(b/454096420), ideally this shouldn't exist, but we have LHDC_ENC_ERROR to convert from
    #[error("Generic Encoder Error")]
    Encoder,
}

pub type Result<T> = std::result::Result<T, Error>;

fn lhdc_enc_nbyte_out(
    enc_text: &mut fdata_all_buffer_struct,
    enc_arith_base: &mut arith::EncoderBase,
    bit_outputter: &mut BitOutputter,
) -> Result<()> {
    let lossy_uc = enc_text
        .fdata_enc_buffer
        .level
        .fdata_q_quant_bit_num
        .as_bytes();
    let umem8: &mut [u8] = enc_text
        .fdata_enc_buffer
        .level
        .fdata_q_quant_2_symbol
        .as_mut_bytes();
    let mut enc_arith = arith::Encoder::new(enc_arith_base, umem8);
    enc_arith.program(
        &enc_text.init_fq_tbl_01,
        enc_text.segment_setting.arith_init_0,
    );
    for uc in lossy_uc
        .iter()
        .take(enc_text.fdata_enc_buffer.level.valid as usize)
    {
        enc_arith.symbol_3(*uc as u32)?;
    }
    enc_arith.program(
        &enc_text.init_fq_tbl_02,
        enc_text.segment_setting.arith_init_1,
    );
    let size = (enc_text.fdata_enc_buffer.level.fdata_q_size
        - enc_text.fdata_enc_buffer.level.valid) as usize;
    for i in 0..size {
        enc_arith.symbol_3(lossy_uc[enc_text.fdata_enc_buffer.level.valid as usize + i] as u32)?;
    }
    let i = enc_arith.clear(bit_outputter)?;
    enc_text.fdata_enc_buffer.level.fdata_q_true_len = i << 3_i32;
    Ok(())
}
static LOG_2_TABLE: [u32; 64] = [
    87720, 87720, 86696, 86256, 89768, 90080, 89328, 89492, 88744, 88600, 89056, 88944, 88304,
    88164, 88468, 88328, 83624, 83696, 83480, 83540, 83936, 83768, 83824, 83120, 83184, 83004,
    83044, 83372, 83348, 83416, 83208, 83320, 82600, 82564, 82672, 82476, 82456, 82544, 82516,
    82828, 82912, 82904, 82744, 82716, 82800, 82768, 82096, 82064, 82160, 82140, 81980, 81944,
    82020, 81984, 82348, 82312, 82324, 82428, 82392, 82208, 82184, 82192, 82296, 82240,
];
fn enc_lossy_check_parameter(ms: i32, khz: i32, resolution: i32) -> i32 {
    if (resolution != 16 && resolution != 24)
        || ms != 50
        || !matches!(khz, 44100 | 48000 | 96000 | 192000)
    {
        return -1;
    }
    0
}

pub fn lhdc_enc_lossy_start(
    ctx: &mut Context,
    ch_num: i32,
    resolution: i32,
    khz: i32,
    ms: i32,
    enc_pixel_size_byte: i32,
) -> i32 {
    if !(1..=2).contains(&ch_num) {
        return -1;
    }
    let fdata_all_buffer = ctx.ebuffer();
    if khz > fdata_all_buffer.khz_top || ms > fdata_all_buffer.ms_top {
        return -1_i32;
    }
    if enc_lossy_check_parameter(ms, khz, resolution) < 0_i32 {
        return -1_i32;
    }
    (*fdata_all_buffer).reset(ms, khz, resolution, ch_num, enc_pixel_size_byte as usize)
}
fn calc_header_data_size(
    header_data_size: &mut i32,
    valid_num: i32,
    segment_num: i32,
    fdata_quant_rem_data_size: i32,
) {
    *header_data_size = 1_i32;
    *header_data_size += 1_i32;
    *header_data_size += 9_i32;
    *header_data_size += 4_i32;
    *header_data_size += valid_num;
    *header_data_size += segment_num - 1_i32;
    *header_data_size += fdata_quant_rem_data_size;
}
fn calc_segment_value(khz: i32, ms: i32, bit_rate: i32, pixel_num: i32) -> i32 {
    if (khz == 44100_i32 || khz == 48000 as libc::c_int)
        && (ms == 100_i32 || ms == 50 as libc::c_int)
    {
        if bit_rate > 119999_i32 {
            SEGMENT_RATE_480_HR as i32
        } else if bit_rate > 95999_i32 {
            SEGMENT_RATE_480 as i32
        } else {
            SEGMENT_RATE_480_LB as i32
        }
    } else if khz == 96000_i32 && ms == 50 as libc::c_int {
        960_i32
    } else if khz == 192000_i32 && ms == 50 as libc::c_int {
        1920_i32
    } else {
        pixel_num
    }
}
fn cale_offset_size(offset_size: &mut i32, frm_byte: libc::c_int) {
    *offset_size *= frm_byte;
    *offset_size = if *offset_size >= 1_i32 << 9 as libc::c_int {
        (1_i32 << 9 as libc::c_int) - 1 as libc::c_int
    } else {
        *offset_size
    };
}

pub fn lhdc_enc_lossy_frame_length_program(
    enc_pixel_size_byte: i32,
    fdata_all_buffer: &mut fdata_all_buffer_struct,
) -> i32 {
    let khz = fdata_all_buffer.khz;
    let ms = fdata_all_buffer.ms;
    let enc_pixel_size_byte_bottom = 30_i32 * fdata_all_buffer.ms / 100 as libc::c_int;
    let enc_pixel_size_byte_top = 2000_i32;
    if enc_pixel_size_byte < enc_pixel_size_byte_bottom
        || enc_pixel_size_byte > enc_pixel_size_byte_top
    {
        return -1_i32;
    }
    let frame_number = enc_pixel_size_byte * 100_i32 / fdata_all_buffer.ms;
    let segment_cutoff = segment_cutoff();
    let mut index = 0;
    while frame_number > segment_cutoff[index].size {
        if index == 17 {
            break;
        }
        index += 1;
    }
    fdata_all_buffer.segment_cutoff = segment_cutoff[index].cutoff * fdata_all_buffer.ms / 100_i32;
    if fdata_all_buffer.segment_cutoff > fdata_all_buffer.pixel_num {
        fdata_all_buffer.segment_cutoff = fdata_all_buffer.pixel_num;
    }
    fdata_all_buffer
        .level_table
        .init(enc_pixel_size_byte, fdata_all_buffer.resolution, khz, ms);
    let bit_rate = enc_pixel_size_byte * 8_i32 * 10000 as libc::c_int / fdata_all_buffer.ms;
    let old = fdata_all_buffer.segment_setting;
    if !fdata_all_buffer.segment_setting.init(calc_segment_value(
        khz,
        ms,
        bit_rate,
        fdata_all_buffer.pixel_num,
    ) as usize)
    {
        return -1_i32;
    }
    // A band index can cover different frequencies after a bitrate change.
    let new = &fdata_all_buffer.segment_setting;
    for i in 0..new.segment_num {
        if i >= old.segment_num || old.segment_offset[i..=i + 1] != new.segment_offset[i..=i + 1] {
            for ch in &mut fdata_all_buffer.fdata_ch_buffer {
                ch.prev_band_energy[i] = -120.0;
            }
        }
    }
    let read_table1 = init_frequency_table(0_i32);
    let read_table2 = init_frequency_table(1_i32);
    index = 0;
    while index < 3 {
        fdata_all_buffer.init_fq_tbl_01[index] =
            (read_table1[index] >> 2_i32) ^ 21930 as libc::c_int as u32;
        fdata_all_buffer.init_fq_tbl_02[index] =
            (read_table2[index] >> 2_i32) ^ 21930 as libc::c_int as u32;
        index += 1;
    }
    let read_table3 = power_of_2_table();
    index = 0;
    while index < 161 {
        fdata_all_buffer.power_of_2_tbl[index] =
            ((read_table3[index]).wrapping_sub(85426866_i32)) ^ 1437226410_i32;
        index += 1;
    }
    index = 0;
    while (index as libc::c_ulong)
        < (::core::mem::size_of::<[u32; 64]>() as libc::c_ulong)
            .wrapping_div(::core::mem::size_of::<u32>() as libc::c_ulong)
    {
        fdata_all_buffer.logarithm_by_2_tbl[index] =
            (LOG_2_TABLE[index] >> 2_i32) ^ 21930 as libc::c_int as u32;
        index += 1;
    }
    fdata_all_buffer.fdata_quant_rem_data_size = if enc_pixel_size_byte < 160_i32 {
        0 as libc::c_int
    } else {
        4 as libc::c_int
    };
    fdata_all_buffer.fdata_quant_rem_data_size_top = if enc_pixel_size_byte < 160_i32 {
        0_i32
    } else {
        ((1_i32 << 4 as libc::c_int) - 1 as libc::c_int) << 7 as libc::c_int
    };
    cale_offset_size(
        &mut fdata_all_buffer.fdata_ch_buffer[0].offset_size,
        fdata_all_buffer.enc_pixel_size_byte / enc_pixel_size_byte,
    );
    cale_offset_size(
        &mut fdata_all_buffer.fdata_ch_buffer[1].offset_size,
        fdata_all_buffer.enc_pixel_size_byte / enc_pixel_size_byte,
    );
    fdata_all_buffer.enc_pixel_size_byte = enc_pixel_size_byte;
    fdata_all_buffer.enc_pixel_size_bits = enc_pixel_size_byte << 3_i32;
    calc_header_data_size(
        &mut fdata_all_buffer.header_data_size,
        fdata_all_buffer.valid_num,
        fdata_all_buffer.segment_setting.segment_num as _,
        fdata_all_buffer.fdata_quant_rem_data_size,
    );
    fdata_all_buffer.target_range = enc_pixel_size_byte * 8_i32 - fdata_all_buffer.header_data_size;
    0_i32
}

pub fn lhdc_enc_lossy_frame_size_program(ctx: &mut Context) -> i32 {
    ctx.ebuffer().pixel_num
}
/// Computes MDCT bins into `ws.raw_mdct[channel]` and updates stock `lossy_fdata_ave`
/// (`avg_eng`) without running ADM/shift, keeping lossless gating bit-identical.
fn mdct_and_avg_eng(
    fdata_all_buffer: &mut fdata_all_buffer_struct,
    ws: &mut PerceptualWorkspace,
    ch_pcm: &[i32],
    channel: usize,
) {
    let pixel_num = fdata_all_buffer.pixel_num as usize;
    let pixel_ov_num = fdata_all_buffer.pixel_ov_num as usize;
    let freqency_ov_top = fdata_all_buffer.freqency_ov_top as usize;

    let ori_input_pcm =
        &mut fdata_all_buffer.frequency_mem.frequency_buffers.freq_data[pixel_ov_num..];
    ori_input_pcm[..pixel_num].copy_from_slice(&ch_pcm[..pixel_num]);
    fdata_all_buffer
        .frequency_mem
        .frequency_process_ch_num
        .set_offset(freqency_ov_top * channel);

    if let Ok(data_in) = <[i32]>::mut_from_bytes(
        fdata_all_buffer
            .frequency_mem
            .frequency_buffers
            .fft_coef_in
            .as_mut_bytes(),
    ) {
        let ecb_pcm = &fdata_all_buffer.frequency_mem.frequency_buffers.freq_data[pixel_ov_num..];
        data_in[..pixel_num].copy_from_slice(&ecb_pcm[..pixel_num]);
    }
    let raw_out = &mut ws.raw_mdct[channel][..pixel_num];
    lhdc_enc_lossy_frequency_operation(
        &mut fdata_all_buffer.frequency_mem,
        channel as i32,
        raw_out,
    );
    fdata_all_buffer.fdata_enc_buffer.lossy_fdata_ave = cal_avg_eng(
        &fdata_all_buffer.segment_setting,
        raw_out,
        &fdata_all_buffer.logarithm_by_2_tbl,
    );
}
fn bit_write_uint(
    nbyte_program: &mut BitOutputter,
    fdata_enc_buffer: &mut fdata_enc_buffer_struct,
    data_offset: i32,
    segment_num: i32,
    valid_num: i32,
    fdata_quant_rem_data_size: i32,
) -> Result<()> {
    let fdata_buffer = &mut fdata_enc_buffer.level;
    let result: i32 = 0 as libc::c_int;
    nbyte_program.write_bits(0, 1)?;
    nbyte_program.write_bits(data_offset as u32, 9)?;
    nbyte_program.write_bits(
        (fdata_enc_buffer.lossy_jump_adus_num as u32).wrapping_sub(8),
        4,
    )?;
    if segment_num - 1_i32 != 0 {
        let mut index: i32 = 0 as libc::c_int;
        while index < segment_num - 1 && result == 0 {
            nbyte_program.write_bits(
                fdata_enc_buffer.lossy_jump_adus_parameter[index as usize] as u32,
                1,
            )?;
            index += 1;
        }
    }
    nbyte_program.write_bits(((fdata_buffer.valid >> 1) - 1) as u32, valid_num as u32)?;
    nbyte_program.write_bits(fdata_buffer.symbol_flag as u32, 1)?;
    nbyte_program.write_bits(
        fdata_buffer.fdata_q_quant_rem[0] as u32,
        fdata_quant_rem_data_size as u32,
    )?;
    Ok(())
}
fn lhdc_enc_lossy_nbyte_out(
    fdata_all_buffer: &mut fdata_all_buffer_struct,
    enc_arith: &mut arith::EncoderBase,
    nbyte_program: &mut BitOutputter,
    channel: i32,
) -> Result<i32> {
    let fdata_ch_buffer: &mut fdata_ch_buffer_struct =
        &mut fdata_all_buffer.fdata_ch_buffer[channel as usize];
    let fdata_enc_buffer: &mut fdata_enc_buffer_struct = &mut fdata_all_buffer.fdata_enc_buffer;
    bit_write_uint(
        nbyte_program,
        fdata_enc_buffer,
        fdata_ch_buffer.offset_size,
        fdata_all_buffer.segment_setting.segment_num as _,
        fdata_all_buffer.valid_num,
        fdata_all_buffer.fdata_quant_rem_data_size,
    )?;

    lhdc_enc_nbyte_out(fdata_all_buffer, enc_arith, nbyte_program)?;
    let fdata_ch_buffer: &mut fdata_ch_buffer_struct =
        &mut fdata_all_buffer.fdata_ch_buffer[channel as usize];
    let fdata_enc_buffer: &mut fdata_enc_buffer_struct = &mut fdata_all_buffer.fdata_enc_buffer;

    let fdata_buffer: &mut fdata_buffer_struct = &mut fdata_enc_buffer.level;
    let mut nbyte = fdata_buffer.fdata_q_true_len;
    let mut word = 0;
    let mut bit_len = 32;
    let non_zero_counter = fdata_buffer.valid;
    let mut index = 0_i32;
    let mut read_byte_number = index;
    let read_data = &mut fdata_buffer.fdata_q_quant
        [(fdata_all_buffer.pixel_num - fdata_buffer.valid) as usize..];
    for (i, (read_data_byte, read_data)) in fdata_buffer
        .fdata_q_quant_rem
        .iter()
        .copied()
        .zip(read_data.iter().copied())
        .take(non_zero_counter as usize)
        .enumerate()
    {
        if bit_len < read_data_byte as u32 + 1 {
            nbyte_program.write_bits(word, 32 - bit_len)?;
            bit_len = 32;
        }
        if read_data_byte != 0 {
            word = (word << read_data_byte)
                | read_data as u32 & (0xffffffffu32 >> (32 - read_data_byte));
            bit_len -= read_data_byte as u32;
            read_byte_number += read_data_byte;
        }
        if read_data != 0 {
            bit_len -= 1;
            word <<= 1;
            if fdata_enc_buffer.lossy_fdata_buf[non_zero_counter as usize - 1 - i] < 0 {
                word |= 1
            }
        }
    }
    nbyte_program.write_bits(word, 32_u32.wrapping_sub(bit_len))?;
    read_byte_number += fdata_buffer.fdata_q_len;
    if read_byte_number < 24_i32 {
        nbyte_program.write_bits(0, (24_i32 - read_byte_number) as u32)?;
        read_byte_number = 24_i32;
    }
    nbyte += read_byte_number;
    if nbyte > fdata_all_buffer.target_range {
        return Err(Error::TargetRange);
    }
    let level_q30 = (fdata_all_buffer
        .level_table
        .level(fdata_ch_buffer.offset_size)
        * (1_i32 << 30) as f32) as u64;
    index = fdata_all_buffer.pixel_num - 1;
    while nbyte < fdata_all_buffer.target_range
        && index >= fdata_all_buffer.pixel_num - fdata_buffer.valid
    {
        let q = fdata_buffer.fdata_q_quant[index as usize] as u64;
        if q != 0 {
            let abs_x = fdata_enc_buffer.lossy_fdata_buf
                [(fdata_all_buffer.pixel_num - 1 - index) as usize]
                .unsigned_abs() as u64;
            let refine_bit = u32::from(abs_x * level_q30 < (q << 30));
            nbyte_program.write_bits(refine_bit, 1)?;
            nbyte += 1;
        }
        index -= 1;
    }
    nbyte += fdata_all_buffer.header_data_size;
    let mut rem = fdata_all_buffer.enc_pixel_size_bits - nbyte;
    while rem > 0 {
        let chunk = rem.min(32);
        nbyte_program.write_bits(0, chunk as u32)?;
        rem -= chunk;
    }
    Ok(fdata_all_buffer.enc_pixel_size_bits)
}

fn lhdc_enc_lossy_nbyte_out_pack(
    fdata_all_buffer: &mut fdata_all_buffer_struct,
    enc_arith: &mut arith::EncoderBase,
    nbyte_program: &mut BitOutputter,
    channel: i32,
) -> i32 {
    lhdc_enc_lossy_nbyte_out(fdata_all_buffer, enc_arith, nbyte_program, channel).unwrap_or(-2)
}

fn encode_lossy_channel(
    ws: &mut PerceptualWorkspace,
    fdata_all_buffer: &mut fdata_all_buffer_struct,
    enc_arith_s: &mut arith::EncoderBase,
    data_l_out: &mut [u32],
    channel: usize,
) -> i32 {
    encode_lossy_channel_perceptual(
        ws,
        fdata_all_buffer,
        enc_arith_s,
        data_l_out,
        channel,
        lhdc_enc_lossy_nbyte_out_pack,
    )
}

pub fn lhdc_enc_top(
    data_in: &[i32],
    data_l_out_size: &mut i32,
    data_r_out_size: &mut i32,
    ctx: &mut Context,
) {
    let ch_num = (ctx.ebuffer.ch_num.max(0) as usize).min(2);
    let pixel_num = ctx.ebuffer.pixel_num as usize;
    let mut channel = 0usize;
    while channel < ch_num {
        let ch_pcm = &data_in[pixel_num * channel..pixel_num * (channel + 1)];
        mdct_and_avg_eng(&mut ctx.ebuffer, &mut ctx.perceptual_ws, ch_pcm, channel);
        let out_words = if channel == 0 {
            &mut ctx.encoded_data_ch0[..]
        } else {
            &mut ctx.encoded_data_ch1[..]
        };
        let written = encode_lossy_channel(
            &mut ctx.perceptual_ws,
            &mut ctx.ebuffer,
            &mut ctx.enc_arith_s,
            out_words,
            channel,
        );
        if channel == 0 {
            *data_l_out_size = written;
        } else {
            *data_r_out_size = written;
        }
        if written < 0 {
            return;
        }
        channel += 1;
    }
    ctx.ebuffer.frame_count += 1;
}
fn lhdc_enc_lossy_nbyte_num_read(channel: i32, khz: i32, ms: i32, bitrate: i32) -> i32 {
    let mut frame_len = bitrate * ms / (8_i32 * 1000 * 10 * channel);
    if khz == 44100_i32 {
        frame_len = bitrate * ms / (735_i32 * 100 * channel);
    }
    frame_len
}

pub fn lhdc_enc_init(
    channel: i32,
    resolution: i32,
    khz: i32,
    ms: i32,
    bitrate: i32,
    ctx: &mut Context,
) -> Result<()> {
    if !(1_i32..=2_i32).contains(&channel)
        || resolution != 16 && resolution != 24
        || !matches!(khz, 44100 | 48000 | 96000 | 192000)
        || ms != 50
        || !(0..=6_400_000).contains(&bitrate)
    {
        return Err(Error::Encoder);
    }
    let frame_len: i32 = lhdc_enc_lossy_nbyte_num_read(channel, khz, ms, bitrate);
    ctx.hdr_s().enc_frm_len_provided = frame_len;
    if lhdc_enc_lossy_start(ctx, channel, resolution, khz, ms, frame_len) < 0_i32 {
        return Err(Error::Encoder);
    }
    let ll_cfg = LosslessConfig {
        sample_rate: khz as u32,
        bits_per_sample: resolution as u8,
        interval: ms as u16,
        effort: CompressionEffort::Standard,
    };
    ctx.lossless_enc = match ctx.lossless_enc.take() {
        Some(mut enc) => {
            if enc.reset(ll_cfg).is_ok() {
                Some(enc)
            } else {
                None
            }
        }
        None => LosslessEncoder::new(ll_cfg).ok(),
    };
    if ctx.lossless_enc.is_none() {
        ctx.lossless_enable = false;
        ctx.lossless_on = false;
    }
    ctx.last_frame_ch_lossless = [false; 2];
    ctx.last_frame_is_raw = false;
    ctx.last_frame_raw_mismatch = false;
    Ok(())
}

pub fn lhdc_enc_get_samples_per_frame(s_fps: &mut i32, ctx: &mut Context) {
    *s_fps = lhdc_enc_lossy_frame_size_program(ctx);
}

pub fn lhdc_enc_set_bitrate(bitrate: i32, ctx: &mut Context) -> Result<()> {
    if !(0..=6_400_000).contains(&bitrate) {
        return Err(Error::BadParams);
    }
    let fdata_all_buffer: &mut fdata_all_buffer_struct = ctx.ebuffer();
    let channel = fdata_all_buffer.ch_num;
    let khz = fdata_all_buffer.khz;
    let ms = fdata_all_buffer.ms;
    let header: &mut Header = ctx.hdr_s();
    let frame_len: i32 = lhdc_enc_lossy_nbyte_num_read(channel, khz, ms, bitrate);
    header.enc_frm_len_provided = frame_len;
    header.enc_frm_len_need_update = 1;
    if lhdc_enc_lossy_frame_length_program(frame_len, ctx.ebuffer()) < 0 {
        return Err(Error::BadParams);
    }
    Ok(())
}

static XOR_MASK: [u8; 8] = [0xff, 0xe7, 0x7a, 0xb3, 0xda, 0xe5, 0xcd, 0x73];
static SCRAMBLE_ORDER: [[u8; 8]; 2] = [[4, 0, 1, 5, 7, 3, 2, 6], [6, 3, 7, 0, 2, 1, 4, 5]];
fn encoded_data_encrypt(encoded_data: &mut [u32]) {
    let mut index: i32;
    let byte = encoded_data.as_mut_bytes();
    let mut tmp_byte: [libc::c_uchar; 8] = [0, 0, 0, 0, 0, 0, 0, 0];
    let scramble_index = byte[8] & 0x1;
    index = 0;
    while index < 8 {
        tmp_byte[index as usize] = byte[index as usize] ^ XOR_MASK[index as usize];
        index += 1;
    }
    index = 0;
    while index < 8 {
        byte[index as usize] =
            tmp_byte[SCRAMBLE_ORDER[scramble_index as usize][index as usize] as i32 as usize];
        index += 1;
    }
}

pub fn lhdc_enc_encode(
    input_buffer_top: &mut [i32],
    output_buffer_top: &mut [u8],
    output_frame_size: &mut i32,
    ctx: &mut Context,
) {
    let mut density_size_workable: i32 = 0;
    if ctx.ebuffer.frame_cnt < 960 {
        ctx.ebuffer.frame_cnt += 1;
    }

    let lossless_active = ctx.lossless_enable && ctx.lossless_on && ctx.lossless_enc.is_some();
    let raw_mode_active = lossless_active && ctx.lossless_raw;
    let use_v2_hdr = raw_mode_active || (ctx.lossless_enable && ctx.ebuffer.khz == 96000);

    let header_size = if use_v2_hdr {
        enc_process_header_v2(
            &mut ctx.hdr_s,
            ctx.ebuffer.ch_num,
            &mut density_size_workable,
            output_buffer_top,
        )
    } else {
        enc_process_header(
            &mut ctx.hdr_s,
            ctx.ebuffer.ch_num,
            &mut density_size_workable,
            output_buffer_top,
        )
    };
    let (hdr_bytes, payload_out) = output_buffer_top.split_at_mut(header_size as usize);

    if ctx.hdr_s.enc_frm_len_need_update != 0 {
        lhdc_enc_lossy_frame_length_program(density_size_workable, &mut ctx.ebuffer);
        ctx.hdr_s.enc_frm_len_need_update = 0;
    }

    if !lossless_active {
        let mut ch0_out_bits: i32 = 0;
        let mut ch1_out_bits: i32 = 0;
        lhdc_enc_top(input_buffer_top, &mut ch0_out_bits, &mut ch1_out_bits, ctx);
        let ch_num = ctx.ebuffer.ch_num.clamp(0, 2);
        if ch0_out_bits < 0 || (ch_num >= 2 && ch1_out_bits < 0) {
            *output_frame_size = 0;
            return;
        }
        let copy_len = ctx.ebuffer.enc_pixel_size_byte as usize;
        encoded_data_encrypt(&mut ctx.encoded_data_ch0);
        if ch_num >= 2 {
            encoded_data_encrypt(&mut ctx.encoded_data_ch1);
        }
        payload_out[0..copy_len].copy_from_slice(&ctx.encoded_data_ch0.as_bytes()[0..copy_len]);
        if ch_num >= 2 {
            payload_out[copy_len..copy_len * 2]
                .copy_from_slice(&ctx.encoded_data_ch1.as_bytes()[0..copy_len]);
        }
        *output_frame_size = header_size + ch_num * copy_len as i32;
        if let Some(ll) = ctx.lossless_enc.as_mut() {
            let pixel_num = ctx.ebuffer.pixel_num as usize;
            for ch in 0..ch_num as usize {
                if let Some(ch_pcm) = input_buffer_top.get(pixel_num * ch..pixel_num * (ch + 1)) {
                    let _ = ll.record_lossy_fallback(ch, ch_pcm);
                }
            }
        }
        ctx.last_frame_ch_lossless = [false; 2];
        ctx.last_frame_is_raw = false;
        ctx.last_frame_raw_mismatch = false;
        return;
    }

    let ch_num = (ctx.ebuffer.ch_num as usize).min(2);
    let pixel_num = ctx.ebuffer.pixel_num as usize;
    let copy_len = ctx.ebuffer.enc_pixel_size_byte as usize;
    let khz = ctx.ebuffer.khz as u32;
    let bps = ctx.ebuffer.resolution as u8;
    let ms = ctx.ebuffer.ms as u32;
    let bps_per_ch = ((copy_len as u32) * 80_000) / ms;
    let segment_eng = LosslessEncoder::segment_energy_threshold(khz, bps, bps_per_ch);
    let raw_ch_len = ctx
        .lossless_enc
        .as_ref()
        .map_or(0, |e| e.raw_channel_bytes());
    let raw_fits_mtu = raw_mode_active
        && raw_ch_len > 0
        && raw_ch_len <= MAX_CH_BYTES
        && (header_size as usize + ch_num * raw_ch_len) <= ctx.host_mtu as usize
        && (ch_num * raw_ch_len) <= payload_out.len();

    let mut ch_lossless = [false; 2];
    for ch in 0..ch_num {
        let ch_pcm = &input_buffer_top[pixel_num * ch..pixel_num * (ch + 1)];
        mdct_and_avg_eng(&mut ctx.ebuffer, &mut ctx.perceptual_ws, ch_pcm, ch);

        let avg_eng = ctx.ebuffer.fdata_enc_buffer.lossy_fdata_ave;
        let ch_words = if ch == 0 {
            &mut ctx.encoded_data_ch0[..]
        } else {
            &mut ctx.encoded_data_ch1[..]
        };

        let can_try_lossless =
            bps_per_ch >= 200_000 && avg_eng <= segment_eng && copy_len <= MAX_CH_BYTES;
        if can_try_lossless {
            if let Some(ll) = ctx.lossless_enc.as_mut() {
                ch_lossless[ch] = ll
                    .encode_channel(ch, ch_pcm, &mut ch_words.as_mut_bytes()[..copy_len])
                    .is_ok();
            }
        } else if let Some(ll) = ctx.lossless_enc.as_mut() {
            let _ = ll.record_lossy_fallback(ch, ch_pcm);
        }

        if ch_lossless[ch] {
            ctx.ebuffer.fdata_ch_buffer[ch].has_prev_frame = false;
        } else if !raw_fits_mtu {
            if encode_lossy_channel(
                &mut ctx.perceptual_ws,
                &mut ctx.ebuffer,
                &mut ctx.enc_arith_s,
                ch_words,
                ch,
            ) < 0
            {
                *output_frame_size = 0;
                return;
            }
            encoded_data_encrypt(ch_words);
        }
    }
    ctx.ebuffer.frame_count += 1;

    let any_lossy = !ch_lossless[0] || (ch_num > 1 && !ch_lossless[1]);
    let mut raw_emitted = false;
    if any_lossy && raw_fits_mtu {
        if let Some(ll) = ctx.lossless_enc.as_mut() {
            raw_emitted = true;
            for ch in 0..ch_num {
                let ch_pcm = &input_buffer_top[pixel_num * ch..pixel_num * (ch + 1)];
                let ch_words = if ch == 0 {
                    &mut ctx.encoded_data_ch0[..]
                } else {
                    &mut ctx.encoded_data_ch1[..]
                };
                if ll
                    .encode_raw_channel(ch, ch_pcm, &mut ch_words.as_mut_bytes()[..raw_ch_len])
                    .is_err()
                {
                    raw_emitted = false;
                    break;
                }
                payload_out[ch * raw_ch_len..(ch + 1) * raw_ch_len]
                    .copy_from_slice(&ch_words.as_bytes()[..raw_ch_len]);
            }
        }
        if !raw_emitted {
            // Raw packing failed unexpectedly; run lossy MDCT fallback using preserved `raw_mdct[ch]`.
            for (ch, &is_ll) in ch_lossless.iter().enumerate().take(ch_num) {
                if !is_ll {
                    let ch_words = if ch == 0 {
                        &mut ctx.encoded_data_ch0[..]
                    } else {
                        &mut ctx.encoded_data_ch1[..]
                    };
                    if encode_lossy_channel(
                        &mut ctx.perceptual_ws,
                        &mut ctx.ebuffer,
                        &mut ctx.enc_arith_s,
                        ch_words,
                        ch,
                    ) < 0
                    {
                        *output_frame_size = 0;
                        return;
                    }
                    encoded_data_encrypt(ch_words);
                }
            }
        } else {
            for ch_buf in ctx.ebuffer.fdata_ch_buffer.iter_mut().take(ch_num) {
                ch_buf.has_prev_frame = false;
            }
        }
    }

    if raw_emitted {
        enc_modify_enc_frm_len_header_v2(&mut ctx.hdr_s, raw_ch_len as i32, hdr_bytes);
        *output_frame_size = header_size + (ch_num * raw_ch_len) as i32;
        ctx.last_frame_ch_lossless = [false; 2];
        ctx.last_frame_is_raw = true;
        ctx.last_frame_raw_mismatch = false;
    } else {
        payload_out[0..copy_len].copy_from_slice(&ctx.encoded_data_ch0.as_bytes()[0..copy_len]);
        if ch_num >= 2 {
            payload_out[copy_len..copy_len * 2]
                .copy_from_slice(&ctx.encoded_data_ch1.as_bytes()[0..copy_len]);
        }
        *output_frame_size = header_size + (ch_num * copy_len) as i32;
        ctx.last_frame_ch_lossless = ch_lossless;
        ctx.last_frame_is_raw = false;
        ctx.last_frame_raw_mismatch = raw_mode_active && any_lossy;
    }
}
