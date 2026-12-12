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

use super::cirbuf::*;
use super::*;
use crate::enc::context::Context;
use crate::enc::process::*;
use crate::lhdc_enc::lhdc_enc_header::*;
use thiserror::Error;
use zerocopy::IntoBytes;

use log::{debug, error, info, warn};

fn copybox<T: Copy>(v: T, count: usize) -> Box<[T]> {
    std::iter::repeat_n(v, count).collect()
}

const MAX_QUEUE_FRAMES: usize = 4;
const MAX_ENC_FRAME_SAMPLE: usize = 960;
type SampleFrequency = u32;
const LHDC_ENC_IN_SR_192000HZ: SampleFrequency = 192000;
const LHDC_ENC_IN_SR_96000HZ: SampleFrequency = 96000;
const LHDC_ENC_IN_SR_48000HZ: SampleFrequency = 48000;
const LHDC_ENC_IN_SR_44100HZ: SampleFrequency = 44100;
type SampleFormat = u32;
const LHDC_ENC_IN_SMPL_FMT_S24: SampleFormat = 24;
const LHDC_ENC_IN_SMPL_FMT_S16: SampleFormat = 16;
type SampleFrame = u32;
const LHDC_ENC_IN_SAMPLE_FRAME_5MS_192000KHZ: SampleFrame = 960;
const LHDC_ENC_IN_SAMPLE_FRAME_5MS_96000KHZ: SampleFrame = 480;
const LHDC_ENC_IN_SAMPLE_FRAME_5MS_48000KHZ: SampleFrame = 240;
const LHDC_ENC_IN_SAMPLE_FRAME_5MS_44100KHZ: SampleFrame = 240;
type FrameDuration = u32;
const LHDC_ENC_IN_FRAME_1S: FrameDuration = 10000;
const LHDC_ENC_IN_FRAME_5MS: FrameDuration = 50;
type Interval = u32;
const LHDC_ENC_IN_INTERVAL_20MS: Interval = 20;
const LHDC_ENC_IN_INTERVAL_10MS: Interval = 10;
type Quality = u32;
const LHDC_ENC_IN_QUALITY_AUTO: Quality = 13;
const LHDC_ENC_IN_QUALITY_MAX_BITRATE: Quality = 12;
const LHDC_ENC_IN_QUALITY_HIGH5: Quality = 12;
const LHDC_ENC_IN_QUALITY_HIGH2: Quality = 9;
const LHDC_ENC_IN_QUALITY_HIGH: Quality = 7;
const LHDC_ENC_IN_QUALITY_LOW: Quality = 5;
const LHDC_ENC_IN_QUALITY_LOW0: Quality = 0;

const ABR_UP_RATE_TIME_CNT: u32 = 300;
const ABR_DOWN_RATE_TIME_CNT: u32 = 4;
const ABR_UP_QUEUE_LENGTH_THRESHOLD: u32 = 1;
const ABR_DOWN_QUEUE_LENGTH_THRESHOLD: u32 = 2;
const ABR_DOWN_TARGET_STAGE: usize = 0;

const VBR_UP_RATE_TIME_CNT: u32 = 100;
const VBR_DOWN_RATE_TIME_CNT: u32 = 100;
const VBR_UP_LOSSY_RATIO_THRESHOLD: u32 = 0;
const VBR_DOWN_LOSSLESS_RATIO_THRESHOLD: u32 = 100;
const VBR_DEMOTE_TO_LOSSY_QLENGTH_THRESHOLD: u32 = 5;

static ABR_TABLE_44K_50F: [u32; 6] = [1, 2, 3, 4, 5, 5];
static ABR_TABLE_48K_50F: [u32; 6] = [1, 2, 3, 4, 5, 5];
static ABR_TABLE_96K_50F: [u32; 6] = [3, 4, 5, 5, 5, 5];
static ABR_TABLE_192K_50F: [u32; 6] = [3, 4, 5, 5, 5, 5];
static ABR_TABLE_LLESS_50F: [u32; 6] = [1, 2, 3, 4, 5, 6];
type MtuSize = u32;
const LHDC_ENC_IN_MTU_MAX: MtuSize = 8192;
const LHDC_ENC_IN_MTU_2MBPS: MtuSize = 660;
const LHDC_ENC_IN_MTU_MIN: MtuSize = 300;
type Version = u32;
const LHDC_ENC_IN_VERSION_1: Version = 1;
type ErrorCode = i32;
const LHDC_ENC_IN_FRET_CODEC_NOT_READY: ErrorCode = -8;
const LHDC_ENC_IN_FRET_SUCCESS: ErrorCode = 0;

#[derive(Debug, Error)]
pub enum Error {
    #[error("Buffer too small")]
    BufTooSmall,
    #[error("Codec not ready")]
    CodecNotReady,
    #[error("Invalid codec")]
    InvalidCodec,
    #[error("Invalid Input Param")]
    InvalidInputParam,
    #[error("InvalidVersion: {0}")]
    InvalidVersion(u32),
    #[error(transparent)]
    Context(#[from] crate::enc::context::Error),
    #[error(transparent)]
    Process(#[from] crate::enc::process::Error),
}

pub type Result<T> = std::result::Result<T, Error>;

pub struct AbrVbrState {
    pub abr_table: &'static [u32],
    pub abr_table_index: usize,
    pub abr_default_bitrate_inx: u32,
    pub abr_max_bitrate_inx: u32,
    pub up_bitrate_cnt: u32,
    pub up_bitrate_sum: u32,
    pub dn_bitrate_cnt: u32,
    pub dn_bitrate_sum: u32,
    pub lless_up_bitrate_sum: u32,
    pub lless_dn_bitrate_sum: u32,
    pub lless_up_bitrate_cnt: u32,
    pub lless_dn_bitrate_cnt: u32,
    pub lless_up_check_bitrate_cnt: u32,
    pub lless_dn_check_bitrate_cnt: u32,
    pub lless_up_rate_time_cnt: u32,
    pub lless_dn_rate_time_cnt: u32,
    pub lless_up_lossy_ratio_th: u32,
    pub lless_dn_lossless_ratio_th: u32,
    pub is_lless_enabled: u32,
    pub is_lless_on: u32,
    pub is_lless_raw: u32,
}

impl Default for AbrVbrState {
    fn default() -> Self {
        Self::new()
    }
}

impl AbrVbrState {
    pub fn new() -> Self {
        Self {
            abr_table: &ABR_TABLE_48K_50F,
            abr_table_index: ABR_TABLE_48K_50F.len() - 1,
            abr_default_bitrate_inx: LHDC_ENC_IN_QUALITY_LOW,
            abr_max_bitrate_inx: LHDC_ENC_IN_QUALITY_MAX_BITRATE,
            up_bitrate_cnt: 0,
            up_bitrate_sum: 0,
            dn_bitrate_cnt: 0,
            dn_bitrate_sum: 0,
            lless_up_bitrate_sum: 0,
            lless_dn_bitrate_sum: 0,
            lless_up_bitrate_cnt: 0,
            lless_dn_bitrate_cnt: 0,
            lless_up_check_bitrate_cnt: 0,
            lless_dn_check_bitrate_cnt: 0,
            lless_up_rate_time_cnt: VBR_UP_RATE_TIME_CNT,
            lless_dn_rate_time_cnt: VBR_DOWN_RATE_TIME_CNT,
            lless_up_lossy_ratio_th: VBR_UP_LOSSY_RATIO_THRESHOLD,
            lless_dn_lossless_ratio_th: VBR_DOWN_LOSSLESS_RATIO_THRESHOLD,
            is_lless_enabled: 0,
            is_lless_on: 0,
            is_lless_raw: 0,
        }
    }

    pub fn configure_table(&mut self, sample_rate: u32, is_lless_enabled: bool) {
        self.abr_table = if is_lless_enabled {
            &ABR_TABLE_LLESS_50F
        } else {
            match sample_rate {
                44100 => &ABR_TABLE_44K_50F,
                96000 => &ABR_TABLE_96K_50F,
                192000 => &ABR_TABLE_192K_50F,
                _ => &ABR_TABLE_48K_50F,
            }
        };
        self.abr_table_index = self.abr_table.len() - 1;
        self.reset_counters();
    }

    pub fn reset_to_default_stage(&mut self) {
        self.abr_table_index = self
            .abr_table
            .iter()
            .position(|&inx| inx >= self.abr_default_bitrate_inx)
            .unwrap_or(self.abr_table.len() - 1);
        self.reset_abr_counters();
    }

    pub fn reset_abr_counters(&mut self) {
        self.up_bitrate_cnt = 0;
        self.up_bitrate_sum = 0;
        self.dn_bitrate_cnt = 0;
        self.dn_bitrate_sum = 0;
    }

    pub fn reset_vbr_up_counters(&mut self) {
        self.lless_up_bitrate_sum = 0;
        self.lless_up_bitrate_cnt = 0;
        self.lless_up_check_bitrate_cnt = 0;
    }

    pub fn reset_vbr_dn_counters(&mut self) {
        self.lless_dn_bitrate_sum = 0;
        self.lless_dn_bitrate_cnt = 0;
        self.lless_dn_check_bitrate_cnt = 0;
    }

    pub fn reset_counters(&mut self) {
        self.reset_abr_counters();
        self.reset_vbr_up_counters();
        self.reset_vbr_dn_counters();
    }
}

pub fn is_lossless_supported(sample_rate: u32, bits_per_sample: u32) -> bool {
    matches!(sample_rate, 44100 | 48000 | 96000)
        && matches!(bits_per_sample, 16 | 24)
        && !(sample_rate == 96000 && bits_per_sample == 16)
}

pub fn select_bitrate_table(
    sample_rate: u32,
    bits_per_sample: u32,
    is_lless_enabled: bool,
) -> &'static [u32] {
    if is_lless_enabled && bits_per_sample == 24 {
        match sample_rate {
            44100 => &g_bitrate_table_lless24_44k,
            96000 => &g_bitrate_table_lless24_96k,
            _ => &g_bitrate_table_lless24_48k,
        }
    } else {
        match sample_rate {
            44100 => &g_bitrate_table_44k,
            96000 => &g_bitrate_table_96k,
            192000 => &g_bitrate_table_192k,
            _ => &g_bitrate_table_48k,
        }
    }
}

pub struct Parameters {
    pub version: u32,
    pub sample_rate: u32,
    pub bits_per_sample: u32,
    pub bits_per_sample_ui: u32,
    pub last_bitrate: u32,
    pub target_bitrate_bps: u32,
    pub quality_status: u32,
    pub actual_bitrate: u32,
    pub max_bitrate_inx: u32,
    pub min_bitrate_inx: u32,
    pub samples_per_frame: u32,
    pub frame_duration: u32,
    pub max_frame_per_packet: u32,
    pub frame_per_packet: u32,
    pub host_mtu_size: u32,
    pub target_mtu_size: u32,
    pub encode_interval: u32,
    pub encoded_frame_size: u32,
    pub max_frame_per_interval: u32,
    pub update_frame_info: bool,
    pub pending_lossless_on: Option<bool>,
    pub pending_lossless_raw: Option<bool>,
    pub lhdc_enc: Context,
    pub input_cbuf: CircularBuffer,
    pub enc_in_buf: Box<[i32]>,
    pub enc_out_buf: Box<[i32]>,
    // TODO(b/454096420) privatize through API
    pub bitrate_table: &'static [u32],
    pub abr: AbrVbrState,
}

impl Parameters {
    pub fn new(version: u32) -> Result<Self> {
        // Stereo
        let ch_num = 2;
        if version != LHDC_ENC_IN_VERSION_1 {
            error!("Invalid version ({version})!");
            return Err(Error::InvalidVersion(version));
        }
        let mut lhdc_enc = Context::new(ch_num, 192000, 50, LHDC_ENC_MODE_OPTION_0)?;
        lhdc_enc.set_version(version as usize)?;
        let last_bitrate = g_bitrate_table_44k[LHDC_ENC_IN_QUALITY_LOW as usize];

        Ok(Self {
            version,
            sample_rate: LHDC_ENC_IN_SR_48000HZ,
            bits_per_sample: LHDC_ENC_IN_SMPL_FMT_S24,
            quality_status: LHDC_ENC_IN_QUALITY_LOW,
            last_bitrate,
            target_bitrate_bps: last_bitrate * 1000,
            actual_bitrate: last_bitrate * 1000,
            max_bitrate_inx: LHDC_ENC_IN_QUALITY_MAX_BITRATE,
            min_bitrate_inx: LHDC_ENC_IN_QUALITY_LOW0,
            frame_duration: LHDC_ENC_IN_FRAME_5MS,
            host_mtu_size: LHDC_ENC_IN_MTU_2MBPS,
            encode_interval: LHDC_ENC_IN_INTERVAL_20MS,
            lhdc_enc,
            input_cbuf: CircularBuffer::new(MAX_QUEUE_FRAMES * MAX_ENC_FRAME_SAMPLE * ch_num),
            enc_in_buf: copybox(0, MAX_ENC_FRAME_SAMPLE * ch_num),
            enc_out_buf: copybox(0, MAX_ENC_FRAME_SAMPLE * ch_num),
            // Intended to be initialized later, were default zero initialized in original codebase
            bitrate_table: &g_bitrate_table_44k,
            bits_per_sample_ui: 0,
            encoded_frame_size: 0,
            frame_per_packet: 0,
            max_frame_per_packet: 0,
            samples_per_frame: 0,
            target_mtu_size: 0,
            update_frame_info: false,
            pending_lossless_on: None,
            pending_lossless_raw: None,
            max_frame_per_interval: 0,
            abr: AbrVbrState::new(),
        })
    }
}

pub const LHDC_ENC_MODE_OPTION_0: Mode = 0;
pub type Mode = u32;

fn lhdcv5_encoder_cal_frame_size_and_frames_in_packet(handle: &mut Parameters) -> i32 {
    if handle.bits_per_sample_ui != LHDC_ENC_IN_SMPL_FMT_S16
        && handle.bits_per_sample_ui != LHDC_ENC_IN_SMPL_FMT_S24
    {
        error!("Invalid bits per sample ({})!", handle.bits_per_sample_ui);
        return LHDC_ENC_IN_FRET_CODEC_NOT_READY;
    }
    if handle.frame_duration == LHDC_ENC_IN_FRAME_5MS {
        match handle.sample_rate {
            44100 => {
                if handle.samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_44100KHZ {
                    error!("Invalid samples per frame ({})!", handle.samples_per_frame);
                    return LHDC_ENC_IN_FRET_CODEC_NOT_READY;
                }
            }
            48000 => {
                if handle.samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_48000KHZ {
                    error!("Invalid samples per frame ({})!", handle.samples_per_frame);
                    return LHDC_ENC_IN_FRET_CODEC_NOT_READY;
                }
            }
            96000 => {
                if handle.samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_96000KHZ {
                    error!("Invalid samples per frame ({})!", handle.samples_per_frame);
                    return LHDC_ENC_IN_FRET_CODEC_NOT_READY;
                }
            }
            192000 => {
                if handle.samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_192000KHZ {
                    error!("Invalid samples per frame ({})!", handle.samples_per_frame);
                    return LHDC_ENC_IN_FRET_CODEC_NOT_READY;
                }
            }
            _ => {
                error!("Invalid samples per frame ({})!", handle.samples_per_frame);
                return LHDC_ENC_IN_FRET_CODEC_NOT_READY;
            }
        }
    } else {
        error!("Invalid frame duration ({})!", handle.frame_duration);
        return LHDC_ENC_IN_FRET_CODEC_NOT_READY;
    }
    if handle.encode_interval != LHDC_ENC_IN_INTERVAL_10MS
        && handle.encode_interval != LHDC_ENC_IN_INTERVAL_20MS
    {
        error!("Invalid encode interval ({})!", handle.encode_interval);
        return LHDC_ENC_IN_FRET_CODEC_NOT_READY;
    }
    if handle.host_mtu_size < LHDC_ENC_IN_MTU_MIN || handle.host_mtu_size > LHDC_ENC_IN_MTU_MAX {
        error!("Invalid AVDTP MTU ({})!", handle.host_mtu_size);
        return LHDC_ENC_IN_FRET_CODEC_NOT_READY;
    }
    let bytes_per_sample: u32 = handle.bits_per_sample_ui.wrapping_div(8).wrapping_mul(2);
    let bytes_per_frame: u32 = handle.samples_per_frame.wrapping_mul(bytes_per_sample);
    debug!(
        "sampleRate({}) samples_per_frame({}) bits_per_sample({}) => bytes_per_pcm_frame({})",
        handle.sample_rate, handle.samples_per_frame, handle.bits_per_sample_ui, bytes_per_frame
    );
    let target_bytes_per_second: u32 = handle.actual_bitrate.wrapping_div(8);
    debug!(
        "target_bitrate({} kbps) actual_bitrate({})",
        handle.last_bitrate, handle.actual_bitrate,
    );
    let bytes_per_second: u32 = handle.sample_rate.wrapping_mul(bytes_per_sample);
    let compress_rate: f32 = target_bytes_per_second as f32 / bytes_per_second as f32;
    let max_output_bytes_per_frame: f32 = bytes_per_frame as f32 * compress_rate;
    let bytes_per_tick: u32 = handle
        .sample_rate
        .wrapping_mul(bytes_per_sample)
        .wrapping_mul(handle.encode_interval)
        .wrapping_div(1000);
    let frames_per_tick: u32 = (bytes_per_tick as f32 / bytes_per_frame as f32 + 0.5f32) as u32;
    debug!(
        "pcm_frames_per_tick({}) encode_interval_ms({}) frame_duration({})",
        frames_per_tick, handle.encode_interval, handle.frame_duration,
    );
    let max_output_bytes_per_tick: u32 =
        (max_output_bytes_per_frame * frames_per_tick as f32) as u32;
    let mut packet_per_tick: u32 = max_output_bytes_per_tick.wrapping_div(handle.host_mtu_size);
    packet_per_tick = if packet_per_tick == 0 {
        1
    } else {
        packet_per_tick
    };
    handle.frame_per_packet = frames_per_tick.wrapping_div(packet_per_tick).max(1);
    let max_mtu_limit: u32 = handle.host_mtu_size;
    let effective_frame_bytes = handle.max_frame_bytes() as f32;
    while handle.frame_per_packet > 1
        && effective_frame_bytes * handle.frame_per_packet as f32 > max_mtu_limit as f32
    {
        handle.frame_per_packet -= 1;
    }
    handle.max_frame_per_packet = handle.frame_per_packet;
    if (max_output_bytes_per_frame * handle.frame_per_packet as f32) < handle.host_mtu_size as f32 {
        handle.target_mtu_size = max_output_bytes_per_frame as u32;
    } else {
        handle.target_mtu_size = handle.host_mtu_size.wrapping_div(handle.frame_per_packet);
    }
    debug!(
        "mtu({}), encoded_frame_size({}) => encoded_frame_per_packet({})",
        handle.host_mtu_size, handle.encoded_frame_size, handle.frame_per_packet,
    );
    LHDC_ENC_IN_FRET_SUCCESS
}

fn read_i32_bits(input: &mut &[u8], bytes: usize) -> i32 {
    let smear = (4 - bytes) * 8;
    let mut raw = [0; 4];
    raw[..bytes].copy_from_slice(&input[..bytes]);
    *input = &input[bytes..];
    i32::from_le_bytes(raw) << smear >> smear
}

fn lhdcv5_encoder_deinterleave24(mut in_0: &[u8], out: &mut [i32], out_samples: usize) {
    let left: usize = 0;
    let right: usize = out_samples;
    for i in 0..out_samples {
        out[left + i] = read_i32_bits(&mut in_0, 3);
        out[right + i] = read_i32_bits(&mut in_0, 3);
    }
}

fn lhdcv5_encoder_deinterleave16(mut in_0: &[u8], out: &mut [i32], out_samples: usize) {
    let left: usize = 0;
    let right: usize = out_samples;
    for i in 0..out_samples {
        out[left + i] = read_i32_bits(&mut in_0, 2);
        out[right + i] = read_i32_bits(&mut in_0, 2);
    }
}

impl Parameters {
    pub fn init(
        &mut self,
        sampling_freq: u32,
        bits_per_sample: u32,
        bitrate_inx: u32,
        frame_duration: u32,
        mtu: u32,
        interval: u32,
    ) -> Result<()> {
        self.init_with_lossless(
            sampling_freq,
            bits_per_sample,
            bitrate_inx,
            frame_duration,
            mtu,
            interval,
            false,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn init_with_lossless(
        &mut self,
        sampling_freq: u32,
        bits_per_sample: u32,
        bitrate_inx: u32,
        frame_duration: u32,
        mtu: u32,
        interval: u32,
        is_lossless_enable: bool,
    ) -> Result<()> {
        let ch_num: u32 = 2;
        let mut samples_per_frame: i32 = 0;
        let mut tmp_bitrate_inx: u32 = 0;
        if self.version != LHDC_ENC_IN_VERSION_1 {
            error!("Invalid version ({})!", self.version);
            return Err(Error::InvalidCodec);
        }
        if sampling_freq != LHDC_ENC_IN_SR_44100HZ
            && sampling_freq != LHDC_ENC_IN_SR_48000HZ
            && sampling_freq != LHDC_ENC_IN_SR_96000HZ
            && sampling_freq != LHDC_ENC_IN_SR_192000HZ
        {
            error!("Invalid sampling frequency ({sampling_freq})");
            return Err(Error::InvalidInputParam);
        }
        if bits_per_sample != LHDC_ENC_IN_SMPL_FMT_S16
            && bits_per_sample != LHDC_ENC_IN_SMPL_FMT_S24
        {
            error!("Invalid bits per sample ({bits_per_sample})!");
            return Err(Error::InvalidInputParam);
        }
        if bitrate_inx > LHDC_ENC_IN_QUALITY_AUTO {
            error!("Invalid bit rate (index) ({bitrate_inx})");
            return Err(Error::InvalidInputParam);
        }
        if frame_duration != 25 && frame_duration != LHDC_ENC_IN_FRAME_5MS {
            error!("Invalid frame duration ({frame_duration})!");
            return Err(Error::InvalidInputParam);
        }
        if !(LHDC_ENC_IN_MTU_MIN..=LHDC_ENC_IN_MTU_MAX).contains(&mtu) {
            error!("Invalid MTU ({mtu})");
            return Err(Error::InvalidInputParam);
        }
        if interval != LHDC_ENC_IN_INTERVAL_10MS && interval != LHDC_ENC_IN_INTERVAL_20MS {
            error!("Invalid encode interval ({interval})!");
            return Err(Error::InvalidInputParam);
        }
        if self.min_bitrate_inx > LHDC_ENC_IN_QUALITY_LOW {
            error!("Error, min bit rate (index) ({})", self.min_bitrate_inx);
            return Err(Error::CodecNotReady);
        }
        if self.max_bitrate_inx < LHDC_ENC_IN_QUALITY_LOW
            || self.max_bitrate_inx > LHDC_ENC_IN_QUALITY_MAX_BITRATE
        {
            error!("Error, max bit rate (index) ({})", self.max_bitrate_inx);
            return Err(Error::CodecNotReady);
        }
        if self.min_bitrate_inx > self.max_bitrate_inx {
            error!(
                "Error, min and max bit rate (index) ({}) ({})",
                self.min_bitrate_inx, self.max_bitrate_inx,
            );
            return Err(Error::CodecNotReady);
        }

        let lossless_capable = is_lossless_supported(sampling_freq, bits_per_sample);
        let active = is_lossless_enable && lossless_capable;
        self.abr.is_lless_enabled = if is_lossless_enable { 1 } else { 0 };
        self.abr.is_lless_raw = 0;
        self.abr.configure_table(sampling_freq, active);
        self.bitrate_table = select_bitrate_table(sampling_freq, bits_per_sample, active);
        self.quality_status = bitrate_inx;
        if bitrate_inx < LHDC_ENC_IN_QUALITY_AUTO {
            tmp_bitrate_inx = bitrate_inx.clamp(self.min_bitrate_inx, self.max_bitrate_inx);
            self.last_bitrate = self.bitrate_table[tmp_bitrate_inx as usize];
            self.quality_status = tmp_bitrate_inx;
        } else if bitrate_inx == LHDC_ENC_IN_QUALITY_AUTO {
            tmp_bitrate_inx = self
                .abr
                .abr_default_bitrate_inx
                .clamp(self.min_bitrate_inx, self.max_bitrate_inx);
            self.last_bitrate = self.bitrate_table[tmp_bitrate_inx as usize];
            self.abr.reset_to_default_stage();
        }
        let lless_on = is_lossless_enable
            && lossless_capable
            && bitrate_inx != LHDC_ENC_IN_QUALITY_AUTO
            && tmp_bitrate_inx >= LHDC_ENC_IN_QUALITY_HIGH;
        self.abr.is_lless_on = if lless_on { 1 } else { 0 };

        info!("target bitrate[{}]:{}", tmp_bitrate_inx, self.last_bitrate);
        self.sample_rate = sampling_freq;
        self.bits_per_sample_ui = bits_per_sample;
        self.bits_per_sample = bits_per_sample;
        self.frame_duration = frame_duration;
        self.host_mtu_size = mtu;
        self.encode_interval = interval;
        self.max_frame_per_interval = interval.wrapping_mul(10).wrapping_div(frame_duration);
        self.input_cbuf.reset();
        self.lhdc_enc.lossless_enable = is_lossless_enable && lossless_capable;
        self.lhdc_enc.lossless_on = lless_on;
        self.lhdc_enc.lossless_raw = false;
        self.lhdc_enc.host_mtu = mtu;
        self.target_bitrate_bps = self.last_bitrate.wrapping_mul(1000);
        self.pending_lossless_on = None;
        self.pending_lossless_raw = None;
        lhdc_enc_init(
            ch_num as i32,
            self.bits_per_sample as i32,
            sampling_freq as i32,
            frame_duration as i32,
            self.target_bitrate_bps as libc::c_int,
            &mut self.lhdc_enc,
        )?;
        lhdc_enc_get_samples_per_frame(&mut samples_per_frame, &mut self.lhdc_enc);
        self.samples_per_frame = samples_per_frame as _;
        if self.frame_duration == LHDC_ENC_IN_FRAME_5MS {
            match self.sample_rate {
                44100 => {
                    if self.samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_44100KHZ {
                        error!("Invalid samples per frame ({})!", self.samples_per_frame);
                        return Err(Error::CodecNotReady);
                    }
                }
                48000 => {
                    if self.samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_48000KHZ {
                        error!("Invalid samples per frame ({})!", self.samples_per_frame);
                        return Err(Error::CodecNotReady);
                    }
                }
                96000 => {
                    if self.samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_96000KHZ {
                        error!("Invalid samples per frame ({})!", self.samples_per_frame);
                        return Err(Error::CodecNotReady);
                    }
                }
                192000 => {
                    if self.samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_192000KHZ {
                        error!("Invalid samples per frame ({})!", self.samples_per_frame);
                        return Err(Error::CodecNotReady);
                    }
                }
                _ => {
                    error!("Invalid sample rate ({})!", self.sample_rate);
                    return Err(Error::CodecNotReady);
                }
            }
        } else {
            error!("Invalid frame duration ({})!", self.frame_duration);
            return Err(Error::CodecNotReady);
        }
        self.refresh_frame_size()?;
        lhdcv5_encoder_cal_frame_size_and_frames_in_packet(self);
        info!("Init Encoder: [sampleRate={} bit_per_sample={} bitrate={} samples_per_frame={} mtu={} encoded_frame_size={} encode_interval={} frame_duration={} frame_per_packet={} max_frame_per_interval={}",
            self.sample_rate,
            self.bits_per_sample,
            self.last_bitrate,
            self.samples_per_frame,
            self.host_mtu_size,
            self.encoded_frame_size,
            self.encode_interval,
            self.frame_duration,
            self.frame_per_packet,
            self.max_frame_per_interval,
        );
        Ok(())
    }

    fn max_frame_bytes(&self) -> usize {
        let enc = &self.lhdc_enc;
        let normal = self.encoded_frame_size as usize;
        if enc.lossless_on && enc.lossless_raw {
            if let Some(ll) = &enc.lossless_enc {
                let raw = 2 + 2 * ll.raw_channel_bytes();
                if raw <= self.host_mtu_size as usize {
                    return normal.max(raw);
                }
            }
        }
        normal
    }

    fn refresh_frame_size(&mut self) -> Result<()> {
        // Reserve the header and give both channels equal payloads.
        let limit = ((self.host_mtu_size - 2) / 2) as i32;
        let enc = &mut self.lhdc_enc;
        if enc.hdr_s.enc_frm_len_provided > limit {
            if lhdc_enc_lossy_frame_length_program(limit, &mut enc.ebuffer) < 0 {
                return Err(Error::CodecNotReady);
            }
            enc.hdr_s.enc_frm_len_provided = limit;
        }
        let mut encoded_frame_size = 0;
        lhdc_enc_get_encoded_frame_size(&mut encoded_frame_size, &mut self.lhdc_enc);
        self.encoded_frame_size = encoded_frame_size as _;
        self.actual_bitrate = self
            .encoded_frame_size
            .wrapping_mul(8)
            .wrapping_mul(LHDC_ENC_IN_FRAME_1S)
            .wrapping_div(self.frame_duration);
        if self.sample_rate == LHDC_ENC_IN_SR_44100HZ {
            self.actual_bitrate = (self.actual_bitrate as f32 * 0.91875f64 as f32) as u32;
        }
        self.update_frame_info = false;
        Ok(())
    }

    pub fn set_lossless_on(&mut self, on: bool) {
        let allow = on && self.lhdc_enc.lossless_enable;
        self.abr.is_lless_on = if allow { 1 } else { 0 };
        self.lhdc_enc.lossless_on = allow;
        self.pending_lossless_on = None;
    }

    pub fn apply_or_defer_lossless_on(&mut self, on: bool) {
        let allow = on && self.lhdc_enc.lossless_enable;
        if !self.lhdc_enc.lossless_enable || self.input_cbuf.is_empty() {
            let prev = self.lhdc_enc.lossless_on;
            self.set_lossless_on(allow);
            if prev != allow
                && self.lhdc_enc.lossless_raw
                && self.samples_per_frame > 0
                && !self.update_frame_info
            {
                let _ = lhdcv5_encoder_cal_frame_size_and_frames_in_packet(self);
            }
        } else {
            self.pending_lossless_on = Some(allow);
        }
    }

    pub fn set_lossless_enable(&mut self, enabled: bool) -> Result<()> {
        if self.abr.is_lless_enabled == u32::from(enabled) {
            return Ok(());
        }
        self.abr.is_lless_enabled = if enabled { 1 } else { 0 };
        let capable = is_lossless_supported(self.sample_rate, self.bits_per_sample);
        let active = enabled && capable;
        self.lhdc_enc.lossless_enable = active;

        let cur_inx = lhdcv5_encoder_get_bitrate_inx(self.last_bitrate, self.bitrate_table)
            .unwrap_or(LHDC_ENC_IN_QUALITY_LOW)
            .min(LHDC_ENC_IN_QUALITY_MAX_BITRATE);
        self.bitrate_table = select_bitrate_table(self.sample_rate, self.bits_per_sample, active);
        self.abr.configure_table(self.sample_rate, active);

        if !active {
            self.set_lossless_on(false);
            self.abr.is_lless_raw = 0;
            self.lhdc_enc.lossless_raw = false;
            self.pending_lossless_raw = None;
        } else if self.quality_status != LHDC_ENC_IN_QUALITY_AUTO
            && cur_inx >= LHDC_ENC_IN_QUALITY_HIGH
        {
            self.apply_or_defer_lossless_on(true);
        }

        let new_bitrate = self.bitrate_table[cur_inx as usize];
        let new_bps = new_bitrate.wrapping_mul(1000);
        if new_bitrate != self.last_bitrate || new_bps != self.target_bitrate_bps {
            self.last_bitrate = new_bitrate;
            self.target_bitrate_bps = new_bps;
            self.update_frame_info = true;
        }
        Ok(())
    }

    pub fn set_lossless_raw_enable(&mut self, enabled: bool) {
        if !self.lhdc_enc.lossless_enable || self.input_cbuf.is_empty() {
            let prev = self.lhdc_enc.lossless_raw;
            self.abr.is_lless_raw = if enabled { 1 } else { 0 };
            self.lhdc_enc.lossless_raw = enabled;
            self.pending_lossless_raw = None;
            if prev != enabled
                && self.lhdc_enc.lossless_on
                && self.samples_per_frame > 0
                && !self.update_frame_info
            {
                let _ = lhdcv5_encoder_cal_frame_size_and_frames_in_packet(self);
            }
        } else {
            self.pending_lossless_raw = Some(enabled);
        }
    }

    pub fn set_current_mtu(&mut self, mtu: u32) -> Result<()> {
        if !(LHDC_ENC_IN_MTU_MIN..=LHDC_ENC_IN_MTU_MAX).contains(&mtu) {
            return Err(Error::InvalidInputParam);
        }
        if !self.input_cbuf.is_empty()
            && self.input_cbuf.len() + self.max_frame_bytes() > mtu as usize
        {
            return Err(Error::CodecNotReady);
        }
        self.host_mtu_size = mtu;
        self.lhdc_enc.host_mtu = mtu;
        self.update_frame_info = true;
        if lhdcv5_encoder_cal_frame_size_and_frames_in_packet(self) != LHDC_ENC_IN_FRET_SUCCESS {
            return Err(Error::CodecNotReady);
        }
        Ok(())
    }
}
pub fn lhdcv5_encoder_get_bitrate(bitrate_inx: u32, bitrate_table: &[u32]) -> Result<u32> {
    if bitrate_inx >= bitrate_table.len() as _ {
        error!("Input bit rate (index) is out of range ({})!", bitrate_inx);
        return Err(Error::InvalidInputParam);
    }
    Ok(bitrate_table[bitrate_inx as usize])
}

pub fn lhdcv5_encoder_get_bitrate_inx(bitrate: u32, bitrate_table: &[u32]) -> Result<u32> {
    let mut index: u32 = 0;
    if bitrate > bitrate_table[bitrate_table.len() - 1] {
        return Err(Error::InvalidInputParam);
    }
    while index < bitrate_table.len() as _ {
        if bitrate_table[index as usize] >= bitrate {
            break;
        }
        index = index.wrapping_add(1);
    }
    Ok(index)
}

pub fn lhdcv5_encoder_set_target_bitrate_inx(
    lhdc: &mut Parameters,
    bitrate_inx: u32,
) -> Result<()> {
    if bitrate_inx > LHDC_ENC_IN_QUALITY_MAX_BITRATE {
        error!("Input parameter is invalid ({bitrate_inx})!");
        return Err(Error::InvalidInputParam);
    }
    let target_bitrate = lhdcv5_encoder_get_bitrate(bitrate_inx, lhdc.bitrate_table)?;
    let target_bps = target_bitrate.wrapping_mul(1000);
    if target_bitrate != lhdc.last_bitrate || target_bps != lhdc.target_bitrate_bps {
        lhdc.last_bitrate = target_bitrate;
        lhdc.target_bitrate_bps = target_bps;
        lhdc.update_frame_info = true;
    }
    info!(
        "set target bitrate succeed (index:{}, bitrate:{})!",
        bitrate_inx, lhdc.last_bitrate
    );
    Ok(())
}

pub fn lhdcv5_encoder_set_bitrate_bps(lhdc: &mut Parameters, bitrate_bps: u32) -> Result<u32> {
    if bitrate_bps == 0 {
        return Err(Error::InvalidInputParam);
    }
    let min_bps = lhdc.bitrate_table[lhdc.min_bitrate_inx as usize].saturating_mul(1000);
    let max_bps = lhdc.bitrate_table[lhdc.max_bitrate_inx as usize].saturating_mul(1000);
    let clamped_bps = bitrate_bps.clamp(min_bps, max_bps);
    let clamped_kbps = clamped_bps.saturating_add(500) / 1000;

    if clamped_bps != lhdc.target_bitrate_bps || clamped_kbps != lhdc.last_bitrate {
        lhdc.target_bitrate_bps = clamped_bps;
        lhdc.last_bitrate = clamped_kbps;
        lhdc.update_frame_info = true;
    }

    let lless_min_bps = lhdc.bitrate_table[LHDC_ENC_IN_QUALITY_HIGH as usize].saturating_mul(1000);
    let want_lless = lhdc.abr.is_lless_enabled == 1
        && lhdc.lhdc_enc.lossless_enable
        && clamped_bps >= lless_min_bps;
    lhdc.apply_or_defer_lossless_on(want_lless);
    Ok(clamped_bps)
}

pub fn lhdcv5_encoder_set_max_bitrate_inx(
    lhdc: &mut Parameters,
    max_bitrate_inx: u32,
) -> Result<()> {
    if !(LHDC_ENC_IN_QUALITY_LOW..=LHDC_ENC_IN_QUALITY_MAX_BITRATE).contains(&max_bitrate_inx) {
        error!("Input MAX. bit rate (index) is invalid ({max_bitrate_inx})");
        return Err(Error::InvalidInputParam);
    }
    if max_bitrate_inx != lhdc.max_bitrate_inx {
        lhdc.max_bitrate_inx = max_bitrate_inx;
        if lhdc.quality_status < LHDC_ENC_IN_QUALITY_AUTO
            && lhdc.quality_status > lhdc.max_bitrate_inx
        {
            // savitech: for downgrade target bitrate limited by max bitrate
            lhdc.quality_status = lhdc.max_bitrate_inx;
        }
        let upd_max_bitrate = lhdcv5_encoder_get_bitrate(lhdc.max_bitrate_inx, lhdc.bitrate_table)?;
        let upd_max_bps = upd_max_bitrate.saturating_mul(1000);
        info!(
            "set_max_bitrate: current bitrate ({}) vs. upd_max_bitrate ({})",
            lhdc.last_bitrate, upd_max_bitrate,
        );
        if lhdc.target_bitrate_bps > upd_max_bps || lhdc.last_bitrate > upd_max_bitrate {
            // savitech: for downgrade target bitrate limited by max bitrate
            let max_bitrate_inx = lhdc.max_bitrate_inx;
            lhdcv5_encoder_set_target_bitrate_inx(lhdc, max_bitrate_inx)?;
            let want_lless = lhdc.lhdc_enc.lossless_enable
                && (lhdc.quality_status != LHDC_ENC_IN_QUALITY_AUTO || lhdc.abr.is_lless_on == 1)
                && max_bitrate_inx >= LHDC_ENC_IN_QUALITY_HIGH;
            lhdc.apply_or_defer_lossless_on(want_lless);
        }
    }
    Ok(())
}

pub fn lhdcv5_encoder_set_min_bitrate_inx(
    lhdc: &mut Parameters,
    min_bitrate_inx: u32,
) -> Result<()> {
    if min_bitrate_inx > LHDC_ENC_IN_QUALITY_LOW {
        error!("Error, min bit rate(index) ({min_bitrate_inx})");
        return Err(Error::InvalidInputParam);
    }
    if min_bitrate_inx != lhdc.min_bitrate_inx {
        lhdc.min_bitrate_inx = min_bitrate_inx;
        if lhdc.quality_status < LHDC_ENC_IN_QUALITY_AUTO
            && lhdc.quality_status < lhdc.min_bitrate_inx
        {
            lhdc.quality_status = lhdc.min_bitrate_inx;
        }
        let upd_min_bitrate = lhdcv5_encoder_get_bitrate(lhdc.min_bitrate_inx, lhdc.bitrate_table)?;
        let upd_min_bps = upd_min_bitrate.saturating_mul(1000);
        info!(
            "set_min_bitrate: current bitrate ({}) vs. upd_min_bitrate ({})",
            lhdc.last_bitrate, upd_min_bitrate,
        );
        if lhdc.target_bitrate_bps < upd_min_bps || lhdc.last_bitrate < upd_min_bitrate {
            let min_bitrate_inx = lhdc.min_bitrate_inx;
            lhdcv5_encoder_set_target_bitrate_inx(lhdc, min_bitrate_inx)?;
            let want_lless = lhdc.lhdc_enc.lossless_enable
                && (lhdc.quality_status != LHDC_ENC_IN_QUALITY_AUTO || lhdc.abr.is_lless_on == 1)
                && min_bitrate_inx >= LHDC_ENC_IN_QUALITY_HIGH;
            lhdc.apply_or_defer_lossless_on(want_lless);
        }
    }
    Ok(())
}

pub fn lhdcv5_encoder_get_frame_len(lhdc: &Parameters) -> Result<u32> {
    if lhdc.frame_duration == LHDC_ENC_IN_FRAME_5MS {
        match lhdc.sample_rate {
            44100 => {
                if lhdc.samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_44100KHZ {
                    error!("Invalid samples per frame ({})!", lhdc.samples_per_frame);
                    return Err(Error::CodecNotReady);
                }
            }
            48000 => {
                if lhdc.samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_48000KHZ {
                    error!("Invalid samples per frame ({})!", lhdc.samples_per_frame);
                    return Err(Error::CodecNotReady);
                }
            }
            96000 => {
                if lhdc.samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_96000KHZ {
                    error!("Invalid samples per frame ({})!", lhdc.samples_per_frame);
                    return Err(Error::CodecNotReady);
                }
            }
            192000 => {
                if lhdc.samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_192000KHZ {
                    error!("Invalid samples per frame ({})!", lhdc.samples_per_frame);
                    return Err(Error::CodecNotReady);
                }
            }
            _ => {
                error!("Invalid sample rate ({})!", lhdc.sample_rate);
                return Err(Error::CodecNotReady);
            }
        }
    } else {
        error!("Invalid frame duration ({})!", lhdc.frame_duration);
        return Err(Error::CodecNotReady);
    }
    Ok(lhdc.samples_per_frame)
}

pub fn lhdcv5_encoder_encode(
    lhdc: &mut Parameters,
    in_0: &[u8],
    out: &mut [u8],
    written_bytes: &mut u32,
    out_frames: &mut u32,
) -> Result<()> {
    let ch_num: u32 = 2;
    let mut out_frames_cnt: u32 = 0;
    let mut encoded_bytes: i32 = 0;

    *out_frames = 0;
    *written_bytes = 0;
    if lhdc.version != LHDC_ENC_IN_VERSION_1 {
        error!("Invalid version ({})!", lhdc.version);
        return Err(Error::InvalidCodec);
    }
    let samples_per_frame = lhdc.samples_per_frame;
    if lhdc.frame_duration == LHDC_ENC_IN_FRAME_5MS {
        match lhdc.sample_rate {
            44100 => {
                if samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_44100KHZ {
                    error!("Invalid samples per frame ({})!", samples_per_frame);
                    return Err(Error::CodecNotReady);
                }
            }
            48000 => {
                if samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_48000KHZ {
                    error!("Invalid samples per frame ({samples_per_frame})!");
                    return Err(Error::CodecNotReady);
                }
            }
            96000 => {
                if samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_96000KHZ {
                    error!("Invalid samples per frame ({samples_per_frame})!");
                    return Err(Error::CodecNotReady);
                }
            }
            192000 => {
                if samples_per_frame != LHDC_ENC_IN_SAMPLE_FRAME_5MS_192000KHZ {
                    error!("Invalid samples per frame ({samples_per_frame})!");
                    return Err(Error::CodecNotReady);
                }
            }
            _ => {
                error!("Invalid sample rate ({})!", lhdc.sample_rate);
                return Err(Error::CodecNotReady);
            }
        }
    } else {
        error!("Invalid frame duration ({})!", lhdc.frame_duration);
        return Err(Error::CodecNotReady);
    }
    if lhdc.input_cbuf.is_empty() {
        let mut recalc_fpp = false;
        if let Some(ll_raw) = lhdc.pending_lossless_raw.take() {
            lhdc.abr.is_lless_raw = if ll_raw { 1 } else { 0 };
            lhdc.lhdc_enc.lossless_raw = ll_raw;
            recalc_fpp = true;
        }
        if let Some(ll_on) = lhdc.pending_lossless_on.take() {
            lhdc.set_lossless_on(ll_on);
            recalc_fpp = true;
        }
        if lhdc.update_frame_info {
            lhdc_enc_set_bitrate(lhdc.target_bitrate_bps as libc::c_int, &mut lhdc.lhdc_enc)?;
            lhdc.refresh_frame_size()?;
            recalc_fpp = true;
        }
        if recalc_fpp
            && lhdcv5_encoder_cal_frame_size_and_frames_in_packet(&mut *lhdc)
                != LHDC_ENC_IN_FRET_SUCCESS
        {
            return Err(Error::CodecNotReady);
        }
    }
    // A retry must see the same MDCT overlap, masking and predictor history.
    let max_frame = lhdc.max_frame_bytes();
    let cbuf = &mut lhdc.input_cbuf;
    let will_flush = cbuf.item_count() + 1 >= lhdc.frame_per_packet as usize;
    if cbuf.empty_len() < max_frame || (will_flush && out.len() < cbuf.len() + max_frame) {
        return Err(Error::BufTooSmall);
    }
    let frame_per_packet = lhdc.max_frame_per_packet;
    if frame_per_packet == 0 || frame_per_packet > lhdc.max_frame_per_interval {
        error!("Invalid number of frames per packet ({frame_per_packet})!");
        return Err(Error::CodecNotReady);
    }
    let encoded_frame_size = lhdc.encoded_frame_size as i32;
    if encoded_frame_size <= 0 || encoded_frame_size > LHDC_ENC_IN_MTU_MAX as i32 {
        error!("Invalid encoded frames bytes ({})!", encoded_frame_size);
        return Err(Error::CodecNotReady);
    }
    let bytes_per_frame_in = samples_per_frame
        .wrapping_mul(ch_num)
        .wrapping_mul(lhdc.bits_per_sample)
        .wrapping_div(8);
    let bytes_per_frame = (samples_per_frame.wrapping_mul(ch_num) as libc::c_ulong)
        .wrapping_mul(::core::mem::size_of::<i32>() as libc::c_ulong)
        as u32;
    if in_0.len() < bytes_per_frame_in as _
        || lhdc.enc_in_buf.len() * std::mem::size_of::<i32>() < bytes_per_frame as usize
    {
        error!(
            "Input buffer is not enough ({}) ({}) ({}) ({})!",
            in_0.len(),
            lhdc.enc_in_buf.len() * std::mem::size_of::<i32>(),
            bytes_per_frame_in,
            bytes_per_frame,
        );
        return Err(Error::BufTooSmall);
    }
    // TODO(b/454096420) Should probably make the buffer an `i32` buffer by default
    let in_tmp = &mut lhdc.enc_in_buf;
    if lhdc.bits_per_sample_ui == LHDC_ENC_IN_SMPL_FMT_S24 {
        lhdcv5_encoder_deinterleave24(in_0, in_tmp, samples_per_frame as usize);
    } else if lhdc.bits_per_sample_ui == LHDC_ENC_IN_SMPL_FMT_S16 {
        lhdcv5_encoder_deinterleave16(in_0, in_tmp, samples_per_frame as usize);
    } else {
        error!("Invalid bits per sample ({})!", lhdc.bits_per_sample_ui);
        return Err(Error::CodecNotReady);
    }
    let out_tmp = lhdc.enc_out_buf.as_mut_bytes();
    let mut enc_bytes_cnt = 0;
    lhdc_enc_encode(in_tmp, out_tmp, &mut encoded_bytes, &mut lhdc.lhdc_enc);
    debug!(
        "LossyOnly - Output (mtu:{} encode_byte:{} cbLen:{} fppkt:{})",
        lhdc.host_mtu_size,
        encoded_bytes,
        cbuf.len(),
        lhdc.frame_per_packet,
    );
    let enc_slice = &out_tmp[..encoded_bytes as usize];
    let item_cnt = cbuf.put(enc_slice).ok_or(Error::BufTooSmall)?;
    if item_cnt as u32 >= lhdc.frame_per_packet {
        out_frames_cnt = item_cnt as u32;
        enc_bytes_cnt = cbuf.len() as _;
        cbuf.get(&mut out[0..cbuf.len()]);
    }
    if encoded_bytes != encoded_frame_size && !lhdc.lhdc_enc.last_frame_is_raw {
        warn!(
            "encoded frame size check not match (expected:{} result {})!",
            encoded_frame_size, encoded_bytes,
        );
    }

    if lhdc.abr.is_lless_enabled == 1 && lhdc.abr.is_lless_on == 1 {
        if lhdc.abr.is_lless_raw == 1 {
            if lhdc.lhdc_enc.last_frame_raw_mismatch {
                let target =
                    LHDC_ENC_IN_QUALITY_HIGH5.clamp(lhdc.min_bitrate_inx, lhdc.max_bitrate_inx);
                let _ = lhdcv5_encoder_set_target_bitrate_inx(lhdc, target);
                lhdc.abr.lless_dn_bitrate_sum = 0;
                lhdc.abr.lless_dn_bitrate_cnt = 0;
                lhdc.abr.lless_up_check_bitrate_cnt = 0;
            }
        } else {
            let both_lossless =
                lhdc.lhdc_enc.last_frame_ch_lossless[0] && lhdc.lhdc_enc.last_frame_ch_lossless[1];
            if both_lossless {
                lhdc.abr.lless_dn_bitrate_sum = lhdc.abr.lless_dn_bitrate_sum.wrapping_add(1);
            } else {
                lhdc.abr.lless_up_bitrate_sum = lhdc.abr.lless_up_bitrate_sum.wrapping_add(1);
            }
            lhdc.abr.lless_up_bitrate_cnt = lhdc.abr.lless_up_bitrate_cnt.wrapping_add(1);
            lhdc.abr.lless_dn_bitrate_cnt = lhdc.abr.lless_dn_bitrate_cnt.wrapping_add(1);
        }
    }

    *written_bytes = enc_bytes_cnt;
    *out_frames = out_frames_cnt;
    debug!(
        "final: mtu:{} written_bytes:{} out_frames:{}",
        lhdc.host_mtu_size, *written_bytes, *out_frames,
    );
    Ok(())
}

pub fn lhdcv5_encoder_vbr_process(lhdc: &mut Parameters) -> Result<()> {
    lhdc.abr.lless_up_check_bitrate_cnt = lhdc.abr.lless_up_check_bitrate_cnt.wrapping_add(1);
    lhdc.abr.lless_dn_check_bitrate_cnt = lhdc.abr.lless_dn_check_bitrate_cnt.wrapping_add(1);

    let min_vbr = LHDC_ENC_IN_QUALITY_HIGH.max(lhdc.min_bitrate_inx);
    let max_vbr = LHDC_ENC_IN_QUALITY_HIGH5.min(lhdc.max_bitrate_inx);
    let cur_inx = lhdcv5_encoder_get_bitrate_inx(lhdc.last_bitrate, lhdc.bitrate_table)?;

    if lhdc.abr.lless_dn_check_bitrate_cnt >= lhdc.abr.lless_dn_rate_time_cnt {
        let sum = lhdc.abr.lless_dn_bitrate_sum;
        let cnt = lhdc.abr.lless_dn_bitrate_cnt;
        lhdc.abr.reset_vbr_dn_counters();
        if cnt > 0 {
            let lossless_ratio = (sum as f32 / cnt as f32) * 100.0;
            if lossless_ratio >= lhdc.abr.lless_dn_lossless_ratio_th as f32
                && cur_inx >= min_vbr
                && cur_inx < max_vbr
            {
                lhdcv5_encoder_set_target_bitrate_inx(lhdc, cur_inx + 1)?;
                return Ok(());
            }
        }
    }

    if lhdc.abr.lless_up_check_bitrate_cnt >= lhdc.abr.lless_up_rate_time_cnt {
        let sum = lhdc.abr.lless_up_bitrate_sum;
        let cnt = lhdc.abr.lless_up_bitrate_cnt;
        lhdc.abr.reset_vbr_up_counters();
        if cnt > 0 {
            let lossy_ratio = (sum as f32 / cnt as f32) * 100.0;
            if lossy_ratio > lhdc.abr.lless_up_lossy_ratio_th as f32
                && cur_inx > min_vbr
                && cur_inx <= max_vbr
            {
                lhdcv5_encoder_set_target_bitrate_inx(lhdc, cur_inx - 1)?;
            }
        }
    }
    Ok(())
}

pub fn lhdcv5_encoder_vbr_plus_process(lhdc: &mut Parameters) -> Result<()> {
    lhdc.abr.lless_up_check_bitrate_cnt = lhdc.abr.lless_up_check_bitrate_cnt.wrapping_add(1);
    lhdc.abr.lless_dn_check_bitrate_cnt = lhdc.abr.lless_dn_check_bitrate_cnt.wrapping_add(1);

    if lhdc.abr.lless_dn_check_bitrate_cnt >= lhdc.abr.lless_dn_rate_time_cnt {
        lhdc.abr.reset_vbr_dn_counters();
        let min_vbr = LHDC_ENC_IN_QUALITY_HIGH.max(lhdc.min_bitrate_inx);
        let max_vbr = LHDC_ENC_IN_QUALITY_HIGH5.min(lhdc.max_bitrate_inx);
        let cur_inx = lhdcv5_encoder_get_bitrate_inx(lhdc.last_bitrate, lhdc.bitrate_table)?;
        if cur_inx > min_vbr && cur_inx <= max_vbr {
            lhdcv5_encoder_set_target_bitrate_inx(lhdc, cur_inx - 1)?;
        }
        lhdc.abr.reset_vbr_up_counters();
    }
    Ok(())
}

fn abr_step_lossy(lhdc: &mut Parameters, queue_len: u32) -> Result<()> {
    let dn_threshold = if lhdc.abr.is_lless_enabled == 1 {
        ABR_DOWN_QUEUE_LENGTH_THRESHOLD
    } else {
        0
    };

    if lhdc.abr.dn_bitrate_cnt >= ABR_DOWN_RATE_TIME_CNT {
        let avg_q = lhdc.abr.dn_bitrate_sum / lhdc.abr.dn_bitrate_cnt;
        lhdc.abr.dn_bitrate_cnt = 0;
        lhdc.abr.dn_bitrate_sum = 0;

        if avg_q > dn_threshold {
            let last_inx = lhdcv5_encoder_get_bitrate_inx(lhdc.last_bitrate, lhdc.bitrate_table)?;
            let target_stage = ABR_DOWN_TARGET_STAGE;
            let target_inx =
                lhdc.abr.abr_table[target_stage].clamp(lhdc.min_bitrate_inx, lhdc.max_bitrate_inx);
            if target_inx <= last_inx && target_stage < lhdc.abr.abr_table_index {
                lhdcv5_encoder_set_target_bitrate_inx(lhdc, target_inx)?;
                lhdc.abr.up_bitrate_cnt = 0;
                lhdc.abr.up_bitrate_sum = 0;
            }
            lhdc.abr.abr_table_index = target_stage;
        }
    }

    if lhdc.abr.up_bitrate_cnt >= ABR_UP_RATE_TIME_CNT {
        let up_sum = lhdc.abr.up_bitrate_sum;
        lhdc.abr.up_bitrate_cnt = 0;
        lhdc.abr.up_bitrate_sum = 0;

        if up_sum < ABR_UP_QUEUE_LENGTH_THRESHOLD {
            let last_inx = lhdcv5_encoder_get_bitrate_inx(lhdc.last_bitrate, lhdc.bitrate_table)?;
            let max_stage = lhdc.abr.abr_table.len() - 1;
            let can_promote = lhdc.abr.is_lless_enabled == 1
                && lhdc.lhdc_enc.lossless_enable
                && matches!(lhdc.sample_rate, 48000 | 96000)
                && lhdc.last_bitrate >= 400;

            if can_promote {
                let promote_inx =
                    LHDC_ENC_IN_QUALITY_HIGH2.clamp(lhdc.min_bitrate_inx, lhdc.max_bitrate_inx);
                lhdcv5_encoder_set_target_bitrate_inx(lhdc, promote_inx)?;
                lhdc.abr.reset_counters();
                lhdc.set_lossless_on(true);
                return Ok(());
            }

            let next_stage = (lhdc.abr.abr_table_index + 1).min(max_stage);
            let next_inx =
                lhdc.abr.abr_table[next_stage].clamp(lhdc.min_bitrate_inx, lhdc.max_bitrate_inx);
            if next_inx >= last_inx && next_stage > lhdc.abr.abr_table_index {
                lhdcv5_encoder_set_target_bitrate_inx(lhdc, next_inx)?;
                lhdc.abr.dn_bitrate_cnt = 0;
                lhdc.abr.dn_bitrate_sum = 0;
            }
            lhdc.abr.abr_table_index = next_stage;
        }
    }

    if queue_len > 0 {
        lhdc.abr.up_bitrate_sum = lhdc.abr.up_bitrate_sum.saturating_add(queue_len);
        lhdc.abr.dn_bitrate_sum = lhdc.abr.dn_bitrate_sum.saturating_add(queue_len);
    }
    lhdc.abr.up_bitrate_cnt = lhdc.abr.up_bitrate_cnt.wrapping_add(1);
    lhdc.abr.dn_bitrate_cnt = lhdc.abr.dn_bitrate_cnt.wrapping_add(1);
    Ok(())
}

pub fn lhdcv5_encoder_adjust_bitrate(lhdc: &mut Parameters, queue_len: u32) -> Result<()> {
    if lhdc.quality_status != LHDC_ENC_IN_QUALITY_AUTO {
        return Err(Error::InvalidInputParam);
    }

    if lhdc.abr.is_lless_enabled != 1 || lhdc.abr.is_lless_on != 1 {
        return abr_step_lossy(lhdc, queue_len);
    }

    if lhdc.abr.dn_bitrate_cnt >= ABR_DOWN_RATE_TIME_CNT {
        let avg_q = lhdc.abr.dn_bitrate_sum / lhdc.abr.dn_bitrate_cnt;
        lhdc.abr.dn_bitrate_cnt = 0;
        lhdc.abr.dn_bitrate_sum = 0;

        if avg_q > VBR_DEMOTE_TO_LOSSY_QLENGTH_THRESHOLD {
            let demote_stage = lhdc
                .abr
                .abr_table
                .iter()
                .position(|&inx| inx >= LHDC_ENC_IN_QUALITY_LOW)
                .unwrap_or(0);
            let demote_inx =
                LHDC_ENC_IN_QUALITY_LOW.clamp(lhdc.min_bitrate_inx, lhdc.max_bitrate_inx);
            lhdcv5_encoder_set_target_bitrate_inx(lhdc, demote_inx)?;
            lhdc.abr.abr_table_index = demote_stage;
            lhdc.abr.reset_counters();
            lhdc.set_lossless_on(false);
            return Ok(());
        }
    } else if lhdc.abr.is_lless_raw == 1 {
        lhdcv5_encoder_vbr_plus_process(lhdc)?;
    } else {
        lhdcv5_encoder_vbr_process(lhdc)?;
    }

    if queue_len > 0 {
        lhdc.abr.up_bitrate_sum = lhdc.abr.up_bitrate_sum.saturating_add(queue_len);
        lhdc.abr.dn_bitrate_sum = lhdc.abr.dn_bitrate_sum.saturating_add(queue_len);
    }
    lhdc.abr.up_bitrate_cnt = lhdc.abr.up_bitrate_cnt.wrapping_add(1);
    lhdc.abr.dn_bitrate_cnt = lhdc.abr.dn_bitrate_cnt.wrapping_add(1);
    Ok(())
}
