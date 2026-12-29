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

const MAX_ENC_FRAME_SAMPLE: usize = 960;
type SampleFrequency = u32;
const LHDC_ENC_IN_SR_192000HZ: SampleFrequency = 192000;
const LHDC_ENC_IN_SR_96000HZ: SampleFrequency = 96000;
const LHDC_ENC_IN_SR_48000HZ: SampleFrequency = 48000;
const LHDC_ENC_IN_SR_44100HZ: SampleFrequency = 44100;
type SampleFormat = u32;
const LHDC_ENC_IN_SMPL_FMT_S24: SampleFormat = 24;
const LHDC_ENC_IN_SMPL_FMT_S16: SampleFormat = 16;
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
const LHDC_ENC_IN_QUALITY_MID: Quality = 6;
const LHDC_ENC_IN_QUALITY_LOW: Quality = 5;
const LHDC_ENC_IN_QUALITY_LOW0: Quality = 0;

const ABR_UP_RATE_TIME_CNT: u32 = 300;
const ABR_DOWN_RATE_TIME_CNT: u32 = 4;
const ABR_DOWN_QUEUE_LENGTH_THRESHOLD: u32 = 2;
const ABR_RECOVERY_TICKS: u32 = 100;
const ABR_FAST_PROBE_TICKS: u32 = 4;
const ABR_PROBE_TICKS: u32 = 10;

const VBR_UP_RATE_TIME_CNT: u32 = 100;
const VBR_DOWN_RATE_TIME_CNT: u32 = 100;
const VBR_UP_LOSSY_RATIO_THRESHOLD: u32 = 0;
const VBR_DOWN_LOSSLESS_RATIO_THRESHOLD: u32 = 100;
const VBR_DEMOTE_TO_LOSSY_QLENGTH_THRESHOLD: u32 = 5;

type MtuSize = u32;
const LHDC_ENC_IN_MTU_MAX: MtuSize = 8192;
const LHDC_ENC_IN_MTU_2MBPS: MtuSize = 660;
const LHDC_ENC_IN_MTU_MIN: MtuSize = 300;
type Version = u32;
const LHDC_ENC_IN_VERSION_1: Version = 1;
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
    pub abr_default_bitrate_inx: u32,
    pub abr_max_bitrate_inx: u32,
    pub up_bitrate_cnt: u32,
    capacity_recovery_limit: Option<u32>,
    budgeted_promotion: Option<(u32, u32)>,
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
}

impl Default for AbrVbrState {
    fn default() -> Self {
        Self::new()
    }
}

impl AbrVbrState {
    pub fn new() -> Self {
        Self {
            abr_default_bitrate_inx: LHDC_ENC_IN_QUALITY_LOW,
            abr_max_bitrate_inx: LHDC_ENC_IN_QUALITY_MAX_BITRATE,
            up_bitrate_cnt: 0,
            capacity_recovery_limit: None,
            budgeted_promotion: None,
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
        }
    }

    // Start with the first nonempty reading and act on the next tick after a full window.
    fn observe_backlog(&mut self, queue: u32, cap: u32) -> u32 {
        let previous = if self.dn_bitrate_cnt >= ABR_DOWN_RATE_TIME_CNT {
            self.dn_bitrate_cnt = 0;
            std::mem::take(&mut self.dn_bitrate_sum)
        } else {
            0
        };
        if queue != 0 || self.dn_bitrate_cnt != 0 {
            self.dn_bitrate_sum += queue.min(cap);
            self.dn_bitrate_cnt += 1;
        }
        previous
    }

    pub fn reset_abr_counters(&mut self) {
        self.up_bitrate_cnt = 0;
        self.capacity_recovery_limit = None;
        self.budgeted_promotion = None;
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
    staged_frame_width: Option<i32>,
    lossless_capability_enabled: bool,
    pending_lossless_enable: Option<bool>,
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
            input_cbuf: CircularBuffer::new(LHDC_ENC_IN_MTU_MAX as usize),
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
            staged_frame_width: None,
            lossless_capability_enabled: false,
            pending_lossless_enable: None,
            pending_lossless_on: None,
            pending_lossless_raw: None,
            max_frame_per_interval: 0,
            abr: AbrVbrState::new(),
        })
    }
}

pub const LHDC_ENC_MODE_OPTION_0: Mode = 0;
pub type Mode = u32;

fn update_packet_size(handle: &mut Parameters) -> Result<()> {
    if handle.bits_per_sample_ui != LHDC_ENC_IN_SMPL_FMT_S16
        && handle.bits_per_sample_ui != LHDC_ENC_IN_SMPL_FMT_S24
    {
        error!("Invalid bits per sample ({})!", handle.bits_per_sample_ui);
        return Err(Error::CodecNotReady);
    }
    lhdcv5_encoder_get_frame_len(handle)?;
    if handle.encode_interval != LHDC_ENC_IN_INTERVAL_10MS
        && handle.encode_interval != LHDC_ENC_IN_INTERVAL_20MS
    {
        error!("Invalid encode interval ({})!", handle.encode_interval);
        return Err(Error::CodecNotReady);
    }
    if handle.host_mtu_size < LHDC_ENC_IN_MTU_MIN || handle.host_mtu_size > LHDC_ENC_IN_MTU_MAX {
        error!("Invalid AVDTP MTU ({})!", handle.host_mtu_size);
        return Err(Error::CodecNotReady);
    }
    let frame_bytes = handle.max_frame_bytes(handle.host_mtu_size) as u32;
    if frame_bytes == 0 || handle.max_frame_per_interval == 0 {
        return Err(Error::CodecNotReady);
    }
    let frames = (handle.host_mtu_size / frame_bytes)
        .max(1)
        .min(handle.max_frame_per_interval);
    // A larger MTU must not delay a rate or format change behind more old frames.
    let frames = if handle.input_cbuf.is_empty() {
        frames
    } else {
        frames.min(handle.frame_per_packet)
    };
    handle.frame_per_packet = frames;
    handle.max_frame_per_packet = frames;
    handle.target_mtu_size = handle.encoded_frame_size.min(handle.host_mtu_size / frames);
    debug!(
        "mtu({}), encoded_frame_size({}) => encoded_frame_per_packet({})",
        handle.host_mtu_size, handle.encoded_frame_size, handle.frame_per_packet,
    );
    Ok(())
}

fn deinterleave<const BYTES: usize>(pcm: &[u8], output: &mut [i32]) {
    let sample = |bytes: &[u8]| {
        let mut word = [0; 4];
        word[4 - BYTES..].copy_from_slice(bytes);
        i32::from_le_bytes(word) >> (8 * (4 - BYTES))
    };
    let (left, right) = output.split_at_mut(output.len() / 2);
    for ((l, r), pair) in left.iter_mut().zip(right).zip(pcm.chunks_exact(BYTES * 2)) {
        *l = sample(&pair[..BYTES]);
        *r = sample(&pair[BYTES..]);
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
        if frame_duration != LHDC_ENC_IN_FRAME_5MS {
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
        self.lossless_capability_enabled = is_lossless_enable;
        self.abr.reset_counters();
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
        }
        let lless_on = is_lossless_enable
            && lossless_capable
            && bitrate_inx != LHDC_ENC_IN_QUALITY_AUTO
            && tmp_bitrate_inx >= LHDC_ENC_IN_QUALITY_HIGH;

        info!("target bitrate[{}]:{}", tmp_bitrate_inx, self.last_bitrate);
        self.sample_rate = sampling_freq;
        self.bits_per_sample_ui = bits_per_sample;
        self.bits_per_sample = bits_per_sample;
        self.frame_duration = frame_duration;
        self.host_mtu_size = mtu;
        self.encode_interval = interval;
        self.max_frame_per_interval = interval.wrapping_mul(10).wrapping_div(frame_duration);
        self.input_cbuf.reset();
        self.staged_frame_width = None;
        self.lhdc_enc.lossless_enable = is_lossless_enable && lossless_capable;
        self.lhdc_enc.lossless_on = lless_on;
        self.lhdc_enc.lossless_raw = false;
        self.lhdc_enc.host_mtu = mtu;
        self.pending_lossless_enable = None;
        if bitrate_inx == LHDC_ENC_IN_QUALITY_AUTO {
            self.last_bitrate = self
                .last_bitrate
                .min(self.bitrate_table[self.auto_ceiling() as usize]);
        }
        self.target_bitrate_bps = self.last_bitrate * 1000;
        self.pending_lossless_on = None;
        self.pending_lossless_raw = None;
        lhdc_enc_init(
            ch_num as i32,
            self.bits_per_sample as i32,
            sampling_freq as i32,
            frame_duration as i32,
            self.target_bitrate_bps as i32,
            &mut self.lhdc_enc,
        )?;
        lhdc_enc_get_samples_per_frame(&mut samples_per_frame, &mut self.lhdc_enc);
        self.samples_per_frame = samples_per_frame as u32;
        self.init_frame_size()?;
        update_packet_size(self)?;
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

    fn enabling_lossless(&self) -> bool {
        self.pending_lossless_enable == Some(true)
            && is_lossless_supported(self.sample_rate, self.bits_per_sample)
    }

    // Choose rates for the next packet without changing the current packet's header.
    pub(super) fn target_table(&self) -> &'static [u32] {
        if self.enabling_lossless() {
            select_bitrate_table(self.sample_rate, self.bits_per_sample, true)
        } else {
            self.bitrate_table
        }
    }

    pub(super) fn auto_ceiling(&self) -> u32 {
        self.ceiling_for_bytes(u64::from(self.host_mtu_size))
            .unwrap_or(self.min_bitrate_inx)
    }

    fn lossy_limit(&self, budget: u64) -> Result<u32> {
        if self.sample_rate == 0 || self.samples_per_frame == 0 {
            return Err(Error::InvalidInputParam);
        }
        let bytes = budget.min(u64::from(self.host_mtu_size));
        let tier = self
            .ceiling_for_bytes(bytes)
            .ok_or(Error::InvalidInputParam)?;
        let nominal = self.target_table()[tier as usize] * 1000;
        if tier == self.max_bitrate_inx {
            return Ok(nominal);
        }
        // One whole byte per channel after the two-byte header. A 44.1 kHz
        // frame still carries 240 samples, so its step is 2940 bit/s.
        let pairs = (bytes - 2) / 2;
        let payload = pairs * 16 * u64::from(self.sample_rate) / u64::from(self.samples_per_frame);
        Ok(nominal.max(payload as u32))
    }

    fn ceiling_for_bytes(&self, budget: u64) -> Option<u32> {
        let limit = budget.min(u64::from(self.host_mtu_size));
        let table = self.target_table();
        // The link must fit the whole nominal frame, even when compression fails.
        (self.min_bitrate_inx..=self.max_bitrate_inx)
            .rev()
            .find(|&index| {
                let bps = table[index as usize] * 1000;
                let bytes = channel_payload_bytes(
                    2,
                    self.sample_rate as i32,
                    self.frame_duration as i32,
                    bps as i32,
                );
                (2 + 2 * bytes) as u64 <= limit
            })
    }

    fn max_frame_bytes(&self, mtu: u32) -> usize {
        let enc = &self.lhdc_enc;
        let normal = self.encoded_frame_size as usize;
        if enc.lossless_on && enc.lossless_raw {
            if let Some(ll) = &enc.lossless_enc {
                let raw = 2 + 2 * ll.raw_channel_bytes();
                if raw <= mtu as usize {
                    return normal.max(raw);
                }
            }
        }
        normal
    }

    fn frame_width_limit(&self) -> i32 {
        // Reserve the header and give both channels equal payloads.
        ((self.host_mtu_size - 2) / 2) as i32
    }

    fn init_frame_size(&mut self) -> Result<()> {
        let limit = self.frame_width_limit();
        let enc = &mut self.lhdc_enc;
        let width = enc.hdr_s.enc_frm_len_provided;
        if width > limit && lhdc_enc_lossy_frame_length_program(limit, &mut enc.ebuffer) < 0 {
            return Err(Error::CodecNotReady);
        }
        self.set_frame_size_metadata(width.min(limit));
        Ok(())
    }

    fn stage_frame_size(&mut self) -> Result<()> {
        let requested = bitrate_payload_bytes(self.target_bitrate_bps as i32, &self.lhdc_enc)?;
        // Size the packet for preflight without changing the DSP history.
        self.set_frame_size_metadata(requested.min(self.frame_width_limit()));
        self.staged_frame_width = Some(requested);
        Ok(())
    }

    fn apply_staged_frame_size(&mut self, requested: i32) -> Result<()> {
        let enc = &mut self.lhdc_enc;
        // Keep both width changes when the MTU clips the requested width.
        let workspace = &mut enc.ebuffer;
        if requested != workspace.enc_pixel_size_byte
            && lhdc_enc_lossy_frame_length_program(requested, workspace) < 0
        {
            return Err(crate::enc::process::Error::BadParams.into());
        }
        let width = enc.hdr_s.enc_frm_len_provided;
        if width != requested && lhdc_enc_lossy_frame_length_program(width, workspace) < 0 {
            return Err(Error::CodecNotReady);
        }
        self.staged_frame_width = None;
        Ok(())
    }

    fn set_frame_size_metadata(&mut self, width: i32) {
        self.lhdc_enc.hdr_s.enc_frm_len_provided = width;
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
    }

    pub(super) fn lossless_on_next_packet(&self) -> bool {
        self.pending_lossless_enable
            .unwrap_or(self.lhdc_enc.lossless_enable)
            && self
                .pending_lossless_on
                .unwrap_or(self.lhdc_enc.lossless_on)
    }

    pub(super) fn discard_redundant_pending_lossless_on(&mut self) {
        if self.lhdc_enc.lossless_on
            && self.pending_lossless_enable.is_none()
            && self.pending_lossless_on == Some(true)
        {
            self.pending_lossless_on = None;
        }
    }

    pub fn set_lossless_on(&mut self, on: bool) {
        let allow = on && self.lhdc_enc.lossless_enable;
        self.lhdc_enc.lossless_on = allow;
        self.pending_lossless_on = None;
    }

    pub fn apply_or_defer_lossless_on(&mut self, on: bool) {
        if self.enabling_lossless() {
            self.pending_lossless_on = Some(on);
            return;
        }
        let allow = on && self.lhdc_enc.lossless_enable;
        if !self.lhdc_enc.lossless_enable || self.input_cbuf.is_empty() {
            let prev = self.lhdc_enc.lossless_on;
            self.set_lossless_on(allow);
            if prev != allow
                && self.lhdc_enc.lossless_raw
                && self.samples_per_frame > 0
                && !self.update_frame_info
            {
                let _ = update_packet_size(self);
            }
        } else {
            self.pending_lossless_on = Some(allow);
        }
    }

    pub fn set_lossless_enable(&mut self, enabled: bool) -> Result<()> {
        if !enabled && self.enabling_lossless() {
            // Cancel the mode request and restore the original bitrate bounds.
            self.pending_lossless_enable = None;
            lhdcv5_encoder_set_bitrate_bps(self, self.target_bitrate_bps)?;
            return Ok(());
        }
        let changed = self.lossless_capability_enabled != enabled;
        if !self.input_cbuf.is_empty() {
            // Capability also selects the header at 96 kHz, even for lossy frames.
            self.pending_lossless_enable = changed.then_some(enabled);
            return Ok(());
        }
        self.pending_lossless_enable = None;
        if !changed {
            return Ok(());
        }
        self.lossless_capability_enabled = enabled;
        let next_lossless = self
            .pending_lossless_on
            .unwrap_or(self.lhdc_enc.lossless_on);
        let capable = is_lossless_supported(self.sample_rate, self.bits_per_sample);
        let active = enabled && capable;
        self.lhdc_enc.lossless_enable = active;

        let cur_inx = lhdcv5_encoder_get_bitrate_inx(self.last_bitrate, self.bitrate_table)
            .unwrap_or(LHDC_ENC_IN_QUALITY_LOW)
            .min(LHDC_ENC_IN_QUALITY_MAX_BITRATE);
        self.bitrate_table = select_bitrate_table(self.sample_rate, self.bits_per_sample, active);
        self.abr.reset_counters();

        if active && self.pending_lossless_on.is_some() {
            // A later setter already chose an exact target in the new table.
            self.set_lossless_on(next_lossless);
            return Ok(());
        }
        if !active {
            self.set_lossless_raw_enable(false);
            self.set_lossless_on(false);
        } else if self.quality_status != LHDC_ENC_IN_QUALITY_AUTO
            && cur_inx >= LHDC_ENC_IN_QUALITY_HIGH
        {
            self.apply_or_defer_lossless_on(true);
        }

        let new_bps = if self.quality_status == LHDC_ENC_IN_QUALITY_AUTO && !next_lossless {
            // A capability change need not quantize an existing lossy target to a tier.
            let minimum = self.bitrate_table[self.min_bitrate_inx as usize] * 1000;
            let maximum = self.bitrate_table[self.max_bitrate_inx as usize] * 1000;
            self.target_bitrate_bps.clamp(minimum, maximum)
        } else {
            self.bitrate_table[cur_inx as usize] * 1000
        };
        let new_bitrate = (new_bps + 500) / 1000;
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
            self.lhdc_enc.lossless_raw = enabled;
            self.pending_lossless_raw = None;
            if prev != enabled
                && self.lhdc_enc.lossless_on
                && self.samples_per_frame > 0
                && !self.update_frame_info
            {
                let _ = update_packet_size(self);
            }
        } else {
            self.pending_lossless_raw = Some(enabled);
        }
    }

    pub fn set_current_mtu(&mut self, mtu: u32) -> Result<()> {
        if !(LHDC_ENC_IN_MTU_MIN..=LHDC_ENC_IN_MTU_MAX).contains(&mtu) {
            return Err(Error::InvalidInputParam);
        }
        // Keep room for an admitted RAW frame or one enabled by the new MTU.
        if !self.input_cbuf.is_empty()
            && self.input_cbuf.len() + self.max_frame_bytes(mtu.max(self.host_mtu_size))
                > mtu as usize
        {
            return Err(Error::CodecNotReady);
        }
        self.host_mtu_size = mtu;
        self.lhdc_enc.host_mtu = mtu;
        self.update_frame_info = true;
        let next_lossless = self
            .pending_lossless_on
            .unwrap_or(self.lhdc_enc.lossless_on);
        if self.quality_status == LHDC_ENC_IN_QUALITY_AUTO && !next_lossless {
            let limit = self.lossy_limit(u64::from(mtu))?;
            if self.target_bitrate_bps > limit {
                lhdcv5_encoder_set_bitrate_bps(self, limit)?;
                self.abr.reset_counters();
            }
        } else if self.quality_status == LHDC_ENC_IN_QUALITY_AUTO {
            let ceiling = self.auto_ceiling();
            if self.target_bitrate_bps > self.target_table()[ceiling as usize] * 1000 {
                lhdcv5_encoder_set_target_bitrate_inx(self, ceiling)?;
                self.abr.reset_counters();
                if ceiling < LHDC_ENC_IN_QUALITY_HIGH {
                    self.apply_or_defer_lossless_on(false);
                }
            }
        }
        update_packet_size(self)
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
    bitrate_table
        .iter()
        .position(|&rate| rate >= bitrate)
        .map(|index| index as u32)
        .ok_or(Error::InvalidInputParam)
}

pub fn lhdcv5_encoder_set_target_bitrate_inx(
    lhdc: &mut Parameters,
    bitrate_inx: u32,
) -> Result<()> {
    if bitrate_inx > LHDC_ENC_IN_QUALITY_MAX_BITRATE {
        error!("Input parameter is invalid ({bitrate_inx})!");
        return Err(Error::InvalidInputParam);
    }
    let target_bitrate = lhdcv5_encoder_get_bitrate(bitrate_inx, lhdc.target_table())?;
    let target_bps = target_bitrate * 1000;
    if bitrate_inx < LHDC_ENC_IN_QUALITY_HIGH && lhdc.pending_lossless_on == Some(true) {
        lhdc.apply_or_defer_lossless_on(false);
    }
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
    let table = lhdc.target_table();
    let min_bps = table[lhdc.min_bitrate_inx as usize].saturating_mul(1000);
    let max_bps = table[lhdc.max_bitrate_inx as usize].saturating_mul(1000);
    let clamped_bps = bitrate_bps.clamp(min_bps, max_bps);
    let clamped_kbps = clamped_bps.saturating_add(500) / 1000;

    if clamped_bps != lhdc.target_bitrate_bps || clamped_kbps != lhdc.last_bitrate {
        lhdc.target_bitrate_bps = clamped_bps;
        lhdc.last_bitrate = clamped_kbps;
        lhdc.update_frame_info = true;
    }

    let lless_min_bps = table[LHDC_ENC_IN_QUALITY_HIGH as usize].saturating_mul(1000);
    lhdc.apply_or_defer_lossless_on(clamped_bps >= lless_min_bps);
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
        let upd_max_bitrate =
            lhdcv5_encoder_get_bitrate(lhdc.max_bitrate_inx, lhdc.target_table())?;
        let upd_max_bps = upd_max_bitrate.saturating_mul(1000);
        info!(
            "set_max_bitrate: current bitrate ({}) vs. upd_max_bitrate ({})",
            lhdc.last_bitrate, upd_max_bitrate,
        );
        if lhdc.target_bitrate_bps > upd_max_bps || lhdc.last_bitrate > upd_max_bitrate {
            // savitech: for downgrade target bitrate limited by max bitrate
            let max_bitrate_inx = lhdc.max_bitrate_inx;
            lhdcv5_encoder_set_target_bitrate_inx(lhdc, max_bitrate_inx)?;
            let next_lossless = lhdc
                .pending_lossless_on
                .unwrap_or(lhdc.lhdc_enc.lossless_on);
            let want_lless = (lhdc.quality_status != LHDC_ENC_IN_QUALITY_AUTO || next_lossless)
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
                && (lhdc.quality_status != LHDC_ENC_IN_QUALITY_AUTO || lhdc.lhdc_enc.lossless_on)
                && min_bitrate_inx >= LHDC_ENC_IN_QUALITY_HIGH;
            lhdc.apply_or_defer_lossless_on(want_lless);
        }
    }
    Ok(())
}

pub fn lhdcv5_encoder_get_frame_len(lhdc: &Parameters) -> Result<u32> {
    let expected = match lhdc.sample_rate {
        44100 | 48000 => 240,
        96000 => 480,
        192000 => 960,
        _ => return Err(Error::CodecNotReady),
    };
    if lhdc.frame_duration != LHDC_ENC_IN_FRAME_5MS || lhdc.samples_per_frame != expected {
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
    lhdcv5_encoder_encode_output(
        lhdc,
        in_0,
        PacketOutput::initialized(out),
        written_bytes,
        out_frames,
    )
}

fn apply_pending_frame_config(lhdc: &mut Parameters) -> Result<()> {
    if !lhdc.input_cbuf.is_empty() {
        return Ok(());
    }

    let mut recalc_packet_size = false;
    if let Some(enable) = lhdc.pending_lossless_enable.take() {
        lhdc.set_lossless_enable(enable)?;
        recalc_packet_size = true;
    }
    if let Some(raw) = lhdc.pending_lossless_raw.take() {
        lhdc.lhdc_enc.lossless_raw = raw;
        recalc_packet_size = true;
    }
    if let Some(on) = lhdc.pending_lossless_on.take() {
        lhdc.set_lossless_on(on);
        recalc_packet_size = true;
    }
    if lhdc.update_frame_info {
        lhdc.stage_frame_size()?;
        recalc_packet_size = true;
    }
    if recalc_packet_size {
        update_packet_size(lhdc)?;
    }
    Ok(())
}

pub(super) fn lhdcv5_encoder_encode_output(
    lhdc: &mut Parameters,
    in_0: &[u8],
    out: PacketOutput<'_>,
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
    let samples_per_frame = lhdcv5_encoder_get_frame_len(lhdc)?;
    apply_pending_frame_config(lhdc)?;
    // A retry must see the same MDCT overlap, masking and predictor history.
    let max_frame = lhdc.max_frame_bytes(lhdc.host_mtu_size);
    let cbuf = &lhdc.input_cbuf;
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
    let samples = (samples_per_frame * ch_num) as usize;
    let input_bytes = samples * (lhdc.bits_per_sample / 8) as usize;
    if in_0.len() < input_bytes || lhdc.enc_in_buf.len() < samples {
        return Err(Error::BufTooSmall);
    }
    let s24 = match lhdc.bits_per_sample_ui {
        LHDC_ENC_IN_SMPL_FMT_S24 => true,
        LHDC_ENC_IN_SMPL_FMT_S16 => false,
        _ => {
            error!("Invalid bits per sample ({})!", lhdc.bits_per_sample_ui);
            return Err(Error::CodecNotReady);
        }
    };
    if let Some(requested) = lhdc.staged_frame_width {
        lhdc.apply_staged_frame_size(requested)?;
    }
    let in_tmp = &mut lhdc.enc_in_buf;
    if s24 {
        deinterleave::<3>(in_0, &mut in_tmp[..samples]);
    } else {
        deinterleave::<2>(in_0, &mut in_tmp[..samples]);
    }
    let cbuf = &mut lhdc.input_cbuf;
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
        cbuf.get_output(out.prefix(cbuf.len()));
    }
    if encoded_bytes != encoded_frame_size && !lhdc.lhdc_enc.last_frame_is_raw {
        warn!(
            "encoded frame size check not match (expected:{} result {})!",
            encoded_frame_size, encoded_bytes,
        );
    }

    if lhdc.lhdc_enc.lossless_enable && lhdc.lhdc_enc.lossless_on {
        if lhdc.lhdc_enc.lossless_raw {
            if lhdc.lhdc_enc.last_frame_raw_mismatch {
                let target = if lhdc.quality_status == LHDC_ENC_IN_QUALITY_AUTO {
                    lhdc.auto_ceiling()
                } else {
                    lhdc.max_bitrate_inx
                };
                lhdcv5_encoder_set_target_bitrate_inx(lhdc, target)?;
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
    let ceiling = lhdc.auto_ceiling();
    adjust_compressed_vbr(lhdc, ceiling)
}

fn adjust_compressed_vbr(lhdc: &mut Parameters, ceiling: u32) -> Result<()> {
    lhdc.abr.lless_up_check_bitrate_cnt = lhdc.abr.lless_up_check_bitrate_cnt.wrapping_add(1);
    lhdc.abr.lless_dn_check_bitrate_cnt = lhdc.abr.lless_dn_check_bitrate_cnt.wrapping_add(1);

    let min_vbr = LHDC_ENC_IN_QUALITY_HIGH.max(lhdc.min_bitrate_inx);
    let max_vbr = LHDC_ENC_IN_QUALITY_HIGH5.min(ceiling);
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
        let max_vbr = LHDC_ENC_IN_QUALITY_HIGH5.min(lhdc.auto_ceiling());
        let cur_inx = lhdcv5_encoder_get_bitrate_inx(lhdc.last_bitrate, lhdc.bitrate_table)?;
        if cur_inx > min_vbr && cur_inx <= max_vbr {
            lhdcv5_encoder_set_target_bitrate_inx(lhdc, cur_inx - 1)?;
        }
        lhdc.abr.reset_vbr_up_counters();
    }
    Ok(())
}

pub(super) fn adjust_with_capacity(
    lhdc: &mut Parameters,
    queue_len: u32,
    capacity_bps: u32,
) -> Result<()> {
    if lhdc.quality_status != LHDC_ENC_IN_QUALITY_AUTO
        || ((lhdc.lhdc_enc.lossless_enable || lhdc.enabling_lossless())
            && (lhdc.lhdc_enc.lossless_raw || lhdc.pending_lossless_raw == Some(true)))
        || lhdc.sample_rate == 0
        || lhdc.samples_per_frame == 0
    {
        return Err(Error::InvalidInputParam);
    }
    // The transport supplies the usable budget after reserving its own overhead.
    let budget = u64::from(capacity_bps) * u64::from(lhdc.samples_per_frame)
        / (8 * u64::from(lhdc.sample_rate));
    if !lhdc.lossless_on_next_packet() {
        return adjust_lossy(lhdc, queue_len, Some(budget));
    }

    // Validate before touching counters or a partially assembled packet.
    let limit = lhdc.lossy_limit(budget)?;
    let ceiling = lhdc
        .ceiling_for_bytes(budget)
        .filter(|&i| i >= LHDC_ENC_IN_QUALITY_HIGH);
    if let Some(ceiling) = ceiling {
        if lhdc.target_bitrate_bps > lhdc.target_table()[ceiling as usize] * 1000 {
            lhdcv5_encoder_set_target_bitrate_inx(lhdc, ceiling)?;
            lhdc.abr.reset_vbr_up_counters();
            lhdc.abr.reset_vbr_dn_counters();
        }
        let threshold = (VBR_DEMOTE_TO_LOSSY_QLENGTH_THRESHOLD + 1) * ABR_DOWN_RATE_TIME_CNT;
        if lhdc.abr.observe_backlog(queue_len, threshold / 2) < threshold {
            return if lhdc.lhdc_enc.lossless_on {
                adjust_compressed_vbr(lhdc, ceiling)
            } else {
                Ok(()) // The last lossy packet must finish before promotion.
            };
        }
    }

    let low = lhdc.bitrate_table[LHDC_ENC_IN_QUALITY_LOW as usize] * 1000;
    lhdcv5_encoder_set_bitrate_bps(lhdc, low.min(limit))?;
    lhdc.abr.reset_counters();
    Ok(())
}

struct LossyAdjustmentBounds {
    limit: u32,
    minimum: u32,
    mid: u32,
    low: u32,
    step: u32,
    rated_promotion: Option<u32>,
    waiting: bool,
}

fn lossy_adjustment_bounds(
    lhdc: &Parameters,
    budget: Option<u64>,
) -> Result<LossyAdjustmentBounds> {
    let base_limit = lhdc.lossy_limit(budget.unwrap_or(u64::MAX))?;
    let minimum = lhdc.bitrate_table[lhdc.min_bitrate_inx as usize] * 1000;
    let mid = lhdc.bitrate_table[LHDC_ENC_IN_QUALITY_MID as usize] * 1000;
    let low = lhdc.bitrate_table[LHDC_ENC_IN_QUALITY_LOW as usize] * 1000;
    let current = lhdc.target_bitrate_bps;
    let step = 16 * lhdc.sample_rate / lhdc.samples_per_frame;
    let promotion = (lhdc.lhdc_enc.lossless_enable || lhdc.enabling_lossless())
        .then(|| lhdc.auto_ceiling())
        .filter(|&ceiling| ceiling >= LHDC_ENC_IN_QUALITY_HIGH);
    let hybrid_sample_rate = matches!(lhdc.sample_rate, 48000 | 96000);
    let rated_promotion = if let Some(budget) = budget {
        promotion
            .and_then(|_| lhdc.ceiling_for_bytes(budget))
            .filter(|&tier| tier >= LHDC_ENC_IN_QUALITY_HIGH)
    } else {
        promotion
    };
    let waiting = rated_promotion.is_some() && hybrid_sample_rate;
    let manual_44k = lhdc.sample_rate == LHDC_ENC_IN_SR_44100HZ
        && lhdc.pending_lossless_enable != Some(false)
        && lhdc.pending_lossless_on == Some(true);
    let limit = if (waiting || manual_44k) && budget.is_none() {
        // Queue feedback can preserve a pending HIGH request, not raise it.
        base_limit.min(current.max(low))
    } else if promotion.is_some() {
        // Leave HIGH for lossless even if the budget fits it on an isolated tick.
        let high = lhdc.target_table()[LHDC_ENC_IN_QUALITY_HIGH as usize] * 1000;
        base_limit.min(((high / step - 1) * step).max(minimum))
    } else {
        base_limit
    };
    Ok(LossyAdjustmentBounds {
        limit,
        minimum,
        mid,
        low,
        step,
        rated_promotion,
        waiting,
    })
}

fn lossy_backoff_target(
    lhdc: &Parameters,
    current: u32,
    minimum: u32,
    mid: u32,
    backlog: u32,
) -> u32 {
    let floor_index =
        if !lhdc.lhdc_enc.lossless_enable && matches!(lhdc.sample_rate, 96000 | 192000) {
            3
        } else {
            1
        };
    let floor = lhdc.bitrate_table[floor_index] * 1000;
    let reduced = if backlog > ABR_DOWN_QUEUE_LENGTH_THRESHOLD * ABR_DOWN_RATE_TIME_CNT {
        floor
    } else {
        (current * 4 / 5).max(floor)
    };
    let reduced = if lhdc.pending_lossless_on == Some(true) {
        reduced.min(mid)
    } else {
        reduced
    };
    reduced.max(minimum)
}

fn adjust_lossy(lhdc: &mut Parameters, queue_len: u32, budget: Option<u64>) -> Result<()> {
    let bounds = lossy_adjustment_bounds(lhdc, budget)?;
    let current = lhdc.target_bitrate_bps;
    let LossyAdjustmentBounds {
        limit,
        minimum,
        mid,
        low,
        step,
        rated_promotion,
        waiting,
    } = bounds;
    let has_headroom = |bps| {
        if budget.is_some() {
            // Different nominal rates can still produce identical on-wire frame lengths.
            bps / step < limit / step
        } else {
            bps < limit
        }
    };
    let mut target = current.min(limit);
    let backlog = lhdc
        .abr
        .observe_backlog(queue_len, ABR_DOWN_QUEUE_LENGTH_THRESHOLD + 1);
    let backoff = (backlog >= ABR_DOWN_RATE_TIME_CNT)
        .then(|| lossy_backoff_target(lhdc, current, minimum, mid, backlog));
    let abr = &mut lhdc.abr;
    if let Some(backoff) = backoff {
        // Back off a pending promotion before the current packet flushes.
        target = target.min(backoff);
        abr.up_bitrate_cnt = 0;
        abr.capacity_recovery_limit = None;
    }
    if budget.is_some() {
        if abr
            .capacity_recovery_limit
            .is_none_or(|observed| observed / step <= current / step)
        {
            abr.capacity_recovery_limit = None;
            abr.up_bitrate_cnt = 0;
        }
    } else if abr.capacity_recovery_limit.take().is_some() {
        abr.up_bitrate_cnt = 0;
    }
    let clean_low = queue_len == 0 && current >= low;
    let ready_ceiling = if budget.is_some() {
        if let Some(ceiling) = rated_promotion.filter(|_| waiting && clean_low) {
            let (ticks, supported) = abr.budgeted_promotion.unwrap_or((0, ceiling));
            let supported = ceiling.min(supported);
            abr.budgeted_promotion = Some((ticks + 1, supported));
            (ticks >= ABR_UP_RATE_TIME_CNT).then_some(supported)
        } else {
            abr.budgeted_promotion = None;
            None
        }
    } else {
        abr.budgeted_promotion = None;
        rated_promotion
            .filter(|_| waiting && clean_low && abr.up_bitrate_cnt >= ABR_UP_RATE_TIME_CNT)
    };
    if let Some(ceiling) = ready_ceiling {
        let index = LHDC_ENC_IN_QUALITY_HIGH2.clamp(lhdc.min_bitrate_inx, ceiling);
        lhdcv5_encoder_set_target_bitrate_inx(lhdc, index)?;
        lhdc.abr.reset_counters();
        lhdc.apply_or_defer_lossless_on(true);
        return Ok(());
    }
    if queue_len == 0 && has_headroom(current) {
        let (wait, next) = if budget.is_some() {
            // Time spent with a small margin cannot authorize a large increase.
            let lowest = abr
                .capacity_recovery_limit
                .map_or(limit, |observed| limit.min(observed));
            abr.capacity_recovery_limit = Some(lowest);
            // One payload step of jitter is harmless at the confirmed rate.
            let confirmed = if limit / step <= lowest / step + 1 {
                limit
            } else {
                lowest
            };
            let fast = current < low || (current > mid && lowest - current >= current / 12);
            let wait = if fast {
                ABR_RECOVERY_TICKS
            } else {
                ABR_UP_RATE_TIME_CNT
            };
            (
                wait,
                if current < mid {
                    mid.min(confirmed)
                } else {
                    confirmed
                },
            )
        } else {
            // Probe one byte per channel. Retain the nominal target when
            // the next frame reaches the negotiated ceiling.
            let pairs = current / step + 1;
            let next = if pairs >= limit / step {
                limit
            } else if pairs == mid / step {
                mid
            } else {
                pairs * step
            };
            let wait = if current < low {
                ABR_FAST_PROBE_TICKS
            } else {
                ABR_PROBE_TICKS
            };
            (wait, next)
        };
        if abr.up_bitrate_cnt >= wait {
            target = next;
            abr.up_bitrate_cnt = 0;
            abr.capacity_recovery_limit = None;
        }
    }
    let recovering = queue_len == 0 && has_headroom(target);
    if !recovering || budget.is_none() {
        abr.capacity_recovery_limit = None;
    } else if abr.capacity_recovery_limit.is_none() {
        abr.capacity_recovery_limit = Some(limit);
    }
    abr.up_bitrate_cnt = if recovering || (queue_len == 0 && waiting && budget.is_none()) {
        abr.up_bitrate_cnt + 1
    } else {
        0
    };
    if target != current {
        lhdcv5_encoder_set_bitrate_bps(lhdc, target)?;
    }
    Ok(())
}

pub fn lhdcv5_encoder_adjust_bitrate(lhdc: &mut Parameters, queue_len: u32) -> Result<()> {
    if lhdc.quality_status != LHDC_ENC_IN_QUALITY_AUTO {
        return Err(Error::InvalidInputParam);
    }

    if !lhdc.lhdc_enc.lossless_on {
        return adjust_lossy(lhdc, queue_len, None);
    }

    // Two heavy readings can demote VBR, one outlier cannot.
    let threshold = (VBR_DEMOTE_TO_LOSSY_QLENGTH_THRESHOLD + 1) * ABR_DOWN_RATE_TIME_CNT;
    if lhdc.abr.observe_backlog(queue_len, threshold / 2) >= threshold {
        let demote_inx = LHDC_ENC_IN_QUALITY_LOW.clamp(lhdc.min_bitrate_inx, lhdc.max_bitrate_inx);
        lhdcv5_encoder_set_target_bitrate_inx(lhdc, demote_inx)?;
        lhdc.abr.reset_counters();
        lhdc.apply_or_defer_lossless_on(false);
        return Ok(());
    }
    if lhdc.lhdc_enc.lossless_raw {
        lhdcv5_encoder_vbr_plus_process(lhdc)?;
    } else {
        lhdcv5_encoder_vbr_process(lhdc)?;
    }

    Ok(())
}
