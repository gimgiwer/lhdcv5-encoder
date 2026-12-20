//! Psychoacoustic masking model, stack-allocated ADM beam search, and exact
//! rate-distortion bit allocation for LHDC v5 lossy channels.

use crate::arith;
use crate::bits::output::BitOutputter;
use crate::lhdc_enc::lhdc_enc_header::SegmentSettings;
use crate::lhdc_enc::lhdc_enc_workspace::{ChannelState, EncoderWorkspace};
use crate::lhdc_enc::lossless::MAX_CH_BYTES;
use crate::math::{bit_width, div, div_round};

const MAX_FRAME_SAMPLES: usize = 960;
const MAX_SYM_BUF: usize = 4800;
const MAX_BANDS: usize = 32;
const BEAM_WIDTH: usize = 16;

/// `sum(raw_mdct^2)` reference for a `0 dBFS` full-scale sine (`~ 2^58`).
const REF_FS_POWER: f64 = 288_230_376_151_711_744.0;
/// Q8 octave scale factor per dB: `256 / (20 * log10(2))`.
const Q8_PER_DB: f32 = 42.520_68;
/// Cap positive encoder shift below `1280` (`+5` octaves) so `(power2 * 2^26) as i32`
/// in `lhdc_freq_shift_apply_encode` never saturates `i32::MAX`.
const MAX_SAFE_POS_SFT: i32 = 1264;

pub static JUMP_TABLE: [i32; 64] = [
    6, 13, 19, 26, 32, 38, 45, 51, 58, 64, 77, 90, 102, 115, 128, 141, 154, 166, 186, 205, 224,
    243, 262, 282, 301, 326, 352, 378, 403, 429, 461, 493, 525, 557, 595, 634, 672, 717, 762, 813,
    870, 934, 1005, 1082, 1165, 1254, 1350, 1453, 1562, 1677, 1798, 1926, 2061, 2202, 2349, 2502,
    2662, 2829, 3002, 3187, 3386, 3603, 3840, 4096,
];

#[derive(Debug, PartialEq, Eq)]
enum Attack {
    None,
    OverBass,
    Isolated,
}

pub(crate) fn shaping_strength(pcm: &[i32], enc: &EncoderWorkspace, stereo: f32) -> f32 {
    match detect_attack(pcm, enc.khz, enc.enc_pixel_size_byte) {
        Attack::None => stereo,
        Attack::OverBass => stereo.min(0.5),
        Attack::Isolated if use_mid_rate_refinement(enc) => match enc.resolution {
            24 => 0.125,
            _ => 0.1875,
        },
        Attack::Isolated => 0.25,
    }
}

fn detect_attack(pcm: &[i32], sample_rate: i32, channel_bytes: i32) -> Attack {
    // Lower budgets need the full masking curve to preserve audible detail.
    if channel_bytes < 80 || pcm.len() < 8 {
        return Attack::None;
    }
    let frame_48k = sample_rate == 48_000 && pcm.len() == 240;
    // The first block has no predecessor. Only trust an exact silence prefix
    // here, since a quiet tone can also rise rapidly near a zero crossing.
    if frame_48k && channel_bytes <= 250 && pcm[..4].iter().all(|&x| x == 0) {
        let block = &pcm[4..30];
        if let Some(first) = block.iter().position(|&x| x != 0) {
            if first + 4 >= 15 {
                return Attack::Isolated;
            }
            // With less silence, reject a dither-sized precursor to a larger peak.
            let initial = block[first].unsigned_abs();
            let peak = block[first..]
                .iter()
                .map(|x| x.unsigned_abs())
                .max()
                .unwrap_or(0);
            if initial >= 16 && initial >= peak.div_ceil(64) {
                return Attack::Isolated;
            }
        }
    }

    let check_bass = frame_48k && channel_bytes <= 156;
    let mut attack = Attack::None;
    let mut last = pcm[0];
    let mut peak_diff = 0.0_f64;
    let mut peak_power = 0.0_f64;
    for (i, block) in pcm.chunks_exact(pcm.len() / 8).enumerate() {
        let mut diff = 0.0;
        let mut power = 0.0;
        for &sample in block {
            let x = f64::from(sample);
            let d = x - f64::from(last);
            diff += d * d;
            power += x * x;
            last = sample;
        }
        if i > 0 && diff > peak_diff * 256.0 && power > peak_power * 4096.0 {
            return Attack::Isolated;
        }
        // A sharp hit can stand out over steady bass without a large power jump.
        // Wait for two smooth blocks and let a later isolated hit take priority.
        if check_bass
            && i >= 2
            && peak_diff * 1024.0 < peak_power
            && power > peak_power
            && diff * 8.0 > power
        {
            attack = Attack::OverBass;
        }
        peak_diff = peak_diff.max(diff);
        peak_power = peak_power.max(power);
    }
    attack
}

/// Preallocated scratch buffers and cached Bark/ATH tables for zero-allocation
/// per-frame lossy encoding.
pub struct PerceptualWorkspace {
    pub raw_mdct: [Box<[i32]>; 2],
    pub shifted_mdct: Box<[i32]>,
    pub q_abs: Box<[u32]>,
    pub log_q: Box<[i32]>,
    pub res_bits: Box<[i32]>,
    pub queue1: Box<[u32]>,
    pub queue2: Box<[u8]>,
    pub active_bands: usize,
    pub band_bark: [f32; MAX_BANDS],
    pub band_ath_db: [f32; MAX_BANDS],
    pub configured_khz: i32,
    pub configured_pixel_num: i32,
    pub configured_segment_num: usize,
    pub configured_scale_jump: i32,
    pub configured_segment_offsets: [usize; MAX_BANDS + 1],
}

impl PerceptualWorkspace {
    pub fn new(_max_frame_size: usize, max_lossy_umem8_len: usize) -> Self {
        let frame_cap = _max_frame_size.max(MAX_FRAME_SAMPLES);
        let sym_cap = max_lossy_umem8_len.max(MAX_SYM_BUF);
        Self {
            raw_mdct: [
                vec![0i32; frame_cap].into_boxed_slice(),
                vec![0i32; frame_cap].into_boxed_slice(),
            ],
            shifted_mdct: vec![0i32; frame_cap].into_boxed_slice(),
            q_abs: vec![0u32; frame_cap].into_boxed_slice(),
            log_q: vec![0i32; frame_cap].into_boxed_slice(),
            res_bits: vec![0i32; frame_cap].into_boxed_slice(),
            queue1: vec![0u32; frame_cap].into_boxed_slice(),
            queue2: vec![0u8; sym_cap].into_boxed_slice(),
            active_bands: 0,
            band_bark: [0.0; MAX_BANDS],
            band_ath_db: [0.0; MAX_BANDS],
            configured_khz: 0,
            configured_pixel_num: 0,
            configured_segment_num: 0,
            configured_scale_jump: -1,
            configured_segment_offsets: [0; MAX_BANDS + 1],
        }
    }

    /// Recomputes Bark band edges and ISO 226 / Terhardt ATH using `fs_actual`.
    pub fn configure(&mut self, khz: i32, pixel_num: i32, seg: &SegmentSettings) {
        let n = pixel_num.max(1) as usize;
        let seg_num = seg.segment_num.min(MAX_BANDS);
        let offsets_match =
            self.configured_segment_offsets[..=seg_num] == seg.segment_offset[..=seg_num];
        if self.configured_khz == khz
            && self.configured_pixel_num == pixel_num
            && self.configured_segment_num == seg.segment_num
            && self.configured_scale_jump == seg.segment_scale_jump
            && offsets_match
        {
            return;
        }
        self.configured_khz = khz;
        self.configured_pixel_num = pixel_num;
        self.configured_segment_num = seg.segment_num;
        self.configured_scale_jump = seg.segment_scale_jump;
        self.configured_segment_offsets[..=seg_num]
            .copy_from_slice(&seg.segment_offset[..=seg_num]);

        let fs = (khz.max(8000)) as f32;
        let df = fs / (2.0 * n as f32);

        let mut active = 0usize;
        for s in 0..seg_num {
            let lo = seg.segment_offset[s];
            let hi = seg.segment_offset[s + 1].min(n);
            if lo >= hi || hi > n {
                break;
            }
            let f_lo = (lo as f32 + 0.5) * df;
            let f_hi = ((hi - 1) as f32 + 0.5) * df;
            let f_c = 0.5 * (f_lo + f_hi);
            self.band_bark[s] = hz_to_bark(f_c);
            let f_khz = (f_c / 1000.0).max(0.05);
            let ath_spl = 3.64 * f_khz.powf(-0.8) - 6.5 * (-0.6 * (f_khz - 3.3).powi(2)).exp()
                + 1e-3 * f_khz.powi(4);
            self.band_ath_db[s] = ath_spl.clamp(-5.0, 96.0);
            active += 1;
        }
        self.active_bands = active;
    }
}

#[inline]
fn hz_to_bark(f_hz: f32) -> f32 {
    13.0 * (0.000_76 * f_hz).atan() + 3.5 * ((f_hz / 7500.0).powi(2)).atan()
}

/// Exact decoder 4-tap moving average matching `src/enc/process.rs:56-71`.
pub fn moving_average_exact(input: &[i32], output: &mut [i32]) {
    const WINDOW: usize = 4;
    if input.len() < WINDOW || output.len() < input.len() {
        return;
    }
    output[0] = input[0];
    let mut total: i32 = input[0..WINDOW].iter().sum();
    output[1] = div_round(total, 4);
    let mut i = 2;
    while i < input.len() - 2 {
        total += input[i + 2] - input[i - 2];
        output[i] = div_round(total, 4);
        i += 1;
    }
    total -= input[i - 2];
    output[i] = div::<3>(total);
    i += 1;
    output[i] = input[i - 1];
}

#[inline]
fn log2_table_lookup(mut val: u32, logarithm_by_2_tbl: &[u32; 64]) -> i32 {
    if val < 64 {
        logarithm_by_2_tbl[val as usize] as i32
    } else {
        let l2 = i32::from(bit_width(val));
        val >>= l2 - 6;
        logarithm_by_2_tbl[val as usize].wrapping_add(((l2 - 1) << 8) as u32) as i32
    }
}

#[inline]
fn adm_step(
    index: &mut i32,
    est_control: &mut i32,
    jump: u8,
    prev_jump: u8,
    is_first: bool,
) -> i32 {
    if !is_first {
        if jump == prev_jump {
            *est_control += 1;
            *index = (*index + *est_control).min(63);
        } else {
            *index = ((*index * 3 + 2) >> 2).max(0);
            *est_control = 1;
        }
    }
    if jump != 0 {
        -JUMP_TABLE[*index as usize]
    } else {
        JUMP_TABLE[*index as usize]
    }
}

/// Computes exact stock `avg_eng` (`lossy_fdata_ave`) over unshifted MDCT bins
/// without altering `data` or running ADM/shift, preserving lossless gating bit-for-bit.
pub fn cal_avg_eng(segment: &SegmentSettings, data: &[i32], logarithm_by_2_tbl: &[u32; 64]) -> i32 {
    let seg_num = segment.segment_num;
    if !(4..=MAX_BANDS).contains(&seg_num) {
        return 0;
    }
    let mut se = [0i32; MAX_BANDS];
    let mut data_sft = [0i32; MAX_BANDS];
    let mut dirty_bottom = 0i32;

    for (s, slot) in se[..seg_num].iter_mut().enumerate() {
        let lo = segment.segment_offset[s];
        let hi = segment.segment_offset[s + 1].min(data.len());
        let mut acc = 0i32;
        if lo < hi {
            for &datum in &data[lo..hi] {
                acc = acc.wrapping_add(((i64::from(datum) * i64::from(datum)) >> 31) as i32);
            }
        }
        acc = ((i64::from(acc) * i64::from(segment.segment_scale[s])) >> segment.segment_scale_jump)
            as i32;
        *slot = acc;
        dirty_bottom = dirty_bottom.wrapping_add(acc);
    }

    data_sft[seg_num - 2] = (((644_245_094_i64 * i64::from(se[seg_num - 1])) >> 31)
        + ((858_993_459_i64 * i64::from(se[seg_num - 2])) >> 31)
        + ((429_496_729_i64 * i64::from(se[seg_num - 3])) >> 31)
        + ((214_748_364_i64 * i64::from(se[seg_num - 4])) >> 31))
        as i32;
    data_sft[seg_num - 1] = (((1_503_238_553_i64 * i64::from(se[seg_num - 1])) >> 31)
        + ((429_496_729_i64 * i64::from(se[seg_num - 2])) >> 31)
        + ((214_748_364_i64 * i64::from(se[seg_num - 3])) >> 31))
        as i32;
    data_sft[0] = (((1_503_238_553_i64 * i64::from(se[0])) >> 31)
        + ((429_496_729_i64 * i64::from(se[1])) >> 31)
        + ((214_748_364_i64 * i64::from(se[2])) >> 31)) as i32;
    data_sft[1] = (((644_245_094_i64 * i64::from(se[0])) >> 31)
        + ((858_993_459_i64 * i64::from(se[1])) >> 31)
        + ((429_496_729_i64 * i64::from(se[2])) >> 31)
        + ((214_748_364_i64 * i64::from(se[3])) >> 31)) as i32;
    for i in 2..(seg_num - 2) {
        data_sft[i] = (((214_748_364_i64 * (i64::from(se[i - 2]) + i64::from(se[i + 2]))) >> 31)
            + ((858_993_459_i64 * i64::from(se[i])) >> 31)
            + ((429_496_729_i64 * (i64::from(se[i - 1]) + i64::from(se[i + 1]))) >> 31))
            as i32;
    }

    dirty_bottom = ((i64::from(dirty_bottom) * i64::from(segment.segment_num_inv)) >> 31) as i32;
    dirty_bottom = (((i64::from(dirty_bottom) * 214_748_i64) >> 31) as i32).max(1);

    let log_dirty_bottom =
        (log2_table_lookup(dirty_bottom as u32, logarithm_by_2_tbl) + 31 * (1 << 8)) >> 1;

    let mut avg = 0i32;
    for &e in &data_sft[..seg_num] {
        let tmp = log2_table_lookup(e as u32, logarithm_by_2_tbl);
        let band_log = if e < dirty_bottom {
            log_dirty_bottom
        } else {
            (tmp + 31 * (1 << 8)) >> 1
        };
        avg = avg.wrapping_add(band_log);
    }
    ((i64::from(avg) * i64::from(segment.segment_num_inv)) >> 31) as i32
}

/// Decodes `(first_idx, jump[])` through the exact decoder operator:
/// `ADM -> zero_mean -> 4-tap moving_average -> clamp[-2560, 1024] -> negate`.
fn decode_adm_envelope(
    seg: &SegmentSettings,
    first_idx: i32,
    jump: &[u8],
    out_data_sft: &mut [i32],
) {
    let s_num = seg.segment_num;
    if !(4..=MAX_BANDS).contains(&s_num) {
        let n = s_num.min(out_data_sft.len());
        out_data_sft[..n].fill(0);
        return;
    }
    if first_idx == 23 {
        out_data_sft[..s_num].fill(0);
        return;
    }

    let mut se = [0i32; MAX_BANDS];
    let mut index = first_idx.clamp(0, 63);
    let mut est_control = 1i32;
    let mut estimate = 0i32;
    se[0] = 0;

    for i in 0..(s_num - 1) {
        let prev = if i == 0 { 0 } else { jump[i - 1] };
        estimate += adm_step(&mut index, &mut est_control, jump[i], prev, i == 0);
        se[i + 1] = estimate;
    }

    let sum_rest: i32 = se[1..s_num].iter().sum();
    let neg_mean = ((-i64::from(sum_rest) * i64::from(seg.segment_num_inv)) >> 31) as i32;
    se[0] = neg_mean;
    for elem in &mut se[1..s_num] {
        *elem += neg_mean;
    }

    moving_average_exact(&se[..s_num], &mut out_data_sft[..s_num]);
    for sft in &mut out_data_sft[..s_num] {
        *sft = -(*sft).clamp(-2560, 1024);
    }
}

struct BandFeatures {
    pwr_norm: [f64; MAX_BANDS],
    db_spl: [f32; MAX_BANDS],
    offset_db: [f32; MAX_BANDS],
    total_energy: f64,
}

/// Measures per-band normalized power, dB SPL, and SFM tonality offset over `0..active`.
fn measure_band_energies_and_sfm(
    ws: &PerceptualWorkspace,
    seg: &SegmentSettings,
    raw_mdct: &[i32],
    pixel_num: usize,
) -> BandFeatures {
    const SPL_REF: f32 = 96.0;
    let active = ws.active_bands;
    let mut feat = BandFeatures {
        pwr_norm: [0.0f64; MAX_BANDS],
        db_spl: [-30.0f32; MAX_BANDS],
        offset_db: [6.0f32; MAX_BANDS],
        total_energy: 0.0f64,
    };
    let n_bins = pixel_num.min(raw_mdct.len());

    for s in 0..active {
        let lo = seg.segment_offset[s];
        let hi = seg.segment_offset[s + 1].min(n_bins);
        if lo >= hi || hi > n_bins {
            continue;
        }
        let mut p_sum = 0.0f64;
        for &x in &raw_mdct[lo..hi] {
            let xf = x as f64;
            p_sum += xf * xf;
        }
        let p_norm = (p_sum / REF_FS_POWER).max(1e-30);
        feat.pwr_norm[s] = p_norm;
        feat.total_energy += p_norm;
        feat.db_spl[s] = (10.0 * (p_norm as f32).log10() + SPL_REF).max(-30.0);

        // SFM tonality over at least 4 bins so narrow low bands remain informative.
        let sfm_lo = if hi - lo >= 4 {
            lo
        } else {
            lo.saturating_sub(1).min(n_bins.saturating_sub(4))
        };
        let sfm_hi = (sfm_lo + 4).max(hi).min(n_bins);
        let k_cnt = (sfm_hi - sfm_lo).max(1) as f64;
        // A single zero bin can otherwise saturate the tonality estimate.
        let floor = if ws.configured_khz == 48_000 && pixel_num == 240 {
            1e-6 * p_norm / k_cnt
        } else {
            0.0
        };
        let mut log_sum = 0.0f64;
        let mut lin_sum = 0.0f64;
        for &x in &raw_mdct[sfm_lo..sfm_hi] {
            let p = (f64::from(x).powi(2) / REF_FS_POWER + 1e-24).max(floor);
            log_sum += p.ln();
            lin_sum += p;
        }
        let ln_sfm = (log_sum / k_cnt - (lin_sum / k_cnt).ln()).min(0.0) as f32;
        let alpha = (-ln_sfm / 6.907_755).clamp(0.0, 1.0);
        let tone_off = (14.5 + 0.35 * ws.band_bark[s]).min(22.0);
        feat.offset_db[s] = alpha * tone_off + (1.0 - alpha) * 6.0;
    }
    feat
}

/// Applies Bark spreading and ATH. Returns whether post-masking history is usable.
fn compute_bark_masking(
    ws: &PerceptualWorkspace,
    feat: &BandFeatures,
    ch_state: &mut ChannelState,
    out_t_final_db: &mut [f32; MAX_BANDS],
) -> bool {
    const SPL_REF: f32 = 96.0;
    let active = ws.active_bands;
    let is_transient = if ch_state.has_prev_frame {
        feat.total_energy / f64::from(ch_state.prev_total_energy).max(1e-18) > 4.0
    } else {
        false
    };

    let use_history = ch_state.has_prev_frame && !is_transient;
    for (dst, out_slot) in out_t_final_db.iter_mut().enumerate().take(active) {
        let mut excit = 0.0f64;
        for src in 0..active {
            let dz = ws.band_bark[dst] - ws.band_bark[src];
            if !(-3.0..=7.5).contains(&dz) {
                continue;
            }
            let spread_db = if dz >= 0.0 {
                let slope = 15.0 - 0.08 * (feat.db_spl[src] - 40.0).clamp(0.0, 50.0);
                -slope * dz
            } else {
                27.0 * dz
            };
            if spread_db > -80.0 {
                excit += feat.pwr_norm[src] * f64::from((spread_db * 0.332_192_8).exp2());
            }
        }
        let off = if is_transient {
            (feat.offset_db[dst] - 3.0).max(4.0)
        } else {
            feat.offset_db[dst]
        };
        let t_mask = 10.0 * (excit.max(1e-30) as f32).log10() + SPL_REF - off;
        let t_spatial = t_mask.max(ws.band_ath_db[dst]);
        let t_post = if use_history {
            ch_state.prev_band_energy[dst] - 12.0
        } else {
            -120.0
        };
        *out_slot = t_spatial.max(t_post);
        ch_state.prev_band_energy[dst] = t_mask;
    }
    ch_state.prev_total_energy = feat.total_energy as f32;
    ch_state.has_prev_frame = true;
    use_history
}

struct PerceptualTargets {
    target_sft: [f32; MAX_BANDS],
    weights: [f32; MAX_BANDS],
}

/// Converts final per-band masking thresholds (dB SPL) into zero-mean Q8 shift targets
/// and perceptual band weights normalized by bits-per-bin (`bpb`).
fn masking_to_target_shifts(
    ws: &PerceptualWorkspace,
    feat: &BandFeatures,
    t_final_db: &[f32; MAX_BANDS],
    bpb: f32,
) -> PerceptualTargets {
    let mut out = PerceptualTargets {
        target_sft: [0.0; MAX_BANDS],
        weights: [0.0; MAX_BANDS],
    };
    let active = ws.active_bands;
    if feat.total_energy < 1e-4 && bpb >= 3.8 {
        out.weights[..active].fill(1.0);
        return out;
    }

    let (shape_gain, max_abs_sft, lf_boost, hf_boost) = if bpb >= 9.0 {
        (0.08f32, 128.0f32, 1.15f32, 0.90f32)
    } else if bpb >= 5.5 {
        (0.20f32, 256.0f32, 1.15f32, 0.90f32)
    } else if bpb >= 3.8 {
        (0.48f32, 640.0f32, 1.15f32, 0.90f32)
    } else {
        (0.60f32, 768.0f32, 1.15f32, 0.90f32)
    };

    let mut raw_sft = [0.0f32; MAX_BANDS];
    let mut active_band = [false; MAX_BANDS];
    let mut is_audible_smr = [false; MAX_BANDS];
    let mut band_smr = [0.0f32; MAX_BANDS];
    let mut w_sum = 0.0f32;
    let mut weighted_mean = 0.0f32;
    let mut min_audible_raw_sft = f32::MAX;
    let min_pwr = feat.total_energy * 1e-7;

    for s in 0..active {
        let smr = feat.db_spl[s] - t_final_db[s];
        band_smr[s] = smr;
        if !(feat.pwr_norm[s] > min_pwr && feat.db_spl[s] > 0.0) {
            out.weights[s] = 0.0;
            continue;
        }
        active_band[s] = true;
        if smr > 0.0 {
            is_audible_smr[s] = true;
            let core_boost = if ws.band_bark[s] <= 18.5 {
                lf_boost
            } else {
                hf_boost
            };
            let w = core_boost * (1.0 + 0.06 * smr.min(40.0));
            let sft_val = -t_final_db[s] * Q8_PER_DB * shape_gain;
            raw_sft[s] = sft_val;
            out.weights[s] = w;
            weighted_mean += w * sft_val;
            w_sum += w;
            min_audible_raw_sft = min_audible_raw_sft.min(sft_val);
        }
    }

    let mut all_w_sum = w_sum;
    let mut all_w_mean = weighted_mean;
    for s in 0..active {
        if !active_band[s] || is_audible_smr[s] {
            continue;
        }
        let neg_smr = (-band_smr[s]).max(0.0);
        let uncapped = -((t_final_db[s].min(55.0) + neg_smr.min(10.0)) * Q8_PER_DB * shape_gain);
        let sft_val = if w_sum > 0.0 {
            uncapped.min(min_audible_raw_sft - neg_smr.min(8.0) * Q8_PER_DB * shape_gain)
        } else {
            uncapped
        };
        let w = if feat.pwr_norm[s] < feat.total_energy * 1e-4 {
            0.02
        } else {
            0.12
        };
        raw_sft[s] = sft_val;
        out.weights[s] = w;
        all_w_mean += w * sft_val;
        all_w_sum += w;
    }

    let mean = if w_sum > 0.0 {
        weighted_mean / w_sum
    } else if all_w_sum > 0.0 {
        all_w_mean / all_w_sum
    } else {
        0.0
    };
    for s in 0..active {
        out.target_sft[s] = if active_band[s] {
            (raw_sft[s] - mean).clamp(-max_abs_sft, max_abs_sft)
        } else {
            0.0
        };
    }
    out
}

fn protect_weak_treble(
    targets: &mut PerceptualTargets,
    feat: &BandFeatures,
    seg: &SegmentSettings,
) {
    // A band straddling 20 kHz can be masked almost entirely by its upper bins.
    // Inside the passband, restrict the adjustment to weak tonal components.
    const MIN_SHIFT: f32 = 200.0; // About 4.7 dB in Q8 octaves.
    for (s, band) in seg.segment_offset[..=seg.segment_num]
        .windows(2)
        .enumerate()
    {
        // At 48 kHz and 5 ms, each MDCT bin spans 100 Hz.
        if band[0] >= 200 {
            break;
        }
        if band[1] < 160 || targets.weights[s] == 0.0 {
            continue;
        }
        let edge = band[1] >= 200;
        let limit = if edge { 1e-3 } else { 1e-5 };
        let weak = (1.0 - feat.pwr_norm[s] / (feat.total_energy * limit)).max(0.0) as f32;
        let tonal = ((feat.offset_db[s] - 6.0) / 3.0).clamp(0.0, 1.0);
        let mix = if edge { weak } else { weak * tonal };
        let shift = &mut targets.target_sft[s];
        *shift += (MIN_SHIFT - *shift).max(0.0) * mix;
        targets.weights[s] = targets.weights[s].max(mix);
    }
}

fn use_mid_rate_refinement(enc: &EncoderWorkspace) -> bool {
    enc.khz == 48_000 && (101..=156).contains(&enc.enc_pixel_size_byte)
}

fn use_low_rate_shaping(ebuffer: &EncoderWorkspace) -> bool {
    ebuffer.khz == 48_000
        && ebuffer.pixel_num == 240
        && (80..=100).contains(&ebuffer.enc_pixel_size_byte)
}

/// Computes perceptual `target_sft` (in Q8 octaves) and band importance weights
/// for `0..active_bands`, plus whether the channel has usable masking history.
fn compute_perceptual_target(
    ws: &PerceptualWorkspace,
    ebuffer: &mut EncoderWorkspace,
    channel: usize,
    bpb: f32,
    strength: f32,
) -> (PerceptualTargets, bool) {
    let seg = &ebuffer.segment_setting;
    let pixel_num = ebuffer.pixel_num as usize;
    let raw_mdct = &ws.raw_mdct[channel][..pixel_num];
    if ws.active_bands == 0 {
        return (
            PerceptualTargets {
                target_sft: [0.0; MAX_BANDS],
                weights: [0.0; MAX_BANDS],
            },
            false,
        );
    }
    let feat = measure_band_energies_and_sfm(ws, seg, raw_mdct, pixel_num);
    let mut t_final_db = [0.0f32; MAX_BANDS];
    let use_history = compute_bark_masking(
        ws,
        &feat,
        &mut ebuffer.fdata_ch_buffer[channel],
        &mut t_final_db,
    );
    let mut targets = masking_to_target_shifts(ws, &feat, &t_final_db, bpb);
    for shift in &mut targets.target_sft {
        *shift *= strength;
    }
    if use_low_rate_shaping(ebuffer) && strength > 0.25 {
        protect_weak_treble(&mut targets, &feat, seg);
    }
    (targets, use_history)
}

#[derive(Clone, Copy)]
struct BeamNode {
    idx: i32,
    est_ctrl: i32,
    last_jump: u8,
    est: i32,
    jumps: u32,
    first_idx: u8,
    score: f32,
}

impl Default for BeamNode {
    fn default() -> Self {
        Self {
            idx: 8,
            est_ctrl: 1,
            last_jump: 0,
            est: 0,
            jumps: 0,
            first_idx: 8,
            score: f32::MAX,
        }
    }
}

/// Scores an ADM candidate `(first_idx, jump[])` against `target_sft`, rejecting
/// any candidate exceeding `MAX_SAFE_POS_SFT` or the safe MDCT shift headroom.
#[allow(clippy::too_many_arguments)]
fn score_adm_candidate(
    seg: &SegmentSettings,
    first_idx: i32,
    active: usize,
    jump: &[u8],
    target_sft: &[f32; MAX_BANDS],
    weights: &[f32; MAX_BANDS],
    band_peak_abs: &[i32; MAX_BANDS],
    power_of_2_tbl: &[i32; 161],
    out_sft: &mut [i32; MAX_BANDS],
) -> Option<f32> {
    decode_adm_envelope(seg, first_idx, jump, out_sft);

    let mut w_sum = 0.0f32;
    let mut mean_actual = 0.0f32;
    let mut mean_target = 0.0f32;

    for s in 0..active {
        let sft = out_sft[s];
        if sft > MAX_SAFE_POS_SFT {
            return None;
        }
        let p2 = fixed_power2_for_sft(power_of_2_tbl, sft);
        if ((i64::from(band_peak_abs[s]) * i64::from(p2)) >> 26) > i64::from(i32::MAX / 2) {
            return None;
        }
        mean_actual += weights[s] * sft as f32;
        mean_target += weights[s] * target_sft[s];
        w_sum += weights[s];
    }

    let dc_actual = if w_sum > 0.0 {
        mean_actual / w_sum
    } else {
        0.0
    };
    let dc_target = if w_sum > 0.0 {
        mean_target / w_sum
    } else {
        0.0
    };

    let mut err = 0.0f32;
    for s in 0..active {
        let d = (out_sft[s] as f32 - dc_actual) - (target_sft[s] - dc_target);
        err += weights[s] * d * d;
    }
    Some(err)
}

fn compute_band_peaks(
    seg: &SegmentSettings,
    raw_mdct: &[i32],
    active: usize,
    pixel_num: usize,
) -> [i32; MAX_BANDS] {
    let mut band_peak_abs = [0i32; MAX_BANDS];
    let n_bins = pixel_num.min(raw_mdct.len());
    for (s, pk_slot) in band_peak_abs.iter_mut().enumerate().take(active) {
        let lo = seg.segment_offset[s];
        let hi = seg.segment_offset[s + 1].min(n_bins);
        if lo >= hi || hi > n_bins {
            continue;
        }
        let mut pk = 0i32;
        for &v in &raw_mdct[lo..hi] {
            pk = pk.max(v.saturating_abs());
        }
        *pk_slot = pk;
    }
    band_peak_abs
}

fn run_adm_beam(
    active: usize,
    target_se: &[f32; MAX_BANDS],
    weights: &[f32; MAX_BANDS],
) -> ([BeamNode; BEAM_WIDTH], usize) {
    let se0_bias = target_se[0];
    let mut beam = [BeamNode::default(); BEAM_WIDTH];
    let mut next_buf = [BeamNode::default(); BEAM_WIDTH * 2];

    let mut cand_cnt = 0usize;
    for f_idx in 8..=22i32 {
        for j in 0..=1u8 {
            let mut idx = f_idx;
            let mut ctrl = 1i32;
            let est = adm_step(&mut idx, &mut ctrl, j, 0, true);
            let d = (est as f32 + se0_bias) - target_se[1];
            next_buf[cand_cnt] = BeamNode {
                idx,
                est_ctrl: ctrl,
                last_jump: j,
                est,
                jumps: u32::from(j),
                first_idx: f_idx as u8,
                score: weights[1] * d * d,
            };
            cand_cnt += 1;
        }
    }
    next_buf[..cand_cnt].sort_unstable_by(|a, b| a.score.total_cmp(&b.score));
    let mut beam_len = cand_cnt.min(BEAM_WIDTH);
    beam[..beam_len].copy_from_slice(&next_buf[..beam_len]);

    for i in 1..(active - 1) {
        let mut n_next = 0usize;
        for b in &beam[..beam_len] {
            for j in 0..=1u8 {
                let mut idx = b.idx;
                let mut est_ctrl = b.est_ctrl;
                let est = b.est + adm_step(&mut idx, &mut est_ctrl, j, b.last_jump, false);
                let d = (est as f32 + se0_bias) - target_se[i + 1];
                let over_pen = if est < -MAX_SAFE_POS_SFT { 1.0e6 } else { 0.0 };
                next_buf[n_next] = BeamNode {
                    idx,
                    est_ctrl,
                    last_jump: j,
                    est,
                    jumps: b.jumps | (u32::from(j) << i),
                    first_idx: b.first_idx,
                    score: b.score + weights[i + 1] * d * d + over_pen,
                };
                n_next += 1;
            }
        }
        next_buf[..n_next].sort_unstable_by(|a, b| a.score.total_cmp(&b.score));
        beam_len = n_next.min(BEAM_WIDTH);
        beam[..beam_len].copy_from_slice(&next_buf[..beam_len]);
    }
    (beam, beam_len)
}

#[allow(clippy::too_many_arguments)]
fn select_best_adm_candidate(
    seg: &SegmentSettings,
    active: usize,
    beam: &[BeamNode],
    target_se: &[f32; MAX_BANDS],
    target_sft: &[f32; MAX_BANDS],
    weights: &[f32; MAX_BANDS],
    band_peak_abs: &[i32; MAX_BANDS],
    power_of_2_tbl: &[i32; 161],
    out_jump: &mut [u8],
    out_data_sft: &mut [i32],
) -> i32 {
    let s_num = seg.segment_num;
    let mut best_err = f32::MAX;
    let mut best_first: Option<i32> = None;
    let mut best_jump = [0u8; MAX_BANDS];
    let mut best_sft = [0i32; MAX_BANDS];
    let mut tmp_jump = [0u8; MAX_BANDS];
    let mut tmp_sft = [0i32; MAX_BANDS];

    for b in beam {
        for (i, slot) in tmp_jump.iter_mut().enumerate().take(active - 1) {
            *slot = ((b.jumps >> i) & 1) as u8;
        }
        for (i, slot) in tmp_jump[..s_num - 1]
            .iter_mut()
            .enumerate()
            .skip(active - 1)
        {
            *slot = ((i - (active - 1)) & 1) as u8;
        }
        if let Some(err) = score_adm_candidate(
            seg,
            i32::from(b.first_idx),
            active,
            &tmp_jump[..s_num - 1],
            target_sft,
            weights,
            band_peak_abs,
            power_of_2_tbl,
            &mut tmp_sft,
        ) {
            if err < best_err {
                best_err = err;
                best_first = Some(i32::from(b.first_idx));
                best_jump[..s_num - 1].copy_from_slice(&tmp_jump[..s_num - 1]);
                best_sft[..s_num].copy_from_slice(&tmp_sft[..s_num]);
            }
        }
    }

    // Evaluate stock ADM heuristic and neutral alternating fallbacks if beam candidates overflowed.
    let stock_first = stock_adm_candidate(seg, active, target_se, &mut tmp_jump);
    if let Some(err) = score_adm_candidate(
        seg,
        stock_first,
        active,
        &tmp_jump[..s_num - 1],
        target_sft,
        weights,
        band_peak_abs,
        power_of_2_tbl,
        &mut tmp_sft,
    ) {
        if err < best_err {
            best_err = err;
            best_first = Some(stock_first);
            best_jump[..s_num - 1].copy_from_slice(&tmp_jump[..s_num - 1]);
            best_sft[..s_num].copy_from_slice(&tmp_sft[..s_num]);
        }
    }

    if best_first.is_none() {
        for phase in [0usize, 1usize] {
            for (i, slot) in tmp_jump[..s_num - 1].iter_mut().enumerate() {
                *slot = ((i + phase) & 1) as u8;
            }
            if let Some(err) = score_adm_candidate(
                seg,
                8,
                active,
                &tmp_jump[..s_num - 1],
                target_sft,
                weights,
                band_peak_abs,
                power_of_2_tbl,
                &mut tmp_sft,
            ) {
                if err < best_err {
                    best_err = err;
                    best_first = Some(8);
                    best_jump[..s_num - 1].copy_from_slice(&tmp_jump[..s_num - 1]);
                    best_sft[..s_num].copy_from_slice(&tmp_sft[..s_num]);
                }
            }
        }
    }

    let chosen_first = best_first.unwrap_or_else(|| {
        for (i, slot) in best_jump[..s_num - 1].iter_mut().enumerate() {
            *slot = (i & 1) as u8;
        }
        decode_adm_envelope(seg, 8, &best_jump[..s_num - 1], &mut best_sft);
        8
    });
    out_jump[..s_num - 1].copy_from_slice(&best_jump[..s_num - 1]);
    out_data_sft[..s_num].copy_from_slice(&best_sft[..s_num]);
    chosen_first
}

/// Runs stack-allocated Beam Search (`beam_width = 16`, `first_idx in 8..=22`)
/// and compares against the stock ADM baseline candidate.
#[allow(clippy::too_many_arguments)]
fn beam_search_adm(
    seg: &SegmentSettings,
    active: usize,
    target_sft: &[f32; MAX_BANDS],
    weights: &[f32; MAX_BANDS],
    raw_mdct: &[i32],
    pixel_num: usize,
    power_of_2_tbl: &[i32; 161],
    out_jump: &mut [u8],
    out_data_sft: &mut [i32],
) -> i32 {
    let s_num = seg.segment_num;
    if active < 2 || !(4..=MAX_BANDS).contains(&s_num) {
        let j_n = s_num.saturating_sub(1).min(out_jump.len());
        let s_n = s_num.min(out_data_sft.len());
        out_jump[..j_n].fill(0);
        out_data_sft[..s_n].fill(0);
        return 22;
    }

    let band_peak_abs = compute_band_peaks(seg, raw_mdct, active, pixel_num);
    let mut target_se = [0.0f32; MAX_BANDS];
    for s in 0..active {
        target_se[s] = -target_sft[s];
    }

    let (beam, beam_len) = run_adm_beam(active, &target_se, weights);
    select_best_adm_candidate(
        seg,
        active,
        &beam[..beam_len],
        &target_se,
        target_sft,
        weights,
        &band_peak_abs,
        power_of_2_tbl,
        out_jump,
        out_data_sft,
    )
}

fn stock_adm_candidate(
    seg: &SegmentSettings,
    active: usize,
    target_se: &[f32; MAX_BANDS],
    out_jump: &mut [u8],
) -> i32 {
    let s_num = seg.segment_num;
    let mut se_in = [0i32; MAX_BANDS];
    let base = target_se[0];
    for s in 1..active {
        se_in[s] = (target_se[s] - base).round() as i32;
    }
    let compare0 = se_in[1].abs();
    let mut index = 8i32;
    while index <= 22 && JUMP_TABLE[index as usize] < compare0 {
        index += 1;
    }
    if index > 8 {
        index -= 1;
    }
    let first_idx = index.clamp(8, 22);
    let mut est_control = 1i32;
    let mut estimate = 0i32;

    for i in 0..(s_num - 1) {
        let tgt = if i + 1 < active {
            se_in[i + 1]
        } else {
            estimate
        };
        let j = if tgt < estimate { 1u8 } else { 0u8 };
        out_jump[i] = j;
        let prev = if i == 0 { 0 } else { out_jump[i - 1] };
        estimate += adm_step(&mut index, &mut est_control, j, prev, i == 0);
    }
    first_idx
}

#[inline]
fn fixed_power2_for_sft(power_of_2_tbl: &[i32; 161], sft: i32) -> i32 {
    let power2 = if sft >= 0 {
        let idx = ((sft >> 4) as usize).min(160);
        power_of_2_tbl[idx] as f32 * 0.000_000_953_674_3_f32
    } else {
        let idx = ((((1 << 8) * 10 + 15 + sft) >> 4) as usize).min(160);
        power_of_2_tbl[idx] as f32 * 0.000_000_000_931_322_6_f32
    };
    (power2 * ((1i64) << 26) as f32) as i32
}

/// Applies `data_sft` to `raw_mdct` into `shifted_mdct` and computes `jump_level_top`
/// for both 16-bit and 24-bit streams. Returns `None` if even `offset_size == 511`
/// exceeds the 24-bit decoder `reserved_bits` bound.
fn apply_shift_and_jump_level_top(
    ebuffer: &mut EncoderWorkspace,
    raw_mdct: &[i32],
    data_sft: &[i32],
    shifted_mdct: &mut [i32],
) -> Option<i32> {
    let pixel_num = ebuffer.pixel_num as usize;
    let seg = &ebuffer.segment_setting;
    shifted_mdct[..pixel_num].copy_from_slice(&raw_mdct[..pixel_num]);

    for (s, &sft) in data_sft
        .iter()
        .enumerate()
        .take(seg.segment_num.min(MAX_BANDS))
    {
        let lo = seg.segment_offset[s];
        let hi = seg.segment_offset[s + 1].min(pixel_num);
        if lo >= hi || hi > pixel_num {
            break;
        }
        let fp2 = fixed_power2_for_sft(&ebuffer.power_of_2_tbl, sft);
        for elem in &mut shifted_mdct[lo..hi] {
            *elem = ((i64::from(*elem) * i64::from(fp2)) >> 26)
                .clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32;
        }
    }

    let mut peak = 0i32;
    for &v in &shifted_mdct[..pixel_num] {
        let a = v.saturating_abs();
        if a > peak {
            peak = a;
        }
    }
    if peak == 0 {
        return Some(0);
    }
    // Keep max quantized magnitude <= 0x00ff_ffff (24 bits) so bit_width(q) <= 24
    // and causal decoder `reserved_bits` never exceeds 24.
    const MAX_Q_24B: i64 = 0x00ff_ffff;
    for idx in 0..=511i32 {
        let lvl = ebuffer.level_table.level(idx);
        let level_q30 = (lvl * (1i32 << 30) as f32) as i64;
        let q_peak = (i64::from(peak) * level_q30 + (1i64 << 29)) >> 30;
        if q_peak <= MAX_Q_24B {
            return Some(idx);
        }
    }
    None
}

/// Returns base even cutoff from `segment_cutoff` clamped to `pixel_num`.
fn dynamic_cutoff(ebuffer: &EncoderWorkspace) -> usize {
    let base_cutoff = (ebuffer.segment_cutoff as usize).min(ebuffer.pixel_num as usize);
    (base_cutoff & !1).max(4)
}

/// Quantizes `shifted[0..cutoff]` in reversed wire order into `q_abs[0..cutoff]`
/// and `log_q[0..cutoff]`. Returns `(valid, nz_count)`.
fn quantize_shifted_bins(
    shifted: &[i32],
    cutoff: usize,
    pixel_num: usize,
    level: f32,
    q_abs: &mut [u32],
    log_q: &mut [i32],
) -> (usize, usize) {
    let cutoff = cutoff.min(pixel_num).min(shifted.len());
    if cutoff < 4 {
        q_abs[..cutoff].fill(0);
        log_q[..cutoff].fill(0);
        return (4, 0);
    }
    let level_q30 = (level * (1i32 << 30) as f32) as i64;
    let thresh_x2 = (1.0f32 / level) as i64;

    let mut nz_count = 0usize;
    let mut first_nz = cutoff;

    for i in 0..cutoff {
        let bin = cutoff - 1 - i;
        let abs_x = (shifted[bin] as i64).abs();
        let q = if (abs_x << 1) >= thresh_x2 {
            ((abs_x * level_q30 + (1i64 << 29)) >> 30) as u32
        } else {
            0
        };
        if q != 0 {
            nz_count += 1;
            if i < first_nz {
                first_nz = i;
            }
        }
        q_abs[i] = q;
        log_q[i] = (i32::from(bit_width(q))) << 7;
    }

    let valid = if first_nz >= cutoff {
        4usize
    } else {
        let orig_idx = (pixel_num - cutoff) + first_nz;
        let v = pixel_num - orig_idx + (orig_idx & 1);
        v.clamp(4, cutoff)
    };
    (valid, nz_count)
}

/// Generates `queue1`/`queue2` symbols (`lhdc_enc_symbol_generation`) without aliasing.
fn generate_lossy_symbols(
    queue1: &[u32],
    coding_step_0: usize,
    queue2: &mut [u8],
) -> Option<usize> {
    let size = queue1.len();
    let limit = queue2.len();
    if size == 0 || limit <= size {
        return None;
    }
    let step_0 = coding_step_0.min(size);
    let idx_max = size - step_0;

    let mut data2_idx = 0usize;
    for (i, &q) in queue1.iter().enumerate() {
        if q > 1 && data2_idx <= idx_max {
            data2_idx = i;
            queue2[i] = 2;
        } else {
            queue2[i] = (q & 1) as u8;
        }
    }
    if data2_idx < size - step_0 {
        data2_idx = size;
    }

    let mut size2 = size;
    let limit = queue2.len();
    for (i, &elem) in queue1.iter().enumerate() {
        let mut tmp;
        if i > data2_idx {
            tmp = elem >> 1;
        } else if elem <= 1 {
            continue;
        } else {
            tmp = elem - 2;
        }
        let mut stop = 0u32;
        if tmp != 0 {
            loop {
                if size2 + 3 >= limit {
                    return None;
                }
                if tmp < 4 {
                    break;
                }
                stop += 1;
                queue2[size2] = 2;
                queue2[size2 + 1] = ((tmp >> 1) & 1) as u8;
                queue2[size2 + 2] = (tmp & 1) as u8;
                size2 += 3;
                tmp >>= 2;
            }
            if stop != 0 {
                tmp -= 1;
            }
            if size2 + tmp as usize >= limit {
                return None;
            }
            for _ in 0..tmp.min(3) {
                queue2[size2] = 1;
                size2 += 1;
            }
        }
        if size2 >= limit {
            return None;
        }
        if tmp <= 2 {
            queue2[size2] = 0;
            size2 += 1;
        }
    }
    Some(size2)
}

fn split_residuals(
    ws: &mut PerceptualWorkspace,
    ebuffer: &EncoderWorkspace,
    cutoff: usize,
    valid: usize,
    symbol_flag: u8,
    init_bn_wire: i32,
) -> usize {
    let start = cutoff - valid;
    let q_slice = &ws.q_abs[start..cutoff];
    let log_slice = &ws.log_q[start..cutoff];
    let init_bn = if ebuffer.fdata_quant_rem_data_size == 0 {
        0
    } else {
        (init_bn_wire.clamp(0, 15)) << 7
    };

    let mut predictor = init_bn;
    let mut rem_sum = 0;
    for (((&q, &log_q), bits), symbol) in q_slice
        .iter()
        .zip(log_slice)
        .zip(&mut ws.res_bits[..valid])
        .zip(&mut ws.queue1[..valid])
    {
        *bits = ((predictor + 64) >> 7).clamp(0, 24);
        *symbol = q >> *bits;
        rem_sum += *bits as usize;
        predictor = if symbol_flag == 1 {
            (predictor * 7 + log_q) >> 3
        } else {
            (predictor * 3 + log_q * 5) >> 3
        };
    }

    rem_sum
}

fn symbol_limit(ws: &PerceptualWorkspace, enc: &EncoderWorkspace) -> usize {
    usize::try_from(enc.lossy_symbol_size_top)
        .unwrap_or(0)
        .min(ws.queue2.len())
        .min(enc.fdata_enc_buffer.level.symbols.len())
}

fn measure_lossy_channel_bits(
    ws: &mut PerceptualWorkspace,
    ebuffer: &EncoderWorkspace,
    enc_arith_base: &mut arith::EncoderBase,
    cutoff: usize,
    valid: usize,
    nz_count: usize,
    (symbol_flag, init_bn_wire): (u8, i32),
) -> Option<i32> {
    let rem_sum = split_residuals(ws, ebuffer, cutoff, valid, symbol_flag, init_bn_wire);
    let lsb_sign_bits = (rem_sum + nz_count).max(24) as i32;
    // The arithmetic stream needs at least one byte. With an explicit initial
    // value we still need the flag comparison for the neighbor search.
    if ebuffer.fdata_quant_rem_data_size == 0
        && ebuffer.header_data_size + lsb_sign_bits + 8 > ebuffer.enc_pixel_size_bits
    {
        return None;
    }
    let limit = symbol_limit(ws, ebuffer);
    let fdata_q_size = generate_lossy_symbols(
        &ws.queue1[..valid],
        ebuffer.segment_setting.codeing_step_0 as usize,
        &mut ws.queue2[..limit],
    )?;
    let mut counter = arith::Encoder::new(enc_arith_base, &mut []);
    counter.count_symbols(
        &ws.queue2[..valid],
        &ebuffer.init_fq_tbl_01,
        ebuffer.segment_setting.arith_init_0,
    )?;
    counter.count_symbols(
        &ws.queue2[valid..fdata_q_size],
        &ebuffer.init_fq_tbl_02,
        ebuffer.segment_setting.arith_init_1,
    )?;
    let arith_bytes = counter.counted_bytes();
    if arith_bytes
        > ws.queue2
            .len()
            .min(ebuffer.fdata_enc_buffer.level.arithmetic_bytes.len())
            .min(MAX_CH_BYTES + 64)
    {
        return None;
    }
    let arith_bytes = arith_bytes as i32;

    let total_bits = ebuffer.header_data_size + (arith_bytes << 3) + lsb_sign_bits;
    Some(total_bits)
}

#[derive(Clone, Copy)]
struct EntropyProbe {
    offset: i32,
    bits: i32,
    flag: u8,
    bn: i32,
}

#[derive(Default)]
struct OffsetSearch {
    winner: Option<WinnerParams>,
    // Only the last few full probes can overlap the refinement window.
    probes: [Option<EntropyProbe>; 4],
}

impl OffsetSearch {
    fn lookup(&self, offset: i32) -> Option<EntropyProbe> {
        self.probes[offset as usize % self.probes.len()].filter(|p| p.offset == offset)
    }

    fn remember(&mut self, probe: EntropyProbe) {
        self.probes[probe.offset as usize % self.probes.len()] = Some(probe);
    }
}

fn find_best_entropy_params(
    ws: &mut PerceptualWorkspace,
    ebuffer: &EncoderWorkspace,
    enc_arith_base: &mut arith::EncoderBase,
    cutoff: usize,
    valid: usize,
    nz_count: usize,
    both_flags: bool,
) -> Option<(i32, u8, i32)> {
    let start = cutoff - valid;
    let nat_wire = if ebuffer.fdata_quant_rem_data_size == 0 {
        0
    } else {
        (ws.log_q[start] >> 7).clamp(0, 15)
    };

    let mut best_bits = i32::MAX;
    let mut best_flag = 1u8;
    let flags: &[u8] = if both_flags { &[1u8, 0u8] } else { &[1u8] };
    for &flag in flags {
        if let Some(bits) = measure_lossy_channel_bits(
            ws,
            ebuffer,
            enc_arith_base,
            cutoff,
            valid,
            nz_count,
            (flag, nat_wire),
        ) {
            if bits < best_bits {
                best_bits = bits;
                best_flag = flag;
            }
        }
    }

    if best_bits == i32::MAX {
        None
    } else {
        Some((best_bits, best_flag, nat_wire))
    }
}

struct EntropyChoice {
    base: (i32, u8, i32),
    shorter: Option<(i32, i32)>,
}

fn refine_entropy_params(
    ws: &mut PerceptualWorkspace,
    ebuffer: &EncoderWorkspace,
    enc_arith_base: &mut arith::EncoderBase,
    cutoff: usize,
    valid: usize,
    nz_count: usize,
    cached: Option<EntropyProbe>,
) -> Option<EntropyChoice> {
    let (mut best_bits, best_flag, nat_wire) = match cached {
        Some(p) => (p.bits, p.flag, p.bn),
        None => {
            find_best_entropy_params(ws, ebuffer, enc_arith_base, cutoff, valid, nz_count, true)?
        }
    };
    if ebuffer.fdata_quant_rem_data_size == 0 {
        return Some(EntropyChoice {
            base: (best_bits, best_flag, nat_wire),
            shorter: None,
        });
    }
    let mut best_bn = nat_wire;
    let mut shortest = (best_bits, nat_wire);
    let neighbors = [nat_wire - 1, nat_wire + 1]
        .into_iter()
        .filter(|bn| (0..=15).contains(bn));
    for bn in neighbors.chain((nat_wire > 1).then_some(0)) {
        if let Some(bits) = measure_lossy_channel_bits(
            ws,
            ebuffer,
            enc_arith_base,
            cutoff,
            valid,
            nz_count,
            (best_flag, bn),
        ) {
            if bits < shortest.0 {
                shortest = (bits, bn);
            }
            if bits + 4 < best_bits {
                best_bits = bits;
                best_bn = bn;
            }
        }
    }
    Some(EntropyChoice {
        base: (best_bits, best_flag, best_bn),
        shorter: (shortest.0 < best_bits).then_some(shortest),
    })
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct WinnerParams {
    offset_size: i32,
    cutoff: usize,
    symbol_flag: u8,
    init_bn_wire: i32,
    spare: i32,
}

/// Binary-searches `offset_size in lo_off..=511` for the finest quantization step
/// that fits within `enc_pixel_size_bits` at `cutoff`.
fn bisect_offset_size(
    ws: &mut PerceptualWorkspace,
    ebuffer: &mut EncoderWorkspace,
    enc_arith_s: &mut arith::EncoderBase,
    lo_off: i32,
    cutoff: usize,
    pixel_num: usize,
    enc_pixel_size_bits: i32,
) -> OffsetSearch {
    let mut lo = lo_off.clamp(0, 511);
    let mut hi = 511i32;
    let mut search = OffsetSearch::default();

    while lo <= hi {
        let mid = lo + ((hi - lo) >> 1);
        let lvl = ebuffer.level_table.level(mid);
        let (valid, nz_count) = quantize_shifted_bins(
            &ws.shifted_mdct,
            cutoff,
            pixel_num,
            lvl,
            &mut ws.q_abs,
            &mut ws.log_q,
        );
        let both_flags = (hi - lo) <= 16;
        if let Some((bits, flag, bn)) = find_best_entropy_params(
            ws,
            ebuffer,
            enc_arith_s,
            cutoff,
            valid,
            nz_count,
            both_flags,
        ) {
            if both_flags {
                search.remember(EntropyProbe {
                    offset: mid,
                    bits,
                    flag,
                    bn,
                });
            }
            if bits <= enc_pixel_size_bits {
                search.winner = Some(WinnerParams {
                    offset_size: mid,
                    cutoff,
                    symbol_flag: flag,
                    init_bn_wire: bn,
                    spare: enc_pixel_size_bits - bits,
                });
                hi = mid - 1;
                continue;
            }
        }
        lo = mid + 1;
    }
    search
}

fn refined_magnitude(sample: u32, q: u32, level_q30: u64, spare: &mut i32) -> f64 {
    let value = f64::from(q);
    if q == 0 || *spare <= 0 {
        return value;
    }
    *spare -= 1;
    let down = u64::from(sample) * level_q30 < (u64::from(q) << 30);
    value + if down { -0.25 } else { 0.25 }
}

// The decoder spends leftover bits on nonzero bins from DC upwards. A slightly
// coarser scale can therefore give lower error after refinement.
fn refined_error(ws: &PerceptualWorkspace, cutoff: usize, level: f32, mut spare: i32) -> f64 {
    let level_q30 = (level * (1 << 30) as f32) as u64;
    let level = f64::from(level);
    let mut error = 0.0;
    for (&sample, &q) in ws.shifted_mdct[..cutoff]
        .iter()
        .zip(ws.q_abs[..cutoff].iter().rev())
    {
        let x = f64::from(sample.unsigned_abs()) * level;
        let reconstructed = refined_magnitude(sample.unsigned_abs(), q, level_q30, &mut spare);
        error += (x - reconstructed).powi(2);
    }
    error / (level * level)
}

fn refinement_steps(enc: &EncoderWorkspace) -> i32 {
    match (enc.khz, enc.pixel_num, enc.enc_pixel_size_byte) {
        (44_100, 240, 108..=110) | (48_000, 240, 80..=100) => 2,
        (44_100, 240, 111..=340) | (48_000, 240, 101..=312) => 1,
        _ => 0,
    }
}

fn refine_winning_offset(
    ws: &mut PerceptualWorkspace,
    ebuffer: &mut EncoderWorkspace,
    enc_arith_s: &mut arith::EncoderBase,
    jump_level_top: i32,
    pixel_num: usize,
    enc_pixel_size_bits: i32,
    search: OffsetSearch,
) -> WinnerParams {
    let win = search.winner.unwrap_or(WinnerParams {
        offset_size: 511,
        cutoff: 4,
        symbol_flag: 1,
        init_bn_wire: 0,
        spare: 0,
    });
    let extra = refinement_steps(ebuffer);
    let last = (win.offset_size + extra).min(511);
    let mut best_probe = win;
    let mut best_score = f64::INFINITY;
    for probe_off in (win.offset_size - 1).max(jump_level_top)..=last {
        let lvl = ebuffer.level_table.level(probe_off);
        let (valid, nz_count) = quantize_shifted_bins(
            &ws.shifted_mdct,
            win.cutoff,
            pixel_num,
            lvl,
            &mut ws.q_abs,
            &mut ws.log_q,
        );
        if let Some(EntropyChoice {
            base: (bits, flag, bn),
            shorter,
        }) = refine_entropy_params(
            ws,
            ebuffer,
            enc_arith_s,
            win.cutoff,
            valid,
            nz_count,
            search.lookup(probe_off),
        ) {
            if bits > enc_pixel_size_bits {
                continue;
            }
            let score = if extra > 0 {
                refined_error(ws, win.cutoff, lvl, enc_pixel_size_bits - bits)
            } else {
                f64::from(probe_off)
            };
            if score < best_score {
                best_score = score;
                // The four-bit predictor is already in every long-frame header.
                // Keep the scale ranking, but use spare bits when they reduce error.
                let (bits, bn) = match shorter {
                    Some((cost, next))
                        if extra > 0
                            && enc_pixel_size_bits - bits < nz_count as i32
                            && refined_error(ws, win.cutoff, lvl, enc_pixel_size_bits - cost)
                                < score =>
                    {
                        (cost, next)
                    }
                    _ => (bits, bn),
                };
                best_probe = WinnerParams {
                    offset_size: probe_off,
                    cutoff: win.cutoff,
                    symbol_flag: flag,
                    init_bn_wire: bn,
                    spare: enc_pixel_size_bits - bits,
                };
            }
        }
    }
    best_probe
}

struct QuantizedChannel {
    params: WinnerParams,
    valid: usize,
    nonzero: usize,
}

// Extra bits refine the next nonzero bins, even if their magnitudes didn't
// change. Compare the whole suffix before and after removing the masking gains.
fn reduces_quantization_error(
    ws: &PerceptualWorkspace,
    enc: &EncoderWorkspace,
    shifts: &[i32],
    original: &[u32],
    level: f32,
    first: usize,
    mut saved: i32,
) -> bool {
    let mut shaped = 0.0;
    let mut unshaped = 0.0;
    let level_q30 = (level * (1 << 30) as f32) as u64;
    let level = f64::from(level);
    let offsets = &enc.segment_setting.segment_offset;
    for (band, &shift) in offsets.windows(2).zip(shifts) {
        let mut delta = 0.0;
        for bin in band[0].max(first)..band[1].min(original.len()) {
            let i = original.len() - 1 - bin;
            let q = ws.q_abs[i];
            let old = original[i];
            if old == q && (q == 0 || saved == 0) {
                continue;
            }
            let sample = ws.shifted_mdct[bin].unsigned_abs();
            let x = f64::from(sample) * level;
            let value = refined_magnitude(sample, q, level_q30, &mut saved);
            delta += (x - value).powi(2) - (x - f64::from(old)).powi(2);
        }
        if delta != 0.0 {
            let gain = fixed_power2_for_sft(&enc.power_of_2_tbl, shift);
            shaped += delta;
            unshaped += delta / f64::from(gain).powi(2);
        }
    }
    shaped < 0.0 && unshaped < 0.0
}

fn quantize_winner(
    ws: &mut PerceptualWorkspace,
    enc: &mut EncoderWorkspace,
    arith: &mut arith::EncoderBase,
    params: WinnerParams,
    shifts: Option<&[i32]>,
) -> QuantizedChannel {
    let cutoff = params.cutoff;
    let level = enc.level_table.level(params.offset_size);
    let quantize = |ws: &mut PerceptualWorkspace| {
        quantize_shifted_bins(
            &ws.shifted_mdct,
            cutoff,
            enc.pixel_num as usize,
            level,
            &mut ws.q_abs,
            &mut ws.log_q,
        )
    };
    let (valid, nonzero) = quantize(ws);
    let mut result = QuantizedChannel {
        params,
        valid,
        nonzero,
    };
    // Keep the original quantizer on cold starts and abrupt rises.
    let Some(shifts) = shifts else {
        return result;
    };
    if !matches!(enc.khz, 44_100 | 48_000) || enc.pixel_num != 240 || params.spare >= nonzero as i32
    {
        return result;
    }

    let mut backup = [0; 240];
    let original = &mut backup[..cutoff];
    original.copy_from_slice(&ws.q_abs[..cutoff]);
    let mut skip = params.spare;
    let mut first = 0;
    let mut candidate_nz = nonzero;
    let mut changed = false;
    for i in (cutoff - valid..cutoff).rev() {
        let q = original[i];
        if q == 0 {
            continue;
        }
        if skip > 0 {
            skip -= 1;
            first = cutoff - i;
            continue;
        }
        // At a power of two, rounding down can save a residual bit.
        if !q.is_power_of_two() {
            continue;
        }
        // Keep the top pair and isolated tones. The lower neighbour has
        // already been processed, so it may no longer support this bin.
        if q == 1
            && (i < cutoff - valid + 2
                || i + 1 == cutoff
                || (original[i - 1] == 0 && ws.q_abs[i + 1] == 0))
        {
            continue;
        }
        let x = f64::from(ws.shifted_mdct[cutoff - 1 - i].unsigned_abs()) * f64::from(level);
        // Rounding down adds 1 + 2(x - q) to squared error in step units.
        if x < f64::from(q) - 0.45 {
            ws.q_abs[i] = q - 1;
            ws.log_q[i] -= 1 << 7;
            candidate_nz -= usize::from(q == 1);
            changed = true;
        }
    }
    if !changed {
        return result;
    }

    let bits = measure_lossy_channel_bits(
        ws,
        enc,
        arith,
        cutoff,
        valid,
        candidate_nz,
        (params.symbol_flag, params.init_bn_wire),
    );
    if bits.is_some_and(|cost| {
        let saved = enc.enc_pixel_size_bits - cost - params.spare;
        saved > 0 && reduces_quantization_error(ws, enc, shifts, original, level, first, saved)
    }) {
        result.nonzero = candidate_nz;
    } else {
        quantize(ws);
    }
    result
}

/// Writes final quantized symbols and arithmetic parameters into `ebuffer` and packs
/// the channel bitstream via `pack_fn`.
fn write_quant_state_and_pack<F>(
    ws: &mut PerceptualWorkspace,
    ebuffer: &mut EncoderWorkspace,
    enc_arith_s: &mut arith::EncoderBase,
    data_l_out: &mut [u32],
    channel: usize,
    quantized: QuantizedChannel,
    pack_fn: F,
) -> i32
where
    F: FnOnce(&mut EncoderWorkspace, &mut arith::EncoderBase, &mut BitOutputter, i32) -> i32,
{
    let pixel_num = ebuffer.pixel_num as usize;
    let QuantizedChannel {
        params: win,
        valid: final_valid,
        nonzero: final_nz,
    } = quantized;
    split_residuals(
        ws,
        ebuffer,
        win.cutoff,
        final_valid,
        win.symbol_flag,
        win.init_bn_wire,
    );
    let limit = symbol_limit(ws, ebuffer);
    let Some(final_q_size) = generate_lossy_symbols(
        &ws.queue1[..final_valid],
        ebuffer.segment_setting.codeing_step_0 as usize,
        &mut ebuffer.fdata_enc_buffer.level.symbols[..limit],
    ) else {
        return -1;
    };

    ebuffer.fdata_ch_buffer[channel].offset_size = win.offset_size;
    ebuffer.fdata_enc_buffer.lossy_fdata_buf[..pixel_num]
        .copy_from_slice(&ws.shifted_mdct[..pixel_num]);

    let level = &mut ebuffer.fdata_enc_buffer.level;
    level.valid = final_valid as i32;
    level.fdata_q_len = final_nz as i32;
    level.symbol_flag = i32::from(win.symbol_flag);
    level.fdata_q_size = final_q_size as i32;

    let q_start = win.cutoff - final_valid;
    let dst_start = pixel_num - final_valid;
    for (dst, &src) in level.fdata_q_quant[dst_start..pixel_num]
        .iter_mut()
        .zip(ws.q_abs[q_start..win.cutoff].iter())
    {
        *dst = src as i32;
    }
    level.fdata_q_quant_rem[..final_valid].copy_from_slice(&ws.res_bits[..final_valid]);
    let mut bo = BitOutputter::new(data_l_out);
    if pack_fn(ebuffer, enc_arith_s, &mut bo, channel as i32) < 0 {
        return -1;
    }
    bo.clear().map_or(-1, |n| n as i32)
}

/// Encodes one lossy channel from unshifted `ws.raw_mdct[channel]`, returning
/// encoded byte count written into `data_l_out` (or `-1` on encoder failure).
pub fn encode_lossy_channel_perceptual<F>(
    ws: &mut PerceptualWorkspace,
    ebuffer: &mut EncoderWorkspace,
    enc_arith_s: &mut arith::EncoderBase,
    data_l_out: &mut [u32],
    channel: usize,
    pack_fn: F,
) -> i32
where
    F: FnOnce(&mut EncoderWorkspace, &mut arith::EncoderBase, &mut BitOutputter, i32) -> i32,
{
    encode_with_shaping(ws, ebuffer, enc_arith_s, data_l_out, channel, 1.0, pack_fn)
}

// Independent masking can bury a quiet stereo component under centre-channel noise.
// Ease off when the channels share energy but still contain distinct information.
pub(crate) fn stereo_strength(left: &[i32], right: &[i32]) -> f32 {
    let (mut ll, mut rr, mut lr) = (0.0_f64, 0.0_f64, 0.0_f64);
    let mut previous: Option<(f64, f64)> = None;
    let (mut dl, mut dr, mut cross) = (0.0, 0.0, 0.0);
    for (&l, &r) in left.iter().zip(right) {
        let (l, r) = (f64::from(l), f64::from(r));
        if let Some((a, b)) = previous {
            dl += (l - a) * (l - a);
            dr += (r - b) * (r - b);
            cross += (l - a) * (r - b);
        }
        previous = Some((l, r));
        ll += l * l;
        rr += r * r;
        lr += l * r;
    }
    if ll == 0.0 || rr == 0.0 {
        return 1.0;
    }
    // Keep full masking for bright material with strong high-frequency energy.
    let smooth = (1.0_f64 - 10.0 * (dl + dr) / (ll + rr)).clamp(0.0, 1.0);
    let shared = 2.0 * lr.abs() / (ll + rr);
    let distinct = (1.0 - lr * lr / (ll * rr)).clamp(0.0, 1.0);
    // Remove shared bass before checking whether the quiet side is noise-like.
    let side_flux = dl * rr + dr * ll - 2.0 * lr * cross;
    let side_energy = 2.0 * (ll * rr - lr * lr);
    let distinct = if side_flux < 0.1 * side_energy {
        distinct * (1.0 + smooth.powi(8))
    } else {
        distinct
    };
    1.0 - 0.7 * (smooth * (shared * 2.0).min(1.0) * (distinct * 32.0).min(1.0)) as f32
}

pub(crate) fn encode_with_shaping<F>(
    ws: &mut PerceptualWorkspace,
    ebuffer: &mut EncoderWorkspace,
    enc_arith_s: &mut arith::EncoderBase,
    data_l_out: &mut [u32],
    channel: usize,
    strength: f32,
    pack_fn: F,
) -> i32
where
    F: FnOnce(&mut EncoderWorkspace, &mut arith::EncoderBase, &mut BitOutputter, i32) -> i32,
{
    let pixel_num = ebuffer.pixel_num as usize;
    let khz = ebuffer.khz;
    let enc_pixel_size_byte = ebuffer.enc_pixel_size_byte as usize;
    let enc_pixel_size_bits = ebuffer.enc_pixel_size_bits;

    let mut jump = [0u8; MAX_BANDS];
    let mut data_sft = [0i32; MAX_BANDS];

    ws.configure(khz, ebuffer.pixel_num, &ebuffer.segment_setting);
    let active_bands = ws.active_bands;
    let mut cutoff_eff = dynamic_cutoff(ebuffer);
    let bpb = (enc_pixel_size_byte as f32 * 8.0) / (cutoff_eff.max(1) as f32);

    let (targets, use_history) = compute_perceptual_target(ws, ebuffer, channel, bpb, strength);
    let first_idx = beam_search_adm(
        &ebuffer.segment_setting,
        active_bands,
        &targets.target_sft,
        &targets.weights,
        &ws.raw_mdct[channel][..pixel_num],
        pixel_num,
        &ebuffer.power_of_2_tbl,
        &mut jump,
        &mut data_sft,
    );

    let s_num = ebuffer.segment_setting.segment_num;
    ebuffer.fdata_enc_buffer.lossy_jump_adus_num = first_idx;
    ebuffer.fdata_enc_buffer.lossy_jump_adus_parameter[..s_num - 1]
        .copy_from_slice(&jump[..s_num - 1]);

    let Some(jump_level_top) = apply_shift_and_jump_level_top(
        ebuffer,
        &ws.raw_mdct[channel][..pixel_num],
        &data_sft,
        &mut ws.shifted_mdct[..pixel_num],
    ) else {
        return -1;
    };
    ebuffer.fdata_enc_buffer.jump_level_top = jump_level_top;

    let search = loop {
        let search = bisect_offset_size(
            ws,
            ebuffer,
            enc_arith_s,
            jump_level_top,
            cutoff_eff,
            pixel_num,
            enc_pixel_size_bits,
        );
        if search.winner.is_some() || cutoff_eff <= 4 {
            break search;
        }
        cutoff_eff = ((cutoff_eff * 3) / 4).max(4) & !1;
    };
    let win = refine_winning_offset(
        ws,
        ebuffer,
        enc_arith_s,
        jump_level_top.clamp(0, 511),
        pixel_num,
        enc_pixel_size_bits,
        search,
    );
    let shifts = use_history.then_some(&data_sft[..s_num]);
    let quantized = quantize_winner(ws, ebuffer, enc_arith_s, win, shifts);
    write_quant_state_and_pack(
        ws,
        ebuffer,
        enc_arith_s,
        data_l_out,
        channel,
        quantized,
        pack_fn,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lhdc_enc::lhdc_enc_workspace::EncoderWorkspace;

    #[test]
    fn split_residuals_tracks_both_predictors_after_leading_zeros() {
        let mut enc = EncoderWorkspace::new(48000, 50, 240, 960, 48);
        assert_eq!(enc.reset(50, 48000, 24, 2, 160), 0);
        let mut ws = PerceptualWorkspace::new(240, 4800);
        ws.q_abs[2..11].copy_from_slice(&[0, 3, 7, 255, 1, 0, 17, 222, 127]);
        for i in 2..11 {
            ws.log_q[i] = i32::from(bit_width(ws.q_abs[i])) << 7;
        }
        for (flag, bits, symbols) in [
            (
                0,
                [3, 1, 2, 3, 6, 3, 1, 4, 6],
                [0, 1, 1, 31, 0, 0, 8, 13, 1],
            ),
            (
                1,
                [3, 3, 3, 3, 3, 3, 3, 3, 4],
                [0, 0, 0, 31, 0, 0, 2, 27, 7],
            ),
        ] {
            let count = split_residuals(&mut ws, &enc, 11, 9, flag, 3);
            assert_eq!(&ws.res_bits[..9], &bits);
            assert_eq!(&ws.queue1[..9], &symbols);
            assert_eq!(count, bits.iter().sum::<i32>() as usize);
        }
    }

    #[test]
    fn fixed_predictor_skips_probes_that_cannot_fit() {
        let mut enc = EncoderWorkspace::new(48000, 50, 240, 960, 48);
        let mut ws = PerceptualWorkspace::new(240, 4800);
        let mut arith = arith::EncoderBase::default();
        ws.q_abs[..240].fill(128);
        ws.log_q[..240].fill(8 << 7);
        for bytes in [125, 160] {
            assert_eq!(enc.reset(50, 48000, 24, 2, bytes), 0);
            let bits = measure_lossy_channel_bits(&mut ws, &enc, &mut arith, 240, 240, 240, (1, 0));
            if bytes == 125 {
                assert_eq!(bits, None);
                let residual = split_residuals(&mut ws, &enc, 240, 240, 1, 0);
                enc.enc_pixel_size_bits = enc.header_data_size + residual as i32 + 240 + 8;
                for fits_minimum in [true, false] {
                    let probe = measure_lossy_channel_bits(
                        &mut ws,
                        &enc,
                        &mut arith,
                        240,
                        240,
                        240,
                        (1, 0),
                    );
                    assert_eq!(probe.is_some(), fits_minimum);
                    enc.enc_pixel_size_bits -= 1;
                }
            } else {
                // A different initial value can still change the winning flag's bit count.
                assert!(bits.unwrap() > enc.enc_pixel_size_bits);
            }
        }
    }

    #[test]
    fn symbol_limit_retries_with_a_smaller_cutoff() {
        let mut enc = EncoderWorkspace::new(48000, 50, 240, 960, 48);
        let mut ws = PerceptualWorkspace::new(240, 4800);
        for (limit, expected) in [(120, 100), (160, 134)] {
            assert_eq!(enc.reset(50, 48000, 24, 2, 312), 0);
            enc.lossy_symbol_size_top = limit;
            ws.raw_mdct[0][..240].fill(1 << 28);
            let mut valid = None;
            let result = encode_lossy_channel_perceptual(
                &mut ws,
                &mut enc,
                &mut arith::EncoderBase::default(),
                &mut [0; 256],
                0,
                |e, _, _, _| {
                    valid = Some(e.fdata_enc_buffer.level.valid);
                    0
                },
            );
            assert_eq!(result, 0);
            assert_eq!(valid, Some(expected));
        }
    }

    #[test]
    fn exhausted_symbol_buffer_never_packs_stale_data() {
        let mut ebuf = EncoderWorkspace::new(48000, 50, 240, 960, 48);
        assert_eq!(ebuf.reset(50, 48000, 24, 2, 125), 0);
        ebuf.lossy_symbol_size_top = 0;
        let mut ws = PerceptualWorkspace::new(240, 4800);
        ws.queue2.fill(2);
        let result = encode_lossy_channel_perceptual(
            &mut ws,
            &mut ebuf,
            &mut arith::EncoderBase::default(),
            &mut [0; 256],
            0,
            |_, _, _, _| panic!("packing after symbol generation failed"),
        );
        assert_eq!(result, -1);
    }

    #[test]
    fn refinement_checks_alternate_initial_values_after_a_cache_hit() {
        let mut enc = EncoderWorkspace::new(48000, 50, 240, 960, 48);
        assert_eq!(enc.reset(50, 48000, 24, 2, 250), 0);
        let mut ws = PerceptualWorkspace::new(240, 4800);
        let mut arith = arith::EncoderBase::default();
        // A four-bit saving is a tie when ranking offsets.
        for (first, step, saved, delta) in [(7, 5, 6, 1), (64, 15, 6, -1), (256, 15, 0, 0)] {
            for i in 0..240 {
                let q = if i == 0 {
                    first
                } else {
                    (i * step % 117 + 1) as u32
                };
                ws.q_abs[i] = q;
                ws.log_q[i] = i32::from(bit_width(q)) << 7;
            }
            let (bits, flag, bn) =
                find_best_entropy_params(&mut ws, &enc, &mut arith, 240, 240, 240, true).unwrap();
            let probe = EntropyProbe {
                offset: 0,
                bits,
                flag,
                bn,
            };
            let refined =
                refine_entropy_params(&mut ws, &enc, &mut arith, 240, 240, 240, Some(probe))
                    .unwrap();
            assert_eq!(refined.base, (bits - saved, flag, bn + delta));
        }
    }

    #[test]
    fn refinement_reuses_only_exact_offset_matches() {
        let mut enc = EncoderWorkspace::new(48000, 50, 240, 960, 48);
        let mut ws = PerceptualWorkspace::new(240, 4800);
        let mut arith = arith::EncoderBase::default();
        for (i, bin) in ws.shifted_mdct[..240].iter_mut().enumerate() {
            *bin = ((i * 12973 % 65537) as i32 - 32768) * 1024;
        }
        for bytes in [80, 125, 160, 183, 221, 250, 279, 309, 312] {
            assert_eq!(enc.reset(50, 48000, 24, 2, bytes), 0);
            let budget = enc.enc_pixel_size_bits;
            let search = bisect_offset_size(&mut ws, &mut enc, &mut arith, 0, 240, 240, budget);
            let winner = search.winner.unwrap();
            let probe = search.probes.iter().flatten().next().unwrap();
            assert!(probe.bits >= enc.header_data_size + 24);
            assert!(search.lookup(probe.offset).is_some());
            assert!(search.lookup(probe.offset + 4).is_none());
            let empty = OffsetSearch {
                winner: Some(winner),
                ..Default::default()
            };
            let cached =
                refine_winning_offset(&mut ws, &mut enc, &mut arith, 0, 240, budget, search);
            let fresh = refine_winning_offset(&mut ws, &mut enc, &mut arith, 0, 240, budget, empty);
            assert_eq!(cached, fresh, "{bytes} bytes");
            let choice = (fresh.offset_size, fresh.init_bn_wire);
            match bytes {
                183 => assert_eq!(choice, (424, 4)), // One extra refinement bit.
                221 => assert_eq!(fresh.init_bn_wire, 5),
                // Saving four bits helps at 309 bytes, but raises the error at 279.
                279 => {
                    assert_eq!(choice, (371, 6));
                    let lvl = enc.level_table.level(371);
                    let (valid, nz) = quantize_shifted_bins(
                        &ws.shifted_mdct,
                        240,
                        240,
                        lvl,
                        &mut ws.q_abs,
                        &mut ws.log_q,
                    );
                    let costs = [6, 7].map(|bn| {
                        measure_lossy_channel_bits(
                            &mut ws,
                            &enc,
                            &mut arith,
                            240,
                            valid,
                            nz,
                            (fresh.symbol_flag, bn),
                        )
                    });
                    assert_eq!(costs, [Some(2223), Some(2219)]);
                    assert!(refined_error(&ws, 240, lvl, 9) < refined_error(&ws, 240, lvl, 13));
                }
                309 => assert_eq!(choice, (352, 8)),
                312 => assert_eq!(choice, (351, 8)),
                _ => {}
            }
        }
    }

    #[test]
    fn refinement_keeps_the_predictor_on_ties_and_outside_the_search_window() {
        let mut enc = EncoderWorkspace::new(48000, 50, 240, 960, 48);
        let mut ws = PerceptualWorkspace::new(240, 4800);
        let mut arith = arith::EncoderBase::default();
        for (bytes, scale, errors) in [(233, 1, [240.0, 240.0]), (322, 8, [8.0, 0.0])] {
            assert_eq!(enc.reset(50, 48000, 24, 2, bytes), 0);
            let budget = enc.enc_pixel_size_bits;
            // At offset 3 a quarter-step is two units. One unit is an exact tie.
            for (i, bin) in ws.shifted_mdct[..240].iter_mut().rev().enumerate() {
                let q = if i == 0 {
                    256
                } else {
                    (i as i32 * 2 % 117 + 1) * scale
                };
                let residual = if bytes == 233 {
                    1
                } else {
                    2 * i32::from(i >= 223)
                };
                *bin = q * 8 + residual;
            }
            let level = enc.level_table.level(3);
            let (valid, nz) = quantize_shifted_bins(
                &ws.shifted_mdct,
                240,
                240,
                level,
                &mut ws.q_abs,
                &mut ws.log_q,
            );
            let choice =
                refine_entropy_params(&mut ws, &enc, &mut arith, 240, valid, nz, None).unwrap();
            assert_eq!(choice.base, (budget - 15, 0, 9));
            assert_eq!(choice.shorter, Some((budget - 17, 8)));
            assert_eq!(
                [15, 17].map(|spare| refined_error(&ws, 240, level, spare)),
                errors
            );
            let search = bisect_offset_size(&mut ws, &mut enc, &mut arith, 0, 240, 240, budget);
            let win = refine_winning_offset(&mut ws, &mut enc, &mut arith, 0, 240, budget, search);
            assert_eq!((win.offset_size, win.init_bn_wire), (3, 9), "{bytes} bytes");
        }
    }

    #[test]
    fn refinement_trades_a_half_step_only_for_lower_error() {
        let mut enc = EncoderWorkspace::new(48000, 50, 240, 960, 48);
        assert_eq!(enc.reset(50, 48000, 24, 2, 80), 0);
        let mut ws = PerceptualWorkspace::new(240, 4800);
        let mut arith = arith::EncoderBase::default();
        let budget = enc.enc_pixel_size_bits;
        // At step 8, bin 176 is equidistant from 0 and 8. Dropping it frees
        // one bit beyond the three already paid for, moving bin 3 from 16 to 18.
        ws.shifted_mdct[..180].fill(16);
        ws.shifted_mdct[176] = 4;
        for (sample, retained) in [(18, 0), (16, 1), (17, 1)] {
            ws.shifted_mdct[3] = sample;
            let search = bisect_offset_size(&mut ws, &mut enc, &mut arith, 0, 180, 240, budget);
            let win = refine_winning_offset(&mut ws, &mut enc, &mut arith, 0, 240, budget, search);
            let result = quantize_winner(&mut ws, &mut enc, &mut arith, win, Some(&[0; MAX_BANDS]));
            assert_eq!(result.nonzero, 179 + retained);
            assert_eq!(
                (ws.q_abs[3], ws.log_q[3]),
                (retained as u32, retained as i32 * 128)
            );
        }
    }

    #[test]
    fn refinement_requires_lower_error_in_both_domains() {
        let mut enc = EncoderWorkspace::new(48000, 50, 240, 960, 48);
        assert_eq!(enc.reset(50, 48000, 24, 2, 80), 0);
        let mut ws = PerceptualWorkspace::new(240, 4800);
        ws.configure(48000, 240, &enc.segment_setting);
        let shifts = [0; MAX_BANDS];
        let mut original = [0u32; 240];
        original[239] = 8;
        ws.q_abs[239] = 9;
        for (sample, expected) in [(70, true), (65, false)] {
            ws.shifted_mdct[0] = sample;
            assert_eq!(
                reduces_quantization_error(&ws, &enc, &shifts, &original, 0.125, 0, 1),
                expected
            );
        }
    }

    #[test]
    fn refinement_spends_bits_from_dc_and_skips_zero_bins() {
        let mut ws = PerceptualWorkspace::new(240, 4800);
        ws.shifted_mdct[..4].copy_from_slice(&[0, -7, 5, 8]);
        ws.q_abs[..4].copy_from_slice(&[2, 1, 2, 0]);
        assert_eq!(refined_error(&ws, 4, 0.25, 0), 2.0);
        assert_eq!(refined_error(&ws, 4, 0.25, 1), 1.0);
        assert_eq!(refined_error(&ws, 4, 0.25, 2), 0.0);
        assert_eq!(refined_error(&ws, 4, 0.25, 3), 1.0);
    }

    #[test]
    fn stereo_shaping_preserves_mono_and_tracks_shared_energy() {
        let left = [1000; 240];
        let mut right = [800; 240];
        assert_eq!(stereo_strength(&left, &right), 1.0);
        assert_eq!(stereo_strength(&left, &[0; 240]), 1.0);
        right[120..].fill(1200);
        let strength = stereo_strength(&left, &right);
        assert!((0.3..0.4).contains(&strength));
        assert_eq!(strength, stereo_strength(&right, &left));
        right.iter_mut().step_by(2).for_each(|x| *x = 0);
        assert_eq!(stereo_strength(&left, &right), 1.0);
    }

    #[test]
    fn stereo_boost_tracks_side_frequency_over_shared_bass() {
        for (frequency, expected) in [(700.0, 0.735), (8000.0, 0.862)] {
            let mut left = [0; 240];
            let mut right = [0; 240];
            for (i, (l, r)) in left.iter_mut().zip(&mut right).enumerate() {
                let t = std::f64::consts::TAU * i as f64 / 48000.0;
                let bass = 30000.0 * (t * 300.0).sin();
                let detail = 1200.0 * (t * frequency).sin();
                *l = (bass + detail).round() as i32;
                *r = (bass - detail).round() as i32;
            }
            let strength = stereo_strength(&left, &right);
            assert!(
                (strength - expected).abs() < 0.001,
                "{frequency} Hz: {strength}"
            );
            assert_eq!(strength, stereo_strength(&left, &right.map(|x| -x)));
            assert_eq!(strength, stereo_strength(&right, &left));
        }
    }

    #[test]
    fn stereo_boost_requires_a_smooth_side_signal() {
        let left = [1000; 240];
        let mut right = [920; 240];
        right[120..].fill(1080);
        let smooth = stereo_strength(&left, &right);
        // Twelve transitions put this balanced square wave exactly at the side flux limit.
        for (i, sample) in right.iter_mut().enumerate() {
            *sample = if (i + 10) % 40 < 20 { 920 } else { 1080 };
        }
        assert!(stereo_strength(&left, &right) > 0.85);
        for pair in right.chunks_exact_mut(2) {
            pair.copy_from_slice(&[920, 1080]);
        }
        let noisy = stereo_strength(&left, &right);
        assert!(smooth < 0.75 && noisy > 0.85, "{smooth} {noisy}");
        assert_eq!(noisy, stereo_strength(&right, &left));
        right.iter_mut().for_each(|x| *x = -*x);
        assert_eq!(noisy, stereo_strength(&left, &right));
    }

    #[test]
    fn refinement_steps_follow_frame_geometry() {
        let mut enc = EncoderWorkspace::new(96000, 50, 480, 1920, 96);
        for (rate, interval, bytes, expected) in [
            (44100, 50, 107, 0),
            (44100, 50, 108, 2),
            (44100, 50, 110, 2),
            (44100, 50, 111, 1),
            (44100, 50, 340, 1),
            (44100, 50, 341, 0),
            (48000, 50, 79, 0),
            (48000, 50, 80, 2),
            (48000, 50, 100, 2),
            (48000, 50, 101, 1),
            (48000, 50, 156, 1),
            (48000, 50, 157, 1),
            (48000, 50, 312, 1),
            (48000, 50, 313, 0),
            (48000, 100, 157, 0),
            (96000, 50, 157, 0),
        ] {
            assert_eq!(
                enc.reset(interval, rate, 24, 2, bytes),
                0,
                "{rate} {interval} {bytes}"
            );
            assert_eq!(refinement_steps(&enc), expected);
        }
    }

    #[test]
    fn attack_strength_tracks_resolution_and_payload() {
        let mut enc = EncoderWorkspace::new(96000, 50, 480, 1920, 96);
        for (rate, bits, bytes, expected) in [
            (48000, 24, 79, 0.75),
            (48000, 24, 100, 0.25),
            (48000, 24, 101, 0.125),
            (48000, 24, 156, 0.125),
            (48000, 24, 157, 0.25),
            (48000, 16, 100, 0.25),
            (48000, 16, 125, 0.1875),
            (48000, 16, 157, 0.25),
            (96000, 24, 125, 0.25),
        ] {
            assert_eq!(enc.reset(50, rate, bits, 2, bytes), 0);
            let mut pcm = vec![0; enc.pixel_num as usize];
            assert_eq!(shaping_strength(&pcm, &enc, 0.75), 0.75);
            pcm[120] = 32000;
            assert_eq!(shaping_strength(&pcm, &enc, 0.75), expected);
        }
    }

    #[test]
    fn bass_attack_only_limits_shaping_on_supported_frames() {
        let mut enc = EncoderWorkspace::new(96000, 50, 480, 1920, 96);
        let bass: [i32; 240] =
            std::array::from_fn(|i| (100_000.0 * (i as f64 * 0.013).sin()) as i32);
        for (rate, bytes, expected) in [
            (48_000, 79, 0.75),
            (48_000, 80, 0.5),
            (48_000, 156, 0.5),
            (48_000, 157, 0.75),
            (44_100, 125, 0.75),
        ] {
            assert_eq!(enc.reset(50, rate, 24, 2, bytes), 0);
            let mut pcm = bass;
            assert_eq!(shaping_strength(&pcm, &enc, 0.75), 0.75);
            pcm[120] += 800_000;
            assert_eq!(shaping_strength(&pcm, &enc, 0.75), expected);
            assert_eq!(shaping_strength(&pcm, &enc, 0.375), 0.375);
        }
    }

    #[test]
    fn bass_attack_needs_two_smooth_blocks_and_yields_to_an_isolated_hit() {
        let mut pcm = [1000; 240];
        pcm[30] = 9000;
        assert_eq!(detect_attack(&pcm, 48_000, 125), Attack::None);
        pcm[30] = 1000;
        pcm[60] = 9000;
        assert_eq!(detect_attack(&pcm, 48_000, 125), Attack::OverBass);
        pcm[120] = 1_000_000;
        assert_eq!(detect_attack(&pcm, 48_000, 125), Attack::Isolated);
    }

    #[test]
    fn bass_attack_rejects_ripple_and_requires_a_sharp_power_rise() {
        let mut pcm = [32; 240];
        // Thirty unit steps give exactly 1/1024 of the first block's power.
        for x in pcm[30..60].iter_mut().step_by(2) {
            *x -= 1;
        }
        pcm[60] = 256;
        assert_eq!(detect_attack(&pcm, 48_000, 125), Attack::None);
        pcm[30..60].fill(32);
        assert_eq!(detect_attack(&pcm, 48_000, 125), Attack::OverBass);
        pcm[60] = -32;
        assert_eq!(detect_attack(&pcm, 48_000, 125), Attack::None);

        // A shorter pulse has the same two edges but less total power.
        pcm.fill(1);
        pcm[60..74].fill(16);
        assert_eq!(detect_attack(&pcm, 48_000, 125), Attack::None);
        pcm[73] = 1;
        assert_eq!(detect_attack(&pcm, 48_000, 125), Attack::OverBass);
    }

    #[test]
    fn isolated_attack_requires_both_energy_ratios_to_exceed_the_threshold() {
        let mut pcm = [0; 240];
        pcm[29] = 1;
        pcm[30..60].fill(17);
        assert_eq!(detect_attack(&pcm, 44_100, 125), Attack::None);
        pcm[30..60].fill(0);
        pcm[30] = 64;
        assert_eq!(detect_attack(&pcm, 44_100, 125), Attack::None);
        pcm[30] = 65;
        assert_eq!(detect_attack(&pcm, 44_100, 125), Attack::Isolated);

        pcm.fill(0);
        pcm[7] = 16;
        pcm[8] = 2048;
        assert_eq!(detect_attack(&pcm, 48_000, 125), Attack::None);
    }

    // Silence and steady-tone fixtures must never trigger the bass correction.
    fn should_protect_attack(pcm: &[i32], sample_rate: i32, channel_bytes: i32) -> bool {
        let attack = detect_attack(pcm, sample_rate, channel_bytes);
        assert_ne!(attack, Attack::OverBass);
        attack == Attack::Isolated
    }

    fn has_isolated_attack(pcm: &[i32]) -> bool {
        should_protect_attack(pcm, 48_000, 125)
    }

    #[test]
    fn early_attack_needs_silence_and_a_supported_budget() {
        assert!(!should_protect_attack(&[0; 7], 48_000, 100));
        assert!(should_protect_attack(
            &[0, 0, 0, 0, 0, 0, 0, 1],
            48_000,
            100
        ));
        let mut early = [0; 240];
        assert!(!should_protect_attack(&early, 48_000, 100));
        early[15] = 32000;
        for bytes in [80, 100, 156, 157, 250] {
            assert!(should_protect_attack(&early, 48_000, bytes));
        }
        for bytes in [79, 251] {
            assert!(!should_protect_attack(&early, 48_000, bytes));
        }
        assert!(!should_protect_attack(&early, 44_100, 100));
        early[14] = 1;
        assert!(!should_protect_attack(&early, 48_000, 100));
        early[14] = 0;
        early[15] = 0;
        early[29] = -32000;
        assert!(should_protect_attack(&early, 48_000, 100));
    }

    #[test]
    fn short_silence_prefix_requires_a_clear_onset() {
        for onset in 4..15 {
            let mut pcm = [0; 240];
            pcm[onset] = -8000;
            pcm[onset + 1] = 32000;
            for bytes in [80, 125, 250] {
                assert!(should_protect_attack(&pcm, 48_000, bytes), "{onset}");
            }
            assert!(!should_protect_attack(&pcm, 48_000, 251));
            assert!(!should_protect_attack(&pcm, 44_100, 125));
            pcm[onset] = 1;
            assert!(!should_protect_attack(&pcm, 48_000, 125));
            pcm[3] = 8000;
            assert!(!should_protect_attack(&pcm, 48_000, 125));
        }
    }

    #[test]
    fn isolated_attack_requires_a_quiet_lead_in() {
        for n in [240, 480, 960] {
            let mut pcm = vec![0; n];
            assert!(!has_isolated_attack(&pcm));
            pcm[n / 2] = 32000;
            assert!(has_isolated_attack(&pcm));
            pcm[0] = 32000;
            assert!(!has_isolated_attack(&pcm));
            for (i, sample) in pcm.iter_mut().enumerate() {
                *sample = (16384.0 * (i as f64 * 0.17).sin()) as i32;
            }
            assert!(!has_isolated_attack(&pcm));
        }
    }

    #[test]
    fn moving_average_exact_matches_boundary_taps() {
        let input = [100, -40, 20, 60, -80, 120, 0, -200];
        let mut out = [0i32; 8];
        moving_average_exact(&input, &mut out);
        assert_eq!(out[0], 100);
        // (100 - 40 + 20 + 60 + 2) / 4 = 142 / 4 = 35
        assert_eq!(out[1], div_round(100 - 40 + 20 + 60, 4));
        // last two taps: div3(sum(input[5..8])) and input[len - 2]
        let sum_tail: i32 = input[5..8].iter().sum();
        assert_eq!(out[6], div::<3>(sum_tail));
        assert_eq!(out[7], input[6]);
    }

    #[test]
    fn decode_adm_envelope_clamps_and_handles_sentinel() {
        let mut ebuf = EncoderWorkspace::new(48000, 50, 240, 960, 48);
        assert_eq!(ebuf.reset(50, 48000, 16, 2, 125), 0);
        let seg = &ebuf.segment_setting;
        let jump = [0u8; MAX_BANDS];
        let mut out_sft = [123i32; MAX_BANDS];

        // Sentinel 23 forces zero shift across all segments.
        decode_adm_envelope(seg, 23, &jump[..seg.segment_num - 1], &mut out_sft);
        assert!(out_sft[..seg.segment_num].iter().all(|&v| v == 0));

        // Monotonic all-zero jump ramps up strongly and hits clamp bounds.
        decode_adm_envelope(seg, 22, &jump[..seg.segment_num - 1], &mut out_sft);
        for &sft in &out_sft[..seg.segment_num] {
            assert!((-1024..=2560).contains(&sft));
        }
        assert_ne!(out_sft[0], out_sft[seg.segment_num - 1]);
    }

    #[test]
    fn beam_search_adm_stays_within_safe_shift_and_beats_or_ties_stock() {
        let mut ebuf = EncoderWorkspace::new(48000, 50, 240, 960, 48);
        assert_eq!(ebuf.reset(50, 48000, 24, 2, 312), 0);
        let seg = &ebuf.segment_setting;
        let active = 28;
        let mut target_sft = [0.0f32; MAX_BANDS];
        let mut weights = [0.0f32; MAX_BANDS];
        for s in 0..active {
            target_sft[s] = if s < 10 { -600.0 } else { 700.0 };
            weights[s] = if s < 18 { 1.5 } else { 0.8 };
        }
        let mut raw_mdct = [0i32; 240];
        raw_mdct[10] = 1 << 28;
        raw_mdct[180] = 1 << 24;

        let mut jump = [0u8; MAX_BANDS];
        let mut data_sft = [0i32; MAX_BANDS];
        let first_idx = beam_search_adm(
            seg,
            active,
            &target_sft,
            &weights,
            &raw_mdct,
            240,
            &ebuf.power_of_2_tbl,
            &mut jump,
            &mut data_sft,
        );

        assert!((8..=22).contains(&first_idx));
        for &sft in &data_sft[..active] {
            assert!(
                sft <= MAX_SAFE_POS_SFT,
                "encoder shift {sft} exceeded safe ceiling {MAX_SAFE_POS_SFT}"
            );
        }

        // Verify weighted zero-mean error is <= stock heuristic error.
        let mut stock_jump = [0u8; MAX_BANDS];
        let mut target_se = [0.0f32; MAX_BANDS];
        for s in 0..active {
            target_se[s] = -target_sft[s];
        }
        let stock_first = stock_adm_candidate(seg, active, &target_se, &mut stock_jump);
        let band_peaks = [1 << 28; MAX_BANDS];
        let mut tmp_sft = [0i32; MAX_BANDS];
        let beam_err = score_adm_candidate(
            seg,
            first_idx,
            active,
            &jump[..seg.segment_num - 1],
            &target_sft,
            &weights,
            &band_peaks,
            &ebuf.power_of_2_tbl,
            &mut tmp_sft,
        )
        .expect("beam candidate must be valid");
        if let Some(stock_err) = score_adm_candidate(
            seg,
            stock_first,
            active,
            &stock_jump[..seg.segment_num - 1],
            &target_sft,
            &weights,
            &band_peaks,
            &ebuf.power_of_2_tbl,
            &mut tmp_sft,
        ) {
            assert!(beam_err <= stock_err + 1e-3);
        }
    }

    #[test]
    fn jump_level_top_bounds_quantized_magnitude_to_24_bits() {
        let mut ebuf = EncoderWorkspace::new(96000, 50, 480, 1920, 96);
        assert_eq!(ebuf.reset(50, 96000, 24, 2, 312), 0);
        let pixel_num = ebuf.pixel_num as usize;
        let bin1 = ebuf.segment_setting.segment_offset[1];
        let mut raw_mdct = [0i32; 480];
        raw_mdct[bin1] = 1 << 27;
        let mut data_sft = [0i32; MAX_BANDS];
        data_sft[1] = 512; // +2 octaves boost -> 1 << 29 (non-wrapping)
        let mut shifted = [0i32; 480];

        let top = apply_shift_and_jump_level_top(&mut ebuf, &raw_mdct, &data_sft, &mut shifted)
            .expect("within 24b level budget");
        assert!(top > 0 && top < 511, "expected 0 < top < 511, got {top}");
        let lvl = ebuf.level_table.level(top);
        let level_q30 = (lvl * (1i32 << 30) as f32) as i64;
        let q = (i64::from(shifted[bin1].abs()) * level_q30 + (1i64 << 29)) >> 30;
        assert!(q <= 0x00ff_ffff, "q={q} exceeded 24-bit bound");
        assert_eq!(pixel_num, 480);

        // Extreme boost must saturate cleanly to i32::MAX without wrapping to 0.
        raw_mdct[bin1] = 1 << 29;
        data_sft[1] = 1024;
        let top_sat = apply_shift_and_jump_level_top(&mut ebuf, &raw_mdct, &data_sft, &mut shifted)
            .expect("saturated magnitude still bounded");
        assert_eq!(shifted[bin1], i32::MAX);
        assert!(top_sat > 0 && top_sat < 511);
    }

    /// Reference implementation of stock `lhdc_enc_freq_shift` `lossy_fdata_ave` over a
    /// zero-padded buffer matching legacy `lossy_fdata_buf`.
    fn stock_freq_shift_avg_eng(
        segment: &SegmentSettings,
        data: &[i32],
        logarithm_by_2_tbl: &[u32; 64],
    ) -> i32 {
        let mut padded = [0i32; MAX_FRAME_SAMPLES * 2];
        padded[..data.len()].copy_from_slice(data);
        let mut se = [0i32; MAX_BANDS];
        let mut data_sft = [0i32; MAX_BANDS];
        let mut dirty_bottom = 0i32;
        let s_num = segment.segment_num;
        for (s, elem) in se[..s_num].iter_mut().enumerate() {
            let mut acc = 0i32;
            for &datum in &padded[segment.segment_offset[s]..segment.segment_offset[s + 1]] {
                acc = acc.wrapping_add(((i64::from(datum) * i64::from(datum)) >> 31) as i32);
            }
            *elem = ((i64::from(acc) * i64::from(segment.segment_scale[s]))
                >> segment.segment_scale_jump) as i32;
            dirty_bottom = dirty_bottom.wrapping_add(*elem);
        }
        data_sft[s_num - 2] = (((644_245_094_i64 * i64::from(se[s_num - 1])) >> 31)
            + ((858_993_459_i64 * i64::from(se[s_num - 2])) >> 31)
            + ((429_496_729_i64 * i64::from(se[s_num - 3])) >> 31)
            + ((214_748_364_i64 * i64::from(se[s_num - 4])) >> 31))
            as i32;
        data_sft[s_num - 1] = (((1_503_238_553_i64 * i64::from(se[s_num - 1])) >> 31)
            + ((429_496_729_i64 * i64::from(se[s_num - 2])) >> 31)
            + ((214_748_364_i64 * i64::from(se[s_num - 3])) >> 31))
            as i32;
        data_sft[0] = (((1_503_238_553_i64 * i64::from(se[0])) >> 31)
            + ((429_496_729_i64 * i64::from(se[1])) >> 31)
            + ((214_748_364_i64 * i64::from(se[2])) >> 31)) as i32;
        data_sft[1] = (((644_245_094_i64 * i64::from(se[0])) >> 31)
            + ((858_993_459_i64 * i64::from(se[1])) >> 31)
            + ((429_496_729_i64 * i64::from(se[2])) >> 31)
            + ((214_748_364_i64 * i64::from(se[3])) >> 31)) as i32;
        for i in 2..(s_num - 2) {
            data_sft[i] = (((214_748_364_i64 * (i64::from(se[i - 2]) + i64::from(se[i + 2])))
                >> 31)
                + ((858_993_459_i64 * i64::from(se[i])) >> 31)
                + ((429_496_729_i64 * (i64::from(se[i - 1]) + i64::from(se[i + 1]))) >> 31))
                as i32;
        }
        dirty_bottom =
            ((i64::from(dirty_bottom) * i64::from(segment.segment_num_inv)) >> 31) as i32;
        dirty_bottom = (((i64::from(dirty_bottom) * 214_748_i64) >> 31) as i32).max(1);
        let log_dirty_bottom =
            (log2_table_lookup(dirty_bottom as u32, logarithm_by_2_tbl) + 31 * (1 << 8)) >> 1;
        let mut avg = 0i32;
        for &e in &data_sft[..s_num] {
            let tmp = log2_table_lookup(e as u32, logarithm_by_2_tbl);
            avg = avg.wrapping_add(if e < dirty_bottom {
                log_dirty_bottom
            } else {
                (tmp + 31 * (1 << 8)) >> 1
            });
        }
        ((i64::from(avg) * i64::from(segment.segment_num_inv)) >> 31) as i32
    }

    #[test]
    fn cal_avg_eng_matches_stock_formula_bit_exact() {
        // Test 481 (192k), 480 (256k), 482 (128k), 960 (96kHz), and 1920 (192kHz).
        let configs = [
            (48000, 60),
            (48000, 160),
            (48000, 40),
            (96000, 312),
            (192000, 500),
        ];
        for (khz, frm_bytes) in configs {
            let mut ebuf =
                EncoderWorkspace::new(khz, 50, khz * 5 / 1000, khz * 10 / 500, khz / 500);
            assert_eq!(ebuf.reset(50, khz, 24, 2, frm_bytes), 0);
            let n = ebuf.pixel_num as usize;

            // Silence, low straddling band (hits bin 226..240 on 48k), and broadband signals.
            let silence = vec![0i32; n];
            assert_eq!(
                cal_avg_eng(&ebuf.segment_setting, &silence, &ebuf.logarithm_by_2_tbl),
                stock_freq_shift_avg_eng(&ebuf.segment_setting, &silence, &ebuf.logarithm_by_2_tbl)
            );

            let mut straddle = vec![0i32; n];
            straddle[n - 2] = 1 << 24;
            straddle[n / 2] = -(1 << 20);
            assert_eq!(
                cal_avg_eng(&ebuf.segment_setting, &straddle, &ebuf.logarithm_by_2_tbl),
                stock_freq_shift_avg_eng(
                    &ebuf.segment_setting,
                    &straddle,
                    &ebuf.logarithm_by_2_tbl
                )
            );

            let mut sweep = vec![0i32; n];
            for (k, slot) in sweep.iter_mut().enumerate() {
                *slot = (((k as i32 * 1_103_515_245).wrapping_add(12345)) >> 4) ^ (1 << 22);
            }
            assert_eq!(
                cal_avg_eng(&ebuf.segment_setting, &sweep, &ebuf.logarithm_by_2_tbl),
                stock_freq_shift_avg_eng(&ebuf.segment_setting, &sweep, &ebuf.logarithm_by_2_tbl)
            );
        }
    }

    #[test]
    fn isolated_spectral_null_does_not_turn_noise_into_a_tone() {
        let mut ws = PerceptualWorkspace::new(240, 4800);
        let mut seg = SegmentSettings {
            segment_num: 1,
            ..Default::default()
        };
        seg.segment_offset[1] = 4;
        ws.configure(48_000, 240, &seg);
        let offset =
            |bins: [i32; 4]| measure_band_energies_and_sfm(&ws, &seg, &bins, 240).offset_db[0];
        let level = 1 << 24;
        let flat = offset([level; 4]);
        let notch = offset([level, 0, -level, level]);
        let tone = offset([level, 0, 0, 0]);
        assert!(flat < notch && notch < tone);
        // Three equal powers and one floored bin give about 14 dB of flatness loss.
        let fraction = (notch - flat) / (tone - flat);
        assert!((0.46..0.48).contains(&fraction), "{fraction}");
        assert!((notch - offset([1024, 0, -1024, 1024])).abs() < 0.01);
        assert_eq!(offset([0; 4]), flat);
        for (rate, samples) in [(44_100, 240), (48_000, 480)] {
            ws.configure(rate, samples, &seg);
            let offset = |bins: [i32; 4]| {
                measure_band_energies_and_sfm(&ws, &seg, &bins, samples as usize).offset_db[0]
            };
            assert_eq!(offset([level, 0, -level, level]), offset([level, 0, 0, 0]));
            assert_eq!(offset([0; 4]), flat);
        }
    }

    #[test]
    fn configure_invalidates_cache_on_segment_table_change() {
        let mut ebuf = EncoderWorkspace::new(48000, 50, 240, 4800, 48);
        let mut ws = PerceptualWorkspace::new(240, 4800);
        // 192 kbps stereo -> 60 B/ch -> SEGMENT_RATE_480 (seg_num = 32)
        assert_eq!(ebuf.reset(50, 48000, 16, 2, 60), 0);
        ws.configure(ebuf.khz, ebuf.pixel_num, &ebuf.segment_setting);
        let off_192 = ws.configured_segment_offsets;
        let bark_192 = ws.band_bark;
        let bands_192 = ws.active_bands;
        // 256 kbps stereo -> 80 B/ch -> SEGMENT_RATE_480_HR (seg_num = 32, different offsets!)
        assert_eq!(ebuf.reset(50, 48000, 16, 2, 80), 0);
        ws.configure(ebuf.khz, ebuf.pixel_num, &ebuf.segment_setting);
        assert_ne!(off_192, ws.configured_segment_offsets);
        assert_ne!(bark_192, ws.band_bark);
        // 128 kbps stereo -> 40 B/ch -> SEGMENT_RATE_480_LB
        assert_eq!(ebuf.reset(50, 48000, 16, 2, 40), 0);
        ws.configure(ebuf.khz, ebuf.pixel_num, &ebuf.segment_setting);
        assert_ne!(bands_192, ws.active_bands);
        assert_eq!(
            &ws.configured_segment_offsets[..=ebuf.segment_setting.segment_num],
            &ebuf.segment_setting.segment_offset[..=ebuf.segment_setting.segment_num]
        );
    }

    #[test]
    fn quantize_shifted_bins_nz_count_matches_actual_nonzero_at_high_offset() {
        let mut ebuf = EncoderWorkspace::new(48000, 50, 240, 960, 48);
        assert_eq!(ebuf.reset(50, 48000, 16, 2, 50), 0);
        let level = ebuf.level_table.level(505);
        let thresh_x2 = (1.0f32 / level) as i64;
        // Pick exact boundary magnitudes around thresh_x2 / 2 where f32 truncation
        // can produce q == 0 even when (abs_x << 1) >= thresh_x2.
        let half = (thresh_x2 >> 1) as i32;
        let mut shifted = [0i32; 240];
        shifted[10] = half;
        shifted[11] = half + 1;
        shifted[20] = half + 2;
        shifted[25] = half * 3;
        let mut q_abs = [0u32; 240];
        let mut log_q = [0i32; 240];
        let (valid, nz_count) =
            quantize_shifted_bins(&shifted, 120, 240, level, &mut q_abs, &mut log_q);
        let actual_nz = q_abs[..120].iter().filter(|&&q| q != 0).count();
        assert_eq!(nz_count, actual_nz);
        assert!(valid >= 4 && (valid & 1) == 0);
    }
}
