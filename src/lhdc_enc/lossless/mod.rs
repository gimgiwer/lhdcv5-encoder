//! LHDC v5 lossless per-channel encoder, workspace, and hybrid energy/budget gates.

pub mod arith;
pub mod dataout;
pub mod lpc;
pub mod nbyte_esti;
pub mod raw;

pub use dataout::{encoded_data_decrypt, encoded_data_encrypt};

use crate::lhdc_enc::lossless::arith::encode_quotients;
use crate::lhdc_enc::lossless::dataout::pack_lossless_channel;
use crate::lhdc_enc::lossless::lpc::{
    apply_overlap_crossfade, apply_taper, autocorrelation, build_overlap_weights, build_taper,
    levinson, quantize, residuals, taper_half, LpcFloat, QuantLpc, MAX_ORDER, MIN_ORDER,
};
use crate::lhdc_enc::lossless::nbyte_esti::{
    estimate_total_bits, fixed_bit_overhead, min_quotient_bits, select_k_rice, warmup_fits_mode1,
};

pub const MAX_CHANNELS: usize = 2;
pub const MAX_FRAME_SAMPLES: usize = 960;
pub const MAX_OVERLAP_SAMPLES: usize = 240;
pub const MAX_BLOCK_SAMPLES: usize = MAX_FRAME_SAMPLES + MAX_OVERLAP_SAMPLES;
/// Upper bound on compressed channel output bytes (well above 96k/24b max budget).
pub const MAX_CH_BYTES: usize = 4096;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CompressionEffort {
    #[default]
    Standard,
    High,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum LosslessError {
    #[error("invalid lossless configuration: sr={sr}, bps={bps}, interval={interval}")]
    InvalidConfig { sr: u32, bps: u8, interval: u16 },
    #[error("invalid channel index {ch}")]
    InvalidChannel { ch: usize },
    #[error("input PCM slice length {got} does not match expected {expected}")]
    InvalidInputLen { got: usize, expected: usize },
    #[error("encoded bitstream exceeds channel budget of {budget_bytes} bytes")]
    BudgetOverflow { budget_bytes: usize },
    #[error("lpc_mode=1 warmup sample overflowed reduced bit width")]
    WarmupOverflow,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LosslessConfig {
    pub sample_rate: u32,
    pub bits_per_sample: u8,
    pub interval: u16,
    pub effort: CompressionEffort,
}

impl LosslessConfig {
    pub fn validate(self) -> Result<(usize, usize), LosslessError> {
        let sr_ok = matches!(self.sample_rate, 44100 | 48000 | 96000);
        let bps_ok = matches!(self.bits_per_sample, 16 | 24);
        let interval_ok = self.interval >= 25 && (self.interval % 25 == 0) && self.interval <= 100;
        let combo_ok = !(self.sample_rate == 96000 && self.bits_per_sample != 24);
        if !sr_ok || !bps_ok || !interval_ok || !combo_ok {
            return Err(LosslessError::InvalidConfig {
                sr: self.sample_rate,
                bps: self.bits_per_sample,
                interval: self.interval,
            });
        }
        let n = LosslessEncoder::frame_samples_for(self.sample_rate, self.interval)?;
        let m = LosslessEncoder::overlap_samples_for(self.sample_rate, self.interval);
        Ok((n, m))
    }
}

/// Preallocated scratch and overlap buffers for zero-allocation per-frame encoding.
pub struct LosslessWorkspace {
    x_buf: Box<[i32]>,
    xw_f32: Box<[f32]>,
    xw_f64: Box<[f64]>,
    taper_mode0_f32: Box<[f32]>,
    taper_mode1_f32: Box<[f32]>,
    taper_mode0_f64: Box<[f64]>,
    taper_mode1_f64: Box<[f64]>,
    ov_wa: Box<[f64]>,
    ov_wb: Box<[f64]>,
    zz: Box<[u32]>,
    best_zz: Box<[u32]>,
    arith_buf: Box<[u8]>,
    best_arith_buf: Box<[u8]>,
    overlap_hist: [Box<[i32]>; MAX_CHANNELS],
    ch_prev_was_lossless: [bool; MAX_CHANNELS],
}

impl Default for LosslessWorkspace {
    fn default() -> Self {
        Self::new()
    }
}

impl LosslessWorkspace {
    pub fn new() -> Self {
        Self {
            x_buf: vec![0i32; MAX_BLOCK_SAMPLES].into_boxed_slice(),
            xw_f32: vec![0.0f32; MAX_BLOCK_SAMPLES].into_boxed_slice(),
            xw_f64: vec![0.0f64; MAX_BLOCK_SAMPLES].into_boxed_slice(),
            taper_mode0_f32: vec![0.0f32; MAX_BLOCK_SAMPLES / 4].into_boxed_slice(),
            taper_mode1_f32: vec![0.0f32; MAX_BLOCK_SAMPLES / 4].into_boxed_slice(),
            taper_mode0_f64: vec![0.0f64; MAX_BLOCK_SAMPLES / 4].into_boxed_slice(),
            taper_mode1_f64: vec![0.0f64; MAX_BLOCK_SAMPLES / 4].into_boxed_slice(),
            ov_wa: vec![0.0f64; MAX_OVERLAP_SAMPLES].into_boxed_slice(),
            ov_wb: vec![0.0f64; MAX_OVERLAP_SAMPLES].into_boxed_slice(),
            zz: vec![0u32; MAX_BLOCK_SAMPLES].into_boxed_slice(),
            best_zz: vec![0u32; MAX_BLOCK_SAMPLES].into_boxed_slice(),
            arith_buf: vec![0u8; MAX_CH_BYTES].into_boxed_slice(),
            best_arith_buf: vec![0u8; MAX_CH_BYTES].into_boxed_slice(),
            overlap_hist: [
                vec![0i32; MAX_OVERLAP_SAMPLES].into_boxed_slice(),
                vec![0i32; MAX_OVERLAP_SAMPLES].into_boxed_slice(),
            ],
            ch_prev_was_lossless: [true; MAX_CHANNELS],
        }
    }

    fn prepare_tables(&mut self, frame_samples: usize, overlap_samples: usize, bps: u8) {
        let len0 = frame_samples;
        let len1 = frame_samples + overlap_samples;
        let h0 = taper_half(len0);
        let h1 = taper_half(len1);
        if bps == 24 {
            build_taper(&mut self.taper_mode0_f64[..h0]);
            build_taper(&mut self.taper_mode1_f64[..h1]);
        } else {
            build_taper(&mut self.taper_mode0_f32[..h0]);
            build_taper(&mut self.taper_mode1_f32[..h1]);
        }
        build_overlap_weights(
            &mut self.ov_wa[..overlap_samples],
            &mut self.ov_wb[..overlap_samples],
        );
        self.clear_history();
    }

    fn clear_history(&mut self) {
        for hist in &mut self.overlap_hist {
            hist.fill(0);
        }
        self.ch_prev_was_lossless = [true; MAX_CHANNELS];
    }
}

pub struct LosslessEncoder {
    config: LosslessConfig,
    frame_samples: usize,
    overlap_samples: usize,
    ws: LosslessWorkspace,
}

impl LosslessEncoder {
    pub fn new(config: LosslessConfig) -> Result<Self, LosslessError> {
        let (frame_samples, overlap_samples) = config.validate()?;
        let mut ws = LosslessWorkspace::new();
        ws.prepare_tables(frame_samples, overlap_samples, config.bits_per_sample);
        Ok(Self {
            config,
            frame_samples,
            overlap_samples,
            ws,
        })
    }

    pub fn reset(&mut self, config: LosslessConfig) -> Result<(), LosslessError> {
        let (frame_samples, overlap_samples) = config.validate()?;
        // The immutable analysis windows depend only on block geometry and precision.
        let reuse_tables = self.frame_samples == frame_samples
            && self.overlap_samples == overlap_samples
            && self.config.bits_per_sample == config.bits_per_sample;
        self.config = config;
        self.frame_samples = frame_samples;
        self.overlap_samples = overlap_samples;
        if reuse_tables {
            self.ws.clear_history();
        } else {
            self.ws
                .prepare_tables(frame_samples, overlap_samples, config.bits_per_sample);
        }
        Ok(())
    }

    #[inline]
    pub fn set_effort(&mut self, effort: CompressionEffort) {
        self.config.effort = effort;
    }

    #[inline]
    pub fn frame_samples(&self) -> usize {
        self.frame_samples
    }

    #[inline]
    pub fn overlap_samples(&self) -> usize {
        self.overlap_samples
    }

    #[inline]
    pub fn raw_channel_bytes(&self) -> usize {
        ((self.config.bits_per_sample as usize + 7) >> 3) * self.frame_samples
    }

    #[inline]
    pub fn is_channel_prev_lossless(&self, ch: usize) -> bool {
        self.ws
            .ch_prev_was_lossless
            .get(ch)
            .copied()
            .unwrap_or(false)
    }

    /// Saves the last `overlap_samples` of `pcm` for `ch` and clears
    /// `ch_prev_was_lossless[ch]` so the next lossless frame uses `lpc_mode = 1`.
    pub fn record_lossy_fallback(&mut self, ch: usize, pcm: &[i32]) -> Result<(), LosslessError> {
        if ch >= MAX_CHANNELS {
            return Err(LosslessError::InvalidChannel { ch });
        }
        if pcm.len() != self.frame_samples {
            return Err(LosslessError::InvalidInputLen {
                got: pcm.len(),
                expected: self.frame_samples,
            });
        }
        let m = self.overlap_samples;
        let tail_start = self.frame_samples - m;
        self.ws.overlap_hist[ch][..m].copy_from_slice(&pcm[tail_start..]);
        self.ws.ch_prev_was_lossless[ch] = false;
        Ok(())
    }

    /// Packs `pcm` as `LLESS_RAW` (LE 16/24-bit + `encoded_data_encrypt` on first
    /// 8 bytes) and records overlap state so a subsequent compressed frame enters
    /// via `lpc_mode = 1`.
    pub fn encode_raw_channel(
        &mut self,
        ch: usize,
        pcm: &[i32],
        out: &mut [u8],
    ) -> Result<usize, LosslessError> {
        if ch >= MAX_CHANNELS {
            return Err(LosslessError::InvalidChannel { ch });
        }
        if pcm.len() != self.frame_samples {
            return Err(LosslessError::InvalidInputLen {
                got: pcm.len(),
                expected: self.frame_samples,
            });
        }
        let written = raw::pack_raw_channel(pcm, self.config.bits_per_sample, out)?;
        self.record_lossy_fallback(ch, pcm)?;
        Ok(written)
    }

    /// Encodes one channel using stateful `lpc_mode` (`0` if previous frame was
    /// lossless, `1` after lossy/raw fallback). On error, automatically records
    /// overlap history for the next frame.
    pub fn encode_channel(
        &mut self,
        ch: usize,
        pcm: &[i32],
        out: &mut [u8],
    ) -> Result<usize, LosslessError> {
        self.encode_channel_stateful(ch, pcm, out, false)
    }

    /// Retry only if the standard predictor exceeds the frame budget or a warmup field.
    pub(crate) fn encode_channel_recover(
        &mut self,
        ch: usize,
        pcm: &[i32],
        out: &mut [u8],
    ) -> Result<usize, LosslessError> {
        self.encode_channel_stateful(ch, pcm, out, true)
    }

    fn encode_channel_stateful(
        &mut self,
        ch: usize,
        pcm: &[i32],
        out: &mut [u8],
        retry_on_overflow: bool,
    ) -> Result<usize, LosslessError> {
        if ch >= MAX_CHANNELS {
            return Err(LosslessError::InvalidChannel { ch });
        }
        let lpc_mode = if self.ws.ch_prev_was_lossless[ch] {
            0
        } else {
            1
        };
        match self.encode_channel_block(ch, pcm, lpc_mode, out, retry_on_overflow) {
            Ok(used) => {
                self.ws.ch_prev_was_lossless[ch] = true;
                Ok(used)
            }
            Err(e) => {
                let _ = self.record_lossy_fallback(ch, pcm);
                Err(e)
            }
        }
    }

    /// Encodes one channel with an explicit `lpc_mode` (`0` or `1`) without
    /// mutating `ch_prev_was_lossless`.
    pub fn encode_channel_with_mode(
        &mut self,
        ch: usize,
        pcm: &[i32],
        lpc_mode: u8,
        out: &mut [u8],
    ) -> Result<usize, LosslessError> {
        self.encode_channel_block(ch, pcm, lpc_mode, out, false)
    }

    fn encode_channel_block(
        &mut self,
        ch: usize,
        pcm: &[i32],
        lpc_mode: u8,
        out: &mut [u8],
        retry_on_overflow: bool,
    ) -> Result<usize, LosslessError> {
        if ch >= MAX_CHANNELS {
            return Err(LosslessError::InvalidChannel { ch });
        }
        if pcm.len() != self.frame_samples {
            return Err(LosslessError::InvalidInputLen {
                got: pcm.len(),
                expected: self.frame_samples,
            });
        }
        if out.len() < 9 || out.len() > MAX_CH_BYTES {
            return Err(LosslessError::BudgetOverflow {
                budget_bytes: out.len(),
            });
        }

        let n = self.frame_samples;
        let m = if lpc_mode == 1 {
            self.overlap_samples
        } else {
            0
        };
        let block_len = m + n;
        let bps = self.config.bits_per_sample;

        if lpc_mode == 1 {
            let ws = &mut self.ws;
            apply_overlap_crossfade(
                &ws.overlap_hist[ch][..m],
                &ws.ov_wa[..m],
                &ws.ov_wb[..m],
                &mut ws.x_buf[..m],
            );
            ws.x_buf[m..block_len].copy_from_slice(pcm);
        } else {
            self.ws.x_buf[..n].copy_from_slice(pcm);
        }

        // Fast-check lpc_mode=1 warmup range for minimum order 5 (if even order 5
        // overflows, higher orders will also fail since widths are monotonic).
        if lpc_mode == 1 && !warmup_fits_mode1(&self.ws.x_buf[..block_len], MIN_ORDER, bps) {
            return Err(LosslessError::WarmupOverflow);
        }

        let first = self.ws.x_buf[0];
        let is_constant = self.ws.x_buf[..block_len].iter().all(|&s| s == first);
        if is_constant {
            let lpc = QuantLpc::CONSTANT;
            let num_res = block_len - lpc.order;
            self.ws.zz[..num_res].fill(0);
            let k_rice = 0u8;
            let fixed_bits = fixed_bit_overhead(lpc.order, num_res, k_rice, lpc_mode, bps);
            let max_arith_bytes = (out.len() * 8).saturating_sub(fixed_bits) / 8;
            if max_arith_bytes == 0 {
                return Err(LosslessError::BudgetOverflow {
                    budget_bytes: out.len(),
                });
            }
            let arith_len = encode_quotients(
                &self.ws.zz[..num_res],
                k_rice,
                &mut self.ws.arith_buf[..max_arith_bytes],
            )
            .map_err(|_| LosslessError::BudgetOverflow {
                budget_bytes: out.len(),
            })?;
            return pack_lossless_channel(
                lpc_mode,
                &lpc,
                &self.ws.arith_buf[..arith_len],
                k_rice,
                &self.ws.zz[..num_res],
                &self.ws.x_buf[..lpc.order],
                bps,
                out,
            );
        }

        if bps == 24 {
            self.encode_non_constant::<f64>(block_len, lpc_mode, out, retry_on_overflow)
        } else {
            self.encode_non_constant::<f32>(block_len, lpc_mode, out, retry_on_overflow)
        }
    }

    fn encode_non_constant<F: LpcFloat + WorkspaceFloatExt>(
        &mut self,
        block_len: usize,
        lpc_mode: u8,
        out: &mut [u8],
        retry_on_overflow: bool,
    ) -> Result<usize, LosslessError> {
        let bps = self.config.bits_per_sample;
        // Pack strictly within `enc_frm_len` bytes (`out.len() * 8` bits, zero-padded).
        let budget_bits = out.len() * 8;
        let k_max = if bps == 24 { 31u8 } else { 15u8 };

        // Compute windowed autocorrelation and Levinson-Durbin.
        let lev = {
            let half = taper_half(block_len);
            let (x_buf, win, xw) = F::workspace_slices(&mut self.ws, lpc_mode, half, block_len);
            apply_taper(x_buf, win, xw);
            let r = autocorrelation(xw);
            levinson(&r)
        };

        if self.config.effort == CompressionEffort::Standard {
            let standard = (|| {
                let order = lev.order;
                if lpc_mode == 1 && !warmup_fits_mode1(&self.ws.x_buf[..block_len], order, bps) {
                    return Err(LosslessError::WarmupOverflow);
                }
                let lpc = quantize(&lev.sets[order - 1], order);
                let num_res = block_len - order;
                let sum_zz = residuals(
                    &self.ws.x_buf[..block_len],
                    &lpc,
                    &mut self.ws.zz[..num_res],
                );
                let k_rice = select_k_rice(sum_zz, num_res, bps);
                let fixed_bits = fixed_bit_overhead(order, num_res, k_rice, lpc_mode, bps);
                let max_arith_bytes = budget_bits.saturating_sub(fixed_bits) / 8;
                if max_arith_bytes == 0 {
                    return Err(LosslessError::BudgetOverflow {
                        budget_bytes: out.len(),
                    });
                }
                let arith_len = encode_quotients(
                    &self.ws.zz[..num_res],
                    k_rice,
                    &mut self.ws.arith_buf[..max_arith_bytes],
                )
                .map_err(|_| LosslessError::BudgetOverflow {
                    budget_bytes: out.len(),
                })?;

                pack_lossless_channel(
                    lpc_mode,
                    &lpc,
                    &self.ws.arith_buf[..arith_len],
                    k_rice,
                    &self.ws.zz[..num_res],
                    &self.ws.x_buf[..order],
                    bps,
                    out,
                )
            })();
            // A shorter predictor can omit a late warmup field without dropping any overlap samples.
            if !retry_on_overflow
                || !matches!(
                    standard,
                    Err(LosslessError::BudgetOverflow { .. } | LosslessError::WarmupOverflow)
                )
            {
                return standard;
            }
        }

        // Reuse the same taper, autocorrelation, LPC sets, and overlap prefix.
        // History is only committed once a complete channel has been packed.
        let mut cap_bits = budget_bits;
        let mut best_lpc = QuantLpc::CONSTANT;
        let mut best_k = 0u8;
        let mut best_arith_len = 0usize;
        let mut saw_warmup_overflow = false;

        for order in MIN_ORDER..=lev.max_order.min(MAX_ORDER) {
            if lpc_mode == 1 && !warmup_fits_mode1(&self.ws.x_buf[..block_len], order, bps) {
                saw_warmup_overflow = true;
                continue;
            }
            let lpc = quantize(&lev.sets[order - 1], order);
            let num_res = block_len - order;
            let sum_zz = residuals(
                &self.ws.x_buf[..block_len],
                &lpc,
                &mut self.ws.zz[..num_res],
            );
            let k_base = select_k_rice(sum_zz, num_res, bps);

            let k_lo = k_base.saturating_sub(2);
            let k_hi = (k_base + 2).min(k_max);
            let extra_zero = (k_base == 3).then_some(0);
            let min_k = extra_zero.unwrap_or(k_lo);
            // Each larger k adds one remainder bit per residual. Even an
            // empty arithmetic stream needs a flush byte.
            let fixed = fixed_bit_overhead(order, num_res, min_k, lpc_mode, bps);
            let available = cap_bits.saturating_sub(fixed);
            if available < 8 || min_quotient_bits(&self.ws.zz[..num_res], min_k) >= available {
                continue;
            }

            // Preserve the ranking and tie order, including the extra k=0.
            let mut scored = [(usize::MAX, 0u8); 6];
            let mut n_cand = 0usize;
            for k in (k_lo..=k_hi).chain(extra_zero) {
                let est = estimate_total_bits(&self.ws.zz[..num_res], order, k, lpc_mode, bps);
                scored[n_cand] = (est, k);
                n_cand += 1;
            }
            scored[..n_cand].sort_unstable_by_key(|&(est, _)| est);

            for &(_, k_rice) in scored[..n_cand.min(2)].iter() {
                // The standard pass already tried this pair at the full budget.
                if self.config.effort == CompressionEffort::Standard
                    && order == lev.order
                    && k_rice == k_base
                {
                    continue;
                }
                let fixed_bits = fixed_bit_overhead(order, num_res, k_rice, lpc_mode, bps);
                let max_arith_bytes = cap_bits.saturating_sub(fixed_bits) / 8;
                if max_arith_bytes == 0 {
                    continue;
                }
                if let Ok(arith_len) = encode_quotients(
                    &self.ws.zz[..num_res],
                    k_rice,
                    &mut self.ws.arith_buf[..max_arith_bytes],
                ) {
                    // A tie keeps the earlier candidate.
                    cap_bits = fixed_bits + arith_len * 8 - 1;
                    best_lpc = lpc;
                    best_k = k_rice;
                    best_arith_len = arith_len;
                    self.ws.best_zz[..num_res].copy_from_slice(&self.ws.zz[..num_res]);
                    self.ws.best_arith_buf[..arith_len]
                        .copy_from_slice(&self.ws.arith_buf[..arith_len]);
                }
            }
        }

        if best_arith_len == 0 {
            return Err(if saw_warmup_overflow {
                LosslessError::WarmupOverflow
            } else {
                LosslessError::BudgetOverflow {
                    budget_bytes: out.len(),
                }
            });
        }

        let num_res = block_len - best_lpc.order;
        pack_lossless_channel(
            lpc_mode,
            &best_lpc,
            &self.ws.best_arith_buf[..best_arith_len],
            best_k,
            &self.ws.best_zz[..num_res],
            &self.ws.x_buf[..best_lpc.order],
            bps,
            out,
        )
    }

    /// Computes `N = (sr_nom * interval) / 10000`.
    pub fn frame_samples_for(sr: u32, interval: u16) -> Result<usize, LosslessError> {
        let sr_nom = if sr == 44100 { 48000 } else { sr };
        let n = (sr_nom as usize * interval as usize) / 10000;
        if n == 0 || n > MAX_FRAME_SAMPLES {
            return Err(LosslessError::InvalidConfig {
                sr,
                bps: 0,
                interval,
            });
        }
        Ok(n)
    }

    /// Computes TDAC overlap length `M` from sample rate and `interval` (0.1 ms units).
    pub fn overlap_samples_for(sr: u32, interval: u16) -> usize {
        let sr_nom = if sr == 44100 { 48000 } else { sr };
        let ov_01ms = match interval {
            25 => 10,
            50 => 20,
            75 | 100 => 25,
            _ => 0,
        };
        (sr_nom as usize * ov_01ms) / 10000
    }

    /// Piecewise-linear signal energy threshold `segment_eng` from `bps_per_ch`
    /// (`lhdc_enc_lossless_segment_eng_read` in `liblhdcv5.so`).
    pub fn segment_energy_threshold(sr: u32, bps: u8, bps_per_ch: u32) -> i32 {
        match (sr, bps) {
            (44100 | 48000, 16) => {
                // <= 767,999 bps/ch -> knots [5910, 6370, 6600, 6900, 7215, 7520, 7680, 10000]
                const KNOTS: [(u32, i32); 8] = [
                    (200_000, 5910),
                    (300_000, 6370),
                    (400_000, 6600),
                    (450_000, 6900),
                    (500_000, 7215),
                    (550_000, 7520),
                    (700_000, 7680),
                    (768_000, 10000),
                ];
                if bps_per_ch >= 768_000 {
                    10000
                } else {
                    interp_knots(&KNOTS, bps_per_ch)
                }
            }
            (44100 | 48000, 24) => {
                const KNOTS: [(u32, i32); 8] = [
                    (200_000, 6900),
                    (400_000, 7010),
                    (550_000, 7222),
                    (675_000, 7343),
                    (750_000, 7448),
                    (825_000, 7602),
                    (900_000, 7800),
                    (1_020_000, 9100),
                ];
                if bps_per_ch >= 1_020_000 {
                    9100
                } else {
                    interp_knots(&KNOTS, bps_per_ch)
                }
            }
            (96000, 24) => {
                const KNOTS: [(u32, i32); 8] = [
                    (200_000, 6800),
                    (675_000, 6905),
                    (1_050_000, 7005),
                    (1_350_000, 7205),
                    (1_500_000, 7305),
                    (1_650_000, 7405),
                    (1_800_000, 7505),
                    (2_250_000, 7800),
                ];
                if bps_per_ch >= 2_250_000 {
                    7800
                } else {
                    interp_knots(&KNOTS, bps_per_ch)
                }
            }
            _ => 0,
        }
    }
}

fn interp_knots(knots: &[(u32, i32); 8], x: u32) -> i32 {
    if x <= knots[0].0 {
        return knots[0].1;
    }
    for w in knots.windows(2) {
        let (x0, y0) = w[0];
        let (x1, y1) = w[1];
        if x <= x1 {
            let num = i64::from(x - x0) * i64::from(y1 - y0);
            let den = i64::from(x1 - x0);
            return y0 + (num / den) as i32;
        }
    }
    knots[7].1
}

/// Private helper trait to select the matching preallocated `taper` and `xw`
/// slices without unsafe transmutation.
trait WorkspaceFloatExt: LpcFloat {
    fn workspace_slices(
        ws: &mut LosslessWorkspace,
        lpc_mode: u8,
        half: usize,
        block_len: usize,
    ) -> (&[i32], &[Self], &mut [Self]);
}

impl WorkspaceFloatExt for f32 {
    fn workspace_slices(
        ws: &mut LosslessWorkspace,
        lpc_mode: u8,
        half: usize,
        block_len: usize,
    ) -> (&[i32], &[Self], &mut [Self]) {
        let win = if lpc_mode == 1 {
            &ws.taper_mode1_f32[..half]
        } else {
            &ws.taper_mode0_f32[..half]
        };
        (&ws.x_buf[..block_len], win, &mut ws.xw_f32[..block_len])
    }
}

impl WorkspaceFloatExt for f64 {
    fn workspace_slices(
        ws: &mut LosslessWorkspace,
        lpc_mode: u8,
        half: usize,
        block_len: usize,
    ) -> (&[i32], &[Self], &mut [Self]) {
        let win = if lpc_mode == 1 {
            &ws.taper_mode1_f64[..half]
        } else {
            &ws.taper_mode0_f64[..half]
        };
        (&ws.x_buf[..block_len], win, &mut ws.xw_f64[..block_len])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lhdc_enc::lhdc_enc_header::{
        enc_modify_enc_frm_len_header_v2, enc_process_header, enc_process_header_v2, Header,
        ENC_SIZE_INDEX, META_INDEX, VERSION_INDEX,
    };
    use crate::lhdc_enc::lossless::arith::{INIT_FREQS_PART1, INIT_FREQS_PART2};
    use crate::lhdc_enc::lossless::nbyte_esti::warmup_widths_mode1;

    struct BitReader<'a> {
        data: &'a [u8],
        bitpos: usize,
        total_bits: usize,
    }

    impl<'a> BitReader<'a> {
        fn new(data: &'a [u8]) -> Self {
            Self {
                data,
                bitpos: 0,
                total_bits: data.len() * 8,
            }
        }

        fn read_bits(&mut self, n: usize) -> u32 {
            if n == 0 {
                return 0;
            }
            assert!(self.bitpos + n <= self.total_bits, "bitstream underrun");
            let mut val = 0u32;
            for _ in 0..n {
                let byte = self.data[self.bitpos >> 3];
                let bit = (byte >> (7 - (self.bitpos & 7))) & 1;
                val = (val << 1) | u32::from(bit);
                self.bitpos += 1;
            }
            val
        }

        fn read_sbits(&mut self, n: usize) -> i32 {
            let v = self.read_bits(n) as i32;
            let sign_bit = 1i32 << (n - 1);
            if (v & sign_bit) != 0 {
                v - (1i32 << n)
            } else {
                v
            }
        }

        fn remaining_bits(&self) -> usize {
            self.total_bits - self.bitpos
        }
    }

    struct SpecRangeDecoder {
        low: u32,
        range: u32,
        code: u32,
        num_syms: usize,
        freq: [u32; 5],
        max_freq: [u32; 5],
        cdf: [u32; 6],
    }

    impl SpecRangeDecoder {
        fn new(br: &mut BitReader<'_>) -> Self {
            let code = br.read_bits(32);
            let mut dec = Self {
                low: 0,
                range: u32::MAX,
                code,
                num_syms: 0,
                freq: [0; 5],
                max_freq: [0; 5],
                cdf: [0; 6],
            };
            dec.set_model(&INIT_FREQS_PART1);
            dec
        }

        fn set_model(&mut self, init: &[u32]) {
            self.num_syms = init.len();
            self.freq[..self.num_syms].copy_from_slice(init);
            self.recompute_cdf();
        }

        fn recompute_cdf(&mut self) {
            let n = self.num_syms;
            let total: u32 = self.freq[..n].iter().sum();
            let inv = 0x8000_0000u32 / total;
            self.cdf[0] = 0;
            let mut acc = 0u32;
            for s in 0..n {
                acc += self.freq[s];
                self.cdf[s + 1] = inv.wrapping_mul(acc) >> 16;
                self.max_freq[s] = self.freq[s] + (self.freq[s] >> 5);
            }
        }

        fn decode_symbol(&mut self, br: &mut BitReader<'_>) -> usize {
            let r_hi = self.range >> 15;
            let rel = self.code.wrapping_sub(self.low);
            let mut sym = self.num_syms - 1;
            for i in 0..self.num_syms {
                let hi = r_hi.wrapping_mul(self.cdf[i + 1]);
                if rel < hi {
                    sym = i;
                    break;
                }
            }
            let off = r_hi.wrapping_mul(self.cdf[sym]);
            let new_range = r_hi.wrapping_mul(self.cdf[sym + 1]).wrapping_sub(off);
            self.low = self.low.wrapping_add(off);
            self.range = new_range;

            while (self.range >> 24) == 0 {
                let next_b = br.read_bits(8);
                self.code = (self.code << 8) | next_b;
                self.low <<= 8;
                self.range <<= 8;
            }

            self.freq[sym] += 1;
            if self.freq[sym] >= self.max_freq[sym] {
                self.recompute_cdf();
            }
            sym
        }

        fn finish(&self, br: &mut BitReader<'_>) {
            let flush_bytes = if self.range < 0x0200_0000 { 2 } else { 1 };
            let rewind_bytes = 4 - flush_bytes;
            br.bitpos -= rewind_bytes * 8;
        }
    }

    fn decode_channel_spec(
        scrambled: &[u8],
        n_samples: usize,
        overlap_len: usize,
        bps: u8,
    ) -> Option<Vec<i32>> {
        let mut ch_bytes = scrambled.to_vec();
        encoded_data_decrypt(&mut ch_bytes);
        let mut br = BitReader::new(&ch_bytes);
        if br.read_bits(1) == 0 {
            return None;
        }
        let lpc_mode = br.read_bits(1) as u8;
        let order = (br.read_bits(2) + 5) as usize;
        let block_len = n_samples + if lpc_mode == 1 { overlap_len } else { 0 };
        let num_res = block_len - order;

        let mut rd = SpecRangeDecoder::new(&mut br);
        let mut q_vals = vec![0u32; num_res];
        let mut rem_digits = vec![0u8; num_res];
        for j in 0..num_res {
            let mut esc = 0u8;
            loop {
                let sym = rd.decode_symbol(&mut br);
                if sym == 4 {
                    esc += 1;
                } else {
                    q_vals[j] = sym as u32;
                    rem_digits[j] = esc;
                    break;
                }
            }
        }
        rd.set_model(&INIT_FREQS_PART2);
        while rem_digits.iter().any(|&r| r > 0) {
            for j in 0..num_res {
                if rem_digits[j] > 0 {
                    let sym = rd.decode_symbol(&mut br) as u32;
                    q_vals[j] = (q_vals[j] << 2) | sym;
                    rem_digits[j] -= 1;
                }
            }
        }
        rd.finish(&mut br);

        let lpc_shift = br.read_bits(8);
        let q_lpc: Vec<i32> = (0..order).map(|_| br.read_sbits(9)).collect();
        let k_width = if bps == 24 { 5 } else { 4 };
        let k_rice = br.read_bits(k_width) as u8;
        let lsbs: Vec<u32> = (0..num_res)
            .map(|_| {
                if k_rice > 0 {
                    br.read_bits(k_rice as usize)
                } else {
                    0
                }
            })
            .collect();
        let warmup: Vec<i32> = if lpc_mode == 0 {
            (0..order).map(|_| br.read_sbits(bps as usize)).collect()
        } else {
            let widths = warmup_widths_mode1(bps);
            (0..order)
                .map(|i| br.read_sbits(widths[i] as usize))
                .collect()
        };

        let rem = br.remaining_bits();
        let mut rem_left = rem;
        while rem_left > 0 {
            let chunk = rem_left.min(32);
            assert_eq!(br.read_bits(chunk), 0, "non-zero trailing padding bits");
            rem_left -= chunk;
        }

        let mut x = vec![0i32; block_len];
        x[..order].copy_from_slice(&warmup);
        for j in 0..num_res {
            let zz = (q_vals[j] << k_rice) | lsbs[j];
            let res = ((zz >> 1) as i32) ^ -((zz & 1) as i32);
            let mut sum = 0i32;
            for i in 0..order {
                sum = sum.wrapping_add(q_lpc[i].wrapping_mul(x[j + i]));
            }
            let pred = sum >> lpc_shift;
            x[order + j] = pred.wrapping_add(res);
        }

        Some(if lpc_mode == 1 {
            x[overlap_len..].to_vec()
        } else {
            x
        })
    }

    #[test]
    fn reset_keeps_exact_tables_and_clears_history_for_all_geometry_pairs() {
        fn same_bits32(a: &[f32], b: &[f32]) {
            assert!(a.iter().zip(b).all(|(&x, &y)| x.to_bits() == y.to_bits()));
        }
        fn same_bits64(a: &[f64], b: &[f64]) {
            assert!(a.iter().zip(b).all(|(&x, &y)| x.to_bits() == y.to_bits()));
        }
        fn same_active_tables(a: &LosslessEncoder, b: &LosslessEncoder) {
            assert_eq!(a.frame_samples, b.frame_samples);
            assert_eq!(a.overlap_samples, b.overlap_samples);
            assert_eq!(a.config.bits_per_sample, b.config.bits_per_sample);
            let m = a.overlap_samples;
            let h0 = taper_half(a.frame_samples);
            let h1 = taper_half(a.frame_samples + m);
            same_bits64(&a.ws.ov_wa[..m], &b.ws.ov_wa[..m]);
            same_bits64(&a.ws.ov_wb[..m], &b.ws.ov_wb[..m]);
            if a.config.bits_per_sample == 24 {
                same_bits64(&a.ws.taper_mode0_f64[..h0], &b.ws.taper_mode0_f64[..h0]);
                same_bits64(&a.ws.taper_mode1_f64[..h1], &b.ws.taper_mode1_f64[..h1]);
            } else {
                same_bits32(&a.ws.taper_mode0_f32[..h0], &b.ws.taper_mode0_f32[..h0]);
                same_bits32(&a.ws.taper_mode1_f32[..h1], &b.ws.taper_mode1_f32[..h1]);
            }
        }

        let configs: Vec<_> = [
            (44100, 16),
            (44100, 24),
            (48000, 16),
            (48000, 24),
            (96000, 24),
        ]
        .into_iter()
        .flat_map(|(sample_rate, bits_per_sample)| {
            [25, 50, 75, 100]
                .into_iter()
                .map(move |interval| LosslessConfig {
                    sample_rate,
                    bits_per_sample,
                    interval,
                    effort: CompressionEffort::Standard,
                })
        })
        .collect();
        assert_eq!(configs.len(), 20);
        for &old in &configs {
            let old_fresh = LosslessEncoder::new(old).unwrap();
            for (i, &next) in configs.iter().enumerate() {
                let mut next = next;
                if i % 2 != 0 {
                    next.effort = CompressionEffort::High;
                }
                let mut reused = LosslessEncoder::new(old).unwrap();
                reused.set_effort(if next.effort == CompressionEffort::High {
                    CompressionEffort::Standard
                } else {
                    CompressionEffort::High
                });
                let current = reused.config;
                for (ch, sample) in [(0, 17), (1, -21)] {
                    reused
                        .record_lossy_fallback(ch, &vec![sample; reused.frame_samples])
                        .unwrap();
                    // Also dirty the inactive suffix of the preallocated history.
                    reused.ws.overlap_hist[ch].fill(sample);
                }
                for invalid in [
                    LosslessConfig {
                        sample_rate: 192000,
                        ..next
                    },
                    LosslessConfig {
                        bits_per_sample: 20,
                        ..next
                    },
                    LosslessConfig {
                        sample_rate: 96000,
                        bits_per_sample: 16,
                        ..next
                    },
                    LosslessConfig {
                        interval: 49,
                        ..next
                    },
                ] {
                    assert_eq!(
                        reused.reset(invalid),
                        Err(LosslessError::InvalidConfig {
                            sr: invalid.sample_rate,
                            bps: invalid.bits_per_sample,
                            interval: invalid.interval,
                        })
                    );
                    assert_eq!(reused.config, current);
                    assert_eq!(reused.ws.ch_prev_was_lossless, [false; 2]);
                    assert!(reused.ws.overlap_hist[0].iter().all(|&x| x == 17));
                    assert!(reused.ws.overlap_hist[1].iter().all(|&x| x == -21));
                    same_active_tables(&reused, &old_fresh);
                }
                reused.reset(next).unwrap();
                assert_eq!(reused.config, next);
                assert_eq!(reused.ws.ch_prev_was_lossless, [true; 2]);
                assert!(reused
                    .ws
                    .overlap_hist
                    .iter()
                    .all(|h| h.iter().all(|&x| x == 0)));
                let fresh = LosslessEncoder::new(next).unwrap();
                same_active_tables(&reused, &fresh);
            }
        }
    }

    #[test]
    fn roundtrip_48k_16b_sine_and_constant_mode0_and_mode1() {
        let cfg = LosslessConfig {
            sample_rate: 48000,
            bits_per_sample: 16,
            interval: 50,
            effort: CompressionEffort::Standard,
        };
        let mut enc = LosslessEncoder::new(cfg).unwrap();
        let n = enc.frame_samples();
        assert_eq!(n, 240);
        assert_eq!(enc.overlap_samples(), 96);

        // 1. Constant frame (silence / DC offset)
        let dc = vec![-1234i32; n];
        let mut out = vec![0u8; 876];
        let used = enc.encode_channel(0, &dc, &mut out).unwrap();
        assert!(used < 64);
        let dec = decode_channel_spec(&out, n, enc.overlap_samples(), 16).unwrap();
        assert_eq!(dec, dc);

        // 2. Smooth 1 kHz sine (mode 0)
        let sine: Vec<i32> = (0..n)
            .map(|i| {
                (16000.0 * (2.0 * core::f64::consts::PI * 1000.0 * (i as f64) / 48000.0).sin())
                    .round() as i32
            })
            .collect();
        let used_std = enc.encode_channel(0, &sine, &mut out).unwrap();
        let dec_sine = decode_channel_spec(&out, n, enc.overlap_samples(), 16).unwrap();
        assert_eq!(dec_sine, sine);

        // 3. Simulate lossy fallback then recover into lpc_mode=1 on next frame
        enc.record_lossy_fallback(0, &sine).unwrap();
        assert!(!enc.is_channel_prev_lossless(0));
        let sine_next: Vec<i32> = (n..2 * n)
            .map(|i| {
                (16000.0 * (2.0 * core::f64::consts::PI * 1000.0 * (i as f64) / 48000.0).sin())
                    .round() as i32
            })
            .collect();
        let used_m1 = enc.encode_channel(0, &sine_next, &mut out).unwrap();
        assert!(used_m1 <= 876);
        assert!(enc.is_channel_prev_lossless(0));
        let dec_m1 = decode_channel_spec(&out, n, enc.overlap_samples(), 16).unwrap();
        assert_eq!(dec_m1, sine_next);

        // Verify High effort achieves <= Standard effort bytes on the sine frame
        enc.set_effort(CompressionEffort::High);
        let used_high = enc.encode_channel(0, &sine, &mut out).unwrap();
        assert!(used_high <= used_std);
        let dec_high = decode_channel_spec(&out, n, enc.overlap_samples(), 16).unwrap();
        assert_eq!(dec_high, sine);
    }

    #[test]
    fn roundtrip_48k_and_96k_24b_multi_tone_and_budget_overflow() {
        for sr in [48000u32, 96000u32] {
            let cfg = LosslessConfig {
                sample_rate: sr,
                bits_per_sample: 24,
                interval: 50,
                effort: CompressionEffort::High,
            };
            let mut enc = LosslessEncoder::new(cfg).unwrap();
            let n = enc.frame_samples();
            let ov = enc.overlap_samples();
            let budget = if sr == 96000 { 2625 } else { 1314 };
            let mut out = vec![0u8; budget];

            let pcm: Vec<i32> = (0..n)
                .map(|i| {
                    let t = i as f64 / sr as f64;
                    let s1 = 3_000_000.0 * (2.0 * core::f64::consts::PI * 997.0 * t).sin();
                    let s2 = 1_200_000.0 * (2.0 * core::f64::consts::PI * 4120.0 * t).cos();
                    (s1 + s2).round() as i32
                })
                .collect();

            // Mode 0
            let used = enc.encode_channel(1, &pcm, &mut out).unwrap();
            assert!(used <= budget);
            assert_eq!(decode_channel_spec(&out, n, ov, 24).unwrap(), pcm);

            // Mode 1 transition
            enc.record_lossy_fallback(1, &pcm).unwrap();
            let used_m1 = enc.encode_channel(1, &pcm, &mut out).unwrap();
            assert!(used_m1 <= budget);
            assert_eq!(decode_channel_spec(&out, n, ov, 24).unwrap(), pcm);

            // Incompressible pseudorandom full-scale 24-bit signal under 1314 B must return BudgetOverflow
            let mut lfsr = 0x1234_5678u32;
            let noise: Vec<i32> = (0..n)
                .map(|_| {
                    lfsr ^= lfsr << 13;
                    lfsr ^= lfsr >> 17;
                    lfsr ^= lfsr << 5;
                    ((lfsr as i32) << 8) >> 8
                })
                .collect();
            let mut tight = vec![0u8; 650];
            assert_eq!(
                enc.encode_channel(0, &noise, &mut tight),
                Err(LosslessError::BudgetOverflow { budget_bytes: 650 })
            );
            assert!(!enc.is_channel_prev_lossless(0));
        }
    }

    #[test]
    fn header_v1_mask_and_v2_13bit_encoding() {
        let mut hdr = Header::default();
        hdr.set_info(VERSION_INDEX, 1);
        hdr.set_info(META_INDEX, 1);
        // Set v1 length >= 1024; must mask to 0x3ff and NOT corrupt VERSION bits [11:10].
        hdr.enc_frm_len_provided = 1314;
        let mut usable = 0;
        let mut frame = [0u8; 4];
        let hdr_sz = enc_process_header(&mut hdr, 2, &mut usable, &mut frame);
        assert_eq!(hdr_sz, 2);
        assert_eq!(hdr.get_info(VERSION_INDEX), 1);
        assert_eq!(hdr.get_info(META_INDEX), 1);
        assert_eq!(hdr.get_info(ENC_SIZE_INDEX), 1314 & 0x3ff);

        // v2 packs 13-bit length across [9:0] and [14:12] while preserving 0x8c00 and clearing [14:12] in hdr.info.
        hdr.enc_frm_len_provided = 1440;
        let hdr_sz_v2 = enc_process_header_v2(&mut hdr, 2, &mut usable, &mut frame);
        assert_eq!(hdr_sz_v2, 2);
        assert_eq!(usable, 1440);
        let raw_u16 = u16::from_le_bytes([frame[0], frame[1]]);
        let parsed_len = (raw_u16 & 0x3ff) | (((raw_u16 >> 12) & 0x7) << 10);
        assert_eq!(parsed_len, 1440);
        assert_eq!((raw_u16 >> 10) & 0x3, 1);
        assert_eq!((raw_u16 >> 15) & 0x1, 1);
        assert_eq!(hdr.info & 0x7000, 0);
        assert_eq!(hdr.info & 0x8c00, 0x8400);

        // Rewrite via enc_modify_enc_frm_len_header_v2 for 720 B raw frame.
        enc_modify_enc_frm_len_header_v2(&mut hdr, 720, &mut frame);
        let mod_u16 = u16::from_le_bytes([frame[0], frame[1]]);
        assert_eq!((mod_u16 & 0x3ff) | (((mod_u16 >> 12) & 0x7) << 10), 720);
        assert_eq!(mod_u16 & 0x8c00, 0x8400);
    }

    #[test]
    fn segment_energy_threshold_boundaries() {
        assert_eq!(
            LosslessEncoder::segment_energy_threshold(48000, 16, 200_000),
            5910
        );
        assert_eq!(
            LosslessEncoder::segment_energy_threshold(48000, 16, 768_000),
            10000
        );
        assert_eq!(
            LosslessEncoder::segment_energy_threshold(48000, 24, 1_020_000),
            9100
        );
        assert_eq!(
            LosslessEncoder::segment_energy_threshold(96000, 24, 2_250_000),
            7800
        );
        // Midpoint interpolation check between (200k, 5910) and (300k, 6370)
        assert_eq!(
            LosslessEncoder::segment_energy_threshold(48000, 16, 250_000),
            6140
        );
    }

    #[test]
    fn roundtrip_44k1_2p5ms_and_raw_to_compressed_transition() {
        // 44.1 kHz uses sr_nom = 48000; 2.5 ms -> N = 120, M = 48.
        let cfg = LosslessConfig {
            sample_rate: 44100,
            bits_per_sample: 16,
            interval: 25,
            effort: CompressionEffort::High,
        };
        let mut enc = LosslessEncoder::new(cfg).unwrap();
        assert_eq!(enc.frame_samples(), 120);
        assert_eq!(enc.overlap_samples(), 48);
        assert_eq!(enc.raw_channel_bytes(), 240);

        let pcm0: Vec<i32> = (0..120)
            .map(|i| {
                (12000.0 * (2.0 * core::f64::consts::PI * 1500.0 * (i as f64) / 44100.0).sin())
                    .round() as i32
            })
            .collect();
        let pcm1: Vec<i32> = (120..240)
            .map(|i| {
                (12000.0 * (2.0 * core::f64::consts::PI * 1500.0 * (i as f64) / 44100.0).sin())
                    .round() as i32
            })
            .collect();

        // Raw frame sets ch_prev_was_lossless = false and saves overlap history.
        let mut raw_buf = [0u8; 240];
        let raw_len = enc.encode_raw_channel(0, &pcm0, &mut raw_buf).unwrap();
        assert_eq!(raw_len, 240);
        assert!(!enc.is_channel_prev_lossless(0));
        let mut raw_dec = [0i32; 120];
        crate::lhdc_enc::lossless::raw::unpack_raw_channel(&raw_buf, 16, &mut raw_dec).unwrap();
        assert_eq!(raw_dec.as_slice(), pcm0.as_slice());

        // Subsequent compressed frame automatically uses lpc_mode = 1 and decodes bit-exact.
        let mut ll_buf = [0u8; 438];
        let used = enc.encode_channel(0, &pcm1, &mut ll_buf).unwrap();
        assert!(used <= 438);
        assert!(enc.is_channel_prev_lossless(0));
        assert_eq!(decode_channel_spec(&ll_buf, 120, 48, 16).unwrap(), pcm1);
    }

    #[test]
    fn high_effort_keeps_the_standard_pair_and_breaks_ties_by_order() {
        let mut enc = LosslessEncoder::new(LosslessConfig {
            sample_rate: 48000,
            bits_per_sample: 16,
            interval: 25,
            effort: CompressionEffort::High,
        })
        .unwrap();
        // Seed 106 needs the standard pair. Orders 5 and 6 tie on seed 330.
        for (mut seed, expected) in [(106u32, 137), (330, 139)] {
            let pcm: [i32; 120] = std::array::from_fn(|_| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed as i32) >> 24
            });
            let mut out = [0; 160];
            assert_eq!(enc.encode_channel(0, &pcm, &mut out), Ok(expected));
            assert_eq!(decode_channel_spec(&out, 120, 48, 16).unwrap(), pcm);
            encoded_data_decrypt(&mut out);
            assert_eq!(out[0] >> 4, 0b1000, "lossless, mode 0, order 5");
        }
    }

    #[test]
    fn recovery_keeps_the_exact_budget_for_a_full_scale_impulse() {
        let make = || {
            LosslessEncoder::new(LosslessConfig {
                sample_rate: 44100,
                bits_per_sample: 16,
                interval: 25,
                effort: CompressionEffort::Standard,
            })
            .unwrap()
        };
        let mut pcm = [0; 120];
        pcm[60] = -32768;
        let mut out = [0; 132];
        assert_eq!(
            make().encode_channel_recover(0, &pcm, &mut out[..131]),
            Err(LosslessError::BudgetOverflow { budget_bytes: 131 })
        );
        assert_eq!(
            make().encode_channel(0, &pcm, &mut out),
            Err(LosslessError::BudgetOverflow { budget_bytes: 132 })
        );
        assert_eq!(make().encode_channel_recover(0, &pcm, &mut out), Ok(132));
        assert_eq!(
            &out[..9],
            &[0xd9, 0x7f, 0xe7, 0x62, 0xb8, 0xb3, 0x7a, 0x65, 0x28]
        );
        assert_eq!(decode_channel_spec(&out, 120, 48, 16).unwrap(), pcm);
    }

    #[test]
    fn budget_recovery_is_exact_and_preserves_standard_and_overlap() {
        for (bps, after_lossy) in [(16, false), (16, true), (24, false), (24, true)] {
            let cfg = LosslessConfig {
                sample_rate: 48000,
                bits_per_sample: bps,
                interval: 50,
                effort: CompressionEffort::Standard,
            };
            let make = |effort| {
                let mut enc = LosslessEncoder::new(LosslessConfig { effort, ..cfg }).unwrap();
                if after_lossy {
                    let overlap = std::array::from_fn::<_, 240, _>(|i| (i as i32 % 17) - 8);
                    enc.record_lossy_fallback(0, &overlap).unwrap();
                }
                enc
            };
            let scale = if bps == 24 { 256.0 } else { 1.0 };
            // Use several spectra so each stream geometry includes a real budget rescue.
            let (pcm, budget, standard_packet, high_packet) = (0..24)
                .find_map(|k| {
                    let pcm = std::array::from_fn::<_, 240, _>(|i| {
                        let t = i as f64 * std::f64::consts::TAU / 48000.0;
                        (scale
                            * (9000.0 * ((330 + 113 * k) as f64 * t).sin()
                                + 5300.0 * (2300.0 * t).sin()
                                + 2500.0 * (5100.0 * t).cos()
                                + 1200.0 * (9400.0 * t).sin()))
                        .round() as i32
                    });
                    let mut standard_packet = [0; 876];
                    let mut high_packet = [0; 876];
                    let std = make(CompressionEffort::Standard)
                        .encode_channel(0, &pcm, &mut standard_packet)
                        .unwrap();
                    let high = make(CompressionEffort::High)
                        .encode_channel(0, &pcm, &mut high_packet)
                        .unwrap();
                    (high < std).then_some((pcm, high, standard_packet, high_packet))
                })
                .unwrap_or_else(|| {
                    panic!("no rescue fixture for {bps}-bit, overlap={after_lossy}")
                });

            let mut roomy = [0; 876];
            let mut retry = make(CompressionEffort::Standard);
            retry.encode_channel_recover(0, &pcm, &mut roomy).unwrap();
            assert_eq!(
                roomy, standard_packet,
                "do not replace successful standard frames"
            );

            let mut tight = vec![0; budget];
            assert_eq!(
                make(CompressionEffort::Standard).encode_channel(0, &pcm, &mut tight),
                Err(LosslessError::BudgetOverflow {
                    budget_bytes: budget
                })
            );
            let mut retry = make(CompressionEffort::Standard);
            assert_eq!(
                retry.encode_channel_recover(0, &pcm, &mut tight),
                Ok(budget)
            );
            assert_eq!(tight, &high_packet[..budget]);
            assert_eq!(decode_channel_spec(&tight, 240, 96, bps).unwrap(), pcm);
            assert!(retry.is_channel_prev_lossless(0));

            let mut retry = make(CompressionEffort::Standard);
            assert!(retry
                .encode_channel_recover(0, &pcm, &mut tight[..budget - 1])
                .is_err());
            assert!(!retry.is_channel_prev_lossless(0));
            retry
                .encode_channel_recover(0, &[0; 240], &mut roomy)
                .unwrap();
            assert_eq!(decode_channel_spec(&roomy, 240, 96, bps).unwrap(), [0; 240]);
        }
    }

    #[test]
    fn high_effort_respects_budget_and_improves_or_matches_standard() {
        let pcm: Vec<i32> = (0..240)
            .map(|i| {
                let t = i as f64 / 48000.0;
                let sig = 10000.0 * (2.0 * core::f64::consts::PI * 700.0 * t).sin()
                    + 5000.0 * (2.0 * core::f64::consts::PI * 2300.0 * t).sin()
                    + 2500.0 * (2.0 * core::f64::consts::PI * 5100.0 * t).cos()
                    + 1200.0 * (2.0 * core::f64::consts::PI * 9400.0 * t).sin();
                sig.round() as i32
            })
            .collect();

        let mut std_enc = LosslessEncoder::new(LosslessConfig {
            sample_rate: 48000,
            bits_per_sample: 16,
            interval: 50,
            effort: CompressionEffort::Standard,
        })
        .unwrap();
        let mut high_enc = LosslessEncoder::new(LosslessConfig {
            sample_rate: 48000,
            bits_per_sample: 16,
            interval: 50,
            effort: CompressionEffort::High,
        })
        .unwrap();

        let mut std_out = vec![0u8; 876];
        let mut high_out = vec![0u8; 876];
        let used_std = std_enc.encode_channel(0, &pcm, &mut std_out).unwrap();
        let used_high = high_enc.encode_channel(0, &pcm, &mut high_out).unwrap();
        assert!(used_high <= used_std, "high={used_high}, std={used_std}");
        assert_eq!(decode_channel_spec(&std_out, 240, 96, 16).unwrap(), pcm);
        assert_eq!(decode_channel_spec(&high_out, 240, 96, 16).unwrap(), pcm);

        // Encode again with exact tight budget == used_high; High succeeds, used_high - 1 overflows.
        let mut exact_out = vec![0u8; used_high];
        let exact_used = high_enc.encode_channel(0, &pcm, &mut exact_out).unwrap();
        assert_eq!(exact_used, used_high);
        assert_eq!(decode_channel_spec(&exact_out, 240, 96, 16).unwrap(), pcm);

        let mut too_small = vec![0u8; used_high - 1];
        assert_eq!(
            high_enc.encode_channel(0, &pcm, &mut too_small),
            Err(LosslessError::BudgetOverflow {
                budget_bytes: used_high - 1
            })
        );
    }
}
