mod common;

use common::lossy_decoder::{decode_lossy_channel, LossyStreamDecoder, RefineMode};
use common::ref_decoder::{parse_header, unscramble, StreamParams};
use common::signals::{
    frame_ch, frame_planar, signal_broadband_music_synth, signal_multitone_harmonic,
    signal_pink_plus_tone, signal_quiet_24bit_detail, signal_sine_1k, signal_transient_drums,
};
use common::vectors::load_vectors;
use lhdcv5::enc::context::Context as EncContext;
use lhdcv5::enc::process::{
    lhdc_enc_encode, lhdc_enc_init, lhdc_enc_lossy_frame_length_program, lhdc_enc_set_bitrate,
};
use std::f64::consts::PI;
use std::time::Instant;

#[derive(Clone, Debug)]
pub struct QualityMetrics {
    pub global_snr_db: f64,
    pub bark_seg_snr_db: f64,
    pub nmr_db: f64,
}

fn global_snr_db(reference: &[i32], decoded: &[i32]) -> f64 {
    assert_eq!(reference.len(), decoded.len());
    let mut sig_pow = 0.0f64;
    let mut err_pow = 0.0f64;
    for (&r, &d) in reference.iter().zip(decoded.iter()) {
        let rf = r as f64;
        let ef = (r as i64 - d as i64) as f64;
        sig_pow += rf * rf;
        err_pow += ef * ef;
    }
    if sig_pow == 0.0 {
        return if err_pow == 0.0 { 120.0 } else { -120.0 };
    }
    if err_pow <= 1e-18 {
        return 120.0;
    }
    10.0 * (sig_pow / err_pow).log10()
}

fn global_snr_db_f64(reference: &[i32], decoded: &[f64]) -> f64 {
    assert_eq!(reference.len(), decoded.len());
    let mut sig_pow = 0.0f64;
    let mut err_pow = 0.0f64;
    for (&r, &d) in reference.iter().zip(decoded.iter()) {
        let rf = r as f64;
        let ef = rf - d;
        sig_pow += rf * rf;
        err_pow += ef * ef;
    }
    if sig_pow == 0.0 {
        return if err_pow <= 1e-18 { 120.0 } else { -120.0 };
    }
    if err_pow <= 1e-18 {
        return 120.0;
    }
    10.0 * (sig_pow / err_pow).log10()
}

#[inline]
fn hz_to_bark(f: f64) -> f64 {
    13.0 * (0.000_76 * f).atan() + 3.5 * (f / 7500.0).powi(2).atan()
}

/// Real-input Hann-windowed DFT power spectrum at bins `1..=n/2`.
fn hann_power_spectrum(samples: &[f64], basis: &[(f64, f64)]) -> Vec<f64> {
    let n = samples.len();
    let half = n / 2;
    let inv_n = 2.0 * PI / n as f64;
    let mut windowed = Vec::with_capacity(n);
    let mut win_norm = 0.0f64;
    for (i, &s) in samples.iter().enumerate() {
        let w = 0.5 * (1.0 - (inv_n * i as f64).cos());
        win_norm += w * w;
        windowed.push(s * w);
    }
    let scale = 1.0 / (win_norm * n as f64).max(1e-30);
    let mut pwr = vec![0.0f64; half + 1];
    for (k, slot) in pwr.iter_mut().enumerate().skip(1) {
        let mut re = 0.0f64;
        let mut im = 0.0f64;
        let row = &basis[(k - 1) * n..k * n];
        for (&x, &(s, c)) in windowed.iter().zip(row) {
            re += x * c;
            im -= x * s;
        }
        *slot = 2.0 * (re * re + im * im) * scale;
    }
    pwr
}

/// Computes Global SNR, Bark-weighted segmental SNR, and Zwicker/MPEG NMR (dB).
pub fn compute_quality_metrics(
    ref_ch0: &[i32],
    ref_ch1: &[i32],
    dec_ch0: &[i32],
    dec_ch1: &[i32],
    sr: u32,
    bits: u32,
    block_len: usize,
) -> QualityMetrics {
    let mut ref_all = Vec::with_capacity(ref_ch0.len() + ref_ch1.len());
    ref_all.extend_from_slice(ref_ch0);
    ref_all.extend_from_slice(ref_ch1);
    let mut dec_all = Vec::with_capacity(dec_ch0.len() + dec_ch1.len());
    dec_all.extend_from_slice(dec_ch0);
    dec_all.extend_from_slice(dec_ch1);
    let g_snr = global_snr_db(&ref_all, &dec_all);

    let full_scale = ((1u64 << (bits - 1)) - 1) as f64;
    // Map 0 dBFS = 96 dB SPL for Absolute Threshold of Hearing (ATH).
    let spl_ref = 96.0f64;

    const NBARK: usize = 24;
    let bin_count = block_len / 2;
    // Reuse the same DFT basis for both channels and every block.
    let inv_n = 2.0 * PI / block_len as f64;
    let basis: Vec<_> = (1..=bin_count)
        .flat_map(|k| (0..block_len).map(move |i| (inv_n * k as f64 * i as f64).sin_cos()))
        .collect();
    let df = sr as f64 / block_len as f64;
    let nyq = (sr as f64 * 0.5).min(20_000.0);
    let mut bin_band = vec![None; bin_count + 1];
    let mut band_center_hz = [0.0f64; NBARK];
    let mut band_counts = [0usize; NBARK];
    for (k, slot) in bin_band.iter_mut().enumerate().skip(1) {
        let f = k as f64 * df;
        if f > nyq {
            continue;
        }
        let b = (hz_to_bark(f).floor() as isize).clamp(0, (NBARK - 1) as isize) as usize;
        *slot = Some(b);
        band_center_hz[b] += f;
        band_counts[b] += 1;
    }
    let mut ath_pwr = [0.0f64; NBARK];
    for b in 0..NBARK {
        let f_khz = if band_counts[b] > 0 {
            (band_center_hz[b] / band_counts[b] as f64) / 1000.0
        } else {
            0.5 + b as f64 * 0.8
        }
        .max(0.05);
        // Terhardt ATH approximation in dB SPL
        let ath_spl = 3.64 * f_khz.powf(-0.8) - 6.5 * (-0.6 * (f_khz - 3.3).powi(2)).exp()
            + 1e-3 * f_khz.powi(4);
        let ath_dbfs = ath_spl - spl_ref;
        ath_pwr[b] = 10.0f64.powf(ath_dbfs / 10.0);
    }

    // Spreading matrix S[dst][src] in linear power
    let mut spread = [[0.0f64; NBARK]; NBARK];
    for (dst, row) in spread.iter_mut().enumerate() {
        for (src, cell) in row.iter_mut().enumerate() {
            let dz = dst as f64 - src as f64;
            let db = if dz >= 0.0 { -10.0 * dz } else { 25.0 * dz };
            *cell = 10.0f64.powf(db / 10.0);
        }
    }

    let mut seg_snrs = Vec::new();
    let mut nmr_frames = Vec::new();

    for (rc, dc) in [(ref_ch0, dec_ch0), (ref_ch1, dec_ch1)] {
        let n_blocks = rc.len() / block_len;
        for blk in 0..n_blocks {
            let off = blk * block_len;
            let mut r_norm = Vec::with_capacity(block_len);
            let mut e_norm = Vec::with_capacity(block_len);
            let mut blk_sig_e = 0.0f64;
            for i in 0..block_len {
                let r = rc[off + i] as f64 / full_scale;
                let e = (rc[off + i] as i64 - dc[off + i] as i64) as f64 / full_scale;
                blk_sig_e += r * r;
                r_norm.push(r);
                e_norm.push(e);
            }
            let blk_rms_db = 10.0 * (blk_sig_e / block_len as f64).max(1e-20).log10();
            if blk_rms_db < -80.0 {
                continue;
            }

            let pr = hann_power_spectrum(&r_norm, &basis);
            let pe = hann_power_spectrum(&e_norm, &basis);

            let mut band_sig = [0.0f64; NBARK];
            let mut band_err = [0.0f64; NBARK];
            for k in 1..=bin_count {
                if let Some(b) = bin_band[k] {
                    band_sig[b] += pr[k];
                    band_err[b] += pe[k];
                }
            }

            // Bark-weighted segmental SNR over populated active bands
            let mut w_sum = 0.0f64;
            let mut snr_w_sum = 0.0f64;
            for b in 0..NBARK {
                if band_counts[b] == 0 || band_sig[b] <= 1e-16 {
                    continue;
                }
                let band_snr = 10.0 * (band_sig[b] / band_err[b].max(1e-18)).log10();
                let clamped = band_snr.clamp(-10.0, 90.0);
                // Perceptual weight slightly emphasizes 1..18 Bark speech/music core
                let w = if b <= 18 { 1.0 } else { 0.5 };
                snr_w_sum += w * clamped;
                w_sum += w;
            }
            if w_sum > 0.0 {
                seg_snrs.push(snr_w_sum / w_sum);
            }

            // NMR: Excitation via spreading + masking threshold (tone/noise offset + ATH)
            let mut nmr_ratios = 0.0f64;
            let mut active_bands = 0usize;
            for dst in 0..NBARK {
                if band_counts[dst] == 0 {
                    continue;
                }
                let mut excit = 0.0f64;
                for src in 0..NBARK {
                    excit += band_sig[src] * spread[dst][src];
                }
                // MPEG psychoacoustic model offset: ~10..15 dB below excitation
                let offset_db = -(14.5 + 0.1 * dst as f64).min(18.0);
                let mask_thresh = (excit * 10.0f64.powf(offset_db / 10.0)).max(ath_pwr[dst]);
                nmr_ratios += band_err[dst] / mask_thresh;
                active_bands += 1;
            }
            if active_bands > 0 {
                let mean_ratio = (nmr_ratios / active_bands as f64).max(1e-12);
                nmr_frames.push(10.0 * mean_ratio.log10());
            }
        }
    }

    let bark_seg_snr_db = if seg_snrs.is_empty() {
        g_snr
    } else {
        seg_snrs.iter().sum::<f64>() / seg_snrs.len() as f64
    };
    let nmr_db = if nmr_frames.is_empty() {
        -60.0
    } else {
        nmr_frames.iter().sum::<f64>() / nmr_frames.len() as f64
    };

    QualityMetrics {
        global_snr_db: g_snr,
        bark_seg_snr_db,
        nmr_db,
    }
}

fn expected_lossy_ch_bytes(sr: u32, bitrate_bps: i32) -> usize {
    if sr == 44100 {
        (bitrate_bps * 50 / (735 * 100 * 2)) as usize
    } else {
        (bitrate_bps * 50 / (8 * 1000 * 10 * 2)) as usize
    }
}

fn encode_lossy_rust(
    sr: u32,
    bits: u32,
    bitrate_bps: i32,
    pcm: &[i32],
    frames: usize,
    n: usize,
) -> Vec<Vec<u8>> {
    let mut ctx = EncContext::new(2, sr as usize, 50, 0).expect("EncContext::new");
    lhdc_enc_init(2, bits as i32, sr as i32, 50, bitrate_bps, &mut ctx).expect("lhdc_enc_init");

    let params = StreamParams {
        sr,
        bps: bits,
        interval: 50,
        raw_mode: false,
        lossless_enable: false,
    };
    let expected_ch = expected_lossy_ch_bytes(sr, bitrate_bps);

    let mut out_frames = Vec::with_capacity(frames);
    let mut pkt = [0u8; 4096];
    for f in 0..frames {
        let mut planar = frame_planar(pcm, n, f);
        let mut out_sz = 0i32;
        lhdc_enc_encode(&mut planar, &mut pkt, &mut out_sz, &mut ctx);
        assert!(out_sz > 2, "invalid encoded frame size {out_sz}");
        let pkt_slice = &pkt[..out_sz as usize];
        let (hdr, ch_len, codec_version) = parse_header(pkt_slice, &params)
            .unwrap_or_else(|e| panic!("header parse failed at {sr}/{bits}b/{bitrate_bps}: {e}"));
        assert_eq!(codec_version, 0, "unexpected low-level header version");
        assert_eq!(
            ch_len, expected_ch,
            "unexpected ch_len at {sr}/{bitrate_bps}"
        );
        assert_eq!(
            pkt_slice.len(),
            hdr + 2 * ch_len,
            "TargetRange/packet truncation"
        );
        out_frames.push(pkt_slice.to_vec());
    }
    out_frames
}

fn measure_encode_us_per_frame(sr: u32, bits: u32, bitrate_bps: i32, pcm_frame: &[i32]) -> f64 {
    let mut ctx = EncContext::new(2, sr as usize, 50, 0).expect("EncContext::new");
    lhdc_enc_init(2, bits as i32, sr as i32, 50, bitrate_bps, &mut ctx).expect("lhdc_enc_init");
    let mut pkt = [0u8; 4096];
    let mut planar = pcm_frame.to_vec();
    let mut out_sz = 0i32;

    for _ in 0..16 {
        planar.copy_from_slice(pcm_frame);
        lhdc_enc_encode(&mut planar, &mut pkt, &mut out_sz, &mut ctx);
    }

    let iters = 200usize;
    let t0 = Instant::now();
    for _ in 0..iters {
        planar.copy_from_slice(pcm_frame);
        lhdc_enc_encode(&mut planar, &mut pkt, &mut out_sz, &mut ctx);
    }
    (t0.elapsed().as_secs_f64() * 1_000_000.0) / iters as f64
}

fn frame0_valid_spectrum_snr_db(
    pcm0: &[i32],
    params: &StreamParams,
    valid: usize,
    spectrum_q30: &[f64],
) -> f64 {
    let n = params.n();
    let m = params.m();
    let num1 = n;
    let num2 = n / 2;
    let num3 = m / 2;
    let num4 = (n - m) / 2;
    let scale = (1u64 << (31 - params.bps)) as f64;
    let inp: Vec<f64> = pcm0.iter().map(|&x| (x as f64) * scale).collect();
    let mut win = Vec::with_capacity(m);
    for i in 0..m {
        let s = (0.5 * PI * (i as f64 + 0.5) / m as f64).sin();
        win.push((0.5 * PI * s * s).sin());
    }
    let mut exact_iv = vec![0.0f64; num1];
    for i in 0..num4 {
        exact_iv[num3 + i] = -inp[num1 - m - 1 - i];
        exact_iv[num2 + i] = -inp[num4 - 1 - i];
    }
    for i in 0..num3 {
        exact_iv[i] =
            -inp[num1 - num3 - 1 - i] * win[num3 + i] - inp[num1 - num3 + i] * win[num3 - 1 - i];
    }
    let mut exact_spec = vec![0.0f64; num1];
    for k in 0..num2 {
        let mut re = 0.0f64;
        let mut im = 0.0f64;
        for m_idx in 0..num2 {
            let angle = -PI / num1 as f64 * (2.0 * k as f64 + 0.5) * (2.0 * m_idx as f64 + 0.5);
            let (s, c) = angle.sin_cos();
            let ar = exact_iv[2 * m_idx];
            let ai = exact_iv[num1 - 1 - 2 * m_idx];
            re += ar * c - ai * s;
            im += ar * s + ai * c;
        }
        exact_spec[2 * k] = re / num2 as f64;
        exact_spec[num1 - 1 - 2 * k] = -im / num2 as f64;
    }
    let sig_p: f64 = exact_spec[..valid].iter().map(|x| x * x).sum();
    let err_p: f64 = exact_spec[..valid]
        .iter()
        .zip(spectrum_q30[..valid].iter())
        .map(|(a, b)| (a - b) * (a - b))
        .sum();
    if sig_p <= 1e-18 {
        return 120.0;
    }
    if err_p <= 1e-18 {
        return 120.0;
    }
    10.0 * (sig_p / err_p).log10()
}

#[test]
fn oracle_lossy_vectors_decode_with_high_snr_and_refinement_gain() {
    let vectors = load_vectors();
    let mut checked = 0usize;
    let mut failures = Vec::new();

    for v in &vectors {
        let is_pure_lossy = v.mode.starts_with("lossy_");
        let is_hybrid_lossy =
            (v.mode == "lless_48k_16b" || v.mode == "lless_48k_24b") && v.signal == "white_noise";
        if !is_pure_lossy && !is_hybrid_lossy {
            continue;
        }
        checked += 1;

        let params = StreamParams {
            sr: v.sr,
            bps: v.bits,
            interval: v.interval,
            raw_mode: v.lossless_raw,
            lossless_enable: v.lossless_status,
        };
        let frames: Vec<&[u8]> = (0..v.frame_sizes.len()).map(|f| v.frame_bytes(f)).collect();

        let mut dec_std = LossyStreamDecoder::new(params, RefineMode::Standard);
        let [out0, out1] = dec_std
            .decode_frames(&frames)
            .unwrap_or_else(|e| panic!("{} decode failed: {e}", v.name()));

        // Exact OLA alignment: K frames of N samples yield K*N - M aligned samples
        let expected_len = v.frame_sizes.len() * v.n - params.m();
        assert_eq!(out0.len(), expected_len);
        assert_eq!(out1.len(), expected_len);

        let mut ref0 = Vec::with_capacity(v.frame_sizes.len() * v.n);
        let mut ref1 = Vec::with_capacity(v.frame_sizes.len() * v.n);
        for f in 0..v.frame_sizes.len() {
            ref0.extend_from_slice(&v.frame_pcm(f, 0));
            ref1.extend_from_slice(&v.frame_pcm(f, 1));
        }
        let ref0_aligned = &ref0[..expected_len];
        let ref1_aligned = &ref1[..expected_len];

        let mut ref_both = Vec::with_capacity(expected_len * 2);
        ref_both.extend_from_slice(ref0_aligned);
        ref_both.extend_from_slice(ref1_aligned);
        let mut dec_both = Vec::with_capacity(expected_len * 2);
        dec_both.extend_from_slice(&out0);
        dec_both.extend_from_slice(&out1);
        let snr_std = global_snr_db(&ref_both, &dec_both);
        let snr_rest = global_snr_db(&ref0_aligned[v.n..], &out0[v.n..]);

        let (hdr0, ch_len0, _) = parse_header(frames[0], &params).unwrap();
        let raw0 = unscramble(&frames[0][hdr0..hdr0 + ch_len0]);
        let ch0_f0 = decode_lossy_channel(&raw0, &params, RefineMode::Standard).unwrap();
        let valid_spec_snr = frame0_valid_spectrum_snr_db(
            &v.frame_pcm(0, 0),
            &params,
            ch0_f0.valid,
            &ch0_f0.spectrum_q30,
        );

        let mut dec_std_f = LossyStreamDecoder::new(params, RefineMode::Standard);
        let [fstd0, fstd1] = dec_std_f.decode_frames_f64(&frames).unwrap();
        let mut fstd_both = Vec::with_capacity(expected_len * 2);
        fstd_both.extend_from_slice(&fstd0);
        fstd_both.extend_from_slice(&fstd1);
        let snr_f64_std = global_snr_db_f64(&ref_both, &fstd_both);

        let mut dec_ign = LossyStreamDecoder::new(params, RefineMode::Ignore);
        let [ign0, ign1] = dec_ign.decode_frames_f64(&frames).unwrap();
        let mut ign_both = Vec::with_capacity(expected_len * 2);
        ign_both.extend_from_slice(&ign0);
        ign_both.extend_from_slice(&ign1);
        let snr_f64_ign = global_snr_db_f64(&ref_both, &ign_both);

        let mut dec_inv = LossyStreamDecoder::new(params, RefineMode::Invert);
        let [inv0, inv1] = dec_inv.decode_frames_f64(&frames).unwrap();
        let mut inv_both = Vec::with_capacity(expected_len * 2);
        inv_both.extend_from_slice(&inv0);
        inv_both.extend_from_slice(&inv1);
        let snr_f64_inv = global_snr_db_f64(&ref_both, &inv_both);

        println!(
            "ORACLE {:34} {:2}b valid0={:3} spec0={:6.2} dB snr_pcm={:6.2} dB snr_rest={:6.2} dB refine={:4} f64_std={:6.2} ign={:6.2} inv={:6.2}",
            v.name(),
            v.bits,
            ch0_f0.valid,
            valid_spec_snr,
            snr_std,
            snr_rest,
            dec_std.total_refine_bits,
            snr_f64_std,
            snr_f64_ign,
            snr_f64_inv
        );

        match v.signal.as_str() {
            "silence" => {
                if snr_std < 90.0 {
                    failures.push(format!("{}: silence SNR {snr_std:.2} < 90.0", v.name()));
                }
            }
            "sine_mono_1k" | "sine_stereo_uncorr" => {
                if snr_std < 55.0 {
                    failures.push(format!("{}: tonal SNR {snr_std:.2} < 55.0", v.name()));
                }
            }
            "dc_offset" => {
                if snr_std < 55.0 || snr_rest < 100.0 {
                    failures.push(format!(
                        "{}: dc_offset snr_std={snr_std:.2} snr_rest={snr_rest:.2}",
                        v.name()
                    ));
                }
            }
            "impulse_fullscale" => {
                if valid_spec_snr < 48.0 || snr_rest < 45.0 || snr_std < 35.0 {
                    failures.push(format!(
                        "{}: impulse valid_spec={valid_spec_snr:.2} snr_rest={snr_rest:.2} snr_std={snr_std:.2}",
                        v.name()
                    ));
                }
            }
            "white_noise" => {
                let min_valid_spec = if is_hybrid_lossy && v.bits == 24 {
                    120.0
                } else if is_hybrid_lossy {
                    75.0
                } else {
                    50.0
                };
                if valid_spec_snr < min_valid_spec || snr_std < 20.0 {
                    failures.push(format!(
                        "{}: white_noise valid_spec={valid_spec_snr:.2} (<{min_valid_spec:.1}) snr_std={snr_std:.2}",
                        v.name()
                    ));
                }
            }
            other => panic!("unexpected oracle signal {other}"),
        }

        if dec_std.total_refine_bits > 0
            && !(snr_f64_std > snr_f64_ign && snr_f64_std > snr_f64_inv)
        {
            failures.push(format!(
                "{}: refinement polarity failed: f64_std={snr_f64_std:.3} f64_ign={snr_f64_ign:.3} f64_inv={snr_f64_inv:.3}",
                v.name()
            ));
        }
    }

    assert_eq!(
        checked, 14,
        "expected 12 pure lossy + 2 hybrid white_noise vectors"
    );
    assert!(
        failures.is_empty(),
        "oracle verification failures:\n{}",
        failures.join("\n")
    );
}

const PHASE1_BASELINE: &[(u32, u32, i32, &str, f64, f64, f64)] = &[
    (48000, 16, 160, "sine_1k", 50.74, 34.69, -4.43),
    (48000, 16, 160, "multitone_harmonic", 42.82, 37.47, -18.19),
    (48000, 16, 160, "pink_plus_tone", 22.73, 14.71, 7.59),
    (48000, 16, 160, "transient_drums", 15.49, 4.59, 15.25),
    (48000, 16, 160, "broadband_music_synth", 25.17, 19.27, 6.18),
    (48000, 16, 160, "quiet_24bit_detail", 41.31, 19.73, -16.41),
    (48000, 16, 256, "sine_1k", 52.75, 40.61, -14.64),
    (48000, 16, 256, "multitone_harmonic", 48.31, 51.84, -22.86),
    (48000, 16, 256, "pink_plus_tone", 27.91, 21.52, 1.32),
    (48000, 16, 256, "transient_drums", 21.37, 10.35, 8.97),
    (48000, 16, 256, "broadband_music_synth", 29.36, 26.03, 1.27),
    (48000, 16, 256, "quiet_24bit_detail", 48.91, 31.69, -27.74),
    (48000, 16, 400, "sine_1k", 63.95, 75.51, -110.98),
    (48000, 16, 400, "multitone_harmonic", 57.92, 60.19, -28.81),
    (48000, 16, 400, "pink_plus_tone", 36.34, 31.26, -8.19),
    (48000, 16, 400, "transient_drums", 28.51, 18.04, 0.09),
    (48000, 16, 400, "broadband_music_synth", 37.49, 34.50, -6.98),
    (48000, 16, 400, "quiet_24bit_detail", 60.19, 76.29, -113.60),
    (48000, 16, 500, "sine_1k", 67.54, 75.79, -111.53),
    (48000, 16, 500, "multitone_harmonic", 64.44, 72.17, -57.05),
    (48000, 16, 500, "pink_plus_tone", 40.56, 37.21, -13.87),
    (48000, 16, 500, "transient_drums", 30.57, 23.41, -5.66),
    (
        48000,
        16,
        500,
        "broadband_music_synth",
        42.77,
        40.98,
        -13.45,
    ),
    (48000, 16, 500, "quiet_24bit_detail", 75.51, 78.45, -117.19),
    (48000, 16, 600, "sine_1k", 71.77, 75.99, -112.09),
    (48000, 16, 600, "multitone_harmonic", 67.29, 83.83, -112.47),
    (48000, 16, 600, "pink_plus_tone", 46.71, 44.17, -20.25),
    (48000, 16, 600, "transient_drums", 35.91, 32.18, -18.54),
    (
        48000,
        16,
        600,
        "broadband_music_synth",
        45.27,
        47.10,
        -19.47,
    ),
    (48000, 16, 600, "quiet_24bit_detail", 120.00, 79.83, -120.00),
    (48000, 16, 800, "sine_1k", 73.60, 76.55, -112.76),
    (48000, 16, 800, "multitone_harmonic", 84.14, 84.64, -113.45),
    (48000, 16, 800, "pink_plus_tone", 49.31, 56.46, -32.86),
    (48000, 16, 800, "transient_drums", 33.83, 44.42, -34.56),
    (
        48000,
        16,
        800,
        "broadband_music_synth",
        47.05,
        59.55,
        -32.38,
    ),
    (48000, 16, 800, "quiet_24bit_detail", 120.00, 79.83, -120.00),
    (48000, 16, 1000, "sine_1k", 73.68, 76.94, -113.72),
    (48000, 16, 1000, "multitone_harmonic", 94.43, 85.28, -114.11),
    (48000, 16, 1000, "pink_plus_tone", 54.76, 68.26, -44.86),
    (48000, 16, 1000, "transient_drums", 37.07, 63.07, -67.39),
    (
        48000,
        16,
        1000,
        "broadband_music_synth",
        46.58,
        71.23,
        -44.38,
    ),
    (
        48000,
        16,
        1000,
        "quiet_24bit_detail",
        120.00,
        79.83,
        -120.00,
    ),
    (48000, 24, 160, "sine_1k", 50.19, 34.60, -3.78),
    (48000, 24, 160, "multitone_harmonic", 43.82, 36.95, -19.40),
    (48000, 24, 160, "pink_plus_tone", 22.68, 14.78, 7.56),
    (48000, 24, 160, "transient_drums", 15.46, 4.08, 15.48),
    (48000, 24, 160, "broadband_music_synth", 25.11, 18.97, 6.31),
    (48000, 24, 160, "quiet_24bit_detail", 44.95, 26.49, -24.94),
    (48000, 24, 256, "sine_1k", 53.00, 38.34, -19.61),
    (48000, 24, 256, "multitone_harmonic", 48.43, 54.06, -27.93),
    (48000, 24, 256, "pink_plus_tone", 27.93, 21.73, 1.27),
    (48000, 24, 256, "transient_drums", 21.55, 10.44, 9.13),
    (48000, 24, 256, "broadband_music_synth", 29.41, 25.65, 1.28),
    (48000, 24, 256, "quiet_24bit_detail", 52.32, 43.08, -41.66),
    (48000, 24, 400, "sine_1k", 64.42, 39.44, -37.45),
    (48000, 24, 400, "multitone_harmonic", 57.54, 66.87, -44.15),
    (48000, 24, 400, "pink_plus_tone", 36.43, 30.94, -8.26),
    (48000, 24, 400, "transient_drums", 26.74, 18.24, -0.28),
    (48000, 24, 400, "broadband_music_synth", 37.48, 34.53, -6.95),
    (48000, 24, 400, "quiet_24bit_detail", 61.29, 56.60, -58.71),
    (48000, 24, 500, "sine_1k", 67.44, 39.63, -42.92),
    (48000, 24, 500, "multitone_harmonic", 64.21, 70.52, -50.86),
    (48000, 24, 500, "pink_plus_tone", 40.20, 37.67, -14.24),
    (48000, 24, 500, "transient_drums", 29.36, 24.10, -6.04),
    (
        48000,
        24,
        500,
        "broadband_music_synth",
        42.52,
        40.86,
        -13.46,
    ),
    (48000, 24, 500, "quiet_24bit_detail", 67.00, 61.34, -65.73),
    (48000, 24, 600, "sine_1k", 71.96, 40.12, -49.57),
    (48000, 24, 600, "multitone_harmonic", 65.94, 72.36, -56.24),
    (48000, 24, 600, "pink_plus_tone", 45.74, 44.21, -20.26),
    (48000, 24, 600, "transient_drums", 31.58, 29.20, -12.15),
    (
        48000,
        24,
        600,
        "broadband_music_synth",
        44.85,
        46.75,
        -18.97,
    ),
    (48000, 24, 600, "quiet_24bit_detail", 73.89, 67.34, -75.58),
    (48000, 24, 800, "sine_1k", 73.17, 44.62, -60.30),
    (48000, 24, 800, "multitone_harmonic", 83.52, 76.57, -68.54),
    (48000, 24, 800, "pink_plus_tone", 46.22, 56.87, -33.08),
    (48000, 24, 800, "transient_drums", 33.40, 41.33, -25.22),
    (
        48000,
        24,
        800,
        "broadband_music_synth",
        45.61,
        59.61,
        -32.02,
    ),
    (48000, 24, 800, "quiet_24bit_detail", 85.98, 70.09, -79.83),
    (48000, 24, 1000, "sine_1k", 68.66, 46.05, -68.31),
    (48000, 24, 1000, "multitone_harmonic", 69.32, 79.94, -76.55),
    (48000, 24, 1000, "pink_plus_tone", 48.09, 68.94, -45.38),
    (48000, 24, 1000, "transient_drums", 32.61, 52.94, -38.27),
    (
        48000,
        24,
        1000,
        "broadband_music_synth",
        46.71,
        71.06,
        -43.95,
    ),
    (48000, 24, 1000, "quiet_24bit_detail", 96.74, 70.63, -80.40),
    (44100, 16, 256, "sine_1k", 54.52, 46.95, -17.43),
    (44100, 16, 256, "multitone_harmonic", 48.75, 51.04, -21.88),
    (44100, 16, 256, "pink_plus_tone", 29.17, 22.87, 0.39),
    (44100, 16, 256, "transient_drums", 23.30, 12.31, 7.82),
    (44100, 16, 256, "broadband_music_synth", 30.68, 26.27, 0.85),
    (44100, 16, 256, "quiet_24bit_detail", 49.10, 32.68, -32.76),
    (44100, 16, 400, "sine_1k", 65.16, 65.74, -52.82),
    (44100, 16, 400, "multitone_harmonic", 59.50, 59.74, -28.84),
    (44100, 16, 400, "pink_plus_tone", 38.63, 32.81, -9.88),
    (44100, 16, 400, "transient_drums", 31.11, 21.51, -2.08),
    (44100, 16, 400, "broadband_music_synth", 39.84, 36.62, -8.38),
    (44100, 16, 400, "quiet_24bit_detail", 63.47, 74.66, -113.87),
    (44100, 16, 600, "sine_1k", 70.42, 84.32, -112.23),
    (44100, 16, 600, "multitone_harmonic", 68.45, 83.59, -112.61),
    (44100, 16, 600, "pink_plus_tone", 47.26, 46.58, -23.23),
    (44100, 16, 600, "transient_drums", 32.14, 33.58, -14.76),
    (
        44100,
        16,
        600,
        "broadband_music_synth",
        46.66,
        49.69,
        -21.49,
    ),
    (44100, 16, 600, "quiet_24bit_detail", 120.00, 77.80, -120.00),
    (44100, 16, 1000, "sine_1k", 109.23, 86.83, -116.94),
    (
        44100,
        16,
        1000,
        "multitone_harmonic",
        107.05,
        85.36,
        -114.73,
    ),
    (44100, 16, 1000, "pink_plus_tone", 52.07, 72.36, -49.15),
    (44100, 16, 1000, "transient_drums", 34.52, 65.50, -61.23),
    (
        44100,
        16,
        1000,
        "broadband_music_synth",
        48.04,
        74.24,
        -48.19,
    ),
    (
        44100,
        16,
        1000,
        "quiet_24bit_detail",
        120.00,
        77.80,
        -120.00,
    ),
    (44100, 24, 256, "sine_1k", 55.27, 48.87, -20.68),
    (44100, 24, 256, "multitone_harmonic", 49.09, 52.38, -26.45),
    (44100, 24, 256, "pink_plus_tone", 29.24, 22.84, 0.41),
    (44100, 24, 256, "transient_drums", 23.27, 12.61, 7.71),
    (44100, 24, 256, "broadband_music_synth", 30.75, 26.16, 0.77),
    (44100, 24, 256, "quiet_24bit_detail", 51.17, 43.45, -45.36),
    (44100, 24, 400, "sine_1k", 63.88, 60.14, -34.83),
    (44100, 24, 400, "multitone_harmonic", 59.51, 65.13, -42.79),
    (44100, 24, 400, "pink_plus_tone", 38.04, 33.13, -9.94),
    (44100, 24, 400, "transient_drums", 27.53, 22.03, -2.14),
    (44100, 24, 400, "broadband_music_synth", 39.79, 37.12, -8.36),
    (44100, 24, 400, "quiet_24bit_detail", 62.81, 56.58, -61.80),
    (44100, 24, 600, "sine_1k", 71.19, 69.59, -48.58),
    (44100, 24, 600, "multitone_harmonic", 67.35, 71.07, -56.24),
    (44100, 24, 600, "pink_plus_tone", 44.91, 46.79, -23.57),
    (44100, 24, 600, "transient_drums", 32.42, 35.33, -15.92),
    (
        44100,
        24,
        600,
        "broadband_music_synth",
        44.95,
        49.32,
        -21.81,
    ),
    (44100, 24, 600, "quiet_24bit_detail", 75.98, 66.87, -78.42),
    (44100, 24, 1000, "sine_1k", 73.57, 80.14, -69.17),
    (44100, 24, 1000, "multitone_harmonic", 73.25, 78.98, -76.91),
    (44100, 24, 1000, "pink_plus_tone", 45.17, 73.75, -50.51),
    (44100, 24, 1000, "transient_drums", 36.93, 61.06, -42.85),
    (
        44100,
        24,
        1000,
        "broadband_music_synth",
        46.45,
        74.96,
        -48.88,
    ),
    (44100, 24, 1000, "quiet_24bit_detail", 99.17, 68.79, -80.80),
    (96000, 24, 256, "sine_1k", 52.12, 59.99, -18.88),
    (96000, 24, 256, "multitone_harmonic", 46.98, 51.75, -29.23),
    (96000, 24, 256, "pink_plus_tone", 22.67, 17.95, 2.81),
    (96000, 24, 256, "transient_drums", 14.06, 5.89, 11.55),
    (96000, 24, 256, "broadband_music_synth", 26.36, 23.53, 2.87),
    (96000, 24, 256, "quiet_24bit_detail", 51.71, 41.53, -42.59),
    (96000, 24, 400, "sine_1k", 53.76, 61.03, -36.80),
    (96000, 24, 400, "multitone_harmonic", 50.07, 64.63, -44.21),
    (96000, 24, 400, "pink_plus_tone", 25.95, 20.67, -0.36),
    (96000, 24, 400, "transient_drums", 18.52, 7.22, 10.45),
    (96000, 24, 400, "broadband_music_synth", 29.45, 25.55, 1.21),
    (96000, 24, 400, "quiet_24bit_detail", 57.85, 55.77, -60.10),
    (96000, 24, 600, "sine_1k", 62.58, 61.56, -51.56),
    (96000, 24, 600, "multitone_harmonic", 54.47, 71.88, -56.83),
    (96000, 24, 600, "pink_plus_tone", 32.22, 28.59, -7.91),
    (96000, 24, 600, "transient_drums", 24.97, 13.21, 3.13),
    (96000, 24, 600, "broadband_music_synth", 35.79, 32.24, -5.06),
    (96000, 24, 600, "quiet_24bit_detail", 63.76, 61.85, -67.92),
    (96000, 24, 1000, "sine_1k", 76.62, 65.03, -62.44),
    (96000, 24, 1000, "multitone_harmonic", 69.41, 76.82, -70.48),
    (96000, 24, 1000, "pink_plus_tone", 45.01, 41.33, -20.29),
    (96000, 24, 1000, "transient_drums", 37.63, 24.28, -9.48),
    (
        96000,
        24,
        1000,
        "broadband_music_synth",
        47.85,
        44.95,
        -18.90,
    ),
    (96000, 24, 1000, "quiet_24bit_detail", 77.21, 67.35, -75.30),
];

#[test]
fn capture_baseline_lossy_quality_table() {
    let frames = 16usize;

    #[derive(Clone, Copy)]
    enum SigKind {
        Sine1k,
        Multitone,
        PinkPlusTone,
        TransientDrums,
        BroadbandMusic,
        Quiet24bDetail,
    }

    let sigs = [
        ("sine_1k", SigKind::Sine1k),
        ("multitone_harmonic", SigKind::Multitone),
        ("pink_plus_tone", SigKind::PinkPlusTone),
        ("transient_drums", SigKind::TransientDrums),
        ("broadband_music_synth", SigKind::BroadbandMusic),
        ("quiet_24bit_detail", SigKind::Quiet24bDetail),
    ];

    let configs: &[(u32, u32, &[i32])] = &[
        (48000, 16, &[160, 256, 400, 500, 600, 800, 1000]),
        (48000, 24, &[160, 256, 400, 500, 600, 800, 1000]),
        (44100, 16, &[256, 400, 600, 1000]),
        (44100, 24, &[256, 400, 600, 1000]),
        (96000, 24, &[256, 400, 600, 1000]),
    ];

    println!("\n=== LHDC v5 LOSSY BASELINE QUALITY TABLE ===");
    println!(
        "{:<6} {:<4} {:<6} {:<22} {:>9} {:>10} {:>9} {:>9}",
        "SR", "BITS", "KBPS", "SIGNAL", "G_SNR_dB", "SEG_SNR_dB", "NMR_dB", "ENC_us/f"
    );

    let mut row_idx = 0usize;
    let mut sum_dg = 0.0f64;
    let mut sum_dseg = 0.0f64;
    let mut sum_dnmr = 0.0f64;

    for &(sr, bits, bitrates) in configs {
        let sr_nom = if sr == 44100 { 48000 } else { sr };
        let n = (sr_nom * 50 / 10000) as usize;
        let params = StreamParams {
            sr,
            bps: bits,
            interval: 50,
            raw_mode: false,
            lossless_enable: false,
        };
        let expected_len = frames * n - params.m();

        for &kbps in bitrates {
            let bitrate_bps = kbps * 1000;
            for &(sig_name, kind) in &sigs {
                let pcm = match kind {
                    SigKind::Sine1k => signal_sine_1k(frames, n, sr, bits),
                    SigKind::Multitone => signal_multitone_harmonic(frames, n, sr, bits),
                    SigKind::PinkPlusTone => signal_pink_plus_tone(frames, n, sr, bits),
                    SigKind::TransientDrums => signal_transient_drums(frames, n, sr, bits),
                    SigKind::BroadbandMusic => signal_broadband_music_synth(frames, n, sr, bits),
                    SigKind::Quiet24bDetail => signal_quiet_24bit_detail(frames, n, sr, bits),
                };

                let encoded = encode_lossy_rust(sr, bits, bitrate_bps, &pcm, frames, n);
                let frame_refs: Vec<&[u8]> = encoded.iter().map(|v| v.as_slice()).collect();
                let mut dec = LossyStreamDecoder::new(params, RefineMode::Standard);
                let [dec0, dec1] = dec
                    .decode_frames(&frame_refs)
                    .unwrap_or_else(|e| panic!("{sr}/{bits}b/{kbps}k/{sig_name}: {e}"));
                assert_eq!(dec0.len(), expected_len);
                assert_eq!(dec1.len(), expected_len);

                let mut ref0 = Vec::with_capacity(frames * n);
                let mut ref1 = Vec::with_capacity(frames * n);
                for f in 0..frames {
                    ref0.extend_from_slice(&frame_ch(&pcm, n, f, 0));
                    ref1.extend_from_slice(&frame_ch(&pcm, n, f, 1));
                }

                let m = compute_quality_metrics(
                    &ref0[..expected_len],
                    &ref1[..expected_len],
                    &dec0,
                    &dec1,
                    sr,
                    bits,
                    n,
                );
                assert!(m.global_snr_db.is_finite());
                assert!(m.bark_seg_snr_db.is_finite());
                assert!(m.nmr_db.is_finite());

                let (b_sr, b_bits, b_kbps, b_sig, base_g, base_seg, base_nmr) =
                    PHASE1_BASELINE[row_idx];
                assert_eq!((b_sr, b_bits, b_kbps, b_sig), (sr, bits, kbps, sig_name));
                row_idx += 1;

                let dg = m.global_snr_db - base_g;
                let dseg = m.bark_seg_snr_db - base_seg;
                let dnmr = m.nmr_db - base_nmr;
                sum_dg += dg;
                sum_dseg += dseg;
                sum_dnmr += dnmr;

                assert!(
                    dg >= -5.0,
                    "{sr}/{bits}b/{kbps}k/{sig_name}: G_SNR dropped {dg:.2} dB"
                );
                assert!(
                    dseg >= -7.0,
                    "{sr}/{bits}b/{kbps}k/{sig_name}: SEG_SNR dropped {dseg:.2} dB"
                );
                if base_nmr >= -25.0 {
                    assert!(
                        dnmr <= 6.0,
                        "{sr}/{bits}b/{kbps}k/{sig_name}: audible NMR worsened {dnmr:+.2} dB"
                    );
                } else {
                    assert!(
                        m.nmr_db <= -21.0,
                        "{sr}/{bits}b/{kbps}k/{sig_name}: sub-threshold NMR rose to {:.2} dB",
                        m.nmr_db
                    );
                }

                if sr == 48000 && sig_name == "broadband_music_synth" {
                    let floor = match (bits, kbps) {
                        (16 | 24, 160) => 18.3,
                        (16 | 24, 256) => 26.05,
                        (16 | 24, 400) => 35.5,
                        (16 | 24, 500) => 41.0,
                        (16, 600) => 46.7,
                        (16, 800) => 58.8,
                        (16, 1000) => 69.7,
                        (24, 600) => 47.2,
                        (24, 800) => 59.2,
                        (24, 1000) => 70.2,
                        _ => panic!("missing broadband floor for {bits}b/{kbps}k"),
                    };
                    assert!(
                        m.bark_seg_snr_db >= floor,
                        "{bits}b/{kbps}k broadband Bark SNR {:.2} below {floor}",
                        m.bark_seg_snr_db
                    );
                }
                if sr == 48000 && bits == 24 && sig_name == "transient_drums" {
                    match kbps {
                        400 => assert!(m.nmr_db < -3.1 && m.bark_seg_snr_db > 20.5),
                        500 => assert!(m.nmr_db < -9.1 && m.bark_seg_snr_db > 25.7),
                        _ => {}
                    }
                }

                if sr == 48000
                    && (160..=500).contains(&kbps)
                    && matches!(
                        sig_name,
                        "pink_plus_tone" | "transient_drums" | "broadband_music_synth"
                    )
                {
                    assert!(
                        m.nmr_db <= base_nmr - 1.5,
                        "{sr}/{bits}b/{kbps}k/{sig_name}: expected >=1.5 dB NMR gain ({base_nmr:.2} -> {:.2})",
                        m.nmr_db
                    );
                }
                if sr == 96000
                    && matches!(
                        sig_name,
                        "pink_plus_tone" | "transient_drums" | "broadband_music_synth"
                    )
                {
                    assert!(
                        m.nmr_db <= base_nmr - 4.5 && m.bark_seg_snr_db >= base_seg + 3.0,
                        "{sr}/{bits}b/{kbps}k/{sig_name}: expected 96k gain (NMR {base_nmr:.2}->{:.2}, SEG {base_seg:.2}->{:.2})",
                        m.nmr_db,
                        m.bark_seg_snr_db
                    );
                }
                if ((sr == 48000 && kbps >= 800) || (sr == 44100 && kbps == 1000))
                    && matches!(
                        sig_name,
                        "pink_plus_tone" | "transient_drums" | "broadband_music_synth"
                    )
                {
                    assert!(
                        m.global_snr_db >= base_g + 10.0,
                        "{sr}/{bits}b/{kbps}k/{sig_name}: expected high-rate G_SNR surge ({base_g:.2} -> {:.2})",
                        m.global_snr_db
                    );
                }
                if ((sr == 48000 && kbps >= 800) || (sr == 44100 && bits == 24 && kbps == 1000))
                    && sig_name == "sine_1k"
                {
                    assert!(
                        m.global_snr_db >= base_g + 14.0,
                        "{sr}/{bits}b/{kbps}k/{sig_name}: expected tonal G_SNR surge ({base_g:.2} -> {:.2})",
                        m.global_snr_db
                    );
                }
                if sig_name == "quiet_24bit_detail" {
                    let bpb = (expected_lossy_ch_bytes(sr, bitrate_bps) as f64) * 8.0 / (n as f64);
                    let g_slack = if bpb < 3.8
                        && m.bark_seg_snr_db >= base_seg + 1.5
                        && m.nmr_db <= base_nmr - 1.5
                    {
                        2.0
                    } else {
                        0.5
                    };
                    assert!(
                        m.global_snr_db >= base_g - g_slack
                            && m.bark_seg_snr_db >= base_seg - 0.2
                            && m.nmr_db <= base_nmr + 1.0,
                        "{sr}/{bits}b/{kbps}k/{sig_name}: quiet regression G {base_g:.2}->{:.2}, SEG {base_seg:.2}->{:.2}, NMR {base_nmr:.2}->{:.2}",
                        m.global_snr_db,
                        m.bark_seg_snr_db,
                        m.nmr_db
                    );
                }

                let timing_us = if !cfg!(debug_assertions) && sig_name == "broadband_music_synth" {
                    let p0 = frame_planar(&pcm, n, 1);
                    let us = measure_encode_us_per_frame(sr, bits, bitrate_bps, &p0);
                    assert!(
                        us < 500.0,
                        "{sr}/{bits}b/{kbps}k encode too slow: {us:.2} us/frame >= 500 us"
                    );
                    us
                } else {
                    0.0
                };
                let timing_col = if timing_us > 0.0 {
                    format!("{timing_us:9.2}")
                } else {
                    "        -".to_string()
                };

                println!(
                    "{:<6} {:<4} {:<6} {:<22} {:>9.2} {:>10.2} {:>9.2} {}",
                    sr,
                    bits,
                    kbps,
                    sig_name,
                    m.global_snr_db,
                    m.bark_seg_snr_db,
                    m.nmr_db,
                    timing_col
                );
            }
        }
    }

    assert_eq!(row_idx, PHASE1_BASELINE.len());
    let avg_dg = sum_dg / row_idx as f64;
    let avg_dseg = sum_dseg / row_idx as f64;
    let avg_dnmr = sum_dnmr / row_idx as f64;
    assert!(avg_dg >= 4.0, "avg G_SNR delta {avg_dg:.2} < +4.0 dB");
    assert!(avg_dseg >= 0.8, "avg SEG_SNR delta {avg_dseg:.2} < +0.8 dB");
    assert!(avg_dnmr <= -1.0, "avg NMR delta {avg_dnmr:.2} > -1.0 dB");
}

#[test]
fn lossy_edge_cases_target_range_192k_and_bitrate_switching() {
    // 1. 48 kHz 16b & 24b silence, DC offset, fullscale impulse, white noise @ 160k/400k/1000k
    for bits in [16u32, 24u32] {
        let frames = 6usize;
        let n = 240usize;
        let max_amp = if bits == 16 { 32767i32 } else { 8_388_607i32 };
        let dc_amp = if bits == 16 { 1000i32 } else { 256_000i32 };
        let silence = vec![0i32; frames * n * 2];
        let mut dc = vec![0i32; frames * n * 2];
        let mut impulse = vec![0i32; frames * n * 2];
        let mut white = vec![0i32; frames * n * 2];
        let mut rng = 0x9e37_79b9_7f4a_7c15u64;
        for f in 0..frames {
            for i in 0..n {
                let idx = f * (2 * n) + i * 2;
                dc[idx] = dc_amp;
                dc[idx + 1] = -dc_amp;
                for c in 0..2 {
                    rng ^= rng << 13;
                    rng ^= rng >> 7;
                    rng ^= rng << 17;
                    let r = ((rng >> 40) as i64) - 8_388_608;
                    white[idx + c] = if bits == 16 {
                        ((r * 32000) >> 23) as i32
                    } else {
                        ((r * 8_000_000) >> 23) as i32
                    };
                }
            }
        }
        impulse[0] = max_amp;
        impulse[1] = -max_amp;
        impulse[2 * n] = max_amp;
        impulse[2 * n + 1] = -max_amp;

        let params = StreamParams {
            sr: 48000,
            bps: bits,
            interval: 50,
            raw_mode: false,
            lossless_enable: false,
        };
        let m = params.m();
        let expected_len = frames * n - m;
        let mut r0 = Vec::with_capacity(frames * n);
        let mut r1 = Vec::with_capacity(frames * n);

        for kbps in [160, 400, 1000] {
            for (name, pcm) in [
                ("silence", &silence),
                ("dc", &dc),
                ("impulse", &impulse),
                ("white", &white),
            ] {
                let encoded = encode_lossy_rust(48000, bits, kbps * 1000, pcm, frames, n);
                let refs: Vec<&[u8]> = encoded.iter().map(|v| v.as_slice()).collect();
                let mut dec = LossyStreamDecoder::new(params, RefineMode::Standard);
                let [d0, d1] = dec
                    .decode_frames(&refs)
                    .unwrap_or_else(|e| panic!("edge 48k/{bits}b/{kbps}k/{name}: {e}"));
                if name == "silence" {
                    assert!(d0.iter().all(|&x| x == 0) && d1.iter().all(|&x| x == 0));
                    continue;
                }
                r0.clear();
                r1.clear();
                for f in 0..frames {
                    r0.extend_from_slice(&frame_ch(pcm, n, f, 0));
                    r1.extend_from_slice(&frame_ch(pcm, n, f, 1));
                }
                let q = compute_quality_metrics(
                    &r0[..expected_len],
                    &r1[..expected_len],
                    &d0,
                    &d1,
                    48000,
                    bits,
                    n,
                );
                match name {
                    "dc" => {
                        let steady0 = &d0[n..expected_len];
                        let steady1 = &d1[n..expected_len];
                        let mean0 =
                            steady0.iter().map(|&v| v as f64).sum::<f64>() / steady0.len() as f64;
                        let mean1 =
                            steady1.iter().map(|&v| v as f64).sum::<f64>() / steady1.len() as f64;
                        assert!(
                            (mean0 - dc_amp as f64).abs() <= (dc_amp as f64) * 0.05
                                && (mean1 + dc_amp as f64).abs() <= (dc_amp as f64) * 0.05,
                            "dc 48k/{bits}b/{kbps}k steady mean mismatch: ({mean0:.1}, {mean1:.1}) vs +/-{dc_amp}"
                        );
                        let min_dc_snr = match kbps {
                            160 => 32.0,
                            400 => 45.0,
                            _ => 65.0,
                        };
                        assert!(
                            q.global_snr_db >= min_dc_snr,
                            "dc 48k/{bits}b/{kbps}k SNR {:.2} < {min_dc_snr:.1}",
                            q.global_snr_db
                        );
                    }
                    "impulse" => {
                        let peak_win0 =
                            d0[n - m..n + m].iter().map(|&v| v.abs()).max().unwrap_or(0);
                        let peak_win1 =
                            d1[n - m..n + m].iter().map(|&v| v.abs()).max().unwrap_or(0);
                        assert!(
                            peak_win0 >= max_amp / 4 && peak_win1 >= max_amp / 4,
                            "impulse 48k/{bits}b/{kbps}k missing spike: ({peak_win0}, {peak_win1})"
                        );
                        let min_imp_snr = match kbps {
                            160 => 2.5,
                            400 => 14.0,
                            _ => 28.0,
                        };
                        assert!(
                            q.global_snr_db >= min_imp_snr,
                            "impulse 48k/{bits}b/{kbps}k SNR {:.2} < {min_imp_snr:.1}",
                            q.global_snr_db
                        );
                    }
                    "white" => {
                        let min_white_snr = match kbps {
                            160 => 2.5,
                            400 => 8.0,
                            _ => 20.0,
                        };
                        assert!(
                            q.global_snr_db >= min_white_snr,
                            "white 48k/{bits}b/{kbps}k SNR {:.2} < {min_white_snr:.1}",
                            q.global_snr_db
                        );
                    }
                    _ => {}
                }
            }
        }
    }

    // 2. 192 kHz 24-bit @ 400 kbps & 1000 kbps (n=960)
    for kbps in [400, 1000] {
        let frames = 8usize;
        let n = 960usize;
        let params = StreamParams {
            sr: 192000,
            bps: 24,
            interval: 50,
            raw_mode: false,
            lossless_enable: false,
        };
        let expected_len = frames * n - params.m();
        let pcm = signal_sine_1k(frames, n, 192000, 24);
        let encoded = encode_lossy_rust(192000, 24, kbps * 1000, &pcm, frames, n);
        let refs: Vec<&[u8]> = encoded.iter().map(|v| v.as_slice()).collect();
        let mut dec = LossyStreamDecoder::new(params, RefineMode::Standard);
        let [d0, d1] = dec.decode_frames(&refs).expect("192k/24b decode");
        let mut r0 = Vec::with_capacity(frames * n);
        let mut r1 = Vec::with_capacity(frames * n);
        for f in 0..frames {
            r0.extend_from_slice(&frame_ch(&pcm, n, f, 0));
            r1.extend_from_slice(&frame_ch(&pcm, n, f, 1));
        }
        let m = compute_quality_metrics(
            &r0[..expected_len],
            &r1[..expected_len],
            &d0,
            &d1,
            192000,
            24,
            n,
        );
        let min_snr = if kbps == 1000 { 48.0 } else { 40.0 };
        assert!(
            m.global_snr_db >= min_snr,
            "192k/24b/{kbps}k sine_1k SNR {:.2} < {min_snr:.1}",
            m.global_snr_db
        );
    }

    // 3. Midstream bitrate switch 160k -> 1000k -> 160k (verifies zero TargetRange/desync)
    let frames = 12usize;
    let n = 240usize;
    let params = StreamParams {
        sr: 48000,
        bps: 24,
        interval: 50,
        raw_mode: false,
        lossless_enable: false,
    };
    let pcm = signal_broadband_music_synth(frames, n, 48000, 24);
    let mut ctx = EncContext::new(2, 48000, 50, 0).expect("EncContext::new");
    lhdc_enc_init(2, 24, 48000, 50, 160_000, &mut ctx).expect("lhdc_enc_init");
    let mut dec = LossyStreamDecoder::new(params, RefineMode::Standard);
    let mut pkt = [0u8; 4096];
    let mut out0 = Vec::new();
    let mut out1 = Vec::new();

    for f in 0..frames {
        let kbps = match f {
            0..=3 => 160,
            4..=7 => 1000,
            _ => 160,
        };
        let target_ch = expected_lossy_ch_bytes(48000, kbps * 1000);
        if f == 4 || f == 8 {
            ctx.hdr_s().enc_frm_len_provided = target_ch as i32;
            let rc = lhdc_enc_lossy_frame_length_program(target_ch as i32, &mut ctx.ebuffer);
            assert_eq!(rc, 0, "midstream rate switch failed at frame {f}");
        }
        let mut planar = frame_planar(&pcm, n, f);
        let mut out_sz = 0i32;
        lhdc_enc_encode(&mut planar, &mut pkt, &mut out_sz, &mut ctx);
        let pkt_slice = &pkt[..out_sz as usize];
        let (hdr, ch_len, _) = parse_header(pkt_slice, &params).unwrap();
        assert_eq!(ch_len, target_ch);
        assert_eq!(pkt_slice.len(), hdr + 2 * ch_len);
        let [f0, f1] = dec
            .decode_frame(pkt_slice)
            .unwrap_or_else(|e| panic!("midstream decode failed at frame {f}: {e}"));
        out0.extend_from_slice(&f0);
        out1.extend_from_slice(&f1);
    }

    let expected_len = frames * n - params.m();
    let mut r0 = Vec::with_capacity(frames * n);
    let mut r1 = Vec::with_capacity(frames * n);
    for f in 0..frames {
        r0.extend_from_slice(&frame_ch(&pcm, n, f, 0));
        r1.extend_from_slice(&frame_ch(&pcm, n, f, 1));
    }
    let m = compute_quality_metrics(
        &r0[..expected_len],
        &r1[..expected_len],
        &out0,
        &out1,
        48000,
        24,
        n,
    );
    assert!(
        m.global_snr_db >= 25.0 && m.bark_seg_snr_db >= 20.0,
        "midstream switch quality unexpectedly low: G={:.2} SEG={:.2}",
        m.global_snr_db,
        m.bark_seg_snr_db
    );
}

#[test]
fn midstream_192k_256k_and_128k_segment_table_switch() {
    let frames = 15usize;
    let n = 240usize;
    let params = StreamParams {
        sr: 48000,
        bps: 24,
        interval: 50,
        raw_mode: false,
        lossless_enable: false,
    };
    let pcm = signal_broadband_music_synth(frames, n, 48000, 24);
    let mut ctx = EncContext::new(2, 48000, 50, 0).expect("EncContext::new");
    lhdc_enc_init(2, 24, 48000, 50, 192_000, &mut ctx).expect("lhdc_enc_init");
    let mut dec = LossyStreamDecoder::new(params, RefineMode::Standard);
    let mut pkt = [0u8; 4096];
    let mut out0 = Vec::new();
    let mut out1 = Vec::new();

    // Exercises 481 (192k) -> 480 (256k) -> 481 (192k) -> 482 (128k, 24 segs) -> 481 (192k).
    let schedule_kbps = [
        192, 192, 192, 256, 256, 256, 192, 192, 192, 128, 128, 128, 192, 192, 192,
    ];
    for (f, &kbps) in schedule_kbps.iter().enumerate() {
        if f > 0 && kbps != schedule_kbps[f - 1] {
            lhdc_enc_set_bitrate(kbps * 1000, &mut ctx).expect("lhdc_enc_set_bitrate");
        }
        let target_ch = expected_lossy_ch_bytes(48000, kbps * 1000);
        let mut planar = frame_planar(&pcm, n, f);
        let mut out_sz = 0i32;
        lhdc_enc_encode(&mut planar, &mut pkt, &mut out_sz, &mut ctx);
        let pkt_slice = &pkt[..out_sz as usize];
        let (hdr, ch_len, _) = parse_header(pkt_slice, &params).unwrap();
        assert_eq!(ch_len, target_ch, "ch_len mismatch at frame {f}");
        assert_eq!(pkt_slice.len(), hdr + 2 * ch_len);
        let [f0, f1] = dec
            .decode_frame(pkt_slice)
            .unwrap_or_else(|e| panic!("segment-switch decode failed at frame {f} ({kbps}k): {e}"));
        out0.extend_from_slice(&f0);
        out1.extend_from_slice(&f1);
    }

    let expected_len = frames * n - params.m();
    let mut r0 = Vec::with_capacity(frames * n);
    let mut r1 = Vec::with_capacity(frames * n);
    for f in 0..frames {
        r0.extend_from_slice(&frame_ch(&pcm, n, f, 0));
        r1.extend_from_slice(&frame_ch(&pcm, n, f, 1));
    }
    let m = compute_quality_metrics(
        &r0[..expected_len],
        &r1[..expected_len],
        &out0,
        &out1,
        48000,
        24,
        n,
    );
    assert!(
        m.global_snr_db >= 20.0 && m.bark_seg_snr_db >= 18.0,
        "192k<->256k<->128k switch quality too low: G={:.2} SEG={:.2}",
        m.global_snr_db,
        m.bark_seg_snr_db
    );
}

#[test]
fn reset_clears_temporal_masking_and_produces_deterministic_frame0() {
    let n = 240usize;
    let quiet = signal_quiet_24bit_detail(1, n, 48000, 24);
    let loud = signal_broadband_music_synth(6, n, 48000, 24);
    let mut pkt = [0u8; 4096];

    let mut ctx = EncContext::new(2, 48000, 50, 0).expect("EncContext::new");
    lhdc_enc_init(2, 24, 48000, 50, 400_000, &mut ctx).expect("lhdc_enc_init clean");
    let mut q_planar = frame_planar(&quiet, n, 0);
    let mut sz_clean = 0i32;
    lhdc_enc_encode(&mut q_planar, &mut pkt, &mut sz_clean, &mut ctx);
    let pkt_clean = pkt[..sz_clean as usize].to_vec();

    // Feed loud multi-frame audio to populate prev_band_energy / has_prev_frame / MDCT overlap.
    for f in 0..6 {
        let mut l_planar = frame_planar(&loud, n, f);
        let mut sz_loud = 0i32;
        lhdc_enc_encode(&mut l_planar, &mut pkt, &mut sz_loud, &mut ctx);
    }

    // Re-encode the quiet frame WITHOUT reset: temporal masking and OLA history must alter output.
    let mut q_planar_unreset = frame_planar(&quiet, n, 0);
    let mut sz_unreset = 0i32;
    lhdc_enc_encode(&mut q_planar_unreset, &mut pkt, &mut sz_unreset, &mut ctx);
    assert_ne!(
        &pkt[..sz_unreset as usize],
        pkt_clean.as_slice(),
        "expected unreset context history to affect subsequent frame"
    );

    // Reset via lhdc_enc_init (calls fdata_all_buffer_struct::reset) and verify bit-exact match.
    lhdc_enc_init(2, 24, 48000, 50, 400_000, &mut ctx).expect("lhdc_enc_init reset");
    let mut q_planar_reset = frame_planar(&quiet, n, 0);
    let mut sz_reset = 0i32;
    lhdc_enc_encode(&mut q_planar_reset, &mut pkt, &mut sz_reset, &mut ctx);
    assert_eq!(
        &pkt[..sz_reset as usize],
        pkt_clean.as_slice(),
        "reset must clear temporal masking and MDCT state for bit-exact frame-0 output"
    );
}

#[test]
fn perceptual_stream_refinement_polarity_strictly_improves_snr() {
    let frames = 8usize;
    let n = 240usize;
    let sr = 48000u32;
    let bps = 16u32;
    let kbps = 600i32;
    let params = StreamParams {
        sr,
        bps,
        interval: 50,
        raw_mode: false,
        lossless_enable: false,
    };

    let sine = signal_sine_1k(frames, n, sr, bps);
    let mut dc = vec![0i32; frames * n * 2];
    for f in 0..frames {
        for i in 0..n {
            let idx = f * (2 * n) + i * 2;
            dc[idx] = 2000;
            dc[idx + 1] = -2000;
        }
    }

    for (label, pcm) in [("sine_1k", &sine), ("dc_2000", &dc)] {
        let encoded = encode_lossy_rust(sr, bps, kbps * 1000, pcm, frames, n);
        let refs: Vec<&[u8]> = encoded.iter().map(|v| v.as_slice()).collect();

        // Confirm refinement bits are actually present in steady-state frames.
        let mut total_refine = 0usize;
        for fr in &refs[1..] {
            let (h, cl, _) = parse_header(fr, &params).unwrap();
            let raw0 = unscramble(&fr[h..h + cl]);
            let ch = decode_lossy_channel(&raw0, &params, RefineMode::Standard).unwrap();
            total_refine += ch.refine_bits;
        }
        assert!(
            total_refine > 0,
            "{label}: expected non-zero refinement bits"
        );

        let mut snr_by_mode = [0.0f64; 3];
        for (idx, mode) in [RefineMode::Standard, RefineMode::Ignore, RefineMode::Invert]
            .into_iter()
            .enumerate()
        {
            let mut dec = LossyStreamDecoder::new(params, mode);
            let [d0, _d1] = dec.decode_frames(&refs).unwrap();
            let mut r0 = Vec::with_capacity(frames * n);
            for f in 0..frames {
                r0.extend_from_slice(&frame_ch(pcm, n, f, 0));
            }
            snr_by_mode[idx] = global_snr_db(&r0[..d0.len()], &d0);
        }

        let min_step = 0.05;
        assert!(
            snr_by_mode[0] > snr_by_mode[1] + min_step
                && snr_by_mode[1] > snr_by_mode[2] + min_step
                && snr_by_mode[0] - snr_by_mode[2] >= 0.35,
            "{label} refinement polarity invalid: std={:.2} ign={:.2} inv={:.2}",
            snr_by_mode[0],
            snr_by_mode[1],
            snr_by_mode[2]
        );
    }
}

#[test]
fn lossy_decoder_rejects_malformed_pass2_and_nonzero_tail_padding() {
    let frames = 2usize;
    let n = 240usize;
    let params = StreamParams {
        sr: 48000,
        bps: 16,
        interval: 50,
        raw_mode: false,
        lossless_enable: false,
    };

    // 1. Corrupt last payload bit (trailing zero-padding region) of an otherwise valid frame.
    let silence = vec![0i32; frames * n * 2];
    let encoded = encode_lossy_rust(48000, 16, 400_000, &silence, frames, n);
    let (h, cl, _) = parse_header(&encoded[1], &params).unwrap();
    let mut raw_bad_tail = unscramble(&encoded[1][h..h + cl]);
    assert_eq!(raw_bad_tail[cl - 1] & 1, 0);
    raw_bad_tail[cl - 1] ^= 0x01;
    let err_tail = decode_lossy_channel(&raw_bad_tail, &params, RefineMode::Standard)
        .expect_err("non-zero trailing padding must fail");
    assert!(
        err_tail.contains("non-zero trailing padding"),
        "unexpected trailing padding error: {err_tail}"
    );

    // 2. Construct malformed 50-byte channel (45-bit header: valid=4, sf=1) with a valid
    //    range-coded pass1=[2,0,0,0] and pass2 containing 17 escape chunks (2,0,0) -> >16 limit.
    let arith_bytes = {
        fn calc_cdf(input: &[u32; 3], buf3: &mut [u32; 3], cdf: &mut [u32; 4]) {
            let mut sum = 0u32;
            cdf[0] = 0;
            for i in 0..3 {
                sum += input[i];
                cdf[i + 1] = sum;
                buf3[i] = input[i] + (input[i] >> 5);
            }
            let w = 0x8000_0000u32 / sum;
            for i in 0..3 {
                cdf[i + 1] = (cdf[i + 1] * w) >> 16;
            }
        }
        let mut big = 0u32;
        let mut valid_bits = u32::MAX;
        let mut out = Vec::<u8>::new();
        let mut encode_seq = |init: [u32; 3], max_shifts: usize, syms: &[u8]| {
            let mut input = init;
            let mut buf3 = [0u32; 3];
            let mut cdf = [0u32; 4];
            calc_cdf(&input, &mut buf3, &mut cdf);
            let mut ring = [0u8; 128];
            let mut idx = 0usize;
            let mut done = 0usize;
            for &s in syms {
                let len = valid_bits >> 15;
                let lower = len.wrapping_mul(cdf[s as usize]);
                let (acc, ovf) = big.overflowing_add(lower);
                if ovf {
                    let mut c = out.len() - 1;
                    while out[c] == u8::MAX {
                        out[c] = 0;
                        c -= 1;
                    }
                    out[c] += 1;
                }
                big = acc;
                valid_bits = len.wrapping_mul(cdf[s as usize + 1]).wrapping_sub(lower);
                while valid_bits < 0x0100_0000 {
                    out.push((big >> 24) as u8);
                    valid_bits <<= 8;
                    big <<= 8;
                }
                if done < max_shifts {
                    ring[done] = s;
                    done += 1;
                    input[s as usize] += 1;
                    if buf3[s as usize] <= input[s as usize] {
                        calc_cdf(&input, &mut buf3, &mut cdf);
                    }
                } else {
                    let old = ring[idx] as usize;
                    if input[old] > 1 {
                        input[old] -= 1;
                    }
                    input[s as usize] += 1;
                    if input[s as usize] >= buf3[s as usize] {
                        calc_cdf(&input, &mut buf3, &mut cdf);
                    }
                    ring[idx] = s;
                    idx = (idx + 1) % max_shifts;
                }
            }
        };
        encode_seq([54, 12, 1], 57, &[2, 0, 0, 0]);
        let mut pass2 = Vec::with_capacity(17 * 3 + 1);
        for _ in 0..17 {
            pass2.extend_from_slice(&[2, 0, 0]);
        }
        pass2.push(0);
        encode_seq([90, 16, 1], 63, &pass2);
        let flush_add = if valid_bits <= 0x0200_0000 {
            valid_bits = 0x0100_0000 >> 9;
            0x0100_0000 >> 1
        } else {
            valid_bits = 0x0100_0000 >> 1;
            0x0100_0000
        };
        let (acc, ovf) = big.overflowing_add(flush_add);
        if ovf {
            let mut c = out.len() - 1;
            while out[c] == u8::MAX {
                out[c] = 0;
                c -= 1;
            }
            out[c] += 1;
        }
        big = acc;
        while valid_bits < 0x0100_0000 {
            out.push((big >> 24) as u8);
            valid_bits <<= 8;
            big <<= 8;
        }
        out
    };
    let mut ch_escape = vec![0u8; 50];
    // Bits [0..45]: flag=0, off=0 (9b), fidx_wire=15 (4b), jump=0 (23b), valid_wire=1 (7b), sf=1 (1b)
    ch_escape[0] = 0b0000_0000;
    ch_escape[1] = 0b0011_1100;
    ch_escape[5] = 0b0001_1000;
    for (bi, &byte) in arith_bytes.iter().enumerate() {
        for bit in 0..8 {
            let pos = 45 + bi * 8 + bit;
            if ((byte >> (7 - bit)) & 1) != 0 {
                ch_escape[pos >> 3] |= 1 << (7 - (pos & 7));
            }
        }
    }
    let err_escape = decode_lossy_channel(&ch_escape, &params, RefineMode::Standard)
        .expect_err("excessive pass2 escape chunks must fail");
    assert!(
        err_escape.contains("exceeds 16 escape chunks"),
        "unexpected escape-chunk error: {err_escape}"
    );
}

#[test]
fn post_masking_follows_frequency_bands_across_bitrate_changes() {
    let mut ctx = EncContext::new(2, 48000, 50, 0).unwrap();
    lhdc_enc_init(2, 24, 48000, 50, 192_000, &mut ctx).unwrap();
    for rate in [192_000, 256_000, 128_000, 192_000] {
        let old = ctx.ebuffer.segment_setting;
        for ch in &mut ctx.ebuffer.fdata_ch_buffer {
            ch.has_prev_frame = true;
            ch.prev_band_energy.fill(42.0);
        }
        lhdc_enc_set_bitrate(rate, &mut ctx).unwrap();
        let new = &ctx.ebuffer.segment_setting;
        for ch in &ctx.ebuffer.fdata_ch_buffer {
            for i in 0..new.segment_num {
                let same = i < old.segment_num
                    && old.segment_offset[i..=i + 1] == new.segment_offset[i..=i + 1];
                assert_eq!(
                    ch.prev_band_energy[i],
                    if same { 42.0 } else { -120.0 },
                    "rate={rate} band={i}"
                );
            }
        }
    }
}

#[test]
fn attack_noise_before_onset() {
    let n = 240;
    let frames = 100;
    let mut pcm = vec![0; frames * n * 2];
    let mut attacks = Vec::new();
    for k in 0..24 {
        let start = (4 * k + 2) * n + (k * 73) % n;
        attacks.push(start);
        for i in 0..170 {
            let t = i as f64;
            let env = 24000.0 * (-t / 32.0).exp();
            let x = if k % 2 == 0 {
                (t * 0.57 + 1.1).sin()
            } else {
                (t * t * 0.73 + 0.9).sin()
            };
            pcm[2 * (start + i)..2 * (start + i) + 2].fill((env * x) as i32);
        }
    }
    // Squared PCM errors measured before attack protection (343f926).
    for (kbps, baseline_pre, baseline_total) in [
        (160, 8.256e9, 2.525e10),
        (256, 3.167e9, 7.403e9),
        (320, 1.185e9, 2.677e9),
        (400, 3.377e8, 7.509e8),
        (500, 8.415e7, 1.877e8),
    ] {
        let packets = encode_lossy_rust(48000, 16, kbps * 1000, &pcm, frames, n);
        let params = StreamParams {
            sr: 48000,
            bps: 16,
            interval: 50,
            raw_mode: false,
            lossless_enable: false,
        };
        let mut dec = LossyStreamDecoder::new(params, RefineMode::Standard);
        let mut decoded = Vec::new();
        for p in packets {
            decoded.extend(dec.decode_frame_f64(&p).unwrap()[0].iter().copied());
        }
        let mut pre = 0.0;
        let mut err = 0.0;
        for &start in &attacks {
            for i in start - 192..start + 192 {
                let e = (decoded[i] - f64::from(pcm[2 * i])).powi(2);
                if i < start {
                    pre += e;
                }
                err += e;
            }
        }
        println!("attack {kbps} pre={pre:.1} total={err:.1}");
        if kbps == 500 {
            assert!(pre < 6.56e7 && err < 1.56e8, "pre={pre} total={err}");
        }
        let (pre_limit, total_limit) = if kbps == 160 {
            (1.01, 1.01)
        } else {
            (0.90, 0.95)
        };
        assert!(
            pre < baseline_pre * pre_limit,
            "{kbps} kbps pre-echo error {pre}"
        );
        assert!(
            err < baseline_total * total_limit,
            "{kbps} kbps total error {err}"
        );
    }
}

fn shared_bass_fixture(side_gain: f64) -> (Vec<i32>, StreamParams, usize, usize) {
    let frames = 80;
    let n = 240;
    let mut pcm = Vec::new();
    for i in 0..frames * n {
        let phase = std::f64::consts::TAU * i as f64 / 48000.0;
        let mid = 3e6 * (phase * 113.0).sin() + 1e6 * (phase * 317.0).sin();
        let side = side_gain * (4e5 * (phase * 733.0).sin() + 2e5 * (phase * 2347.0).sin());
        pcm.extend([(mid + side) as i32, (mid - side) as i32]);
    }
    let params = StreamParams {
        sr: 48000,
        bps: 24,
        interval: 50,
        raw_mode: false,
        lossless_enable: false,
    };
    (pcm, params, frames, n)
}

#[test]
fn stereo_side_survives_frame_by_frame_rate_changes() {
    let (pcm, params, frames, n) = shared_bass_fixture(1.0);
    let rates = [256_000, 259_200, 400_000, 656_000, 899_200, 320_000];
    let mut ctx = EncContext::new(2, 48000, 50, 0).unwrap();
    lhdc_enc_init(2, 24, 48000, 50, rates[0], &mut ctx).unwrap();
    let mut packets = Vec::new();
    let mut packet = [0; 4096];
    for (frame, rate) in rates.into_iter().cycle().take(frames).enumerate() {
        lhdc_enc_set_bitrate(rate, &mut ctx).unwrap();
        let mut size = 0;
        lhdc_enc_encode(
            &mut frame_planar(&pcm, n, frame),
            &mut packet,
            &mut size,
            &mut ctx,
        );
        assert_eq!(size as usize, 2 + 2 * expected_lossy_ch_bytes(48000, rate));
        packets.push(packet[..size as usize].to_vec());
    }
    let refs: Vec<_> = packets.iter().map(Vec::as_slice).collect();
    let [left, right] = LossyStreamDecoder::new(params, RefineMode::Standard)
        .decode_frames(&refs)
        .unwrap();
    assert_eq!(left.len(), frames * n - 96);
    assert_eq!(right.len(), left.len());
    for (frame, (l, r)) in left.chunks(n).zip(right.chunks(n)).enumerate() {
        let reference: Vec<_> = pcm[frame * 2 * n..][..2 * l.len()]
            .chunks_exact(2)
            .map(|pair| pair[0] - pair[1])
            .collect();
        let side: Vec<_> = l.iter().zip(r).map(|(a, b)| a - b).collect();
        let snr = global_snr_db(&reference, &side);
        let floor = if frame == 0 { 40.0 } else { 68.0 };
        assert!(
            snr >= floor,
            "frame {frame} side SNR {snr} dB below {floor} dB"
        );
    }
}

#[test]
fn stereo_side_survives_shared_bass() {
    check_side_snr(1.0, [63.0, 67.0, 70.0, 77.0]);
}

#[test]
fn quiet_stereo_side_survives_shared_bass() {
    check_side_snr(0.25, [56.0, 59.0, 65.0, 67.0]);
}

fn check_side_snr(side_gain: f64, floors: [f64; 4]) {
    let (pcm, params, frames, n) = shared_bass_fixture(side_gain);
    for (bitrate, floor) in [256_000, 320_000, 400_000, 500_000].into_iter().zip(floors) {
        let encoded = encode_lossy_rust(48000, 24, bitrate, &pcm, frames, n);
        let refs: Vec<_> = encoded.iter().map(Vec::as_slice).collect();
        let [left, right] = LossyStreamDecoder::new(params, RefineMode::Standard)
            .decode_frames(&refs)
            .unwrap();
        let reference: Vec<_> = pcm
            .chunks_exact(2)
            .take(left.len())
            .map(|pair| pair[0] - pair[1])
            .collect();
        let side: Vec<_> = left.iter().zip(right).map(|(l, r)| l - r).collect();
        let snr = global_snr_db(&reference, &side);
        assert!(
            snr >= floor,
            "{bitrate} bps side SNR {snr} dB below {floor} dB"
        );
    }
}

#[test]
fn weak_treble_survives_a_dense_low_band() {
    let frames = 120;
    let n = 240;
    let mut pcm = Vec::with_capacity(frames * n * 2);
    let mut treble = Vec::with_capacity(frames * n);
    for i in 0..frames * n {
        let phase = 2.0 * PI * i as f64 / 48_000.0;
        let mut mid = 0.0;
        for partial in 0..60 {
            let frequency = 80.0 * 90f64.powf(partial as f64 / 59.0);
            mid += (phase * frequency + (partial * partial) as f64).sin()
                * 0.08
                * (80.0 / frequency).powf(0.45);
        }
        let side = 0.05 * (phase * 300.0).sin() + 0.025 * (phase * 2230.0).sin();
        let tone = 0.00038 * (phase * 18_200.0).sin();
        treble.push(tone);
        for sample in [mid + side + tone, mid - side + tone] {
            pcm.push((sample * 8_388_607.0).round() as i32);
        }
    }
    let params = StreamParams {
        sr: 48000,
        bps: 24,
        interval: 50,
        raw_mode: false,
        lossless_enable: false,
    };
    for bitrate in [256_000, 320_000] {
        let encoded = encode_lossy_rust(48000, 24, bitrate, &pcm, frames, n);
        let refs: Vec<_> = encoded.iter().map(Vec::as_slice).collect();
        let [left, right] = LossyStreamDecoder::new(params, RefineMode::Standard)
            .decode_frames(&refs)
            .unwrap();
        // Project onto the input tone so additional treble noise cannot hide a dropout.
        let mut original = 0.0;
        let mut decoded = 0.0;
        for i in n..(frames - 1) * n {
            original += treble[i] * f64::from(pcm[2 * i] + pcm[2 * i + 1]);
            decoded += treble[i] * f64::from(left[i] + right[i]);
        }
        let gain = decoded / original;
        assert!(
            (0.8..1.2).contains(&gain),
            "{bitrate} bps treble gain {gain}"
        );
    }
}

#[test]
fn rejected_rate_preserves_the_next_packet() {
    let mut ctx = EncContext::new(2, 48000, 50, 0).unwrap();
    lhdc_enc_init(2, 24, 48000, 50, 400_000, &mut ctx).unwrap();
    let (pcm, _, frames, n) = shared_bass_fixture(1.0);
    let control = encode_lossy_rust(48000, 24, 400_000, &pcm, frames, n);
    let mut packet = [0; 4096];
    for (frame, expected) in control.iter().take(3).enumerate() {
        if frame > 0 {
            let invalid = [0, 47_999][frame - 1];
            assert!(lhdc_enc_set_bitrate(invalid, &mut ctx).is_err());
        }
        let mut size = 0;
        lhdc_enc_encode(
            &mut frame_planar(&pcm, n, frame),
            &mut packet,
            &mut size,
            &mut ctx,
        );
        assert_eq!(size as usize, expected.len());
        assert_eq!(&packet[..size as usize], expected);
    }
}

#[test]
fn rate_change_requires_an_initialized_stream() {
    let mut ctx = EncContext::new(2, 48000, 50, 0).unwrap();
    assert!(lhdc_enc_set_bitrate(400_000, &mut ctx).is_err());
}

#[test]
fn lossy_header_rejects_channel_lengths_above_ten_bits() {
    let mut ctx = EncContext::new(2, 48000, 50, 0).unwrap();
    let overflow = 1024 * 3200;
    ctx.lossless_enable = true;
    assert!(lhdc_enc_init(2, 24, 48000, 50, overflow, &mut ctx).is_err());
    lhdc_enc_init(2, 24, 48000, 50, overflow - 1, &mut ctx).unwrap();
    assert!(lhdc_enc_set_bitrate(overflow, &mut ctx).is_err());
    assert_eq!(ctx.hdr_s.enc_frm_len_provided, 1023);
}

#[test]
fn extended_header_keeps_the_high_length_bit_on_lossy_fallback() {
    let mut ctx = EncContext::new(2, 96000, 50, 0).unwrap();
    assert!(lhdc_enc_init(2, 24, 96000, 50, 1024 * 3200, &mut ctx).is_err());
    ctx.lossless_enable = true;
    lhdc_enc_init(2, 24, 96000, 50, 400_000, &mut ctx).unwrap();
    lhdc_enc_set_bitrate(1024 * 3200, &mut ctx).unwrap();
    assert!(lhdc_enc_set_bitrate(6_400_001, &mut ctx).is_err());
    let mut packet = [0; 4096];
    let mut size = 0;
    lhdc_enc_encode(&mut [0; 960], &mut packet, &mut size, &mut ctx);
    let params = StreamParams {
        sr: 96000,
        bps: 24,
        interval: 50,
        raw_mode: false,
        lossless_enable: true,
    };
    assert_eq!(size, 2050);
    assert_eq!(
        parse_header(&packet[..size as usize], &params).unwrap().1,
        1024
    );
}

#[test]
fn invalid_rate_reinitialization_keeps_stream_geometry() {
    let mut ctx = EncContext::new(2, 48000, 50, 0).unwrap();
    lhdc_enc_init(2, 24, 48000, 50, 400_000, &mut ctx).unwrap();
    for (channels, interval, rate) in [(0, 50, 400_000), (2, 25, 400_000), (2, 50, 44_100 - 1)] {
        assert!(lhdc_enc_init(channels, 16, 44100, interval, rate, &mut ctx).is_err());
        assert_eq!(ctx.ebuffer.khz, 48000);
        assert_eq!(ctx.ebuffer.resolution, 24);
    }
    lhdc_enc_set_bitrate(48_000, &mut ctx).unwrap();
    assert_eq!(ctx.hdr_s.enc_frm_len_provided, 15);
}

#[test]
#[ignore = "set LHDC_TEST_PCM to a stereo s24le file"]
fn measure_lossy_music() {
    let sr = match std::env::var("LHDC_TEST_RATE").as_deref() {
        Ok("44100") => 44100,
        Ok("48000") | Err(std::env::VarError::NotPresent) => 48000,
        _ => panic!("LHDC_TEST_RATE must be 44100 or 48000"),
    };
    let bits = match std::env::var("LHDC_TEST_BITS").as_deref() {
        Ok("16") => 16,
        Ok("24") | Err(std::env::VarError::NotPresent) => 24,
        _ => panic!("LHDC_TEST_BITS must be 16 or 24"),
    };
    let raw = std::fs::read(std::env::var_os("LHDC_TEST_PCM").unwrap()).unwrap();
    let export = std::env::var_os("LHDC_QUALITY_DIR").map(std::path::PathBuf::from);
    assert_eq!(raw.len() % 6, 0, "incomplete stereo sample");
    let pcm: Vec<_> = raw
        .chunks_exact(3)
        .map(|s| i32::from_le_bytes([0, s[0], s[1], s[2]]) >> (32 - bits))
        .collect();
    let n = 240;
    let frames = pcm.len() / (2 * n);
    assert!(frames >= 3);
    let params = StreamParams {
        sr,
        bps: bits,
        interval: 50,
        raw_mode: false,
        lossless_enable: false,
    };
    let samples = frames * n - 96;
    let reference = &pcm[..2 * samples];
    let left: Vec<_> = reference.iter().step_by(2).copied().collect();
    let right: Vec<_> = reference.iter().skip(1).step_by(2).copied().collect();
    let side: Vec<_> = left.iter().zip(&right).map(|(l, r)| l - r).collect();
    let rates: Vec<i32> = match std::env::var("LHDC_TEST_KBPS") {
        Ok(value) => value
            .split(',')
            .map(|rate| {
                rate.parse::<i32>()
                    .expect("LHDC_TEST_KBPS must contain integers")
            })
            .collect(),
        Err(std::env::VarError::NotPresent) => {
            vec![160, 256, 320, 400, 500, 600, 700, 800, 900, 1000]
        }
        Err(error) => panic!("invalid LHDC_TEST_KBPS: {error}"),
    };
    assert!(rates.iter().all(|rate| (64..=1400).contains(rate)));
    println!("kbps,encoded_bps,snr_db,bark_snr_db,nmr_db,side_snr_db");
    for kbps in rates {
        let packets = encode_lossy_rust(sr, bits, kbps * 1000, &pcm, frames, n);
        let bytes: usize = packets.iter().map(Vec::len).sum();
        let refs: Vec<_> = packets.iter().map(Vec::as_slice).collect();
        let [l, r] = LossyStreamDecoder::new(params, RefineMode::Standard)
            .decode_frames(&refs)
            .unwrap();
        assert_eq!((l.len(), r.len()), (samples, samples));
        let m = compute_quality_metrics(&left, &right, &l, &r, sr, bits, n);
        let decoded_side: Vec<_> = l.iter().zip(&r).map(|(l, r)| l - r).collect();
        let side_snr = global_snr_db(&side, &decoded_side);
        if let Some(dir) = &export {
            use std::io::Write;
            let file = std::fs::File::create_new(dir.join(format!("{kbps}.s24le"))).unwrap();
            let mut out = std::io::BufWriter::new(file);
            for (&left, &right) in l.iter().zip(&r) {
                for sample in [left, right] {
                    // Preserve the scoring tool's S24 container at either codec depth.
                    let limit = 1 << (bits - 1);
                    let packed = sample.clamp(-limit, limit - 1) << (24 - bits);
                    out.write_all(&packed.to_le_bytes()[..3]).unwrap();
                }
            }
            out.flush().unwrap();
        }
        println!(
            "{kbps},{},{:.4},{:.4},{:.4},{side_snr:.4}",
            bytes as u64 * 8 * u64::from(sr) / (frames * n) as u64,
            m.global_snr_db,
            m.bark_seg_snr_db,
            m.nmr_db
        );
    }
}

fn pre_echo_energy(pcm: &[i32], starts: &[usize], rate: i32) -> f64 {
    let n = 240;
    let frames = pcm.len() / (2 * n);
    let params = StreamParams {
        sr: 48000,
        bps: 24,
        interval: 50,
        raw_mode: false,
        lossless_enable: false,
    };
    let packets = encode_lossy_rust(48000, 24, rate, pcm, frames, n);
    let refs: Vec<_> = packets.iter().map(Vec::as_slice).collect();
    let channels = LossyStreamDecoder::new(params, RefineMode::Standard)
        .decode_frames(&refs)
        .unwrap();
    let mut pre = 0.0;
    for (ch, channel) in channels.iter().enumerate() {
        for &start in starts {
            pre += channel[start - 192..start]
                .iter()
                .zip(pcm[2 * (start - 192) + ch..].iter().step_by(2))
                .map(|(&x, &reference)| (f64::from(x) - f64::from(reference)).powi(2))
                .sum::<f64>();
        }
    }
    pre
}

#[test]
fn pre_echo_at_every_onset_position_24bit() {
    let n = 240;
    let frames = 4 * n + 2;
    let mut pcm = vec![0; frames * n * 2];
    let starts: Vec<_> = (0..n).map(|k| (4 * k + 2) * n + k).collect();
    for (k, &start) in starts.iter().enumerate() {
        let frequency = 0.14 + 0.97 * k as f64 / n as f64;
        for i in 0..180 {
            let t = i as f64;
            let burst = (t * frequency + 0.4).sin() * (-t / 42.0).exp() * 8388607.0;
            let pos = 2 * (start + i);
            pcm[pos] = (0.8 * burst).round() as i32;
            pcm[pos + 1] = (0.6 * burst).round() as i32;
        }
    }
    for (rate, limit) in [
        (400_000, 1.74e13),
        (500_000, 3.99e12),
        (503_000, 3.95e12),
        (800_000, 3.99e10),
    ] {
        let pre = pre_echo_energy(&pcm, &starts, rate);
        println!("{rate} bps pre-echo energy {pre}");
        assert!(pre < limit);
    }
}

#[test]
fn short_lead_in_limits_pre_echo_at_400_kbps() {
    let n = 240;
    let frames = 4 * 66 + 2;
    let mut pcm = vec![0; frames * n * 2];
    let mut starts = Vec::new();
    for k in 0..66 {
        let start = (4 * k + 2) * n + 4 + k % 11;
        starts.push(start);
        let frequency = 0.06 + 2.42 * ((73 * k) % n) as f64 / n as f64;
        for i in 0..180 {
            let t = i as f64;
            let burst = (t * frequency + k as f64 * 1.74).sin() * (-t / 42.0).exp() * 8388607.0;
            let pos = 2 * (start + i);
            pcm[pos] = (0.8 * burst).round() as i32;
            pcm[pos + 1] = (0.6 * burst).round() as i32;
        }
    }
    let pre = pre_echo_energy(&pcm, &starts, 400_000);
    assert!(pre < 1.4e13, "pre-echo energy {pre}");
}

#[test]
fn attacks_over_bass_limit_error_before_onset() {
    let n = 240;
    let mut pcm = Vec::new();
    for i in 0..(4 * 72 + 2) * n {
        let phase = i as f64 * 0.013;
        pcm.push((phase.sin() * 720_000.0) as i32);
        pcm.push(((phase + 0.2).sin() * 680_000.0) as i32);
    }
    let mut starts = Vec::new();
    for k in 0..72 {
        let start = (4 * k + 2) * n + (73 * k) % n;
        starts.push(start);
        let frequency = 0.14 + 0.027 * k as f64;
        for i in 0..180 {
            let t = i as f64;
            let burst = (t * frequency + k as f64 * 1.71).sin() * (-t / 46.0).exp();
            pcm[2 * (start + i)] += (burst * 5_300_000.0) as i32;
            pcm[2 * (start + i) + 1] += (burst * 4_200_000.0) as i32;
        }
    }
    for (rate, limit) in [(256_000, 2.0e14), (400_000, 2.4e13), (500_000, 5.5e12)] {
        let pre = pre_echo_energy(&pcm, &starts, rate);
        assert!(pre < limit, "{rate} bps pre-echo energy {pre}");
    }
}
