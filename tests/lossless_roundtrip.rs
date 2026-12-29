mod common;

use common::ref_decoder::{
    decode_frame, decode_packet, expected_prefix, ChannelKind, DecodedFrame, StreamParams,
};
use common::signals::{dc, frame_ch, impulse, silence, sine_mono, sine_stereo, white_noise};
use common::vectors::pack_pcm;
use lhdcv5::lhdc_api::{
    Context, LHDC_ENC_INTERVAL_20MS, LHDC_FRAME_5MS, LHDC_QUALITY_AUTO, LHDC_QUALITY_HIGH,
    LHDC_QUALITY_HIGH5, LHDC_VERSION_1,
};
use lhdcv5::lhdc_enc::lhdc_enc_header::{
    enc_modify_enc_frm_len_header_v2, enc_process_header, enc_process_header_v2, Header,
    VERSION_INDEX,
};
use lhdcv5::lhdc_enc::lossless::{
    CompressionEffort, LosslessConfig, LosslessEncoder, LosslessError,
};

fn build_header(ch_len: usize, use_v2: bool) -> [u8; 2] {
    let mut hdr = Header::default();
    hdr.set_info(VERSION_INDEX, 1);
    hdr.enc_frm_len_provided = ch_len as i32;
    let mut out = [0u8; 2];
    let mut usable = 0i32;
    if use_v2 {
        enc_process_header_v2(&mut hdr, 2, &mut usable, &mut out);
    } else {
        enc_process_header(&mut hdr, 2, &mut usable, &mut out);
    }
    out
}

fn encode_and_decode_frames(
    sr: u32,
    bps: u8,
    interval: u16,
    ch_budget: usize,
    effort: CompressionEffort,
    pcm: &[i32],
    frames: usize,
) -> Vec<(usize, usize)> {
    let cfg = LosslessConfig {
        sample_rate: sr,
        bits_per_sample: bps,
        interval,
        effort,
    };
    let mut enc = LosslessEncoder::new(cfg).expect("valid config");
    let n = enc.frame_samples();
    let use_v2 = sr == 96000;
    let params = StreamParams {
        sr,
        bps: u32::from(bps),
        interval: u32::from(interval),
        raw_mode: false,
        lossless_enable: true,
    };

    let mut stats = Vec::with_capacity(frames);
    for f in 0..frames {
        let ch0 = frame_ch(pcm, n, f, 0);
        let ch1 = frame_ch(pcm, n, f, 1);
        let mut buf0 = vec![0u8; ch_budget];
        let mut buf1 = vec![0u8; ch_budget];

        let used0 = enc
            .encode_channel(0, &ch0, &mut buf0)
            .unwrap_or_else(|e| panic!("sr={sr} bps={bps} f={f} ch0 failed: {e}"));
        let used1 = enc
            .encode_channel(1, &ch1, &mut buf1)
            .unwrap_or_else(|e| panic!("sr={sr} bps={bps} f={f} ch1 failed: {e}"));
        assert!(used0 <= ch_budget && used1 <= ch_budget);

        let hdr = build_header(ch_budget, use_v2);
        let mut frame = Vec::with_capacity(2 + 2 * ch_budget);
        frame.extend_from_slice(&hdr);
        frame.extend_from_slice(&buf0);
        frame.extend_from_slice(&buf1);

        let dec = decode_frame(&frame, &params)
            .unwrap_or_else(|e| panic!("sr={sr} bps={bps} f={f} decode failed: {e}"));
        assert!(dec.all_lossless());
        assert_eq!(dec.channels[0].pcm.as_deref().unwrap(), ch0.as_slice());
        assert_eq!(dec.channels[1].pcm.as_deref().unwrap(), ch1.as_slice());
        stats.push((used0, used1));
    }
    stats
}

#[test]
fn roundtrip_16bit_all_core_signals() {
    let frames = 8;
    let n = 240;
    let ch_budget = 437; // 1400 kbps stereo 5ms: 874 B payload + 2 B hdr = 876 B
    for effort in [CompressionEffort::Standard, CompressionEffort::High] {
        let signals: [(&str, Vec<i32>); 5] = [
            ("silence", silence(frames, n)),
            ("dc_1000", dc(frames, n, 1000, -1000)),
            ("sine_mono_1k", sine_mono(frames, n, 16, 1000.0, 0.5)),
            (
                "sine_stereo",
                sine_stereo(frames, n, 16, 1000.0, 2300.0, 0.5),
            ),
            ("impulse_32767", impulse(frames, n, 16, 17)),
        ];
        for (name, pcm) in signals {
            let stats = encode_and_decode_frames(48000, 16, 50, ch_budget, effort, &pcm, frames);
            assert_eq!(stats.len(), frames, "{name} ({effort:?})");
        }
    }
}

#[test]
fn roundtrip_24bit_all_core_signals_including_extremes() {
    let frames = 8;
    let n = 240;
    let ch_budget = 656; // 2100 kbps stereo 5ms: 1312 B payload + 2 B hdr = 1314 B
    for effort in [CompressionEffort::Standard, CompressionEffort::High] {
        let signals: [(&str, Vec<i32>); 6] = [
            ("silence", silence(frames, n)),
            ("dc_1000", dc(frames, n, 1000, -1000)),
            ("dc_scaled", dc(frames, n, 1000 << 8, -(1000 << 8))),
            ("sine_mono_1k", sine_mono(frames, n, 24, 1000.0, 0.5)),
            (
                "sine_stereo",
                sine_stereo(frames, n, 24, 1000.0, 2300.0, 0.5),
            ),
            ("impulse_8388607", impulse(frames, n, 24, 19)),
        ];
        for (name, pcm) in signals {
            let stats = encode_and_decode_frames(48000, 24, 50, ch_budget, effort, &pcm, frames);
            assert_eq!(stats.len(), frames, "{name} ({effort:?})");
        }

        // Verify exact 24-bit bounds (+8388607 / -8388608) in a dedicated impulse frame.
        let mut ext = silence(2, n);
        ext[0] = 8_388_607;
        ext[1] = -8_388_608;
        ext[n * 2] = -8_388_608;
        ext[n * 2 + 1] = 8_388_607;
        encode_and_decode_frames(48000, 24, 50, ch_budget, effort, &ext, 2);
    }
}

#[test]
fn roundtrip_44k1_96k_and_2p5ms_modes() {
    // 44.1 kHz uses nominal 48 kHz block size (240 samples @ 5 ms)
    let pcm_44k_16 = sine_stereo(4, 240, 16, 1000.0, 2300.0, 0.45);
    encode_and_decode_frames(44100, 16, 50, 437, CompressionEffort::High, &pcm_44k_16, 4);

    let pcm_44k_24 = sine_stereo(4, 240, 24, 1000.0, 2300.0, 0.45);
    encode_and_decode_frames(44100, 24, 50, 656, CompressionEffort::High, &pcm_44k_24, 4);

    // 96 kHz 24-bit (480 samples @ 5 ms, v2 13-bit header length > 1023)
    let pcm_96k_24 = sine_stereo(4, 480, 24, 1000.0, 3100.0, 0.45);
    encode_and_decode_frames(
        96000,
        24,
        50,
        1312,
        CompressionEffort::Standard,
        &pcm_96k_24,
        4,
    );
    encode_and_decode_frames(96000, 24, 50, 1312, CompressionEffort::High, &pcm_96k_24, 4);

    // 2.5 ms interval (interval=25, N=120, M=48)
    let pcm_2p5ms = sine_stereo(4, 120, 16, 1000.0, 2300.0, 0.45);
    encode_and_decode_frames(48000, 16, 25, 218, CompressionEffort::High, &pcm_2p5ms, 4);
}

#[test]
fn lossy_to_lossless_lpc_mode1_overlap_transition() {
    for (bps, ch_budget, amp) in [(16u8, 437usize, 0.4), (24u8, 656usize, 0.02)] {
        let cfg = LosslessConfig {
            sample_rate: 48000,
            bits_per_sample: bps,
            interval: 50,
            effort: CompressionEffort::Standard,
        };
        let mut enc = LosslessEncoder::new(cfg).unwrap();
        let n = enc.frame_samples();
        let m = enc.overlap_samples();
        assert_eq!(n, 240);
        assert_eq!(m, 96);

        let params = StreamParams {
            sr: 48000,
            bps: u32::from(bps),
            interval: 50,
            raw_mode: false,
            lossless_enable: true,
        };

        // Use a gentle low-amplitude signal for the lossy frame tail so the TDAC
        // prefix starts within the reduced lpc_mode=1 warmup bit widths.
        let lossy_pcm = sine_stereo(1, n, u32::from(bps), 500.0, 800.0, 0.005);
        let lossy0 = frame_ch(&lossy_pcm, n, 0, 0);
        let lossy1 = frame_ch(&lossy_pcm, n, 0, 1);

        enc.record_lossy_fallback(0, &lossy0).unwrap();
        enc.record_lossy_fallback(1, &lossy1).unwrap();
        assert!(!enc.is_channel_prev_lossless(0));
        assert!(!enc.is_channel_prev_lossless(1));

        // Frame 1: must emit lpc_mode=1 with exact TDAC crossfade prefix + exact PCM
        let next_pcm = sine_stereo(2, n, u32::from(bps), 1000.0, 2300.0, amp);
        let cur0 = frame_ch(&next_pcm, n, 0, 0);
        let cur1 = frame_ch(&next_pcm, n, 0, 1);

        let mut buf0 = vec![0u8; ch_budget];
        let mut buf1 = vec![0u8; ch_budget];
        enc.encode_channel(0, &cur0, &mut buf0).unwrap();
        enc.encode_channel(1, &cur1, &mut buf1).unwrap();
        assert!(enc.is_channel_prev_lossless(0));
        assert!(enc.is_channel_prev_lossless(1));

        let hdr = build_header(ch_budget, false);
        let mut frame1 = Vec::with_capacity(2 + 2 * ch_budget);
        frame1.extend_from_slice(&hdr);
        frame1.extend_from_slice(&buf0);
        frame1.extend_from_slice(&buf1);

        let dec1 = decode_frame(&frame1, &params).unwrap();
        for (ch, (src_prev, src_cur)) in [(lossy0, cur0), (lossy1, cur1)].iter().enumerate() {
            match dec1.channels[ch].kind {
                ChannelKind::Lossless { lpc_mode, .. } => {
                    assert_eq!(
                        lpc_mode, 1,
                        "bps={bps} ch={ch}: expected lpc_mode=1 after fallback"
                    );
                }
                ref other => panic!("expected lossless, got {other:?}"),
            }
            assert_eq!(
                dec1.channels[ch].pcm.as_deref().unwrap(),
                src_cur.as_slice()
            );
            let block = dec1.channels[ch].block.as_deref().unwrap();
            assert_eq!(block.len(), m + n);
            let exp_prefix = expected_prefix(&src_prev[n - m..]);
            assert_eq!(&block[..m], exp_prefix.as_slice());
        }

        // Frame 2: steady state resumes with lpc_mode=0
        let f2_ch0 = frame_ch(&next_pcm, n, 1, 0);
        let f2_ch1 = frame_ch(&next_pcm, n, 1, 1);
        enc.encode_channel(0, &f2_ch0, &mut buf0).unwrap();
        enc.encode_channel(1, &f2_ch1, &mut buf1).unwrap();
        let mut frame2 = Vec::with_capacity(2 + 2 * ch_budget);
        frame2.extend_from_slice(&hdr);
        frame2.extend_from_slice(&buf0);
        frame2.extend_from_slice(&buf1);

        let dec2 = decode_frame(&frame2, &params).unwrap();
        for (ch, expected) in [f2_ch0, f2_ch1].iter().enumerate() {
            match dec2.channels[ch].kind {
                ChannelKind::Lossless { lpc_mode, .. } => assert_eq!(lpc_mode, 0),
                ref other => panic!("expected lossless, got {other:?}"),
            }
            assert_eq!(
                dec2.channels[ch].pcm.as_deref().unwrap(),
                expected.as_slice()
            );
        }
    }
}

#[test]
fn lpc_mode1_warmup_overflow_triggers_fallback_error() {
    let cfg = LosslessConfig {
        sample_rate: 48000,
        bits_per_sample: 16,
        interval: 50,
        effort: CompressionEffort::Standard,
    };
    let mut enc = LosslessEncoder::new(cfg).unwrap();
    // Large samples near the end of the lossy history drive x_buf[2] (~ -86)
    // outside the 7-bit signed warmup range [-64, 63] for lpc_mode=1.
    let lossy_tail = vec![32767i32; 240];
    enc.record_lossy_fallback(0, &lossy_tail).unwrap();

    let cur = vec![0i32; 240];
    let mut out = vec![0u8; 437];
    let err = enc.encode_channel(0, &cur, &mut out).unwrap_err();
    assert_eq!(err, LosslessError::WarmupOverflow);
}

#[test]
fn white_noise_overflows_compressed_budget_and_recovers_via_lless_raw() {
    for (bps, comp_ch_len, raw_ch_len, mtu_cap) in [
        (16u8, 437usize, 480usize, 1000usize),
        (24u8, 656usize, 720usize, 2089usize),
    ] {
        let cfg = LosslessConfig {
            sample_rate: 48000,
            bits_per_sample: bps,
            interval: 50,
            effort: CompressionEffort::High,
        };
        let mut enc = LosslessEncoder::new(cfg).unwrap();
        assert_eq!(enc.raw_channel_bytes(), raw_ch_len);
        let n = enc.frame_samples();
        let pcm = white_noise(4, n, u32::from(bps), 0x4C48_4443_0000_0001);
        let params = StreamParams {
            sr: 48000,
            bps: u32::from(bps),
            interval: 50,
            raw_mode: true,
            lossless_enable: true,
        };

        for f in 0..4 {
            let ch0 = frame_ch(&pcm, n, f, 0);
            let ch1 = frame_ch(&pcm, n, f, 1);

            let mut comp_buf = vec![0u8; comp_ch_len];
            let err_m0 = enc
                .encode_channel_with_mode(0, &ch0, 0, &mut comp_buf)
                .unwrap_err();
            assert_eq!(
                err_m0,
                LosslessError::BudgetOverflow {
                    budget_bytes: comp_ch_len
                }
            );

            let err0 = enc.encode_channel(0, &ch0, &mut comp_buf).unwrap_err();
            assert!(
                matches!(
                    err0,
                    LosslessError::BudgetOverflow { .. } | LosslessError::WarmupOverflow
                ),
                "unexpected error on white noise frame {f}: {err0:?}"
            );

            let mut raw0 = vec![0u8; raw_ch_len];
            let mut raw1 = vec![0u8; raw_ch_len];
            let w0 = enc.encode_raw_channel(0, &ch0, &mut raw0).unwrap();
            let w1 = enc.encode_raw_channel(1, &ch1, &mut raw1).unwrap();
            assert_eq!(w0, raw_ch_len);
            assert_eq!(w1, raw_ch_len);

            let mut hdr = Header::default();
            hdr.set_info(VERSION_INDEX, 1);
            let mut hdr_bytes = [0u8; 2];
            enc_modify_enc_frm_len_header_v2(&mut hdr, raw_ch_len as i32, &mut hdr_bytes);

            let mut frame = Vec::with_capacity(2 + 2 * raw_ch_len);
            frame.extend_from_slice(&hdr_bytes);
            frame.extend_from_slice(&raw0);
            frame.extend_from_slice(&raw1);
            assert!(
                frame.len() <= mtu_cap,
                "raw frame {} exceeds mtu_cap {}",
                frame.len(),
                mtu_cap
            );

            let dec = decode_frame(&frame, &params).unwrap();
            assert!(dec.all_raw());
            assert_eq!(dec.channels[0].pcm.as_deref().unwrap(), ch0.as_slice());
            assert_eq!(dec.channels[1].pcm.as_deref().unwrap(), ch1.as_slice());
        }
    }
}

#[test]
fn context_full_pipeline_hybrid_fallback_raw_and_mtu_cap() {
    for (bps, mtu_comp, mtu_raw) in [(16u32, 1000u32, 1000u32), (24u32, 1392u32, 2089u32)] {
        let n = 240usize;
        let frames = 4usize;

        // 1. Hybrid lossy fallback on white noise when raw=false
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(
            48000,
            bps,
            LHDC_QUALITY_HIGH5,
            LHDC_FRAME_5MS,
            mtu_comp,
            LHDC_ENC_INTERVAL_20MS,
            true,
        )
        .unwrap();
        let noise_pcm = white_noise(frames, n, bps, 0x4C48_4443_1234_5678);
        let silence_pcm = silence(frames, n);
        let params_comp = StreamParams {
            sr: 48000,
            bps,
            interval: 50,
            raw_mode: false,
            lossless_enable: true,
        };

        let mut out_buf = vec![0u8; 4096];
        for f in 0..frames {
            let slice = &noise_pcm[f * n * 2..(f + 1) * n * 2];
            let pcm_bytes = pack_pcm(slice, bps);
            let mut written = 0u32;
            let mut out_frames = 0u32;
            ctx.enc_process(&pcm_bytes, &mut out_buf, &mut written, &mut out_frames)
                .unwrap();
            assert!(
                written <= mtu_comp,
                "bps={bps} f={f}: written {written} > mtu {mtu_comp}"
            );
            if out_frames > 0 {
                let decoded = decode_packet(
                    &out_buf[..written as usize],
                    out_frames as usize,
                    &params_comp,
                )
                .unwrap();
                for df in &decoded {
                    assert!(df.all_lossy(), "bps={bps} f={f}: expected LOSSY fallback");
                }
            }
        }

        // Transition from full-scale noise back to silence:
        // frame 0 may fall back due to WarmupOverflow from the noise tail (which
        // clears the overlap history to silence), after which lpc_mode=1 recovers
        // bit-exact lossless and subsequent frames run steady-state lpc_mode=0.
        let mut saw_mode1 = false;
        let mut saw_mode0 = false;
        for f in 0..frames {
            let slice = &silence_pcm[f * n * 2..(f + 1) * n * 2];
            let pcm_bytes = pack_pcm(slice, bps);
            let mut written = 0u32;
            let mut out_frames = 0u32;
            ctx.enc_process(&pcm_bytes, &mut out_buf, &mut written, &mut out_frames)
                .unwrap();
            assert!(written <= mtu_comp);
            if out_frames > 0 {
                let decoded = decode_packet(
                    &out_buf[..written as usize],
                    out_frames as usize,
                    &params_comp,
                )
                .unwrap();
                for df in &decoded {
                    if df.all_lossless() {
                        for ch in 0..2 {
                            if let ChannelKind::Lossless { lpc_mode, .. } = df.channels[ch].kind {
                                if lpc_mode == 1 {
                                    saw_mode1 = true;
                                } else {
                                    saw_mode0 = true;
                                }
                            }
                            assert_eq!(
                                df.channels[ch].pcm.as_deref().unwrap(),
                                vec![0i32; n].as_slice()
                            );
                        }
                    } else {
                        assert!(df.all_lossy());
                        assert!(
                            !saw_mode1,
                            "bps={bps} f={f}: unexpected lossy after lossless recovery"
                        );
                    }
                }
            }
        }
        assert!(
            saw_mode1,
            "bps={bps}: expected lpc_mode=1 transition frame after lossy fallback"
        );
        assert!(
            saw_mode0,
            "bps={bps}: expected steady-state lpc_mode=0 after transition"
        );

        // 2. LLESS_RAW recovery on white noise when raw=true and MTU fits
        let mut ctx_raw = Context::new(LHDC_VERSION_1).unwrap();
        ctx_raw
            .init_encoder_ex(
                48000,
                bps,
                LHDC_QUALITY_HIGH5,
                LHDC_FRAME_5MS,
                mtu_raw,
                LHDC_ENC_INTERVAL_20MS,
                true,
            )
            .unwrap();
        ctx_raw.set_lossless_raw_enable(true).unwrap();
        let params_raw = StreamParams {
            sr: 48000,
            bps,
            interval: 50,
            raw_mode: true,
            lossless_enable: true,
        };
        let mut raw_decoded_frames = 0usize;
        for f in 0..frames {
            let slice = &noise_pcm[f * n * 2..(f + 1) * n * 2];
            let pcm_bytes = pack_pcm(slice, bps);
            let mut written = 0u32;
            let mut out_frames = 0u32;
            ctx_raw
                .enc_process(&pcm_bytes, &mut out_buf, &mut written, &mut out_frames)
                .unwrap();
            assert!(
                written <= mtu_raw,
                "bps={bps} f={f}: written {written} > mtu_raw {mtu_raw}"
            );
            if out_frames > 0 {
                let decoded = decode_packet(
                    &out_buf[..written as usize],
                    out_frames as usize,
                    &params_raw,
                )
                .unwrap();
                for df in &decoded {
                    assert!(df.all_raw(), "bps={bps} f={f}: expected LLESS_RAW");
                    let ref0 = frame_ch(&noise_pcm, n, raw_decoded_frames, 0);
                    let ref1 = frame_ch(&noise_pcm, n, raw_decoded_frames, 1);
                    assert_eq!(df.channels[0].pcm.as_deref().unwrap(), ref0.as_slice());
                    assert_eq!(df.channels[1].pcm.as_deref().unwrap(), ref1.as_slice());
                    raw_decoded_frames += 1;
                }
            }
        }
        assert!(raw_decoded_frames > 0);
    }

    // 3. MTU cap check: 24-bit raw=true with mtu=1392 (4-DH5) cannot emit 1442-byte raw frame;
    //    must fall back to lossy and keep written <= 1392.
    let mut ctx_cap = Context::new(LHDC_VERSION_1).unwrap();
    ctx_cap
        .init_encoder_ex(
            48000,
            24,
            LHDC_QUALITY_HIGH5,
            LHDC_FRAME_5MS,
            1392,
            LHDC_ENC_INTERVAL_20MS,
            true,
        )
        .unwrap();
    ctx_cap.set_lossless_raw_enable(true).unwrap();
    let noise = white_noise(2, 240, 24, 0xCAFE_BABE);
    let mut out_buf = vec![0u8; 4096];
    let params_cap = StreamParams {
        sr: 48000,
        bps: 24,
        interval: 50,
        raw_mode: true,
        lossless_enable: true,
    };
    for f in 0..2 {
        let pcm_bytes = pack_pcm(&noise[f * 480..(f + 1) * 480], 24);
        let mut written = 0u32;
        let mut out_frames = 0u32;
        ctx_cap
            .enc_process(&pcm_bytes, &mut out_buf, &mut written, &mut out_frames)
            .unwrap();
        assert!(written <= 1392, "MTU cap violated: wrote {written} > 1392");
        if out_frames > 0 {
            let decoded = decode_packet(
                &out_buf[..written as usize],
                out_frames as usize,
                &params_cap,
            )
            .unwrap();
            for df in &decoded {
                assert!(
                    df.all_lossy(),
                    "expected lossy fallback when raw exceeds MTU"
                );
            }
        }
    }
}

#[test]
fn context_runtime_lossy_to_lossless_tdac_transitions() {
    let cases = [
        // (sr, bps, interval, mtu, amp)
        (44100u32, 16u8, LHDC_ENC_INTERVAL_20MS, 1000u32, 0.01f64),
        (44100u32, 24u8, LHDC_ENC_INTERVAL_20MS, 1500u32, 0.05f64),
        (48000u32, 16u8, LHDC_ENC_INTERVAL_20MS, 1000u32, 0.01f64),
        (48000u32, 24u8, LHDC_ENC_INTERVAL_20MS, 1392u32, 0.05f64),
        (96000u32, 24u8, 10u32, 2820u32, 0.05f64),
    ];

    for (sr, bps, interval, mtu, amp) in cases {
        let n = if sr == 96000 { 480usize } else { 240usize };
        let m = if sr == 96000 { 192usize } else { 96usize };
        let total_frames = 42usize; // 12 lossy -> 10 lossless -> 10 lossy -> 10 lossless
        let pcm = sine_stereo(total_frames, n, u32::from(bps), 610.0, 1490.0, amp);

        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(
            sr,
            u32::from(bps),
            LHDC_QUALITY_HIGH5,
            LHDC_FRAME_5MS,
            mtu,
            interval,
            false,
        )
        .unwrap();

        let mut out_buf = vec![0u8; 8192];
        let mut decoded_frames = Vec::with_capacity(total_frames);
        let mut lossless_enabled = false;

        let mut push_phase = |start: usize, count: usize, ll_on: bool| {
            if ll_on != lossless_enabled {
                ctx.set_lossless_enable(ll_on).unwrap();
                lossless_enabled = ll_on;
            }
            let params = StreamParams {
                sr,
                bps: u32::from(bps),
                interval: 50,
                raw_mode: false,
                lossless_enable: ll_on,
            };
            let mut phase_frames = 0usize;
            for f in start..(start + count) {
                let slice = &pcm[f * n * 2..(f + 1) * n * 2];
                let pcm_bytes = pack_pcm(slice, u32::from(bps));
                let mut written = 0u32;
                let mut out_frames = 0u32;
                ctx.enc_process(&pcm_bytes, &mut out_buf, &mut written, &mut out_frames)
                    .unwrap();
                assert!(
                    written <= mtu,
                    "sr={sr} bps={bps} f={f}: written {written} > mtu {mtu}"
                );
                if out_frames > 0 {
                    let dec =
                        decode_packet(&out_buf[..written as usize], out_frames as usize, &params)
                            .unwrap();
                    phase_frames += dec.len();
                    decoded_frames.extend(dec);
                }
            }
            assert_eq!(
                phase_frames, count,
                "sr={sr} bps={bps} ll_on={ll_on}: packet queue not flushed cleanly at boundary"
            );
        };

        // 12 lossy -> 10 lossless -> 10 lossy -> 10 lossless
        push_phase(0, 12, false);
        push_phase(12, 10, true);
        push_phase(22, 10, false);
        push_phase(32, 10, true);
        assert_eq!(decoded_frames.len(), total_frames);

        for (f, df) in decoded_frames.iter().enumerate() {
            let is_lossless_phase = (12..22).contains(&f) || (32..42).contains(&f);
            if !is_lossless_phase {
                assert!(
                    df.all_lossy(),
                    "sr={sr} bps={bps} f={f}: expected lossy frame"
                );
                continue;
            }

            assert!(
                df.all_lossless(),
                "sr={sr} bps={bps} f={f}: expected lossless frame"
            );
            let expected_mode = if f == 12 || f == 32 { 1 } else { 0 };
            for ch in 0..2 {
                match df.channels[ch].kind {
                    ChannelKind::Lossless { lpc_mode, .. } => {
                        assert_eq!(
                            lpc_mode, expected_mode,
                            "sr={sr} bps={bps} f={f} ch={ch}: wrong lpc_mode"
                        );
                    }
                    ref other => panic!("expected lossless, got {other:?}"),
                }
                let ref_cur = frame_ch(&pcm, n, f, ch);
                let dec_pcm = df.channels[ch].pcm.as_deref().unwrap();
                let max_abs_err = dec_pcm
                    .iter()
                    .zip(ref_cur.iter())
                    .map(|(&a, &b)| (a - b).abs())
                    .max()
                    .unwrap_or(0);
                assert_eq!(
                    max_abs_err, 0,
                    "sr={sr} bps={bps} f={f} ch={ch}: non-zero PCM error"
                );

                if expected_mode == 1 {
                    let prev_ch = frame_ch(&pcm, n, f - 1, ch);
                    let exp_prefix = expected_prefix(&prev_ch[n - m..]);
                    let block = df.channels[ch].block.as_deref().unwrap();
                    assert_eq!(block.len(), m + n);
                    assert_eq!(
                        &block[..m],
                        exp_prefix.as_slice(),
                        "sr={sr} bps={bps} f={f} ch={ch}: TDAC crossfade prefix mismatch"
                    );
                }
            }
        }
    }
}

#[test]
fn context_lossy_to_lossless_warmup_overflow_recovers_cleanly() {
    for (bps, mtu) in [(16u32, 1000u32), (24u32, 1392u32)] {
        let n = 240usize;
        let m = 96usize;
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(
            48000,
            bps,
            LHDC_QUALITY_HIGH5,
            LHDC_FRAME_5MS,
            mtu,
            LHDC_ENC_INTERVAL_20MS,
            false,
        )
        .unwrap();

        // Full-scale lossy frames whose tail overflows lpc_mode=1 reduced warmup widths.
        let loud_lossy = sine_stereo(4, n, bps, 500.0, 1100.0, 1.0);
        // Transition to low-amplitude signal: frame 4 falls back to lossy (`ch1` via
        // `WarmupOverflow`, `ch0` via `BudgetOverflow`) while recording the quiet tail;
        // frame 5 enters lossless cleanly via `lpc_mode=1`, and frame 6+ runs `lpc_mode=0`.
        let gentle_pcm = sine_stereo(4, n, bps, 700.0, 1300.0, 0.005);

        let mut out_buf = vec![0u8; 4096];
        let params_lossy = StreamParams {
            sr: 48000,
            bps,
            interval: 50,
            raw_mode: false,
            lossless_enable: false,
        };
        for f in 0..4 {
            let pcm_bytes = pack_pcm(&loud_lossy[f * n * 2..(f + 1) * n * 2], bps);
            let mut written = 0u32;
            let mut out_frames = 0u32;
            ctx.enc_process(&pcm_bytes, &mut out_buf, &mut written, &mut out_frames)
                .unwrap();
            assert_eq!(out_frames, 1);
            let dec = decode_packet(&out_buf[..written as usize], 1, &params_lossy).unwrap();
            assert!(dec[0].all_lossy());
        }

        ctx.set_lossless_enable(true).unwrap();
        let params_ll = StreamParams {
            sr: 48000,
            bps,
            interval: 50,
            raw_mode: false,
            lossless_enable: true,
        };

        let mut modes = Vec::new();
        for f in 0..4 {
            let pcm_bytes = pack_pcm(&gentle_pcm[f * n * 2..(f + 1) * n * 2], bps);
            let mut written = 0u32;
            let mut out_frames = 0u32;
            ctx.enc_process(&pcm_bytes, &mut out_buf, &mut written, &mut out_frames)
                .unwrap();
            assert_eq!(out_frames, 1);
            let dec = decode_packet(&out_buf[..written as usize], 1, &params_ll).unwrap();
            let df = &dec[0];
            if df.all_lossy() {
                modes.push(None);
            } else {
                assert!(df.all_lossless());
                let mut frame_mode = None;
                for ch in 0..2 {
                    let ch_mode = match df.channels[ch].kind {
                        ChannelKind::Lossless { lpc_mode, .. } => lpc_mode,
                        _ => unreachable!(),
                    };
                    if let Some(m0) = frame_mode {
                        assert_eq!(ch_mode, m0, "bps={bps} f={f}: channel lpc_mode mismatch");
                    } else {
                        frame_mode = Some(ch_mode);
                    }
                    if ch_mode == 1 {
                        let prev_f = f
                            .checked_sub(1)
                            .expect("lpc_mode=1 cannot occur on frame 0 without prior lossy tail");
                        let prev_ch = frame_ch(&gentle_pcm, n, prev_f, ch);
                        let exp_prefix = expected_prefix(&prev_ch[n - m..]);
                        let block = df.channels[ch].block.as_deref().unwrap();
                        assert_eq!(block.len(), m + n);
                        assert_eq!(&block[..m], exp_prefix.as_slice());
                    }
                    assert_eq!(
                        df.channels[ch].pcm.as_deref().unwrap(),
                        frame_ch(&gentle_pcm, n, f, ch).as_slice()
                    );
                }
                modes.push(frame_mode);
            }
        }
        assert_eq!(
            modes,
            vec![None, Some(1), Some(0), Some(0)],
            "bps={bps}: expected fallback -> lpc_mode=1 -> lpc_mode=0"
        );
    }
}

#[test]
fn context_recovers_lossless_after_late_mode1_warmup_overflow() {
    use lhdcv5::lhdc_api::{LHDC_ENC_INTERVAL_10MS, LHDC_QUALITY_LOW};
    use lhdcv5::lhdc_enc::lossless::nbyte_esti::warmup_fits_mode1;

    let shape = [0, 32, 48, 64, 48, 32, 0, -32, -48, -64, -48, -32];
    for sr in [44_100, 48_000] {
        for (bits, impulse, amp, width, late) in
            [(16, 25_000, 1, 437, 588), (24, 6_400_000, 4, 656, 150_584)]
        {
            let params = StreamParams::new(sr, bits, false);
            let (n, m) = (params.n(), params.m());
            let step = 16 * sr / n as u32;
            let mtu = 2 + 2 * width;
            let current: Vec<_> = (0..n).map(|i| amp * shape[i % shape.len()]).collect();
            for tap in [2, 7] {
                let mut prev = vec![0; n];
                prev[n - 1 - tap] = impulse;
                let prefix = expected_prefix(&prev[n - m..]);
                if tap == 7 {
                    assert_eq!(prefix[..8], [0, 0, 0, 0, 0, 0, 0, -late]);
                    assert!(warmup_fits_mode1(&prefix, 7, bits as u8));
                    assert!(!warmup_fits_mode1(&prefix, 8, bits as u8));

                    // Only the streaming encoder retries a failed standard prediction.
                    let mut standard = LosslessEncoder::new(LosslessConfig {
                        sample_rate: sr,
                        bits_per_sample: bits as u8,
                        interval: 50,
                        effort: CompressionEffort::Standard,
                    })
                    .unwrap();
                    standard.record_lossy_fallback(0, &prev).unwrap();
                    let mut out = vec![0; width as usize];
                    assert_eq!(
                        standard.encode_channel(0, &current, &mut out),
                        Err(LosslessError::WarmupOverflow)
                    );
                } else {
                    assert!(!warmup_fits_mode1(&prefix, 5, bits as u8));
                }

                let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
                ctx.init_encoder(
                    sr,
                    bits,
                    LHDC_QUALITY_LOW,
                    LHDC_FRAME_5MS,
                    mtu,
                    LHDC_ENC_INTERVAL_10MS,
                )
                .unwrap();
                let encode = |ctx: &mut Context, mono: &[i32], count| {
                    let pcm = mono.iter().flat_map(|&x| [x, -x]).collect::<Vec<_>>();
                    let mut out = vec![0; mtu as usize];
                    let (mut bytes, mut frames) = (0, 0);
                    ctx.enc_process(&pack_pcm(&pcm, bits), &mut out, &mut bytes, &mut frames)
                        .unwrap();
                    assert_eq!(frames, count);
                    decode_packet(&out[..bytes as usize], count as usize, &params).unwrap()
                };

                assert!(encode(&mut ctx, &vec![0; n], 0).is_empty());
                let prior = encode(&mut ctx, &prev, 2);
                assert!(prior.iter().all(|f| f.all_lossy()));

                ctx.set_lossless_enable(true).unwrap();
                ctx.set_bitrate_bps(step * width).unwrap();
                let recovered = encode(&mut ctx, &current, 1);
                assert_eq!(recovered[0].ch_len, width as usize);
                if tap == 2 {
                    assert!(recovered[0].all_lossy());
                    continue;
                }

                let steady = vec![3; n];
                let next = encode(&mut ctx, &steady, 1);
                for (i, sign) in [1, -1].into_iter().enumerate() {
                    let channel = &recovered[0].channels[i];
                    assert!(
                        matches!(
                            channel.kind,
                            ChannelKind::Lossless {
                                lpc_mode: 1,
                                order: 5..=7,
                                ..
                            }
                        ),
                        "{sr} Hz S{bits} ch{i}: {:?}",
                        channel.kind
                    );
                    let signed = |xs: &[i32]| xs.iter().map(|&x| x * sign).collect::<Vec<_>>();
                    assert_eq!(channel.pcm.as_deref(), Some(signed(&current).as_slice()));
                    let block = channel.block.as_deref().unwrap();
                    assert_eq!(block.len(), n + m);
                    assert_eq!(&block[..m], signed(&prefix).as_slice());

                    let channel = &next[0].channels[i];
                    assert!(matches!(
                        channel.kind,
                        ChannelKind::Lossless { lpc_mode: 0, .. }
                    ));
                    assert_eq!(channel.pcm.as_deref(), Some(signed(&steady).as_slice()));
                }
            }
        }
    }
}

#[test]
fn raw_profile_emits_pcm_at_reserved_width() {
    use lhdcv5::enc::{
        context::Context as EncContext,
        process::{lhdc_enc_encode, lhdc_enc_init, lhdc_enc_set_bitrate},
    };

    let mut ctx = EncContext::new(2, 48_000, 50, 0).unwrap();
    ctx.set_version(1).unwrap();
    ctx.lossless_enable = true;
    ctx.lossless_on = true;
    ctx.lossless_raw = true;
    ctx.host_mtu = 962;
    lhdc_enc_init(2, 16, 48_000, 50, 1_532_800, &mut ctx).unwrap();
    let params = StreamParams::new(48_000, 16, true);

    for (rate, width, header, mode) in [
        (1_532_800, 479, [0xdf, 0x05], Some(0)),
        (1_536_000, 480, [0xe0, 0x05], None),
        (1_532_800, 479, [0xdf, 0x05], Some(1)),
    ] {
        lhdc_enc_set_bitrate(rate, &mut ctx).unwrap();
        let mut pcm = [0; 480];
        let mut out = [0xa5; 2048];
        let mut written = 0;
        lhdc_enc_encode(&mut pcm, &mut out, &mut written, &mut ctx);
        assert_eq!(written as usize, 2 + 2 * width);
        assert_eq!(out[..2], header);
        let (frame, guard) = out.split_at(written as usize);
        assert!(guard.iter().all(|&b| b == 0xa5));
        let decoded = decode_frame(frame, &params).unwrap();
        assert_eq!(decoded.ch_len, width);
        for (i, ch) in decoded.channels.iter().enumerate() {
            let samples = ch.pcm.as_deref().unwrap();
            assert_eq!(samples.len(), 240);
            assert!(
                samples.iter().all(|&x| x == 0),
                "W{width} ch{i}, first decoded sample: {}",
                samples[0]
            );
            if let Some(expected) = mode {
                assert!(
                    matches!(ch.kind, ChannelKind::Lossless { lpc_mode, .. } if lpc_mode == expected)
                );
                let block = ch.block.as_deref().unwrap();
                assert_eq!(block.len(), if expected == 1 { 336 } else { 240 });
                assert!(block.iter().all(|&x| x == 0));
            } else {
                assert_eq!(ch.kind, ChannelKind::Raw);
            }
            assert_eq!(
                ctx.lossless_enc
                    .as_ref()
                    .unwrap()
                    .is_channel_prev_lossless(i),
                mode.is_some()
            );
        }
        assert_eq!(ctx.last_frame_is_raw, mode.is_none());
        assert_eq!(ctx.last_frame_ch_lossless, [mode.is_some(); 2]);
        assert!(!ctx.last_frame_raw_mismatch);
    }
}

#[test]
fn compressed_profile_keeps_reserved_raw_width() {
    use lhdcv5::enc::{
        context::Context as EncContext,
        process::{lhdc_enc_encode, lhdc_enc_init},
    };

    let mut ctx = EncContext::new(2, 48_000, 50, 0).unwrap();
    ctx.set_version(1).unwrap();
    ctx.lossless_enable = true;
    ctx.lossless_on = true;
    ctx.lossless_raw = false;
    ctx.host_mtu = 962;
    lhdc_enc_init(2, 16, 48_000, 50, 1_536_000, &mut ctx).unwrap();
    assert_eq!(
        (ctx.ebuffer.khz, ctx.ebuffer.enc_pixel_size_byte),
        (48_000, 480)
    );

    let mut pcm = [0; 480];
    pcm[..240].fill(257);
    pcm[240..].fill(-403);
    let mut out = [0xa5; 8 + 962 + 8];
    let mut written = 0;
    lhdc_enc_encode(&mut pcm, &mut out[8..8 + 962 + 4], &mut written, &mut ctx);
    assert_eq!(written, 962);
    assert!(out[..8].iter().chain(&out[8 + 962..]).all(|&b| b == 0xa5));

    let frame = &out[8..8 + 962];
    // Same header as RAW at this width. The active profile decides the kind.
    assert_eq!(frame[..2], [0xe0, 0x05]);
    let params = StreamParams::new(48_000, 16, false);
    let decoded = decode_frame(frame, &params).unwrap();
    assert_eq!(
        (decoded.header_len, decoded.ch_len, decoded.version),
        (2, 480, 1)
    );
    assert_eq!(decoded.channels.len(), 2);
    for (channel, expected) in decoded.channels.iter().zip([257, -403]) {
        assert!(matches!(
            channel.kind,
            ChannelKind::Lossless { lpc_mode: 0, .. }
        ));
        assert_eq!(channel.pcm.as_deref(), Some(&[expected; 240][..]));
    }
    assert_eq!(ctx.last_frame_ch_lossless, [true; 2]);
    assert!(!ctx.last_frame_is_raw);
}

#[test]
fn context_reinit_resets_overlap_and_mono_lossy_to_lossless_records_ch0() {
    use lhdcv5::enc::{
        context::Context as EncContext,
        process::{lhdc_enc_encode, lhdc_enc_init},
    };

    let n = 240usize;
    let m = 96usize;
    let pcm = sine_stereo(6, n, 16, 610.0, 1490.0, 0.01);
    let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
    ctx.init_encoder_ex(
        48000,
        16,
        LHDC_QUALITY_HIGH5,
        LHDC_FRAME_5MS,
        1000,
        LHDC_ENC_INTERVAL_20MS,
        false,
    )
    .unwrap();

    let mut out_buf = vec![0u8; 4096];
    let params_lossy = StreamParams {
        sr: 48000,
        bps: 16,
        interval: 50,
        raw_mode: false,
        lossless_enable: false,
    };
    for f in 0..3 {
        let pcm_bytes = pack_pcm(&pcm[f * n * 2..(f + 1) * n * 2], 16);
        let mut written = 0u32;
        let mut out_frames = 0u32;
        ctx.enc_process(&pcm_bytes, &mut out_buf, &mut written, &mut out_frames)
            .unwrap();
        assert_eq!(out_frames, 1);
        let dec = decode_packet(&out_buf[..written as usize], 1, &params_lossy).unwrap();
        assert!(dec[0].all_lossy());
    }

    // Re-init resets overlap history so frame 0 starts cleanly in lpc_mode=0.
    ctx.init_encoder_ex(
        48000,
        16,
        LHDC_QUALITY_HIGH5,
        LHDC_FRAME_5MS,
        1000,
        LHDC_ENC_INTERVAL_20MS,
        true,
    )
    .unwrap();
    let params_ll = StreamParams {
        sr: 48000,
        bps: 16,
        interval: 50,
        raw_mode: false,
        lossless_enable: true,
    };
    let pcm_bytes = pack_pcm(&pcm[3 * n * 2..4 * n * 2], 16);
    let mut written = 0u32;
    let mut out_frames = 0u32;
    ctx.enc_process(&pcm_bytes, &mut out_buf, &mut written, &mut out_frames)
        .unwrap();
    assert_eq!(out_frames, 1);
    let dec = decode_packet(&out_buf[..written as usize], 1, &params_ll).unwrap();
    assert!(dec[0].all_lossless());
    for ch in 0..2 {
        assert!(matches!(
            dec[0].channels[ch].kind,
            ChannelKind::Lossless { lpc_mode: 0, .. }
        ));
    }

    // Mono encoder path (`ch_num == 1`): records only ch0 overlap during lossy frames.
    let mut enc_ctx = EncContext::new(1, 48000, 50, 0).unwrap();
    lhdc_enc_init(1, 16, 48000, 50, 900_000, &mut enc_ctx).unwrap();
    enc_ctx.host_mtu = 1000;
    let mut mono_out = [0u8; 2048];
    let mut frame_size = 0i32;

    for f in 0..3 {
        let mut ch0_in = frame_ch(&pcm, n, f, 0);
        lhdc_enc_encode(&mut ch0_in, &mut mono_out, &mut frame_size, &mut enc_ctx);
        assert!(frame_size > 2);
        let ll = enc_ctx.lossless_enc.as_ref().unwrap();
        assert!(!ll.is_channel_prev_lossless(0));
        assert!(ll.is_channel_prev_lossless(1));
    }

    enc_ctx.lossless_enable = true;
    enc_ctx.lossless_on = true;
    for (offset, expected_mode) in [(3usize, 1u8), (4usize, 0u8)] {
        let mut ch0_in = frame_ch(&pcm, n, offset, 0);
        let ch0_ref = ch0_in.clone();
        lhdc_enc_encode(&mut ch0_in, &mut mono_out, &mut frame_size, &mut enc_ctx);
        let fsz = frame_size as usize;
        assert!(fsz > 2);
        // Mirror single-channel payload twice to reuse the 2-channel spec decoder.
        let ch_payload = &mono_out[2..fsz];
        let mut stereo_frame = Vec::with_capacity(2 + 2 * ch_payload.len());
        stereo_frame.extend_from_slice(&mono_out[..2]);
        stereo_frame.extend_from_slice(ch_payload);
        stereo_frame.extend_from_slice(ch_payload);
        let dec = decode_frame(&stereo_frame, &params_ll).unwrap();
        assert!(dec.all_lossless());
        assert!(matches!(
            dec.channels[0].kind,
            ChannelKind::Lossless { lpc_mode, .. } if lpc_mode == expected_mode
        ));
        assert_eq!(dec.channels[0].pcm.as_deref().unwrap(), ch0_ref.as_slice());
        if expected_mode == 1 {
            let prev_ch = frame_ch(&pcm, n, offset - 1, 0);
            let exp_prefix = expected_prefix(&prev_ch[n - m..]);
            let block = dec.channels[0].block.as_deref().unwrap();
            assert_eq!(block.len(), m + n);
            assert_eq!(&block[..m], exp_prefix.as_slice());
        }
    }
}

#[test]
fn reset_matching_geometry_preserves_exact_packets_and_fresh_history() {
    use common::ref_decoder::{decode_lossless_channel, decode_raw_channel, unscramble};

    let config = |(sample_rate, bits_per_sample, interval)| LosslessConfig {
        sample_rate,
        bits_per_sample,
        interval,
        effort: CompressionEffort::Standard,
    };
    for (old, next) in [
        ((44100, 16, 50), (48000, 16, 50)),
        ((48000, 16, 50), (44100, 16, 50)),
        ((48000, 24, 50), (96000, 24, 25)),
        ((96000, 24, 25), (48000, 24, 50)),
        ((48000, 24, 100), (96000, 24, 50)),
        ((48000, 16, 50), (48000, 24, 50)),
        ((48000, 24, 50), (48000, 16, 50)),
        ((96000, 24, 50), (96000, 24, 50)),
    ] {
        let next = config(next);
        let mut reused = LosslessEncoder::new(config(old)).unwrap();
        for ch in 0..2 {
            let dirty = vec![900 - 1400 * ch as i32; reused.frame_samples()];
            reused.record_lossy_fallback(ch, &dirty).unwrap();
        }
        reused.reset(next).unwrap();
        let mut fresh = LosslessEncoder::new(next).unwrap();
        let p = StreamParams {
            sr: next.sample_rate,
            bps: u32::from(next.bits_per_sample),
            interval: u32::from(next.interval),
            raw_mode: false,
            lossless_enable: true,
        };
        let (n, m) = (p.n(), p.m());
        let encode_exact = |a: &mut LosslessEncoder,
                            b: &mut LosslessEncoder,
                            lane: usize,
                            input: &[i32],
                            prefix: Option<&[i32]>| {
            let mut out_a = [0x5a; 1030];
            let mut out_b = out_a;
            let used_a = a.encode_channel(lane, input, &mut out_a[3..1027]).unwrap();
            let used_b = b.encode_channel(lane, input, &mut out_b[3..1027]).unwrap();
            assert_eq!(used_a, used_b);
            assert_eq!(out_a, out_b);
            assert_eq!(&out_a[..3], &[0x5a; 3]);
            assert_eq!(&out_a[1027..], &[0x5a; 3]);
            let decoded = decode_lossless_channel(&unscramble(&out_a[3..1027]), &p)
                .unwrap()
                .unwrap();
            let mode = u8::from(prefix.is_some());
            assert!(
                matches!(decoded.kind, ChannelKind::Lossless { lpc_mode, .. } if lpc_mode == mode)
            );
            assert_eq!(decoded.pcm.as_deref(), Some(input));
            if let Some(prefix) = prefix {
                let decoded = decoded.block.unwrap();
                assert_eq!(decoded.len(), n + m);
                assert_eq!(&decoded[..m], prefix);
            }
        };
        for lane in 0..2 {
            let x: Vec<_> = (0..n).map(|i| ((i * 3 + lane) % 17) as i32 - 7).collect();
            let predecessor: Vec<_> = (0..n).map(|i| ((i * 5 + lane) % 11) as i32 - 4).collect();
            encode_exact(&mut reused, &mut fresh, lane, &x, None);
            if lane == 0 {
                reused.record_lossy_fallback(lane, &predecessor).unwrap();
                fresh.record_lossy_fallback(lane, &predecessor).unwrap();
            } else {
                let mut raw = vec![0; p.raw_ch_bytes()];
                let mut other = raw.clone();
                assert_eq!(
                    reused.encode_raw_channel(lane, &predecessor, &mut raw),
                    Ok(raw.len())
                );
                assert_eq!(
                    fresh.encode_raw_channel(lane, &predecessor, &mut other),
                    Ok(other.len())
                );
                assert_eq!(raw, other);
                assert_eq!(
                    decode_raw_channel(&unscramble(&raw), &p).unwrap(),
                    predecessor
                );
            }
            let prefix = expected_prefix(&predecessor[n - m..]);
            assert!(prefix.iter().any(|&v| v != 0));
            encode_exact(&mut reused, &mut fresh, lane, &x, Some(&prefix));
            encode_exact(&mut reused, &mut fresh, lane, &x, None);

            let mut a = [0x5a; 10];
            let mut b = a;
            let error = Err(LosslessError::BudgetOverflow { budget_bytes: 8 });
            assert_eq!(reused.encode_channel(lane, &x, &mut a[1..9]), error);
            assert_eq!(fresh.encode_channel(lane, &x, &mut b[1..9]), error);
            assert_eq!(a, [0x5a; 10]);
            assert_eq!(a, b);
            assert!(!reused.is_channel_prev_lossless(lane));
            assert!(!fresh.is_channel_prev_lossless(lane));
        }
    }
}

fn packet_context(index: u32, mtu: u32, lossless: bool) -> Context {
    let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
    ctx.init_encoder_ex(
        48000,
        16,
        index,
        LHDC_FRAME_5MS,
        mtu,
        LHDC_ENC_INTERVAL_20MS,
        lossless,
    )
    .unwrap();
    ctx
}

fn packet(ctx: &mut Context, capacity: usize) -> lhdcv5::lhdc_api::Result<Vec<u8>> {
    let pcm = pack_pcm(&sine_stereo(1, 240, 16, 440.0, 880.0, 0.3), 16);
    let mut out = vec![0; capacity];
    let (mut bytes, mut frames) = (0, 0);
    ctx.enc_process(&pcm, &mut out, &mut bytes, &mut frames)?;
    out.truncate(bytes as usize);
    Ok(out)
}

#[test]
fn packet_mtu_caps_one_frame_and_restores_target() {
    let mut ctx = packet_context(7, 401, false);
    let first = packet(&mut ctx, 1000).unwrap();
    assert_eq!(first.len(), 400);
    assert_eq!(u16::from_le_bytes([first[0], first[1]]) & 1023, 199);
    ctx.set_current_mtu(1000).unwrap();
    assert_eq!(packet(&mut ctx, 1000).unwrap().len(), 564);
    ctx.set_current_mtu(400).unwrap();
    ctx.set_bitrate_bps(1_000_000).unwrap();
    assert_eq!(packet(&mut ctx, 400).unwrap().len(), 400);
}

#[test]
fn packet_mtu_rejects_shrink_that_strands_buffered_audio() {
    let mut ctx = packet_context(5, 1000, false);
    assert!(packet(&mut ctx, 1000).unwrap().is_empty());
    assert!(ctx.set_current_mtu(400).is_err());
    assert!(packet(&mut ctx, 1000).unwrap().is_empty());
    assert_eq!(packet(&mut ctx, 1000).unwrap().len(), 756);
    ctx.set_current_mtu(400).unwrap();
    assert_eq!(packet(&mut ctx, 400).unwrap().len(), 252);
}

#[test]
fn packet_mtu_growth_must_fit_newly_available_raw_fallback() {
    let params = StreamParams::new(48_000, 24, true);
    let noise = white_noise(1, 240, 24, 1600);
    let pcm = pack_pcm(&noise, 24);
    for (mtu, pending, accepted, size) in [
        (1441, false, true, 628),
        (1442, false, false, 628),
        (1755, false, false, 628),
        (1756, false, true, 1756),
        (1442, true, true, 628),
    ] {
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(48_000, 24, LHDC_QUALITY_HIGH, LHDC_FRAME_5MS, 665, 10, true)
            .unwrap();
        ctx.set_lossless_raw_enable(!pending).unwrap();
        ctx.reset_abr().unwrap();
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (500, 1));

        let mut out = [0; 1756];
        let (mut bytes, mut frames) = (0, 0);
        ctx.enc_process(&[0; 1440], &mut out, &mut bytes, &mut frames)
            .unwrap();
        assert_eq!((bytes, frames), (0, 0));
        if pending {
            ctx.set_lossless_raw_enable(true).unwrap();
        }
        // A 1442-byte RAW frame needs another 314 bytes for the buffered frame.
        assert_eq!(ctx.set_current_mtu(mtu).is_ok(), accepted, "MTU {mtu}");
        ctx.enc_process(&pcm, &mut out[..size], &mut bytes, &mut frames)
            .unwrap();
        assert_eq!((bytes as usize, frames), (size, 2));
        let decoded = decode_packet(&out[..size], 2, &params).unwrap();
        for ch in &decoded[0].channels {
            assert_eq!(ch.pcm.as_deref(), Some(&[0; 240][..]));
        }
        if size == 1756 {
            assert!(decoded[1].all_raw());
            for (i, ch) in decoded[1].channels.iter().enumerate() {
                assert_eq!(ch.pcm.as_deref().unwrap(), frame_ch(&noise, 240, 0, i));
            }
        } else {
            assert!(decoded[1].all_lossy());
        }
        if !accepted {
            ctx.set_current_mtu(mtu).unwrap();
        }
        if mtu >= 1442 {
            ctx.enc_process(&pcm, &mut out[..1442], &mut bytes, &mut frames)
                .unwrap();
            assert_eq!((bytes, frames), (1442, 1));
            let raw = decode_packet(&out[..1442], 1, &params).unwrap();
            assert!(raw[0].all_raw());
            for (i, ch) in raw[0].channels.iter().enumerate() {
                assert_eq!(ch.pcm.as_deref().unwrap(), frame_ch(&noise, 240, 0, i));
            }
        }
    }
}

#[test]
fn packet_capacity_recovers_when_lossless_disable_removes_raw() {
    let mut ctx = packet_context(LHDC_QUALITY_HIGH, 1200, true);
    ctx.set_lossless_raw_enable(true).unwrap();
    let (mut bytes, mut frames) = (0, 0);
    ctx.enc_process(&[0; 960], &mut [0; 1200], &mut bytes, &mut frames)
        .unwrap();
    assert_eq!((bytes, frames), (564, 1));
    ctx.set_lossless_enable(false).unwrap();
    assert_eq!((ctx.last_bitrate(), ctx.lossless_raw_enabled()), (900, 0));
    assert!(packet(&mut ctx, 1200).unwrap().is_empty());
    let wire = packet(&mut ctx, 1200).unwrap();
    assert_eq!(wire.len(), 1128);
    let params = StreamParams {
        lossless_enable: false,
        ..StreamParams::new(48_000, 16, false)
    };
    assert!(decode_packet(&wire, 2, &params)
        .unwrap()
        .iter()
        .all(DecodedFrame::all_lossy));
}

#[test]
fn packet_retry_preserves_lossy_overlap_and_masking() {
    let mut ctx = packet_context(7, 1000, false);
    let mut control = packet_context(7, 1000, false);
    assert!(packet(&mut ctx, 563).is_err());
    for _ in 0..3 {
        assert_eq!(
            packet(&mut ctx, 564).unwrap(),
            packet(&mut control, 564).unwrap()
        );
    }
}

#[test]
fn cancelled_capacity_probe_preserves_masking() {
    use lhdcv5::lhdc_api::{lhdc_api_internal, Error, LHDC_ENC_INTERVAL_10MS};
    use std::f64::consts::TAU;

    let mut differences = Vec::new();
    for (sr, bits) in [(44_100, 16), (44_100, 24), (48_000, 16), (48_000, 24)] {
        let cap = |width: u32| (width + 1) * sr / 15;
        let pcm: Vec<Vec<u8>> = (0..7)
            .map(|frame| {
                let samples = (0..240)
                    .flat_map(|i| {
                        let j = frame * 240 + i;
                        let t = f64::from(j) / f64::from(sr);
                        let tone = |hz: f64, phase: f64| (TAU * hz * t + phase).sin();
                        // Release the upper tones before the first fixture probe frame.
                        let release = if j < 864 { 1.0 } else { 0.045 };
                        let value = 0.11 * tone(231.0, 0.18)
                            + release * (0.37 * tone(4651.0, 0.37) + 0.25 * tone(8479.0, 1.03));
                        let full = f64::from((1 << (bits - 1)) - 1);
                        [(value * full).round() as i32; 2]
                    })
                    .collect::<Vec<_>>();
                pack_pcm(&samples, bits)
            })
            .collect();
        let new = || {
            let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
            ctx.init_encoder(
                sr,
                bits,
                LHDC_QUALITY_AUTO,
                LHDC_FRAME_5MS,
                300,
                LHDC_ENC_INTERVAL_10MS,
            )
            .unwrap();
            ctx.adjust_bitrate_with_capacity(0, cap(74)).unwrap();
            ctx
        };
        let [mut control, mut repeated, mut cancelled, mut admitted, mut retry] =
            std::array::from_fn(|_| new());
        let mut input_short = ((sr, bits) == (48_000, 16)).then(new);

        const CANARY: u8 = 0xa7;
        let encode = |ctx: &mut Context, frame: usize, width: usize, count: u32| {
            let frame_len = 2 + 2 * width;
            let mut out = [CANARY; 316];
            let (mut bytes, mut frames) = (0, 0);
            ctx.enc_process(&pcm[frame], &mut out[8..308], &mut bytes, &mut frames)
                .unwrap();
            let end = bytes as usize + 8;
            assert_eq!(frames, count);
            assert_eq!(bytes as usize, frame_len * count as usize);
            assert!(out[..8].iter().chain(&out[end..]).all(|&b| b == CANARY));
            for header in out[8..end].chunks_exact(frame_len) {
                assert_eq!(
                    usize::from(u16::from_le_bytes([header[0], header[1]])) & 1023,
                    width,
                );
            }
            out[8..end].to_vec()
        };
        let short = |ctx: &mut Context, short_input: bool| {
            let mut out = [CANARY; 316];
            let input = &pcm[4][..pcm[4].len() - usize::from(short_input)];
            let capacity = if short_input { 300 } else { 151 };
            let (mut bytes, mut frames) = (u32::MAX, u32::MAX);
            assert!(matches!(
                ctx.enc_process(input, &mut out[8..8 + capacity], &mut bytes, &mut frames),
                Err(Error::Internal(lhdc_api_internal::Error::BufTooSmall))
            ));
            assert_eq!((bytes, frames), (0, 0));
            assert_eq!(out, [CANARY; 316]);
        };

        for f in 0..4 {
            let count = if f % 2 == 0 { 0 } else { 2 };
            let baseline = encode(&mut control, f, 74, count);
            for ctx in [&mut repeated, &mut cancelled, &mut admitted, &mut retry]
                .into_iter()
                .chain(input_short.iter_mut())
            {
                assert_eq!(encode(ctx, f, 74, count), baseline);
            }
        }
        // Both traces receive the promotion even when they never admit it.
        for ctx in [
            &mut control,
            &mut repeated,
            &mut cancelled,
            &mut admitted,
            &mut retry,
        ]
        .into_iter()
        .chain(input_short.iter_mut())
        {
            for _ in 0..101 {
                ctx.adjust_bitrate_with_capacity(0, cap(75)).unwrap();
            }
        }

        short(&mut retry, false);
        assert_eq!(
            encode(&mut retry, 4, 75, 1),
            encode(&mut admitted, 4, 75, 1)
        );
        for ctx in [&mut retry, &mut admitted] {
            ctx.adjust_bitrate_with_capacity(0, cap(74)).unwrap();
            encode(ctx, 5, 74, 0);
        }
        assert_eq!(
            encode(&mut retry, 6, 74, 2),
            encode(&mut admitted, 6, 74, 2)
        );

        short(&mut cancelled, false);
        if let Some(ctx) = &mut input_short {
            short(ctx, true);
        }
        for ctx in [&mut control, &mut repeated, &mut cancelled]
            .into_iter()
            .chain(input_short.iter_mut())
        {
            ctx.adjust_bitrate_with_capacity(0, cap(74)).unwrap();
            encode(ctx, 4, 74, 0);
        }
        let baseline = encode(&mut control, 5, 74, 2);
        assert_eq!(baseline, encode(&mut repeated, 5, 74, 2));
        for (reason, ctx) in [("short-output", &mut cancelled)]
            .into_iter()
            .chain(input_short.iter_mut().map(|ctx| ("short-input", ctx)))
        {
            let result = encode(ctx, 5, 74, 2);
            if baseline == result {
                continue;
            }
            let differing_bytes = [(0, 2, 76), (0, 76, 150), (150, 152, 226), (150, 226, 300)].map(
                |(start, lo, hi)| {
                    assert_eq!(baseline[start..start + 2], result[start..start + 2]);
                    baseline[lo..hi]
                        .iter()
                        .zip(&result[lo..hi])
                        .filter(|(a, b)| a != b)
                        .count()
                },
            );
            differences.push((reason, sr, bits, differing_bytes));
        }
    }
    assert!(
        differences.is_empty(),
        "cancelled probe changed W74 packet lanes: {differences:?}"
    );
}

#[test]
fn packet_repeated_lossless_setting_keeps_exact_target() {
    let mut ctx = packet_context(7, 1000, true);
    ctx.set_bitrate_bps(750_000).unwrap();
    ctx.set_lossless_enable(true).unwrap();
    assert_eq!(ctx.last_bitrate(), 750);
    assert_eq!(ctx.lossless_status(), 0);
}

// Compare changing the next packet's profile before and after the current packet flushes.
fn enable_transition(
    params: StreamParams,
    partial: bool,
    change: impl Fn(&mut Context),
) -> (u32, u32, Vec<u8>, Vec<u8>) {
    let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
    let (sr, bits) = (params.sr, params.bps);
    ctx.init_encoder_ex(sr, bits, LHDC_QUALITY_AUTO, LHDC_FRAME_5MS, 4096, 10, false)
        .unwrap();
    let encode = |ctx: &mut Context, sample: i32| {
        let pcm = pack_pcm(&[sample, -sample].repeat(params.n()), bits);
        let mut out = [0; 4096];
        let (mut bytes, mut frames) = (0, 0);
        ctx.enc_process(&pcm, &mut out, &mut bytes, &mut frames)
            .unwrap();
        assert_eq!(frames, if bytes == 0 { 0 } else { 2 });
        out[..bytes as usize].to_vec()
    };

    assert!(encode(&mut ctx, 11).is_empty());
    if partial {
        change(&mut ctx);
    }
    let old = encode(&mut ctx, 13);
    assert_eq!(old.len(), if sr == 44_100 { 548 } else { 504 });
    assert_eq!(ctx.lossless_status(), 0);
    if !partial {
        change(&mut ctx);
    }
    assert!(encode(&mut ctx, 17).is_empty());
    let wire = encode(&mut ctx, 19);
    (ctx.last_bitrate(), ctx.lossless_status(), old, wire)
}

#[test]
fn pending_enable_uses_the_new_bitrate_table() {
    for (sr, bits, high, size) in [
        (44_100, 16, 900_000, 614),
        (44_100, 24, 1_350_000, 920),
        (48_000, 24, 1_350_000, 844),
        (96_000, 24, 2_700_000, 1688),
    ] {
        let params = StreamParams::new(sr, bits, false);
        for requested in [high - 1, high, high + 150_000] {
            let set_rate = |ctx: &mut Context| {
                ctx.set_lossless_enable(true).unwrap();
                ctx.set_min_bitrate_inx(4).unwrap();
                assert_eq!(ctx.set_bitrate_bps(requested).unwrap(), requested);
                if requested > high {
                    ctx.set_max_bitrate_inx(LHDC_QUALITY_HIGH).unwrap();
                    let capacity = size * if sr == 44_100 { 1470 } else { 1600 };
                    ctx.set_lossless_raw_enable(true).unwrap();
                    assert!(ctx.adjust_bitrate_with_capacity(0, capacity).is_err());
                    ctx.set_lossless_raw_enable(false).unwrap();
                    ctx.adjust_bitrate_with_capacity(0, capacity).unwrap();
                }
                assert_eq!(
                    ctx.get_target_bitrate_inx(ctx.last_bitrate()).unwrap(),
                    LHDC_QUALITY_HIGH
                );
            };
            let actual = enable_transition(params, true, set_rate);
            assert_eq!(actual, enable_transition(params, false, set_rate));
            let (kbps, mode, _, wire) = actual;
            // The status must distinguish HIGH-1 from HIGH even when kbps rounds up.
            assert_eq!((kbps, mode), (high / 1000, u32::from(requested >= high)));
            assert_eq!(wire.len(), 2 * size as usize);
            for (frame, sample) in decode_packet(&wire, 2, &params)
                .unwrap()
                .iter()
                .zip([17, 19])
            {
                if mode == 0 {
                    assert!(frame.all_lossy());
                } else {
                    for (ch, value) in frame.channels.iter().zip([sample, -sample]) {
                        assert_eq!(ch.pcm.as_ref().unwrap(), &vec![value; params.n()]);
                    }
                }
            }
        }
    }
}

#[test]
fn queue_feedback_preserves_an_explicit_pending_rate_at_44100() {
    for (bits, high) in [(16, 900_000), (24, 1_350_000)] {
        let params = StreamParams::new(44_100, bits, false);
        for requested in [high, high + 50_000] {
            let run = |partial, busy| {
                enable_transition(params, partial, |ctx| {
                    ctx.set_lossless_enable(true).unwrap();
                    ctx.set_bitrate_bps(requested).unwrap();
                    ctx.adjust_bitrate(0).unwrap();
                    for _ in 0..busy {
                        ctx.adjust_bitrate(1).unwrap();
                    }
                })
            };
            for busy in [0, 4] {
                let actual = run(true, busy);
                assert_eq!((actual.0, actual.1), (requested / 1000, 1));
                assert_eq!(actual, run(false, busy));
            }
            // Until the last lossy packet drains, its backlog window still applies.
            let (kbps, mode, _, wire) = run(true, 5);
            assert_eq!((kbps, mode), (480, 0));
            assert!(decode_packet(&wire, 2, &params)
                .unwrap()
                .iter()
                .all(|f| f.all_lossy()));
        }
        let (kbps, mode, _, _) = enable_transition(params, true, |ctx| {
            ctx.set_lossless_enable(true).unwrap();
            for _ in 0..3600 {
                ctx.adjust_bitrate(0).unwrap();
            }
        });
        assert_eq!((kbps, mode), (((high / 2940 - 1) * 2940 + 500) / 1000, 0));
    }
}

#[test]
fn canceling_a_pending_enable_drops_the_manual_promotion() {
    for (bits, high) in [(16, 900_000), (24, 1_350_000), (24, 2_100_000)] {
        let params = StreamParams::new(44_100, bits, false);
        for reenable in [false, true] {
            let run = |partial| {
                enable_transition(params, partial, |ctx| {
                    if partial {
                        ctx.set_lossless_enable(true).unwrap();
                    }
                    ctx.set_bitrate_bps(high).unwrap();
                    if partial {
                        ctx.set_lossless_enable(false).unwrap();
                    }
                    // Enabling alone in AUTO must not revive the canceled promotion.
                    if reenable {
                        ctx.set_lossless_enable(true).unwrap();
                    }
                })
            };
            let actual = run(true);
            assert_eq!(actual, run(false));
            let (kbps, mode, _, wire) = actual;
            assert_eq!((kbps, mode), ((high / 1000).min(1400), 0));
            assert!(decode_packet(&wire, 2, &params)
                .unwrap()
                .iter()
                .all(|f| f.all_lossy()));
        }
    }
}

#[test]
fn auto_lossless_request_keeps_intermediate_lossy_packets() {
    for bits in [16, 24] {
        let make_context = || {
            let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
            ctx.init_encoder_ex(
                48_000,
                bits,
                LHDC_QUALITY_AUTO,
                LHDC_FRAME_5MS,
                1000,
                10,
                false,
            )
            .unwrap();
            for _ in 0..910 {
                ctx.adjust_bitrate_with_capacity(0, 780_000).unwrap();
            }
            ctx
        };
        let mut ctx = make_context();
        let mut control = make_context();
        let pcm = pack_pcm(&sine_stereo(1, 240, bits, 440.0, 880.0, 0.3), bits);
        let encode = |ctx: &mut Context| {
            let mut out = [0; 1000];
            let (mut bytes, mut frames) = (0, 0);
            ctx.enc_process(&pcm, &mut out, &mut bytes, &mut frames)
                .unwrap();
            (frames, out[..bytes as usize].to_vec())
        };
        for request in [true, false] {
            ctx.set_lossless_enable(request).unwrap();
            let (frames, wire) = encode(&mut ctx);
            assert_eq!((ctx.last_bitrate(), frames, wire.len()), (774, 0, 0));
            assert_eq!(encode(&mut control), (0, vec![]));
            let expected = encode(&mut control);
            assert_eq!((expected.0, expected.1.len()), (2, 972));
            assert_eq!(encode(&mut ctx), expected, "{bits} bits");
            assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (774, 0));
        }
        assert_eq!(encode(&mut ctx), (0, vec![]));
        assert_eq!(encode(&mut control), (0, vec![]));
        ctx.set_lossless_enable(true).unwrap();
        ctx.set_lossless_enable(false).unwrap();
        assert_eq!(encode(&mut ctx), encode(&mut control));
        assert_eq!(encode(&mut ctx), encode(&mut control));
        assert_eq!(encode(&mut ctx), encode(&mut control));
    }
}

#[test]
fn auto_lossless_request_finishes_partial_extended_packet() {
    let params = StreamParams::new(96_000, 24, false);
    let mut out = [0; 4128];
    let mut encode = |ctx: &mut Context, value: i32| {
        let pcm = pack_pcm(&[value, -value].repeat(480), 24);
        let (mut bytes, mut frames) = (0, 0);
        ctx.enc_process(&pcm, &mut out, &mut bytes, &mut frames)
            .unwrap();
        (frames, out[..bytes as usize].to_vec())
    };
    let check_exact = |wire: Vec<u8>, samples| {
        assert_eq!(wire.len(), 4128);
        for encoded in wire.chunks_exact(2064) {
            assert_ne!(u16::from_le_bytes([encoded[0], encoded[1]]) & 0x7000, 0);
        }
        for (frame, sample) in decode_packet(&wire, 2, &params)
            .unwrap()
            .iter()
            .zip(samples)
        {
            assert_eq!(frame.ch_len, 1031);
            assert_eq!(frame.channels[0].pcm.as_deref(), Some(&[sample; 480][..]));
            assert_eq!(frame.channels[1].pcm.as_deref(), Some(&[-sample; 480][..]));
        }
    };
    for cancel in [false, true] {
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(
            96_000,
            24,
            LHDC_QUALITY_AUTO,
            LHDC_FRAME_5MS,
            4128,
            LHDC_ENC_INTERVAL_20MS,
            true,
        )
        .unwrap();
        for _ in 0..301 {
            ctx.adjust_bitrate_with_capacity(0, 3_302_400).unwrap();
        }
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (3300, 1));
        assert_eq!(encode(&mut ctx, 17), (0, vec![]));
        let (old_target, new_target, new_packet) = if cancel {
            (3300, 1100, 2752)
        } else {
            ctx.adjust_bitrate_with_capacity(0, 3_001_600).unwrap();
            (3000, 1000, 2504)
        };
        ctx.set_lossless_enable(false).unwrap();
        if cancel {
            ctx.set_lossless_enable(true).unwrap();
        } else {
            ctx.set_current_mtu(4200).unwrap();
        }
        let (frames, wire) = encode(&mut ctx, 19);
        assert_eq!(frames, 2);
        check_exact(wire, [17, 19]);
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (old_target, 1));
        if cancel {
            assert_eq!(encode(&mut ctx, 21), (0, vec![]));
            let (frames, wire) = encode(&mut ctx, 23);
            assert_eq!(frames, 2);
            check_exact(wire, [21, 23]);
            ctx.set_lossless_enable(false).unwrap();
            assert_eq!(ctx.lossless_status(), 0);
        }
        for _ in 0..3 {
            assert_eq!(encode(&mut ctx, 0), (0, vec![]));
        }
        let (frames, wire) = encode(&mut ctx, 0);
        assert_eq!((frames, wire.len()), (4, new_packet));
        let lossy = StreamParams {
            lossless_enable: false,
            ..params
        };
        assert!(decode_packet(&wire, 4, &lossy)
            .unwrap()
            .iter()
            .all(|f| f.all_lossy()));
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (new_target, 0));
        if !cancel {
            assert_eq!(encode(&mut ctx, 29), (0, vec![]));
            ctx.set_lossless_enable(true).unwrap();
            ctx.init_encoder_ex(
                96_000,
                24,
                LHDC_QUALITY_HIGH,
                LHDC_FRAME_5MS,
                1000,
                LHDC_ENC_INTERVAL_20MS,
                false,
            )
            .unwrap();
            let (frames, wire) = encode(&mut ctx, 0);
            assert_eq!((frames, wire.len()), (1, 564));
            assert!(decode_frame(&wire, &lossy).unwrap().all_lossy());
            assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (900, 0));
        }
    }
}

#[test]
fn packet_raw_reserves_fallback_space_before_encoding() {
    let mut ctx = packet_context(7, 1000, true);
    ctx.set_lossless_raw_enable(true).unwrap();
    let mut out = [0; 962];
    let (mut bytes, mut frames) = (0, 0);
    let pcm = [0; 960];
    assert!(ctx
        .enc_process(&pcm, &mut out[..961], &mut bytes, &mut frames)
        .is_err());
    assert_eq!((bytes, frames), (0, 0));
    ctx.enc_process(&pcm, &mut out, &mut bytes, &mut frames)
        .unwrap();
    assert_eq!((bytes, frames), (564, 1));
}

#[test]
fn auto_rate_tracks_queue_and_recovers_without_lossless() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
    for _ in 0..5 {
        ctx.adjust_bitrate(1).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 320);
    for _ in 0..101 {
        ctx.adjust_bitrate(0).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 400);
    for _ in 0..310 {
        ctx.adjust_bitrate(0).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 500);
    assert_eq!(ctx.lossless_status(), 0);
    for _ in 0..5 {
        ctx.adjust_bitrate(12).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 160);
}

#[test]
fn hybrid_auto_filters_isolated_queue_spikes_before_and_after_promotion() {
    for active in [false, true] {
        for idle in 0..4 {
            let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
            for _ in 0..(if active { 301 } else { 0 }) + idle {
                ctx.adjust_bitrate(0).unwrap();
            }
            let expected = if active { (1100, 1) } else { (400, 0) };
            assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), expected);
            for queue in [u32::MAX, 0, 0, 0, 0] {
                ctx.adjust_bitrate(queue).unwrap();
            }
            assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), expected);
        }
    }
}

#[test]
fn hybrid_auto_recovers_one_byte_at_a_time_before_promotion() {
    for idle in 0..4 {
        let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
        for _ in 0..idle {
            ctx.adjust_bitrate(0).unwrap();
        }
        for _ in 0..5 {
            ctx.adjust_bitrate(1).unwrap();
        }
        assert_eq!(ctx.last_bitrate(), 320);
        for _ in 0..5 {
            ctx.adjust_bitrate(0).unwrap();
        }
        assert_eq!(ctx.last_bitrate(), 323);
        for _ in 0..96 {
            ctx.adjust_bitrate(0).unwrap();
        }
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (400, 0));
        for _ in 0..299 {
            ctx.adjust_bitrate(0).unwrap();
        }
        assert_eq!(ctx.lossless_status(), 0);
        ctx.adjust_bitrate(0).unwrap();
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1100, 1));
    }
}

#[test]
fn hybrid_auto_demotes_after_four_busy_readings_at_any_phase() {
    for idle in 0..4 {
        let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
        for _ in 0..301 + idle {
            ctx.adjust_bitrate(0).unwrap();
        }
        for _ in 0..4 {
            ctx.adjust_bitrate(6).unwrap();
            assert_eq!(ctx.lossless_status(), 1);
        }
        ctx.adjust_bitrate(6).unwrap();
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (400, 0));
    }
}

#[test]
fn hybrid_auto_at_44100_probes_up_to_one_frame_step_below_high() {
    for (bits, high) in [(16, 900_000), (24, 1_350_000)] {
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(
            44100,
            bits,
            LHDC_QUALITY_AUTO,
            LHDC_FRAME_5MS,
            1000,
            LHDC_ENC_INTERVAL_20MS,
            true,
        )
        .unwrap();
        for _ in 0..3500 {
            ctx.adjust_bitrate(0).unwrap();
            assert_eq!(ctx.lossless_status(), 0);
        }
        let pairs = high / 2940 - 1;
        assert_eq!(ctx.last_bitrate(), (pairs * 2940 + 500) / 1000);
        let mut out = [0; 1000];
        let (mut bytes, mut frames) = (0, 0);
        let pcm = pack_pcm(&sine_stereo(1, 240, bits, 440.0, 880.0, 0.3), bits);
        ctx.enc_process(&pcm, &mut out, &mut bytes, &mut frames)
            .unwrap();
        assert_eq!((bytes, frames), (2 + 2 * pairs, 1));
    }
}

#[test]
fn hybrid_auto_reset_discards_backlog_from_active_vbr() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
    for _ in 0..301 {
        ctx.adjust_bitrate(0).unwrap();
    }
    for _ in 0..4 {
        ctx.adjust_bitrate(6).unwrap();
    }
    ctx.reset_abr().unwrap();
    ctx.adjust_bitrate(0).unwrap();
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1100, 1));
}

#[test]
fn auto_lossless_requires_a_full_tier_within_mtu_and_quality_cap() {
    for (bits, mtu, max_index, target, active) in [
        (16, 665, 12, 1000, 1),
        (16, 1000, 6, 500, 0),
        (24, 665, 12, 500, 0),
        (24, 1000, 12, 1500, 1),
    ] {
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(
            48000,
            bits,
            LHDC_QUALITY_AUTO,
            LHDC_FRAME_5MS,
            mtu,
            LHDC_ENC_INTERVAL_20MS,
            true,
        )
        .unwrap();
        ctx.set_max_bitrate_inx(max_index).unwrap();
        let ticks = if active == 1 { 301 } else { 311 };
        for _ in 0..ticks {
            ctx.adjust_bitrate(0).unwrap();
        }
        assert_eq!(
            (ctx.last_bitrate(), ctx.lossless_status()),
            (target, active)
        );
    }
}

#[test]
fn auto_rechecks_lossless_budget_when_mtu_shrinks() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
    for _ in 0..301 {
        ctx.adjust_bitrate(0).unwrap();
    }
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1100, 1));
    ctx.set_current_mtu(665).unwrap();
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1000, 1));
    ctx.set_current_mtu(500).unwrap();
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (500, 0));
    assert_eq!(packet(&mut ctx, 500).unwrap().len(), 314);
}

#[test]
fn auto_cancels_pending_promotion_before_packet_flush() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
    for _ in 0..300 {
        ctx.adjust_bitrate(0).unwrap();
    }
    assert!(packet(&mut ctx, 1000).unwrap().is_empty());
    ctx.adjust_bitrate(0).unwrap();
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1100, 0));
    for _ in 0..5 {
        ctx.adjust_bitrate(1).unwrap();
    }
    assert!(packet(&mut ctx, 1000).unwrap().is_empty());
    assert_eq!(packet(&mut ctx, 1000).unwrap().len(), 756);
    assert!(packet(&mut ctx, 1000).unwrap().is_empty());
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (500, 0));
}

#[test]
fn raw_fallback_respects_auto_mtu_ceiling() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, true);
    ctx.set_lossless_raw_enable(true).unwrap();
    for _ in 0..301 {
        ctx.adjust_bitrate(0).unwrap();
    }
    let pcm = pack_pcm(&white_noise(1, 240, 16, 0x4816), 16);
    let mut out = [0; 665];
    let (mut bytes, mut frames) = (0, 0);
    ctx.enc_process(&pcm, &mut out, &mut bytes, &mut frames)
        .unwrap();
    assert_eq!((bytes, frames), (626, 1));
    assert_eq!(ctx.last_bitrate(), 1000);
}

#[test]
fn capacity_limits_new_frames_and_recovers_gradually() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
    let tick = Context::adjust_bitrate_with_capacity;
    tick(&mut ctx, 0, 403_200).unwrap();
    assert_eq!(ctx.last_bitrate(), 400);
    tick(&mut ctx, 0, 403_199).unwrap();
    assert_eq!(ctx.last_bitrate(), 397);
    tick(&mut ctx, 0, 323_200).unwrap();
    assert_eq!(ctx.last_bitrate(), 320);
    for _ in 0..610 {
        tick(&mut ctx, 0, 323_200).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 320);
    assert!(tick(&mut ctx, 0, 1).is_err());
    assert_eq!(ctx.last_bitrate(), 320);
    for _ in 0..610 {
        tick(&mut ctx, 0, 502_400).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 500);
    for _ in 0..5 {
        tick(&mut ctx, 12, u32::MAX).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 160);
    assert!(tick(&mut packet_context(5, 665, false), 0, u32::MAX).is_err());
}

#[test]
fn capacity_hybrid_promotes_only_after_confirmed_full_tier() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
    for _ in 0..650 {
        ctx.adjust_bitrate_with_capacity(0, 780_000).unwrap();
    }
    assert!(ctx.last_bitrate() > 500);
    assert_eq!(ctx.lossless_status(), 0);
    ctx.adjust_bitrate_with_capacity(0, 902_400).unwrap();
    assert_eq!(ctx.lossless_status(), 0);
    for _ in 0..300 {
        ctx.adjust_bitrate_with_capacity(0, 902_400).unwrap();
    }
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (900, 1));
    assert_eq!(packet(&mut ctx, 1000).unwrap().len(), 564);
    ctx.adjust_bitrate_with_capacity(0, 700_000).unwrap();
    assert_eq!(ctx.lossless_status(), 0);
    assert!(ctx.last_bitrate() <= 500);
    for _ in 0..8 {
        let wire = packet(&mut ctx, 1000).unwrap();
        assert!(wire.len() <= 1000);
    }
}

#[test]
fn capacity_hybrid_demotes_tiers_without_exceeding_frame_budget() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
    for _ in 0..301 {
        ctx.adjust_bitrate_with_capacity(0, 1_102_400).unwrap();
    }
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1100, 1));
    ctx.adjust_bitrate_with_capacity(0, 1_001_600).unwrap();
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1000, 1));
    for _ in 0..400 {
        ctx.adjust_bitrate_with_capacity(0, 1_001_600).unwrap();
        assert!(ctx.last_bitrate() <= 1000);
    }
    ctx.adjust_bitrate_with_capacity(0, 902_400).unwrap();
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (900, 1));
    assert_eq!(packet(&mut ctx, 1000).unwrap().len(), 564);
    let status = (ctx.last_bitrate(), ctx.lossless_status());
    assert!(ctx.adjust_bitrate_with_capacity(0, 1).is_err());
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), status);
}

#[test]
fn capacity_recovery_waits_after_a_queued_lossless_demotion() {
    let run = |before_flush| {
        let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1200, true);
        for _ in 0..301 {
            ctx.adjust_bitrate_with_capacity(0, 902_400).unwrap();
        }
        assert!(packet(&mut ctx, 1200).unwrap().is_empty());
        ctx.adjust_bitrate_with_capacity(0, 323_200).unwrap();
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (320, 1));

        if before_flush {
            ctx.adjust_bitrate_with_capacity(12, 1_102_400).unwrap();
        }
        let old = packet(&mut ctx, 1200).unwrap();
        assert_eq!(old.len(), 1128);
        if !before_flush {
            ctx.adjust_bitrate_with_capacity(12, 1_102_400).unwrap();
        }
        assert_eq!(ctx.last_bitrate(), 320);
        for _ in 0..3 {
            assert!(packet(&mut ctx, 1200).unwrap().is_empty());
        }
        let new = packet(&mut ctx, 1200).unwrap();
        assert_eq!((ctx.lossless_status(), new.len()), (0, 808));
        for _ in 0..100 {
            ctx.adjust_bitrate_with_capacity(0, 1_102_400).unwrap();
            assert_eq!(ctx.last_bitrate(), 320);
        }
        ctx.adjust_bitrate_with_capacity(0, 1_102_400).unwrap();
        assert_eq!(ctx.last_bitrate(), 500);
        (old, new)
    };
    assert_eq!(run(true), run(false));
}

#[test]
fn capacity_hybrid_rejects_raw_mode_before_mutating_the_rate() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
    ctx.set_lossless_raw_enable(true).unwrap();
    let before = ctx.last_bitrate();
    assert!(ctx.adjust_bitrate_with_capacity(0, 640_000).is_err());
    assert_eq!(ctx.last_bitrate(), before);
}

#[test]
fn capacity_hybrid_cancels_pending_promotion_without_stranding_pcm() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
    for _ in 0..300 {
        ctx.adjust_bitrate_with_capacity(0, 1_102_400).unwrap();
    }
    assert!(packet(&mut ctx, 1000).unwrap().is_empty());
    ctx.adjust_bitrate_with_capacity(0, 1_102_400).unwrap();
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1100, 0));
    ctx.adjust_bitrate_with_capacity(0, 402_000).unwrap();
    assert!(ctx.last_bitrate() < 400);
    assert!(packet(&mut ctx, 1000).unwrap().is_empty());
    assert_eq!(packet(&mut ctx, 1000).unwrap().len(), 756);
    assert_eq!(ctx.lossless_status(), 0);
}

#[test]
fn capacity_lossy_accepts_inert_raw_configuration() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
    ctx.set_lossless_raw_enable(true).unwrap();
    ctx.adjust_bitrate_with_capacity(0, 323_200).unwrap();
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (320, 0));
    assert!(packet(&mut ctx, 665).unwrap().is_empty());
    assert!(packet(&mut ctx, 665).unwrap().is_empty());
    assert_eq!(packet(&mut ctx, 665).unwrap().len(), 606);
}

#[test]
fn capacity_hybrid_trace_fits_actual_packets_and_preserves_exact_channels() {
    for bits in [16, 24] {
        let mtu = 1392;
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(
            48_000,
            bits,
            LHDC_QUALITY_AUTO,
            LHDC_FRAME_5MS,
            mtu,
            LHDC_ENC_INTERVAL_20MS,
            true,
        )
        .unwrap();
        let params = StreamParams {
            sr: 48_000,
            bps: bits,
            interval: 50,
            raw_mode: false,
            lossless_enable: true,
        };
        let pcm = vec![0; 480];
        let packed = pack_pcm(&pcm, bits);
        let mut out = vec![0; mtu as usize];
        let (mut lossy_frames, mut exact_frames) = (0, 0);
        for (ticks, capacity, queue) in [
            (180, 640_000, 0),
            (2, 1_800_000, 0),
            (148, 1_100_000, 0),
            (330, 1_800_000, 0),
            (5, 1_800_000, 12),
            (360, 1_800_000, 0),
            (52, 1_602_000, 0),
            (20, 780_000, 0),
            (20, 323_200, 0),
        ] {
            for _ in 0..ticks {
                ctx.adjust_bitrate_with_capacity(queue, capacity).unwrap();
                // Start the capacity tick at a packet boundary so no previous
                // frame was already queued under a different capacity estimate.
                let (mut bytes, mut n) = (0, 0);
                for _ in 0..4 {
                    ctx.enc_process(&packed, &mut out, &mut bytes, &mut n)
                        .unwrap();
                    if n > 0 {
                        break;
                    }
                }
                assert!(n > 0 && bytes <= mtu);
                assert!(u64::from(bytes) * 1600 <= u64::from(n) * u64::from(capacity));
                let decoded = decode_packet(&out[..bytes as usize], n as usize, &params).unwrap();
                for f in decoded {
                    if f.channels.iter().all(|ch| ch.pcm.is_some()) {
                        assert!(f
                            .channels
                            .iter()
                            .all(|ch| ch.pcm.as_deref() == Some(&pcm[..240])));
                        exact_frames += 1;
                    } else {
                        lossy_frames += 1;
                    }
                }
            }
        }
        assert!(lossy_frames > 0 && exact_frames > 0, "depth={bits}");
    }
}

#[test]
fn capacity_hybrid_96k_preserves_extended_header_and_demotes_below_high() {
    let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
    ctx.init_encoder_ex(
        96_000,
        24,
        LHDC_QUALITY_AUTO,
        LHDC_FRAME_5MS,
        2200,
        LHDC_ENC_INTERVAL_20MS,
        true,
    )
    .unwrap();
    let params = StreamParams {
        sr: 96_000,
        bps: 24,
        interval: 50,
        raw_mode: false,
        lossless_enable: true,
    };
    let pcm = pack_pcm(&[1234, -227].repeat(480), 24);
    let mut out = [0; 2200];
    for _ in 0..301 {
        ctx.adjust_bitrate_with_capacity(0, 3_302_400).unwrap();
    }
    for (cap, kbps, expected) in [(3_302_400, 3300, 2064), (2_700_800, 2700, 1688)] {
        ctx.adjust_bitrate_with_capacity(0, cap).unwrap();
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (kbps, 1));
        let (mut bytes, mut n) = (0, 0);
        ctx.enc_process(&pcm, &mut out, &mut bytes, &mut n).unwrap();
        assert_eq!((bytes, n), (expected, 1));
        let frame = decode_frame(&out[..bytes as usize], &params).unwrap();
        assert_eq!(frame.channels[0].pcm.as_deref(), Some(&[1234; 480][..]));
        assert_eq!(frame.channels[1].pcm.as_deref(), Some(&[-227; 480][..]));
    }
    ctx.adjust_bitrate_with_capacity(0, 2_700_799).unwrap();
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (400, 0));
}

#[test]
fn compressed_vbr_changes_tiers_from_observed_frames_with_or_without_capacity() {
    for budgeted in [false, true] {
        let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
        let tick = |ctx: &mut Context| {
            if budgeted {
                ctx.adjust_bitrate_with_capacity(0, 1_203_200).unwrap()
            } else {
                ctx.adjust_bitrate(0).unwrap()
            }
        };
        for _ in 0..301 {
            tick(&mut ctx);
        }
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1100, 1));
        let silence = pack_pcm(&[0; 480], 16);
        let noise = pack_pcm(&white_noise(1, 240, 16, 0x4848), 16);
        let mut out = [0; 1000];
        let (mut bytes, mut n) = (0, 0);
        for _ in 0..99 {
            ctx.enc_process(&silence, &mut out, &mut bytes, &mut n)
                .unwrap();
            tick(&mut ctx);
            assert_eq!(ctx.last_bitrate(), 1100);
        }
        ctx.enc_process(&silence, &mut out, &mut bytes, &mut n)
            .unwrap();
        tick(&mut ctx);
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1200, 1));
        for _ in 0..100 {
            ctx.enc_process(&silence, &mut out, &mut bytes, &mut n)
                .unwrap();
            tick(&mut ctx);
        }
        assert_eq!(ctx.last_bitrate(), if budgeted { 1200 } else { 1300 });
        for _ in 0..100 {
            ctx.enc_process(&noise, &mut out, &mut bytes, &mut n)
                .unwrap();
            tick(&mut ctx);
        }
        assert_eq!(ctx.last_bitrate(), if budgeted { 1100 } else { 1200 });
        assert_eq!(ctx.lossless_status(), 1);
    }
}

#[test]
fn capacity_hybrid_promotion_uses_lowest_confirmed_ceiling() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
    for _ in 0..299 {
        ctx.adjust_bitrate_with_capacity(0, 1_102_400).unwrap();
    }
    ctx.adjust_bitrate_with_capacity(0, 902_400).unwrap();
    assert_eq!(ctx.lossless_status(), 0);
    ctx.adjust_bitrate_with_capacity(0, 1_102_400).unwrap();
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (900, 1));
    assert_eq!(packet(&mut ctx, 1000).unwrap().len(), 564);
}

#[test]
fn capacity_hybrid_uses_lossy_headroom_when_capacity_crosses_high() {
    for (sr, bits, mtu, high_capacity, lossy_kbps, lossy_bytes, high_kbps, high_bytes) in [
        (44100, 16, 1000, 902_580, 897, 612, 900, 614),
        (44100, 24, 1000, 1_352_400, 1347, 918, 1350, 920),
        (48000, 16, 1000, 902_400, 896, 562, 900, 564),
        (48000, 24, 1000, 1_350_400, 1344, 842, 1350, 844),
        (96000, 24, 2200, 2_700_800, 2694, 1686, 2700, 1688),
    ] {
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(sr, bits, LHDC_QUALITY_AUTO, LHDC_FRAME_5MS, mtu, 10, true)
            .unwrap();
        let params = StreamParams::new(sr, bits, false);
        let pcm = vec![0; params.n() * 2 * (bits as usize / 8)];
        let mut out = [0; 2200];
        let mut check_packet = |ctx: &mut Context, kbps, status, frame_bytes| {
            let (mut bytes, mut frames) = (0, 0);
            ctx.enc_process(&pcm, &mut out, &mut bytes, &mut frames)
                .unwrap();
            assert_eq!(
                (ctx.last_bitrate(), ctx.lossless_status(), bytes, frames),
                (kbps, status, frame_bytes, 1),
                "{sr} Hz, {bits} bits"
            );
            let frame = decode_frame(&out[..bytes as usize], &params).unwrap();
            if status == 0 {
                assert!(frame.all_lossy());
            } else {
                assert!(frame.all_lossless());
            }
        };
        for _ in 0..350 {
            ctx.adjust_bitrate_with_capacity(0, high_capacity - 1)
                .unwrap();
            ctx.adjust_bitrate_with_capacity(0, high_capacity).unwrap();
            assert_eq!(ctx.lossless_status(), 0);
        }
        for capacity in [high_capacity, high_capacity - 1] {
            ctx.adjust_bitrate_with_capacity(0, capacity).unwrap();
            check_packet(&mut ctx, lossy_kbps, 0, lossy_bytes);
        }
        for _ in 0..300 {
            ctx.adjust_bitrate_with_capacity(0, high_capacity).unwrap();
            assert_eq!(ctx.lossless_status(), 0);
        }
        check_packet(&mut ctx, lossy_kbps, 0, lossy_bytes);
        ctx.adjust_bitrate_with_capacity(0, high_capacity).unwrap();
        if sr == 44100 {
            check_packet(&mut ctx, lossy_kbps, 0, lossy_bytes);
        } else {
            check_packet(&mut ctx, high_kbps, 1, high_bytes);
        }
    }
}

#[test]
fn capacity_hybrid_spike_restarts_promotion_with_a_fresh_ceiling() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
    for _ in 0..300 {
        ctx.adjust_bitrate_with_capacity(0, 902_400).unwrap();
    }
    ctx.adjust_bitrate_with_capacity(1, 902_400).unwrap();
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (400, 0));
    for _ in 0..300 {
        ctx.adjust_bitrate_with_capacity(0, 1_102_400).unwrap();
    }
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (400, 0));
    ctx.adjust_bitrate_with_capacity(0, 1_102_400).unwrap();
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1100, 1));
}

#[test]
fn capacity_hybrid_filters_a_spike_and_demotes_at_full_backlog_window() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
    for _ in 0..301 {
        ctx.adjust_bitrate_with_capacity(0, 1_102_400).unwrap();
    }
    for q in [u32::MAX, 0, 0, 0, 0, 5, 5, 5, 5, 0] {
        ctx.adjust_bitrate_with_capacity(q, 1_102_400).unwrap();
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1100, 1));
    }
    for q in [6, 6, 6, 6] {
        ctx.adjust_bitrate_with_capacity(q, 1_102_400).unwrap();
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1100, 1));
    }
    ctx.adjust_bitrate_with_capacity(0, 1_102_400).unwrap();
    assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (400, 0));
}

#[test]
fn capacity_change_preserves_partial_packet() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
    ctx.adjust_bitrate_with_capacity(0, 403_200).unwrap();
    assert!(packet(&mut ctx, 665).unwrap().is_empty());
    ctx.adjust_bitrate_with_capacity(0, 323_200).unwrap();
    assert_eq!(packet(&mut ctx, 665).unwrap().len(), 504);
    assert!(packet(&mut ctx, 665).unwrap().is_empty());
    assert!(packet(&mut ctx, 665).unwrap().is_empty());
    assert_eq!(packet(&mut ctx, 665).unwrap().len(), 606);
}

#[test]
fn capacity_reaches_the_highest_negotiated_tier() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
    for _ in 0..1200 {
        ctx.adjust_bitrate_with_capacity(0, 1_001_600).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 1000);
    assert_eq!(packet(&mut ctx, 665).unwrap().len(), 626);
    ctx.adjust_bitrate_with_capacity(0, 1_001_599).unwrap();
    assert_eq!(packet(&mut ctx, 665).unwrap().len(), 624);
    ctx.adjust_bitrate_with_capacity(0, 902_400).unwrap();
    assert_eq!(ctx.last_bitrate(), 900);
    assert_eq!(packet(&mut ctx, 665).unwrap().len(), 564);
    ctx.set_max_bitrate_inx(6).unwrap();
    for _ in 0..610 {
        ctx.adjust_bitrate_with_capacity(0, u32::MAX).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 500);
}

#[test]
fn capacity_recovers_below_the_queue_only_floor() {
    for rate in [96000, 192000] {
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(
            rate,
            16,
            LHDC_QUALITY_AUTO,
            LHDC_FRAME_5MS,
            665,
            LHDC_ENC_INTERVAL_20MS,
            false,
        )
        .unwrap();
        ctx.adjust_bitrate_with_capacity(0, 67_200).unwrap();
        assert_eq!(ctx.last_bitrate(), 64);
        for _ in 0..610 {
            ctx.adjust_bitrate_with_capacity(0, 195_200).unwrap();
        }
        assert_eq!(ctx.last_bitrate(), 192);
    }
}

#[test]
fn capacity_uses_the_gap_below_high_quality() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
    for _ in 0..1200 {
        ctx.adjust_bitrate_with_capacity(0, 780_000).unwrap();
    }
    // 487 whole bytes, minus two for the header, split evenly between channels.
    assert_eq!(packet(&mut ctx, 665).unwrap().len(), 486);
    assert_eq!(ctx.last_bitrate(), 774);
    ctx.adjust_bitrate_with_capacity(0, 640_000).unwrap();
    assert_eq!(packet(&mut ctx, 665).unwrap().len(), 400);
    for _ in 0..100 {
        ctx.adjust_bitrate_with_capacity(0, 900_000).unwrap();
    }
    assert_eq!(packet(&mut ctx, 665).unwrap().len(), 400);
    for _ in 0..300 {
        ctx.adjust_bitrate_with_capacity(0, 902_400).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 900);
    for _ in 0..5 {
        ctx.adjust_bitrate_with_capacity(12, 780_000).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 160);
}

#[test]
fn capacity_respects_mtu_and_negotiated_limit_in_the_gap() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 487, false);
    for _ in 0..1200 {
        ctx.adjust_bitrate_with_capacity(0, u32::MAX).unwrap();
    }
    assert_eq!(packet(&mut ctx, 487).unwrap().len(), 486);
    ctx.set_max_bitrate_inx(6).unwrap();
    for _ in 0..610 {
        ctx.adjust_bitrate_with_capacity(0, 780_000).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 500);
    assert_eq!(packet(&mut ctx, 487).unwrap().len(), 314);
}

#[test]
fn capacity_fits_even_frames_at_each_sample_rate() {
    for rate in [44100, 48000, 96000, 192000] {
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(
            rate,
            16,
            LHDC_QUALITY_AUTO,
            LHDC_FRAME_5MS,
            665,
            LHDC_ENC_INTERVAL_20MS,
            false,
        )
        .unwrap();
        let samples = if rate == 44100 { 240 } else { rate / 200 };
        let pcm = vec![0; samples as usize * 4];
        for bytes in [534, 533, 473, 418, 367] {
            let capacity = bytes * 8 * rate / samples;
            for _ in 0..610 {
                ctx.adjust_bitrate_with_capacity(0, capacity).unwrap();
            }
            let mut out = [0; 665];
            let (mut size, mut frames) = (0, 0);
            ctx.enc_process(&pcm, &mut out, &mut size, &mut frames)
                .unwrap();
            assert_eq!(frames, 1);
            assert_eq!(size, bytes & !1, "{rate} Hz, {capacity} bps");
        }
    }
}

#[test]
fn falling_capacity_does_not_hide_a_backlog() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
    for _ in 0..1200 {
        ctx.adjust_bitrate_with_capacity(0, 880_000).unwrap();
    }
    for capacity in [
        850_000, 840_000, 830_000, 820_000, 810_000, 800_000, 790_000, 780_000,
    ] {
        ctx.adjust_bitrate_with_capacity(12, capacity).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 160);
}

#[test]
fn capacity_recovery_counts_headroom_instead_of_time_at_the_limit() {
    for duration in [1, 110, 300, 350] {
        let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
        for _ in 0..900 {
            ctx.adjust_bitrate_with_capacity(0, 780_000).unwrap();
        }
        for _ in 0..duration {
            ctx.adjust_bitrate_with_capacity(0, 600_000).unwrap();
        }
        for _ in 0..100 {
            ctx.adjust_bitrate_with_capacity(0, 780_000).unwrap();
            assert_eq!(ctx.last_bitrate(), 595);
        }
        ctx.adjust_bitrate_with_capacity(0, 780_000).unwrap();
        assert_eq!(ctx.last_bitrate(), 774, "dip lasted {duration} ticks");
    }
}

#[test]
fn capacity_recovery_waits_for_a_clear_queue_and_ignores_small_spikes() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
    for _ in 0..900 {
        ctx.adjust_bitrate_with_capacity(0, 780_000).unwrap();
    }
    for _ in 0..200 {
        ctx.adjust_bitrate_with_capacity(0, 800_000).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 774);
    ctx.adjust_bitrate_with_capacity(1, 900_000).unwrap();
    assert_eq!(ctx.last_bitrate(), 774);
    for _ in 0..100 {
        ctx.adjust_bitrate_with_capacity(0, 900_000).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 774);
    ctx.adjust_bitrate_with_capacity(0, 900_000).unwrap();
    assert_eq!(ctx.last_bitrate(), 896);
}

#[test]
fn capacity_recovery_does_not_skip_the_mid_tier() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
    for _ in 0..610 {
        ctx.adjust_bitrate_with_capacity(0, 502_400).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 500);
    for _ in 0..299 {
        ctx.adjust_bitrate_with_capacity(0, 780_000).unwrap();
        assert_eq!(ctx.last_bitrate(), 500);
    }
    ctx.adjust_bitrate_with_capacity(0, 780_000).unwrap();
    assert_eq!(ctx.last_bitrate(), 500);
    ctx.adjust_bitrate_with_capacity(0, 780_000).unwrap();
    assert_eq!(ctx.last_bitrate(), 774);
}

#[test]
fn capacity_auto_tracks_each_stereo_frame_size() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1005, false);
    for _ in 0..3000 {
        ctx.adjust_bitrate_with_capacity(0, u32::MAX).unwrap();
    }
    for pairs in (21..=438u32).rev() {
        let capacity = pairs * 3200 + 3199;
        ctx.adjust_bitrate_with_capacity(0, capacity).unwrap();
        let mut frames = 0;
        let mut bytes = 0;
        let mut out = [0; 1005];
        for _ in 0..4 {
            ctx.enc_process(&[0; 960], &mut out, &mut bytes, &mut frames)
                .unwrap();
            if frames != 0 {
                break;
            }
        }
        assert!(frames > 0);
        assert_eq!(bytes, 2 * pairs * frames, "budget {capacity}");
    }
}

#[test]
fn queue_auto_probes_between_tiers_up_to_the_mtu() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
    let mut rates = Vec::new();
    for _ in 0..2400 {
        ctx.adjust_bitrate(0).unwrap();
        rates.push(ctx.last_bitrate());
    }
    assert!(rates.windows(2).all(|pair| pair[0] <= pair[1]));
    for (lo, hi) in [(400, 500), (500, 900), (900, 1000), (1000, 1060)] {
        assert!(rates.iter().any(|&r| lo < r && r < hi), "{lo}..{hi}");
    }
    assert_eq!(packet(&mut ctx, 665).unwrap().len(), 664);
    for _ in 0..5 {
        ctx.adjust_bitrate(1).unwrap();
    }
    assert!((800..900).contains(&ctx.last_bitrate()));
    for _ in 0..5 {
        ctx.adjust_bitrate(12).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 160);
}

#[test]
fn queue_auto_visits_each_frame_size_and_honors_caps() {
    for rate in [44100, 48000, 96000, 192000] {
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(
            rate,
            16,
            LHDC_QUALITY_AUTO,
            LHDC_FRAME_5MS,
            665,
            LHDC_ENC_INTERVAL_20MS,
            false,
        )
        .unwrap();
        ctx.set_min_bitrate_inx(3).unwrap();
        ctx.set_max_bitrate_inx(7).unwrap();
        for _ in 0..5 {
            ctx.adjust_bitrate(20).unwrap();
        }
        let samples = if rate == 44100 { 240 } else { rate / 200 };
        let pcm = vec![0; samples as usize * 4];
        let mut out = [0; 665];
        let mut previous = 0;
        for _ in 0..2600 {
            ctx.adjust_bitrate(0).unwrap();
            let (mut bytes, mut frames) = (0, 0);
            ctx.enc_process(&pcm, &mut out, &mut bytes, &mut frames)
                .unwrap();
            if frames == 0 {
                continue;
            }
            let frame = bytes / frames;
            if previous != 0 {
                assert!(
                    frame == previous || frame == previous + 2,
                    "{rate}: {previous} -> {frame}"
                );
            }
            previous = frame;
        }
        assert_eq!(ctx.last_bitrate(), 900);
        assert_eq!(previous, 2 + 2 * (900_000 * samples / (16 * rate)));
        assert_eq!(ctx.lossless_status(), 0);
    }
}

#[test]
fn auto_mtu_change_keeps_intermediate_targets_that_fit() {
    for lossless in [false, true] {
        let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1005, lossless);
        if lossless {
            for _ in 0..301 {
                ctx.adjust_bitrate_with_capacity(0, 1_102_400).unwrap();
            }
            assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1100, 1));
            assert_eq!(packet(&mut ctx, 1005).unwrap().len(), 688);
        }
        for _ in 0..910 {
            ctx.adjust_bitrate_with_capacity(0, 780_000).unwrap();
        }
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (774, 0));
        ctx.set_current_mtu(530).unwrap();
        assert_eq!(packet(&mut ctx, 530).unwrap().len(), 486);
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (774, 0));
        ctx.set_current_mtu(431).unwrap();
        assert_eq!(packet(&mut ctx, 431).unwrap().len(), 430);
    }
}

#[test]
fn mtu_updates_finish_partial_hybrid_packets_before_changing_format() {
    let params = StreamParams::new(48_000, 16, false);
    let mut out = [0; 2504];
    let mut encode = |ctx: &mut Context, value: i32| {
        let pcm = pack_pcm(&[value, -value].repeat(240), 16);
        let (mut bytes, mut frames) = (0, 0);
        ctx.enc_process(&pcm, &mut out, &mut bytes, &mut frames)
            .unwrap();
        (frames, out[..bytes as usize].to_vec())
    };

    for (old_mtu, new_mtu) in [(1252, 2504), (2504, 1252)] {
        let mut ctx = packet_context(LHDC_QUALITY_AUTO, old_mtu, true);
        ctx.set_min_bitrate_inx(4).unwrap();
        ctx.set_max_bitrate_inx(8).unwrap();
        for _ in 0..301 {
            ctx.adjust_bitrate_with_capacity(0, 1_403_200).unwrap();
        }
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1000, 1));
        assert_eq!(encode(&mut ctx, 17), (0, vec![]));
        assert!(ctx.set_current_mtu(1251).is_err());
        assert!(ctx.adjust_bitrate_with_capacity(12, 323_199).is_err());
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (1000, 1));
        ctx.adjust_bitrate_with_capacity(0, 323_200).unwrap();
        assert_eq!((ctx.last_bitrate(), ctx.lossless_status()), (320, 1));
        ctx.set_current_mtu(new_mtu).unwrap();
        let (n, wire) = encode(&mut ctx, 19);
        assert_eq!((n, wire.len()), (2, 1252), "{old_mtu} -> {new_mtu}");
        for (frame, sample) in decode_packet(&wire, 2, &params)
            .unwrap()
            .iter()
            .zip([17, 19])
        {
            assert_eq!(frame.channels[0].pcm.as_deref(), Some(&[sample; 240][..]));
            assert_eq!(frame.channels[1].pcm.as_deref(), Some(&[-sample; 240][..]));
        }
        for _ in 0..3 {
            assert_eq!(encode(&mut ctx, 0), (0, vec![]));
        }
        let (n, wire) = encode(&mut ctx, 0);
        assert_eq!((n, wire.len()), (4, 808));
        assert!(decode_packet(&wire, 4, &params)
            .unwrap()
            .iter()
            .all(|f| f.all_lossy()));
    }

    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, true);
    for _ in 0..300 {
        ctx.adjust_bitrate_with_capacity(0, 902_400).unwrap();
    }
    assert_eq!(encode(&mut ctx, 0), (0, vec![]));
    ctx.adjust_bitrate_with_capacity(0, 902_400).unwrap();
    ctx.set_current_mtu(1130).unwrap();
    let (n, wire) = encode(&mut ctx, 0);
    assert_eq!((n, wire.len()), (2, 504));
    assert!(decode_packet(&wire, 2, &params)
        .unwrap()
        .iter()
        .all(|f| f.all_lossy()));
    assert_eq!(encode(&mut ctx, 0), (0, vec![]));
    let (n, wire) = encode(&mut ctx, 0);
    assert_eq!((n, wire.len()), (2, 1128));
    for frame in decode_packet(&wire, 2, &params).unwrap() {
        assert!(frame
            .channels
            .iter()
            .all(|ch| ch.pcm.as_deref() == Some(&[0; 240][..])));
    }
}

#[test]
fn queue_auto_never_drops_below_the_negotiated_minimum() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
    ctx.set_min_bitrate_inx(4).unwrap();
    for _ in 0..10 {
        ctx.adjust_bitrate(12).unwrap();
        assert!(ctx.last_bitrate() >= 320);
    }
    assert_eq!(ctx.last_bitrate(), 320);
    assert!(ctx.adjust_bitrate_with_capacity(0, 323_199).is_err());
    assert_eq!(ctx.last_bitrate(), 320);
}

/// Optional observations of this fixed 48 kHz, stereo, RAW-disabled run only.
#[derive(Default)]
struct HybridMusicDiagnostics {
    previous_tail: Option<[[i32; 96]; 2]>,
    previous_lossy: [bool; 2],
    lanes: [u64; 3],    // mode 0, mode 1, lossy
    packet: [usize; 2], // min, max
    width: [usize; 2],
}

impl HybridMusicDiagnostics {
    fn observe(
        &mut self,
        frame: &DecodedFrame,
        packet_bytes: usize,
        samples: &[i32],
    ) -> Result<(), (usize, &'static str)> {
        let mut lanes = [0; 3];
        let mut lossy = [false; 2];
        for (lane, channel) in frame.channels.iter().enumerate() {
            match channel.kind {
                ChannelKind::Lossless { lpc_mode: 0, .. } => lanes[0] += 1,
                ChannelKind::Lossless { lpc_mode: 1, .. } => {
                    let Some(tail) = self
                        .previous_tail
                        .as_ref()
                        .filter(|_| self.previous_lossy[lane])
                    else {
                        return Err((lane, "mode 1 without a preceding lossy lane"));
                    };
                    let expected = expected_prefix(&tail[lane]);
                    if !channel
                        .block
                        .as_ref()
                        .is_some_and(|block| block.len() == 240 + 96 && block[..96] == expected)
                    {
                        return Err((lane, "mode 1 source prefix mismatch"));
                    }
                    lanes[1] += 1;
                }
                ChannelKind::Lossy => {
                    lossy[lane] = true;
                    lanes[2] += 1;
                }
                _ => return Err((lane, "unexpected channel kind in RAW-disabled run")),
            }
        }
        if self.previous_tail.is_none() {
            self.packet = [packet_bytes; 2];
            self.width = [frame.ch_len; 2];
        } else {
            self.packet = [
                self.packet[0].min(packet_bytes),
                self.packet[1].max(packet_bytes),
            ];
            self.width = [
                self.width[0].min(frame.ch_len),
                self.width[1].max(frame.ch_len),
            ];
        }
        for (total, observed) in self.lanes.iter_mut().zip(lanes) {
            *total += observed;
        }
        self.previous_lossy = lossy;
        self.previous_tail = Some(std::array::from_fn(|lane| {
            std::array::from_fn(|i| samples[2 * (240 - 96 + i) + lane])
        }));
        Ok(())
    }

    fn summary(
        &self,
        bits: u32,
        mtu: u32,
        frames: u64,
        packet_bytes: u64,
        src_tail_bytes: usize,
    ) -> String {
        assert_eq!(self.lanes.iter().sum::<u64>(), 2 * frames);
        format!(
            "# lhdc_hybrid_diag_v1 bits={bits} mtu={mtu} frames={frames} packet_min={} packet_max={} \
             packet_bytes={packet_bytes} ch_width_min={} ch_width_max={} src_tail_bytes={src_tail_bytes} \
             mode0_lanes={} mode1_lanes={} lossy_lanes={} raw_enabled=0 raw_lanes=0 mode1_prefix_samples={}",
            self.packet[0], self.packet[1], self.width[0], self.width[1],
            self.lanes[0], self.lanes[1], self.lanes[2], self.lanes[1] * 96,
        )
    }
}

#[test]
fn reference_mode1_prefix_matches_s24_near_a_rounding_boundary() {
    use common::ref_decoder::{decode_lossless_channel, unscramble};

    let params = StreamParams::new(48000, 24, false);
    let mut enc = LosslessEncoder::new(LosslessConfig {
        sample_rate: 48000,
        bits_per_sample: 24,
        interval: 50,
        effort: CompressionEffort::Standard,
    })
    .unwrap();
    let mut previous = [0; 240];
    previous[144 + 35] = 534_242;
    previous[144 + 60] = -220_704;
    enc.record_lossy_fallback(0, &previous).unwrap();
    let mut channel = [0; 656];
    enc.encode_channel(0, &[0; 240], &mut channel).unwrap();
    let decoded = decode_lossless_channel(&unscramble(&channel), &params)
        .unwrap()
        .unwrap();
    assert!(matches!(
        decoded.kind,
        ChannelKind::Lossless { lpc_mode: 1, .. }
    ));
    let prefix = expected_prefix(&previous[144..]);
    let block = decoded.block.unwrap();
    // At index 60, the previous square-first oracle rounded to a different
    // integer on x86_64. Compare to the wire, not a platform-specific tie.
    assert_eq!(block[60], prefix[60]);
    assert_eq!(&block[..96], &prefix);
    assert_eq!(&block[96..], &[0; 240]);
}

#[test]
fn hybrid_music_diagnostics_check_same_lane_source_prefix() {
    use lhdcv5::lhdc_api::{LHDC_ENC_INTERVAL_10MS, LHDC_QUALITY_LOW};

    let shape = [0, 32, 48, 64, 48, 32, 0, -32, -48, -64, -48, -32];
    for (bits, impulse, amp, width, late) in [
        (16, 25_000, 1, 437, -588),
        (24, 6_400_000, 4, 656, -150_584),
    ] {
        let n = 240;
        let mtu = 2 + 2 * width;
        let params = StreamParams::new(48000, bits, false);
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder(
            48000,
            bits,
            LHDC_QUALITY_LOW,
            LHDC_FRAME_5MS,
            350,
            LHDC_ENC_INTERVAL_10MS,
        )
        .unwrap();
        let encode = |ctx: &mut Context, samples: &[i32]| {
            let mut out = vec![0; mtu as usize];
            let (mut bytes, mut n) = (0, 0);
            ctx.enc_process(&pack_pcm(samples, bits), &mut out, &mut bytes, &mut n)
                .unwrap();
            assert_eq!(n, 1);
            let frame = decode_packet(&out[..bytes as usize], 1, &params)
                .unwrap()
                .remove(0);
            (frame, bytes as usize)
        };

        // Left has an early, mandatory warmup overflow; right has a legal
        // shorter predictor and an exact nonzero mode-1 overlap.
        let mut previous = vec![0; 2 * n];
        previous[2 * (n - 1 - 2)] = impulse;
        previous[2 * (n - 1 - 7) + 1] = impulse;
        let (old, old_bytes) = encode(&mut ctx, &previous);
        assert!(old.all_lossy());
        ctx.set_current_mtu(mtu).unwrap();
        ctx.set_lossless_enable(true).unwrap();
        ctx.set_bitrate_bps(3200 * width).unwrap();

        let next: Vec<_> = (0..n)
            .flat_map(|i| [0, amp * shape[i % shape.len()]])
            .collect();
        let (mixed, mixed_bytes) = encode(&mut ctx, &next);
        assert_eq!(mixed.ch_len, width as usize);
        assert_eq!(mixed.channels[0].kind, ChannelKind::Lossy);
        let right = &mixed.channels[1];
        assert!(matches!(
            right.kind,
            ChannelKind::Lossless { lpc_mode: 1, .. }
        ));
        assert_eq!(right.block.as_ref().unwrap()[7], late);
        assert_eq!(
            right.pcm.as_deref(),
            Some(frame_ch(&next, n, 0, 1).as_slice())
        );

        let mut wrong = HybridMusicDiagnostics::default();
        assert_eq!(
            wrong.observe(&mixed, mixed_bytes, &next),
            Err((1, "mode 1 without a preceding lossy lane"))
        );
        let mut swapped = previous.clone();
        for pair in swapped.chunks_exact_mut(2) {
            pair.swap(0, 1);
        }
        wrong.observe(&old, old_bytes, &swapped).unwrap();
        assert_eq!(
            wrong.observe(&mixed, mixed_bytes, &next),
            Err((1, "mode 1 source prefix mismatch"))
        );
        assert_eq!(wrong.lanes, [0, 0, 2]);

        let mut stats = HybridMusicDiagnostics::default();
        stats.observe(&old, old_bytes, &previous).unwrap();
        stats.observe(&mixed, mixed_bytes, &next).unwrap();
        // Left was lossy but right was not; provenance is per lane.
        assert_eq!(
            stats.observe(&mixed, mixed_bytes, &next),
            Err((1, "mode 1 without a preceding lossy lane"))
        );
        let total_bytes = (old_bytes + mixed_bytes) as u64;
        let summary = stats.summary(bits, mtu, 2, total_bytes, 17);
        let expected = format!(
            "# lhdc_hybrid_diag_v1 bits={bits} mtu={mtu} frames=2 packet_min={old_bytes} packet_max={mixed_bytes} \
             packet_bytes={total_bytes} ch_width_min={} ch_width_max={width} src_tail_bytes=17 \
             mode0_lanes=0 mode1_lanes=1 lossy_lanes=3 raw_enabled=0 raw_lanes=0 mode1_prefix_samples=96",
            old.ch_len,
        );
        assert_eq!(summary, expected);

        let steady = [3; 480];
        let (follow, follow_bytes) = encode(&mut ctx, &steady);
        assert!(matches!(
            follow.channels[1].kind,
            ChannelKind::Lossless { lpc_mode: 0, .. }
        ));
        stats.observe(&follow, follow_bytes, &steady).unwrap();
        assert!(stats.lanes[0] > 0);
    }
}

#[test]
#[ignore = "set LHDC_TEST_PCM to a 48 kHz stereo s24le file"]
fn measure_hybrid_music() {
    let path = std::env::var_os("LHDC_TEST_PCM").expect("set LHDC_TEST_PCM");
    let raw = std::fs::read(path).expect("read packed stereo PCM");
    let frames = raw.chunks_exact(240 * 2 * 3);
    assert!(frames.len() > 0, "need at least one complete 5 ms frame");
    let diagnostics = std::env::var("LHDC_HYBRID_DIAGNOSTICS").as_deref() == Ok("1");
    println!("bits,mtu,frames,both_lossless,one_lossless,both_lossy,encoded_bps");
    for bits in [24, 16] {
        let params = StreamParams {
            sr: 48000,
            bps: bits,
            interval: 50,
            raw_mode: false,
            lossless_enable: true,
        };
        for mtu in [564, 626, 665, 1005, 1392] {
            let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
            ctx.init_encoder_ex(
                48000,
                bits,
                LHDC_QUALITY_HIGH5,
                LHDC_FRAME_5MS,
                mtu,
                LHDC_ENC_INTERVAL_20MS,
                true,
            )
            .unwrap();
            let mut out = vec![0; mtu as usize];
            let mut counts = [0u64; 3];
            let mut total_bytes = 0u64;
            let mut stats = diagnostics.then(HybridMusicDiagnostics::default);
            for (index, chunk) in frames.clone().enumerate() {
                let samples: Vec<_> = chunk
                    .chunks_exact(3)
                    .map(|s| i32::from_le_bytes([0, s[0], s[1], s[2]]) >> (32 - bits))
                    .collect();
                let pcm = pack_pcm(&samples, bits);
                let (mut bytes, mut n) = (0, 0);
                ctx.enc_process(&pcm, &mut out, &mut bytes, &mut n).unwrap();
                assert!(bytes <= mtu);
                // At HIGH5 each of these MTUs holds exactly one encoded frame.
                assert_eq!(n, 1);
                let decoded = decode_packet(&out[..bytes as usize], 1, &params).unwrap();
                let mut exact = 0;
                for (ch, channel) in decoded[0].channels.iter().enumerate() {
                    if let Some(reconstructed) = &channel.pcm {
                        assert_eq!(reconstructed.len(), 240);
                        for (i, &sample) in reconstructed.iter().enumerate() {
                            assert_eq!(
                                sample,
                                samples[2 * i + ch],
                                "frame {index}, channel {ch}, sample {i}"
                            );
                        }
                        exact += 1;
                    }
                }
                counts[exact] += 1;
                total_bytes += u64::from(bytes);
                if let Some(stats) = stats.as_mut() {
                    stats
                        .observe(&decoded[0], bytes as usize, &samples)
                        .unwrap_or_else(|(lane, reason)| {
                            panic!("frame {index}, channel {lane}: {reason}")
                        });
                }
            }
            let [lossy, mixed, both] = counts;
            let total = frames.len() as u64;
            let bps = total_bytes * 8 * 200 / total;
            println!("{bits},{mtu},{total},{both},{mixed},{lossy},{bps}");
            if let Some(stats) = stats {
                eprintln!(
                    "{}",
                    stats.summary(bits, mtu, total, total_bytes, frames.remainder().len())
                );
            }
        }
    }
}

#[test]
fn queue_auto_distinguishes_moderate_and_severe_congestion() {
    for (queue, expected) in [(2, 320), (3, 160)] {
        let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
        for _ in 0..5 {
            ctx.adjust_bitrate(queue).unwrap();
        }
        assert_eq!(ctx.last_bitrate(), expected);
    }
}

#[test]
fn auto_rejects_uninitialized_frame_size() {
    let mut params = lhdcv5::lhdc_api::lhdc_api_internal::Parameters::new(LHDC_VERSION_1).unwrap();
    params.quality_status = LHDC_QUALITY_AUTO;
    assert!(params.set_current_mtu(665).is_err());
}

#[test]
fn isolated_queue_spikes_do_not_collapse_lossy_auto() {
    for capacity in [None, Some(403_200)] {
        for position in 0..4 {
            let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
            for tick in 0..position + 5 {
                let queue = if tick == position { u32::MAX } else { 0 };
                if let Some(bps) = capacity {
                    ctx.adjust_bitrate_with_capacity(queue, bps).unwrap();
                } else {
                    ctx.adjust_bitrate(queue).unwrap();
                }
            }
            assert_eq!(ctx.last_bitrate(), 400);
        }
    }
}

#[test]
fn sustained_congestion_reacts_independently_of_idle_window_phase() {
    for idle in 0..4 {
        for (queue, expected) in [(1, 320), (2, 320), (3, 160), (u32::MAX, 160)] {
            let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
            for _ in 0..idle {
                ctx.adjust_bitrate(0).unwrap();
            }
            for _ in 0..5 {
                ctx.adjust_bitrate(queue).unwrap();
            }
            assert_eq!(ctx.last_bitrate(), expected);
        }
    }
}

#[test]
fn a_capacity_spike_cannot_borrow_the_small_increase_timer() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
    for _ in 0..900 {
        ctx.adjust_bitrate_with_capacity(0, 780_000).unwrap();
    }
    assert_eq!(ctx.last_bitrate(), 774);
    for _ in 0..200 {
        ctx.adjust_bitrate_with_capacity(0, 800_000).unwrap();
    }
    for _ in 0..2 {
        ctx.adjust_bitrate_with_capacity(0, 1_000_000).unwrap();
        assert_eq!(ctx.last_bitrate(), 774);
    }
    for _ in 0..99 {
        ctx.adjust_bitrate_with_capacity(0, 1_000_000).unwrap();
    }
    // A full interval of modest headroom only authorizes the modest increase.
    assert_eq!(packet(&mut ctx, 665).unwrap().len(), 500);
    ctx.adjust_bitrate_with_capacity(0, 640_000).unwrap();
    assert_eq!(packet(&mut ctx, 665).unwrap().len(), 400);
}

#[test]
fn capacity_recovery_starts_with_capacity_feedback() {
    let mut ctx = packet_context(LHDC_QUALITY_AUTO, 1000, true);
    ctx.set_bitrate_bps(774_400).unwrap();
    for _ in 0..200 {
        ctx.adjust_bitrate(0).unwrap();
    }
    for _ in 0..100 {
        ctx.adjust_bitrate_with_capacity(0, 880_000).unwrap();
        assert_eq!(ctx.last_bitrate(), 774);
    }
    ctx.adjust_bitrate_with_capacity(0, 880_000).unwrap();
    assert_eq!(ctx.last_bitrate(), 877);
}

#[test]
fn capacity_fast_recovery_ends_at_low() {
    for (budget, ticks) in [(323_200, 100), (403_200, 300)] {
        let mut ctx = packet_context(LHDC_QUALITY_AUTO, 665, false);
        ctx.adjust_bitrate_with_capacity(0, budget).unwrap();
        for _ in 0..ticks {
            ctx.adjust_bitrate_with_capacity(0, 502_400).unwrap();
            assert!(ctx.last_bitrate() < 500);
        }
        ctx.adjust_bitrate_with_capacity(0, 502_400).unwrap();
        assert_eq!(ctx.last_bitrate(), 500);
    }
}
