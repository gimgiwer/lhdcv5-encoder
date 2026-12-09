mod common;

use common::ref_decoder::{
    decode_frame, decode_packet, expected_prefix, ChannelKind, StreamParams,
};
use common::signals::{dc, frame_ch, impulse, silence, sine_mono, sine_stereo, white_noise};
use common::vectors::pack_pcm;
use lhdcv5::lhdc_api::{
    Context, LHDC_ENC_INTERVAL_20MS, LHDC_FRAME_5MS, LHDC_QUALITY_HIGH5, LHDC_VERSION_1,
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
