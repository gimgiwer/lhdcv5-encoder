mod common;

use common::ref_decoder::{decode_frame, ChannelKind, StreamParams};
use common::vectors::load_vectors;

#[test]
fn decode_all_36_oracle_vectors_bit_exact() {
    let vectors = load_vectors();
    assert_eq!(vectors.len(), 36, "expected 36 oracle vectors in manifest");

    let mut total_frames = 0usize;
    let mut lossless_frames = 0usize;
    let mut raw_frames = 0usize;
    let mut lossy_frames = 0usize;

    for v in &vectors {
        let sum_sizes: usize = v.frame_sizes.iter().sum();
        assert_eq!(
            sum_sizes,
            v.encoded.len(),
            "{}: frame_sizes sum != encoded len",
            v.name()
        );

        let params = StreamParams {
            sr: v.sr,
            bps: v.bits,
            interval: v.interval,
            raw_mode: v.lossless_raw,
            lossless_enable: v.lossless_status,
        };

        for fidx in 0..v.frame_sizes.len() {
            total_frames += 1;
            let frame = v.frame_bytes(fidx);
            let decoded = decode_frame(frame, &params)
                .unwrap_or_else(|e| panic!("{} frame {}: decode error: {}", v.name(), fidx, e));

            assert_eq!(decoded.channels.len(), 2);

            if v.mode.starts_with("lossy_") {
                assert!(
                    decoded.all_lossy(),
                    "{} f{}: expected LOSSY, got {:?}",
                    v.name(),
                    fidx,
                    decoded.channels.iter().map(|c| &c.kind).collect::<Vec<_>>()
                );
                lossy_frames += 1;
            } else if v.mode == "lless_48k_16b" || v.mode == "lless_48k_24b" {
                if v.signal == "white_noise" {
                    assert!(
                        decoded.all_lossy(),
                        "{} f{}: expected hybrid LOSSY fallback for white_noise",
                        v.name(),
                        fidx
                    );
                    lossy_frames += 1;
                } else {
                    assert!(
                        decoded.all_lossless(),
                        "{} f{}: expected LOSSLESS, got {:?}",
                        v.name(),
                        fidx,
                        decoded.channels.iter().map(|c| &c.kind).collect::<Vec<_>>()
                    );
                    for ch in 0..2 {
                        let dec_pcm = decoded.channels[ch].pcm.as_deref().unwrap();
                        let ref_pcm = v.frame_pcm(fidx, ch);
                        let max_err = dec_pcm
                            .iter()
                            .zip(ref_pcm.iter())
                            .map(|(a, b)| (a - b).abs())
                            .max()
                            .unwrap_or(0);
                        assert_eq!(
                            max_err,
                            0,
                            "{} f{} ch{}: non-zero max_abs_err={}",
                            v.name(),
                            fidx,
                            ch,
                            max_err
                        );
                        assert_eq!(
                            dec_pcm,
                            ref_pcm.as_slice(),
                            "{} f{} ch{} mismatch",
                            v.name(),
                            fidx,
                            ch
                        );
                    }
                    lossless_frames += 1;
                }
            } else if v.mode == "lless_raw_48k_16b" || v.mode == "lless_raw_48k_24b" {
                if v.signal == "white_noise" {
                    assert!(
                        decoded.all_raw(),
                        "{} f{}: expected LLESS_RAW for white_noise, got {:?}",
                        v.name(),
                        fidx,
                        decoded.channels.iter().map(|c| &c.kind).collect::<Vec<_>>()
                    );
                    for ch in 0..2 {
                        let dec_pcm = decoded.channels[ch].pcm.as_deref().unwrap();
                        let ref_pcm = v.frame_pcm(fidx, ch);
                        assert_eq!(
                            dec_pcm,
                            ref_pcm.as_slice(),
                            "{} f{} ch{} raw mismatch",
                            v.name(),
                            fidx,
                            ch
                        );
                    }
                    raw_frames += 1;
                } else {
                    assert!(
                        decoded.all_lossless(),
                        "{} f{}: expected LOSSLESS, got {:?}",
                        v.name(),
                        fidx,
                        decoded.channels.iter().map(|c| &c.kind).collect::<Vec<_>>()
                    );
                    for ch in 0..2 {
                        let dec_pcm = decoded.channels[ch].pcm.as_deref().unwrap();
                        let ref_pcm = v.frame_pcm(fidx, ch);
                        assert_eq!(
                            dec_pcm,
                            ref_pcm.as_slice(),
                            "{} f{} ch{} mismatch",
                            v.name(),
                            fidx,
                            ch
                        );
                    }
                    lossless_frames += 1;
                }
            } else {
                panic!("unexpected vector mode {}", v.mode);
            }

            // Sanity-check lossless metadata invariants
            for ch in &decoded.channels {
                if let ChannelKind::Lossless {
                    lpc_mode,
                    order,
                    lpc_shift,
                    ..
                } = ch.kind
                {
                    assert_eq!(
                        lpc_mode,
                        0,
                        "{} f{}: expected steady-state lpc_mode=0",
                        v.name(),
                        fidx
                    );
                    assert!(
                        (5..=8).contains(&order),
                        "{} f{}: invalid LPC order {}",
                        v.name(),
                        fidx,
                        order
                    );
                    assert!(
                        lpc_shift <= 31,
                        "{} f{}: invalid lpc_shift {}",
                        v.name(),
                        fidx,
                        lpc_shift
                    );
                }
            }
        }
    }

    assert_eq!(total_frames, 36 * 8);
    assert_eq!(lossless_frames, 20 * 8);
    assert_eq!(raw_frames, 2 * 8);
    assert_eq!(lossy_frames, 14 * 8);
}

#[test]
fn ref_decoder_rejects_corrupted_oracle_bits() {
    let vectors = load_vectors();
    let v = vectors
        .iter()
        .find(|v| v.mode == "lless_48k_24b" && v.signal == "sine_mono_1k")
        .expect("sine_mono_1k 24b vector");
    let params = StreamParams {
        sr: v.sr,
        bps: v.bits,
        interval: v.interval,
        raw_mode: v.lossless_raw,
        lossless_enable: v.lossless_status,
    };

    // Mutate a payload byte inside ch0 -> either decode error or sample mismatch
    let mut bad = v.frame_bytes(0).to_vec();
    bad[12] ^= 0x01;
    match decode_frame(&bad, &params) {
        Err(_) => {}
        Ok(df) => {
            let dec = df.channels[0].pcm.as_deref().unwrap();
            assert_ne!(
                dec,
                v.frame_pcm(0, 0).as_slice(),
                "corrupted bitstream decoded identically"
            );
        }
    }

    // Mutate trailing zero-padding byte -> must return Err
    let mut bad_pad = v.frame_bytes(0).to_vec();
    let last_ch0 = 2 + bad_pad.len() / 2 - 1;
    bad_pad[last_ch0] ^= 0x01;
    assert!(
        decode_frame(&bad_pad, &params).is_err(),
        "non-zero trailing padding must be rejected by ref_decoder"
    );
}
