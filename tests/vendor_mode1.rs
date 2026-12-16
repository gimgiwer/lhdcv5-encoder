#[path = "common/ref_decoder.rs"]
mod ref_decoder;

use ref_decoder::{decode_frame, decode_lossless_channel, unscramble, ChannelKind, StreamParams};

#[test]
fn vendor_mode1_recovers_exact_silence_after_lossy() {
    let fixtures: &[(u32, u32, usize, &[u8])] = &[
        (
            44100,
            16,
            306,
            include_bytes!("../tools/vectors/vendor_mode1/44100-16.bin"),
        ),
        (
            44100,
            24,
            459,
            include_bytes!("../tools/vectors/vendor_mode1/44100-24.bin"),
        ),
        (
            48000,
            16,
            281,
            include_bytes!("../tools/vectors/vendor_mode1/48000-16.bin"),
        ),
        (
            48000,
            24,
            421,
            include_bytes!("../tools/vectors/vendor_mode1/48000-24.bin"),
        ),
    ];
    for &(sr, bits, width, wire) in fixtures {
        let params = StreamParams::new(sr, bits, false);
        assert_eq!((params.n(), params.m()), (240, 96));

        let frame_size = 2 + 2 * width;
        assert_eq!(wire.len(), 2 * frame_size);
        // These are two consecutive codec frames, not a transport packet.
        let (previous, current) = wire.split_at(frame_size);
        let previous = decode_frame(previous, &params).unwrap();
        assert_eq!(
            (previous.header_len, previous.ch_len, previous.version),
            (2, width, 1)
        );
        assert!(
            previous.all_lossy(),
            "{sr}/{bits}: predecessor was not stereo lossy"
        );

        let frame = decode_frame(current, &params).unwrap();
        assert_eq!(
            (frame.header_len, frame.ch_len, frame.version),
            (2, width, 1)
        );
        for (c, channel) in frame.channels.iter().enumerate() {
            assert_eq!(
                channel.kind,
                ChannelKind::Lossless {
                    lpc_mode: 1,
                    order: 5,
                    lpc_shift: 0,
                    k_rice: 0
                },
                "{sr}/{bits} ch{c}"
            );
            let block = channel.block.as_deref().unwrap();
            assert_eq!(block.len(), 336);
            assert_eq!(&block[..96], &[0; 96], "{sr}/{bits} ch{c} prefix");
            assert_eq!(&block[96..], &[0; 240], "{sr}/{bits} ch{c} body");
            assert_eq!(
                channel.pcm.as_deref(),
                Some(&[0; 240][..]),
                "{sr}/{bits} ch{c} PCM"
            );

            // Cut the genuine compressed payload, after unscrambling, so the
            // channel reader sees the truncation rather than the frame header.
            let start = 2 + c * width;
            let raw = unscramble(&current[start..start + width]);
            let err = decode_lossless_channel(&raw[..9], &params).unwrap_err();
            assert!(
                err.contains("bitstream underrun"),
                "{sr}/{bits} ch{c}: {err}"
            );
        }
    }
}
