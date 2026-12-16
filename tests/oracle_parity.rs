mod common;

use common::ref_decoder::{
    decode_packet, expected_prefix, parse_header, ChannelKind, StreamParams,
};
use common::signals::{frame_ch, gen, white_noise};
use common::vectors::{load_vectors, pack_pcm, vectors_dir};
use lhdcv5::lhdc_api::{
    Context, LHDC_ENC_INTERVAL_10MS, LHDC_FRAME_5MS, LHDC_QUALITY_HIGH, LHDC_QUALITY_HIGH5,
    LHDC_VERSION_1,
};
use lhdcv5::lhdc_enc::lhdc_enc_header::{enc_process_header, Header, VERSION_INDEX};
use lhdcv5::lhdc_enc::lossless::{CompressionEffort, LosslessConfig, LosslessEncoder};
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::process::Command;

struct TempDir(PathBuf);

impl TempDir {
    fn new(prefix: &str) -> Self {
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let path = std::env::temp_dir().join(format!("{prefix}_{}_{nanos}", std::process::id()));
        std::fs::create_dir_all(&path).unwrap();
        Self(path)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn split_frame_sizes(enc_bytes: &[u8], params: &StreamParams) -> Vec<usize> {
    let mut sizes = Vec::new();
    let mut off = 0usize;
    while off < enc_bytes.len() {
        let (hdr, ch_len, _) = parse_header(&enc_bytes[off..], params).expect("valid frame header");
        let fsz = hdr + 2 * ch_len;
        assert!(
            off + fsz <= enc_bytes.len(),
            "truncated frame in encoded buffer"
        );
        sizes.push(fsz);
        off += fsz;
    }
    sizes
}

fn json_escape(s: &str) -> String {
    s.replace('\\', "\\\\").replace('"', "\\\"")
}

fn verify_with_python(tmp: &TempDir) -> Result<String, String> {
    let script = Path::new(env!("CARGO_MANIFEST_DIR")).join("tools/verify_spec_decode.py");
    let out = Command::new("python3")
        .arg(script)
        .arg("--vectors")
        .arg(&tmp.0)
        .output()
        .expect("run verify_spec_decode.py");
    let stdout = String::from_utf8(out.stdout).unwrap();
    if out.status.success() {
        Ok(stdout)
    } else {
        Err(format!(
            "verify_spec_decode.py failed (rc={:?})\nSTDOUT:\n{stdout}\nSTDERR:\n{}",
            out.status.code(),
            String::from_utf8_lossy(&out.stderr)
        ))
    }
}

#[test]
fn manual_44k1_hybrid_checks_mtu_and_recovers_each_channel() {
    const N: usize = 240;
    const M: usize = 96;
    let tmp = TempDir::new("lhdcv5_44k1_manual");
    let mut entries = Vec::new();
    for (bits, mtu, size, fallback_ch) in [
        (16, 614, 614, 0),
        (16, 613, 612, 1),
        (24, 920, 920, 0),
        (24, 919, 918, 1),
    ] {
        let params = StreamParams::new(44100, bits, false);
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(
            params.sr,
            bits,
            LHDC_QUALITY_HIGH,
            LHDC_FRAME_5MS,
            mtu,
            LHDC_ENC_INTERVAL_10MS,
            true,
        )
        .unwrap();
        assert_eq!(ctx.lossless_status(), 1);

        let noise = white_noise(1, N, bits, 0x4410_881b);
        // Leave a quiet tail for the first compressed frame's 96-sample prefix.
        let pcm = gen(3, N, |i, ch| {
            if i < N - M && ch == fallback_ch {
                noise[2 * i + ch]
            } else {
                ((i * (3 + 2 * ch)) % (29 + 4 * ch)) as i32 - 14 - 2 * ch as i32
            }
        });
        let mut packet = vec![0; mtu as usize];
        let mut wire = Vec::new();
        for (f, frame) in pcm.chunks_exact(2 * N).enumerate() {
            let (mut bytes, mut frames) = (0, 0);
            ctx.enc_process(&pack_pcm(frame, bits), &mut packet, &mut bytes, &mut frames)
                .unwrap();
            assert_eq!((bytes, frames), (size, 1), "{bits} bits, MTU {mtu}");
            let bytes = &packet[..bytes as usize];
            let decoded = decode_packet(bytes, 1, &params).unwrap();
            for (ch, channel) in decoded[0].channels.iter().enumerate() {
                if f == 0 && ch == fallback_ch {
                    assert_eq!(channel.kind, ChannelKind::Lossy);
                    continue;
                }
                let expected_mode = u8::from(f == 1 && ch == fallback_ch);
                let ChannelKind::Lossless { lpc_mode, .. } = channel.kind else {
                    panic!("{bits} bits, MTU {mtu}, frame {f}, channel {ch}: expected lossless");
                };
                assert_eq!(lpc_mode, expected_mode);
                assert_eq!(channel.pcm.as_deref().unwrap(), frame_ch(&pcm, N, f, ch));
                if expected_mode == 1 {
                    let prev = frame_ch(&pcm, N, f - 1, ch);
                    assert_eq!(
                        &channel.block.as_deref().unwrap()[..M],
                        expected_prefix(&prev[N - M..])
                    );
                }
            }
            wire.extend_from_slice(bytes);
        }

        let id = format!("{bits}b_mtu{mtu}");
        std::fs::write(tmp.0.join(format!("{id}.pcm")), pack_pcm(&pcm, bits)).unwrap();
        std::fs::write(tmp.0.join(format!("{id}.bin")), wire).unwrap();
        entries.push(format!(
            r#"{{"mode":"manual_44k1","signal":"{id}","sr":44100,"bits":{bits},"lossless_status":true,"lossless_raw":false,"pcm_file":"{id}.pcm","encoded_file":"{id}.bin","frame_sizes":[{size},{size},{size}]}}"#
        ));
    }
    let manifest = format!(
        r#"{{"frame_duration_0p1ms":50,"samples_per_frame_per_ch":240,"vectors":[{}]}}"#,
        entries.join(",")
    );
    let manifest_path = tmp.0.join("manifest.json");
    std::fs::write(&manifest_path, &manifest).unwrap();
    let stdout = verify_with_python(&tmp).unwrap();
    assert!(
        stdout.contains("vectors=4 total_frames=12 lossless=8 raw=0 lossy=0 mixed=4 failures=0"),
        "{stdout}"
    );

    // Corrupt just the lossless side of each mixed frame's reference PCM.
    for (file, offset) in [("16b_mtu614.pcm", 2), ("24b_mtu919.pcm", 0)] {
        let path = tmp.0.join(file);
        let mut pcm = std::fs::read(&path).unwrap();
        pcm[offset] ^= 1;
        std::fs::write(path, pcm).unwrap();
    }
    let path = tmp.0.join("24b_mtu920.bin");
    let mut wire = std::fs::read(&path).unwrap();
    wire[0] ^= 1;
    std::fs::write(path, wire).unwrap();
    let forbidden = entries[1].replace(r#""lossless_status":true"#, r#""lossless_status":false"#);
    std::fs::write(&manifest_path, manifest.replace(&entries[1], &forbidden)).unwrap();
    let errors = verify_with_python(&tmp).unwrap_err();
    for failure in [
        "manual_44k1/16b_mtu614: non-zero max_abs_err=1",
        "manual_44k1/24b_mtu919: non-zero max_abs_err=1",
        "manual_44k1/24b_mtu920 f0: hdr_len=2+2*458 != 920",
        "manual_44k1/16b_mtu613 f0: lossy vector has lossless flag",
    ] {
        assert!(errors.contains(failure), "{errors}");
    }
}

#[test]
fn rust_encoder_parity_verified_by_python_spec_decoder() {
    let vectors = load_vectors();
    assert_eq!(vectors.len(), 36);

    let tmp = TempDir::new("lhdcv5_oracle_parity");
    let src_vectors_dir = vectors_dir();

    // Copy PCM inputs into temp dir so verify_spec_decode.py resolves pcm_file cleanly.
    for bits in [16u32, 24u32] {
        let src_pcm_dir = src_vectors_dir.join(format!("pcm_48k_{bits}b"));
        let dst_pcm_dir = tmp.0.join(format!("pcm_48k_{bits}b"));
        std::fs::create_dir_all(&dst_pcm_dir).unwrap();
        for entry in std::fs::read_dir(&src_pcm_dir).unwrap() {
            let entry = entry.unwrap();
            let path = entry.path();
            if path.extension().and_then(|s| s.to_str()) == Some("pcm") {
                std::fs::copy(&path, dst_pcm_dir.join(path.file_name().unwrap())).unwrap();
            }
        }
    }

    let mut manifest_entries = Vec::with_capacity(vectors.len());
    let mut rust_ll_frames = 0usize;
    let mut oracle_ll_frames = 0usize;

    for v in &vectors {
        let num_frames = v.frame_sizes.len();
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(
            v.sr,
            v.bits,
            v.bitrate_inx,
            LHDC_FRAME_5MS,
            v.mtu,
            20,
            v.lossless_init,
        )
        .unwrap();
        if v.lossless_raw {
            ctx.set_lossless_raw_enable(true).unwrap();
        }

        let params = StreamParams {
            sr: v.sr,
            bps: v.bits,
            interval: v.interval,
            raw_mode: v.lossless_raw,
            lossless_enable: v.lossless_status,
        };

        let mut encoded_all = Vec::new();
        let mut calls_json = Vec::new();
        let mut pkt_buf = vec![0u8; 8192];

        for fidx in 0..num_frames {
            let slice = &v.pcm[fidx * v.n * 2..(fidx + 1) * v.n * 2];
            let pcm_bytes = pack_pcm(slice, v.bits);
            let mut written = 0u32;
            let mut out_frames = 0u32;
            ctx.enc_process(&pcm_bytes, &mut pkt_buf, &mut written, &mut out_frames)
                .unwrap_or_else(|e| panic!("{} f{fidx}: enc_process failed: {e}", v.name()));
            assert!(
                written <= v.mtu,
                "{} f{fidx}: packet size {written} exceeds MTU {}",
                v.name(),
                v.mtu
            );

            let off = encoded_all.len();
            encoded_all.extend_from_slice(&pkt_buf[..written as usize]);
            calls_json.push(format!(
                "{{\"call_idx\": {fidx}, \"offset\": {off}, \"written\": {written}, \"out_frames\": {out_frames}}}"
            ));

            if out_frames > 0 {
                let decoded =
                    decode_packet(&pkt_buf[..written as usize], out_frames as usize, &params)
                        .unwrap_or_else(|e| {
                            panic!("{} f{fidx}: ref_decoder failed: {e}", v.name())
                        });
                for df in decoded {
                    if df.all_lossless() {
                        rust_ll_frames += 1;
                    }
                }
            }
        }

        // Count oracle lossless frames from reference bitstream for comparison.
        for fidx in 0..num_frames {
            let dec_ora = decode_packet(v.frame_bytes(fidx), 1, &params).unwrap();
            if dec_ora[0].all_lossless() {
                oracle_ll_frames += 1;
            }
        }

        let frame_sizes = split_frame_sizes(&encoded_all, &params);
        assert_eq!(
            frame_sizes.len(),
            num_frames,
            "{}: frame count mismatch",
            v.name()
        );

        let mode_dir = tmp.0.join(&v.mode);
        std::fs::create_dir_all(&mode_dir).unwrap();
        let rel_bin = format!("{}/{}.bin", v.mode, v.signal);
        let rel_meta = format!("{}/{}.meta.json", v.mode, v.signal);
        let rel_pcm = format!("pcm_48k_{}b/{}.pcm", v.bits, v.signal);

        std::fs::write(tmp.0.join(&rel_bin), &encoded_all).unwrap();
        let meta_body = format!(
            "{{\n  \"mode\": \"{}\",\n  \"signal\": \"{}\",\n  \"sr\": {},\n  \"bits\": {},\n  \"bitrate_inx\": {},\n  \"mtu\": {},\n  \"lossless_init\": {},\n  \"lossless_status\": {},\n  \"lossless_raw\": {},\n  \"total_written\": {},\n  \"calls\": [{}]\n}}\n",
            json_escape(&v.mode),
            json_escape(&v.signal),
            v.sr,
            v.bits,
            v.bitrate_inx,
            v.mtu,
            u8::from(v.lossless_init),
            u8::from(v.lossless_status),
            u8::from(v.lossless_raw),
            encoded_all.len(),
            calls_json.join(", ")
        );
        std::fs::write(tmp.0.join(&rel_meta), meta_body).unwrap();

        let frame_sizes_json = frame_sizes
            .iter()
            .map(|s| s.to_string())
            .collect::<Vec<_>>()
            .join(", ");
        manifest_entries.push(format!(
            concat!(
                "    {{\n",
                "      \"mode\": \"{}\",\n",
                "      \"signal\": \"{}\",\n",
                "      \"pcm_file\": \"{}\",\n",
                "      \"encoded_file\": \"{}\",\n",
                "      \"meta_file\": \"{}\",\n",
                "      \"sr\": {},\n",
                "      \"bits\": {},\n",
                "      \"lossless_status\": {},\n",
                "      \"lossless_raw\": {},\n",
                "      \"frame_sizes\": [{}]\n",
                "    }}"
            ),
            json_escape(&v.mode),
            json_escape(&v.signal),
            json_escape(&rel_pcm),
            json_escape(&rel_bin),
            json_escape(&rel_meta),
            v.sr,
            v.bits,
            u8::from(v.lossless_status),
            u8::from(v.lossless_raw),
            frame_sizes_json
        ));
    }

    let manifest = format!(
        "{{\n  \"frame_duration_0p1ms\": 50,\n  \"samples_per_frame_per_ch\": 240,\n  \"vectors\": [\n{}\n  ]\n}}\n",
        manifest_entries.join(",\n")
    );
    std::fs::write(tmp.0.join("manifest.json"), manifest).unwrap();

    assert!(
        rust_ll_frames >= oracle_ll_frames,
        "Rust encoder produced fewer lossless frames ({rust_ll_frames}) than oracle ({oracle_ll_frames})"
    );

    let stdout = verify_with_python(&tmp).unwrap();
    assert!(
        stdout.contains("SUMMARY: vectors=36 total_frames=288") && stdout.contains("failures=0"),
        "unexpected summary in verify_spec_decode.py output:\n{stdout}"
    );
    for line in stdout.lines().filter(|l| l.contains("sr=")) {
        assert!(
            line.contains("max_abs_err=0"),
            "non-zero max_abs_err in line: {line}"
        );
    }
}

#[test]
fn python_decoder_rejects_truncated_s24_reference() {
    // Missing S24 bytes can look like valid silence to int.from_bytes.
    let tmp = TempDir::new("lhdcv5_short_pcm");
    let vector = load_vectors()
        .into_iter()
        .find(|v| v.name() == "lless_48k_24b/silence")
        .unwrap();
    let pcm = pack_pcm(&vector.pcm, 24);
    std::fs::write(tmp.0.join("wire.bin"), vector.encoded).unwrap();
    let manifest = format!(
        r#"{{"frame_duration_0p1ms":50,"samples_per_frame_per_ch":240,
             "vectors":[{{"mode":"lless_48k_24b","signal":"silence","sr":48000,"bits":24,
             "lossless_status":true,"lossless_raw":false,"frame_sizes":{:?},
             "encoded_file":"wire.bin","pcm_file":"reference.pcm"}}]}}"#,
        vector.frame_sizes
    );
    std::fs::write(tmp.0.join("manifest.json"), manifest).unwrap();
    let path = tmp.0.join("reference.pcm");
    std::fs::write(&path, &pcm).unwrap();
    let stdout = verify_with_python(&tmp).unwrap();
    assert!(
        stdout.contains("total_frames=8 lossless=8 raw=0 lossy=0 failures=0"),
        "{stdout}"
    );
    for missing in [1, 240 * 2 * 3] {
        let actual = pcm.len() - missing;
        std::fs::write(&path, &pcm[..actual]).unwrap();
        let error = verify_with_python(&tmp).unwrap_err();
        assert!(
            error.contains(&format!("reference PCM has {actual} bytes, needs 11520")),
            "{error}"
        );
        assert!(
            error.contains("total_frames=0 lossless=0 raw=0 lossy=0 failures=1"),
            "{error}"
        );
    }
}

#[test]
fn python_decoder_checks_native_raw_sample_geometry() {
    let tmp = TempDir::new("lhdcv5_native_raw");
    let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
    ctx.init_encoder_ex(
        44_100,
        24,
        LHDC_QUALITY_HIGH5,
        LHDC_FRAME_5MS,
        1442,
        LHDC_ENC_INTERVAL_10MS,
        true,
    )
    .unwrap();
    ctx.set_lossless_raw_enable(true).unwrap();
    // With a wrong frame length these RAW low bytes look like two lossy flags.
    let mut samples = white_noise(1, 240, 24, 0x44100);
    samples[..2].copy_from_slice(&[256, -256]);
    let pcm = pack_pcm(&samples, 24);
    let mut frame = [0; 1442];
    let (mut bytes, mut frames) = (0, 0);
    ctx.enc_process(&pcm, &mut frame, &mut bytes, &mut frames)
        .unwrap();
    assert_eq!((bytes, frames), (1442, 1));
    std::fs::write(tmp.0.join("wire.bin"), frame).unwrap();
    std::fs::write(tmp.0.join("reference.pcm"), pcm).unwrap();

    for declared in [240, 220, 221] {
        let manifest = format!(
            r#"{{"frame_duration_0p1ms":50,"samples_per_frame_per_ch":{declared},
                 "vectors":[{{"mode":"native_raw","signal":"noise","sr":44100,"bits":24,
                 "lossless_status":true,"lossless_raw":true,"frame_sizes":[1442],
                 "encoded_file":"wire.bin","pcm_file":"reference.pcm"}}]}}"#
        );
        std::fs::write(tmp.0.join("manifest.json"), manifest).unwrap();
        let result = verify_with_python(&tmp);
        if declared == 240 {
            let stdout = result.unwrap();
            assert!(
                stdout.contains("total_frames=1 lossless=0 raw=1 lossy=0 failures=0"),
                "{stdout}"
            );
        } else {
            let error = result.unwrap_err();
            assert!(
                error.contains(&format!(
                    "needs 240 samples per frame per channel, manifest declares {declared}"
                )),
                "{error}"
            );
            assert!(
                error.contains("total_frames=0 lossless=0 raw=0 lossy=0 failures=1"),
                "{error}"
            );
        }
    }
}

#[test]
fn rust_and_python_decode_native_44k1_raw_transition() {
    use std::{io::Write, process::Stdio};

    const N: usize = 240;
    const M: usize = 96;
    const GUARD: usize = 5;
    let zero = [0; 2 * N];
    let mut pipe = Vec::new();
    for (bits, width, raw_width, ll_header, raw_header) in [
        (16, 306, 480, [0x32, 0x05], [0xe0, 0x05]),
        (24, 459, 720, [0xcb, 0x05], [0xd0, 0x06]),
    ] {
        let mtu = 2 + 2 * raw_width;
        let params = StreamParams::new(44_100, bits, true);
        assert_eq!((params.n(), params.m()), (N, M));
        let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
        ctx.init_encoder_ex(
            44_100,
            bits,
            LHDC_QUALITY_HIGH,
            LHDC_FRAME_5MS,
            mtu as u32,
            LHDC_ENC_INTERVAL_10MS,
            true,
        )
        .unwrap();
        ctx.set_lossless_raw_enable(true).unwrap();
        assert_eq!((ctx.lossless_status(), ctx.lossless_raw_enabled()), (1, 1));

        // Use the known mixed-lane fixture at these same widths. With RAW
        // enabled the one loud side makes the complete stereo frame RAW.
        let noise = white_noise(1, N, bits, 0x4410_881b);
        let source = gen(2, N, |i, ch| {
            if i < N - M && ch == 0 {
                noise[2 * i + ch]
            } else {
                ((i * (3 + 2 * ch)) % (29 + 4 * ch)) as i32 - 14 - 2 * ch as i32
            }
        });
        let (raw_source, current) = source.split_at(2 * N);
        let prefixes: [Vec<i32>; 2] =
            std::array::from_fn(|ch| expected_prefix(&frame_ch(raw_source, N, 0, ch)[N - M..]));
        assert!(prefixes.iter().all(|p| p.iter().any(|&v| v != 0)));
        assert_ne!(prefixes[0], prefixes[1]);

        for (f, (pcm, want_width, want_header, want_mode)) in [
            (&zero[..], width, ll_header, Some(0)),
            (raw_source, raw_width, raw_header, None),
            (current, width, ll_header, Some(1)),
        ]
        .into_iter()
        .enumerate()
        {
            let input = pack_pcm(pcm, bits);
            let mut out = vec![0xa5; mtu + 2 * GUARD];
            let (mut bytes, mut frames) = (0, 0);
            ctx.enc_process(
                &input,
                &mut out[GUARD..GUARD + mtu],
                &mut bytes,
                &mut frames,
            )
            .unwrap();
            assert_eq!(
                (bytes as usize, frames),
                (2 + 2 * want_width, 1),
                "S{bits} f{f}"
            );
            assert_eq!((ctx.lossless_status(), ctx.lossless_raw_enabled()), (1, 1));
            let end = GUARD + bytes as usize;
            assert!(out[..GUARD].iter().chain(&out[end..]).all(|&b| b == 0xa5));
            let packet = &out[GUARD..end];
            assert_eq!(packet[..2], want_header, "S{bits} f{f}");
            let decoded = decode_packet(packet, 1, &params).unwrap();
            let frame = &decoded[0];
            assert_eq!(
                (frame.header_len, frame.ch_len, frame.version),
                (2, want_width, 1)
            );
            for (ch, lane) in frame.channels.iter().enumerate() {
                let body = frame_ch(pcm, N, 0, ch);
                assert_eq!(
                    lane.pcm.as_deref(),
                    Some(body.as_slice()),
                    "S{bits} f{f} ch{ch}"
                );
                if let Some(expected_mode) = want_mode {
                    assert!(
                        matches!(lane.kind, ChannelKind::Lossless { lpc_mode, .. } if lpc_mode == expected_mode)
                    );
                    let block = lane.block.as_deref().unwrap();
                    if expected_mode == 1 {
                        assert_eq!(block.len(), M + N);
                        assert_eq!(&block[..M], prefixes[ch]);
                        assert_eq!(&block[M..], body);
                    } else {
                        assert_eq!(block, body);
                    }
                } else {
                    assert_eq!(lane.kind, ChannelKind::Raw);
                }
            }
            pipe.extend_from_slice(packet);
            pipe.extend_from_slice(&input);
        }
    }

    let script = r#"
import math
import sys
from verify_spec_decode import (
    decode_compressed_lossless_channel, decode_raw_channel, overlap_samples,
    parse_outer_header, read_pcm_frame, unscramble_channel,
)

N, M, sr = 240, 96, 44100
wire_and_pcm = sys.stdin.buffer.read()
assert overlap_samples(sr, 50) == M
s = []
for i in range(M):
    t = math.sin((math.pi / 2) * (i + 0.5) / M)
    s.append(math.sin((math.pi / 2) * t * t))

def prefix(tail):
    result = []
    for i, w in enumerate(s):
        j = M - 1 - i
        x = (w * w) * tail[i] - (w * s[j]) * tail[j]
        result.append(int(math.copysign(math.floor(abs(x) + 0.5), x)))
    return result

off = 0
for bits, comp, raw, comp_word, raw_word in (
    (16, 306, 480, 0x0532, 0x05e0), (24, 459, 720, 0x05cb, 0x06d0),
):
    assert raw == N * (bits // 8)
    previous = None
    for f, (width, word) in enumerate(((comp, comp_word), (raw, raw_word), (comp, comp_word))):
        size = 2 + 2 * width
        frame = wire_and_pcm[off : off + size]
        pcm = wire_and_pcm[off + size : off + size + 2 * raw]
        off += size + 2 * raw
        assert len(frame) == size and len(pcm) == 2 * raw
        assert frame[:2] == word.to_bytes(2, "little")
        assert parse_outer_header(frame, True, True, sr) == (2, width, 1)
        body = read_pcm_frame(pcm, 0, N, bits)
        for ch, expected in enumerate(body):
            start = 2 + ch * width
            data = unscramble_channel(frame[start : start + width])
            if f == 1:
                assert width == raw
                assert decode_raw_channel(data, N, bits) == expected
            else:
                assert width != raw and data[0] >> 6 == (2 if f == 0 else 3)
                assert decode_compressed_lossless_channel(data, N, M, bits) == expected
                if f == 2:
                    left, right = (prefix(lane[-M:]) for lane in previous)
                    assert any(left) and any(right) and left != right
                    assert decode_compressed_lossless_channel(data, N + M, 0, bits) == (left, right)[ch] + expected
        if f == 1:
            previous = body
assert off == len(wire_and_pcm)
"#;
    let mut python = Command::new("python3")
        .args(["-B", "-E", "-c"])
        .arg(script)
        .current_dir(Path::new(env!("CARGO_MANIFEST_DIR")).join("tools"))
        .stdin(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("run independent Python spec decoder");
    python.stdin.take().unwrap().write_all(&pipe).unwrap();
    let result = python.wait_with_output().unwrap();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
}

#[test]
fn python_decoder_reads_negotiated_96k_v2_header() {
    use lhdcv5::lhdc_api::LHDC_ENC_INTERVAL_20MS;
    use std::{io::Write, process::Stdio};

    let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
    ctx.init_encoder_ex(
        96_000,
        24,
        LHDC_QUALITY_HIGH5,
        LHDC_FRAME_5MS,
        2820,
        LHDC_ENC_INTERVAL_20MS,
        true,
    )
    .unwrap();
    let pcm = pack_pcm(&[1234, -227].repeat(480), 24);
    let mut packet = [0; 2820];
    let (mut bytes, mut frames) = (0, 0);
    ctx.enc_process(&pcm, &mut packet, &mut bytes, &mut frames)
        .unwrap();
    assert_eq!((bytes, frames), (2626, 1));
    let frame = &packet[..bytes as usize];
    // V1 would read only the low ten bits and report 288 bytes per channel.
    assert_eq!(frame[..2], [0x20, 0x15]);

    let params = StreamParams::new(96_000, 24, false);
    let decoded = decode_packet(frame, 1, &params).unwrap();
    let decoded = &decoded[0];
    assert_eq!(
        (decoded.header_len, decoded.ch_len, decoded.version),
        (2, 1312, 1)
    );
    assert!(decoded.all_lossless());
    assert_eq!(decoded.channels[0].pcm.as_deref(), Some(&[1234; 480][..]));
    assert_eq!(decoded.channels[1].pcm.as_deref(), Some(&[-227; 480][..]));

    let script = r#"
import sys
from verify_spec_decode import decode_compressed_lossless_channel, parse_outer_header, unscramble_channel

frame = sys.stdin.buffer.read()
hdr, width, version = parse_outer_header(frame, False, True, 96000)
assert (hdr, width, version) == (2, 1312, 1), (hdr, width, version)
assert len(frame) == hdr + 2 * width
for ch, expected in enumerate((1234, -227)):
    start = hdr + ch * width
    data = unscramble_channel(frame[start : start + width])
    assert decode_compressed_lossless_channel(data, 480, 192, 24) == [expected] * 480, ch
"#;
    let mut python = Command::new("python3")
        .args(["-B", "-E", "-c"])
        .arg(script)
        .current_dir(Path::new(env!("CARGO_MANIFEST_DIR")).join("tools"))
        .stdin(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("run independent Python spec decoder");
    python.stdin.take().unwrap().write_all(frame).unwrap();
    let result = python.wait_with_output().unwrap();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
}

#[test]
fn manually_packed_mode1_p8_shift8_matches_both_decoders() {
    use common::ref_decoder::{decode_lossless_channel, unscramble};
    use lhdcv5::lhdc_api::LHDC_QUALITY_LOW;
    use lhdcv5::lhdc_enc::lossless::{
        arith::encode_quotients,
        dataout::pack_lossless_channel,
        lpc::{residuals, QuantLpc},
        nbyte_esti::{fixed_bit_overhead, warmup_fits_mode1},
    };
    use std::{io::Write, process::Stdio};

    let mut ctx = Context::new(LHDC_VERSION_1).unwrap();
    ctx.init_encoder_ex(
        48000,
        24,
        LHDC_QUALITY_LOW,
        LHDC_FRAME_5MS,
        350,
        LHDC_ENC_INTERVAL_10MS,
        false,
    )
    .unwrap();
    let previous = [7, -19].repeat(240);
    let params = StreamParams {
        lossless_enable: false,
        ..StreamParams::new(48000, 24, false)
    };
    let mut out = [0; 350];
    let (mut bytes, mut frames) = (0, 0);
    ctx.enc_process(&pack_pcm(&previous, 24), &mut out, &mut bytes, &mut frames)
        .unwrap();
    assert_eq!((ctx.lossless_status(), frames), (0, 1));
    assert!(decode_packet(&out[..bytes as usize], 1, &params).unwrap()[0].all_lossy());

    // Only the predecessor is an ordinary streamed encode. Force this
    // legal channel layout because the current fitter cannot emit shift 8.
    let right = frame_ch(&previous, 240, 0, 1);
    let left = frame_ch(&previous, 240, 0, 0);
    let prefix = expected_prefix(&right[144..]);
    assert!(prefix.iter().any(|&v| v != 0));
    assert_ne!(prefix, expected_prefix(&left[144..]));
    let mut block = [0; 336];
    block[..96].copy_from_slice(&prefix);
    block[96..].fill(-7);
    block[96 + 17] = 13;
    let lpc = QuantLpc {
        order: 8,
        shift: 8,
        q: [-10, -2, 3, -2, 3, -4, 10, 251],
    };
    assert!(warmup_fits_mode1(&block, lpc.order, 24));
    let mut zz = [0; 328];
    residuals(&block, &lpc, &mut zz);
    // Check negative fractional prediction uses floor, not truncation.
    let mut fractional_negative = false;
    for (i, &got) in zz.iter().enumerate() {
        let acc: i32 = lpc
            .q
            .iter()
            .zip(&block[i..i + 8])
            .map(|(&w, &x)| w * x)
            .sum();
        let r = block[i + 8] - acc.div_euclid(256);
        fractional_negative |= acc < 0 && acc % 256 != 0;
        assert_eq!(got, (if r < 0 { -2 * r - 1 } else { 2 * r }) as u32);
    }
    assert!(fractional_negative);
    let k = 3;
    let mut channel = [0; 656];
    let mut arith = [0; 656];
    let max_arith = (8 * channel.len() - fixed_bit_overhead(8, zz.len(), k, 1, 24)) / 8;
    let len = encode_quotients(&zz, k, &mut arith[..max_arith]).unwrap();
    let used = pack_lossless_channel(
        1,
        &lpc,
        &arith[..len],
        k,
        &zz,
        &block[..8],
        24,
        &mut channel,
    )
    .unwrap();
    assert!((1..=channel.len()).contains(&used));

    let parsed =
        decode_lossless_channel(&unscramble(&channel), &StreamParams::new(48000, 24, false))
            .unwrap()
            .unwrap();
    assert_eq!(
        parsed.kind,
        ChannelKind::Lossless {
            lpc_mode: 1,
            order: 8,
            lpc_shift: 8,
            k_rice: 3
        }
    );
    assert_eq!(parsed.block.as_deref(), Some(&block[..]));
    assert_eq!(parsed.pcm.as_deref(), Some(&block[96..]));

    let script = r#"
import math
import sys
from verify_spec_decode import decode_compressed_lossless_channel, unscramble_channel

packet = sys.stdin.buffer.read()
assert len(packet) == 656
data = unscramble_channel(packet)
s = []
for i in range(96):
    t = math.sin((math.pi / 2) * (i + 0.5) / 96)
    s.append(math.sin((math.pi / 2) * t * t))
def pcm_round(value):
    return int(math.copysign(math.floor(abs(value) + 0.5), value))
prefix = [pcm_round(-19 * (w * w) + 19 * (w * s[95 - i])) for i, w in enumerate(s)]
assert any(prefix)
body = [-7] * 240
body[17] = 13
assert decode_compressed_lossless_channel(data, 336, 0, 24) == prefix + body
assert decode_compressed_lossless_channel(data, 240, 96, 24) == body
"#;
    let mut python = Command::new("python3")
        // Keep the oracle assertions enabled and avoid bytecode artifacts.
        .args(["-B", "-E", "-c"])
        .arg(script)
        .current_dir(Path::new(env!("CARGO_MANIFEST_DIR")).join("tools"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("run independent Python spec decoder");
    python.stdin.take().unwrap().write_all(&channel).unwrap();
    let result = python.wait_with_output().unwrap();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
}

#[test]
fn python_decoder_wraps_lpc_sum_and_residual() {
    use lhdcv5::lhdc_enc::lossless::{
        arith::encode_quotients,
        dataout::pack_lossless_channel,
        lpc::{residuals, QuantLpc},
    };

    let tmp = TempDir::new("lhdcv5_lpc_wrap");
    let write_vector = |id: usize, channel: &[u8; 656], output: &[i32]| {
        let mut wire = (0x400u16 | 656).to_le_bytes().to_vec();
        wire.extend_from_slice(channel);
        wire.extend_from_slice(channel);
        let pcm = gen(1, 240, |i, _| output[i]);
        std::fs::write(tmp.0.join(format!("{id}.bin")), wire).unwrap();
        std::fs::write(tmp.0.join(format!("{id}.pcm")), pack_pcm(&pcm, 24)).unwrap();
    };
    let mut entries = Vec::new();
    // Pack known predictors so the boundary cases don't depend on LPC fitting.
    let mut append = |mode: u8, lpc: &QuantLpc, block: &[i32], n: usize, expected: u32| {
        let mut zz = vec![0; block.len() - lpc.order];
        residuals(block, lpc, &mut zz);
        assert_eq!(zz[n - lpc.order], expected);
        let mut arith = [0; 656];
        let len = encode_quotients(&zz, 0, &mut arith).unwrap();
        let mut channel = [0; 656];
        pack_lossless_channel(mode, lpc, &arith[..len], 0, &zz, block, 24, &mut channel).unwrap();
        let id = entries.len();
        write_vector(id, &channel, &block[block.len() - 240..]);
        entries.push(format!(
            r#"{{"mode":"lpc{mode}","signal":"case{id}","sr":48000,"bits":24,
                "lossless_status":true,"lossless_raw":false,"frame_sizes":[1314],
                "encoded_file":"{id}.bin","pcm_file":"{id}.pcm"}}"#
        ));
    };

    // First predictor sums: i32::MAX, MAX+1, MIN, MIN-1.
    let lpc = QuantLpc {
        order: 5,
        shift: 8,
        q: [255, 1, 1, 0, 0, 0, 0, 0],
    };
    for (a, b, expected) in [
        (8_388_607, 255, 16_777_213),
        (8_388_607, 256, 16_777_216),
        (-8_388_608, 0, 16_777_216),
        (-8_388_608, -1, 16_777_213),
    ] {
        let mut block = [0; 240];
        block[..3].copy_from_slice(&[a, a, b]);
        append(0, &lpc, &block, 5, expected);
    }

    // At shift zero the residual addition can itself overflow in either direction.
    let lpc = QuantLpc { shift: 0, ..lpc };
    for (b, sample, expected) in [(256, 0, u32::MAX), (255, -2, u32::MAX - 1)] {
        let mut block = [0; 240];
        block[..3].copy_from_slice(&[8_388_607, 8_388_607, b]);
        block[5] = sample;
        append(0, &lpc, &block, 5, expected);
    }

    // A wrap at sample 88 affects later PCM even though the decoder drops the prefix.
    let lpc = QuantLpc {
        order: 8,
        shift: 7,
        q: [30, -33, -73, -30, 36, 54, 20, 44],
    };
    for (hi, lo, expected) in [
        (8_388_607, -8_388_608, 30_581_004),
        (-8_388_608, 8_388_607, 30_580_999),
    ] {
        let mut history = [0; 96];
        history[80..88].copy_from_slice(&[hi, lo, lo, lo, hi, hi, lo, hi]);
        let mut block = [0; 336];
        block[..96].copy_from_slice(&expected_prefix(&history));
        append(1, &lpc, &block, 88, expected);
    }

    let manifest = format!(
        r#"{{"frame_duration_0p1ms":50,"samples_per_frame_per_ch":240,"vectors":[{}]}}"#,
        entries.join(",")
    );
    std::fs::write(tmp.0.join("manifest.json"), manifest).unwrap();
    let stdout = verify_with_python(&tmp).unwrap();
    assert!(
        stdout.contains("vectors=8 total_frames=8 lossless=8 raw=0 lossy=0 failures=0"),
        "{stdout}"
    );

    // A quotient of 2^31 with k=2 would wrap a malformed residual to silence.
    let mut zz = [0; 235];
    zz[0] = 1 << 31;
    let mut arith = [0; 656];
    let len = encode_quotients(&zz, 0, &mut arith).unwrap();
    let mut channel = [0; 656];
    let lpc = QuantLpc::CONSTANT;
    pack_lossless_channel(0, &lpc, &arith[..len], 2, &zz, &[0; 5], 24, &mut channel).unwrap();
    write_vector(0, &channel, &[0; 240]);
    let error = verify_with_python(&tmp).unwrap_err();
    assert!(
        error.contains("residual 0: zigzag value exceeds u32"),
        "{error}"
    );
}

#[test]
fn compression_effort_high_beats_or_ties_standard_and_matches_oracle_count() {
    let vectors = load_vectors();
    // Deduplicate the 6 signals per bit depth across lossless oracle modes.
    let mut seen = BTreeSet::new();

    let mut std_total_bytes = 0usize;
    let mut high_total_bytes = 0usize;
    let mut std_ll_frames = 0usize;
    let mut high_ll_frames = 0usize;
    let mut oracle_ll_frames = 0usize;

    for v in &vectors {
        if v.mode != "lless_48k_16b" && v.mode != "lless_48k_24b" {
            continue;
        }
        let params = StreamParams {
            sr: v.sr,
            bps: v.bits,
            interval: v.interval,
            raw_mode: false,
            lossless_enable: true,
        };
        for fidx in 0..v.frame_sizes.len() {
            let dec = decode_packet(v.frame_bytes(fidx), 1, &params).unwrap();
            if dec[0].all_lossless() {
                oracle_ll_frames += 1;
            }
        }

        if !seen.insert((v.bits, v.signal.clone())) {
            continue;
        }
        // Oracle per-channel compressed budget: 437 B (16b @ 1400 kbps) / 656 B (24b @ 2100 kbps).
        let ch_budget = if v.bits == 16 { 437usize } else { 656usize };
        let n = v.n;
        let num_frames = v.frame_sizes.len();

        let mut enc_std = LosslessEncoder::new(LosslessConfig {
            sample_rate: v.sr,
            bits_per_sample: v.bits as u8,
            interval: v.interval as u16,
            effort: CompressionEffort::Standard,
        })
        .unwrap();
        let mut enc_high = LosslessEncoder::new(LosslessConfig {
            sample_rate: v.sr,
            bits_per_sample: v.bits as u8,
            interval: v.interval as u16,
            effort: CompressionEffort::High,
        })
        .unwrap();

        for fidx in 0..num_frames {
            let ch0 = frame_ch(&v.pcm, n, fidx, 0);
            let ch1 = frame_ch(&v.pcm, n, fidx, 1);

            let mut std_b0 = vec![0u8; ch_budget];
            let mut std_b1 = vec![0u8; ch_budget];
            if let (Ok(u0), Ok(u1)) = (
                enc_std.encode_channel(0, &ch0, &mut std_b0),
                enc_std.encode_channel(1, &ch1, &mut std_b1),
            ) {
                std_total_bytes += u0 + u1;
                std_ll_frames += 1;
            }

            let mut hi_b0 = vec![0u8; ch_budget];
            let mut hi_b1 = vec![0u8; ch_budget];
            if let (Ok(u0), Ok(u1)) = (
                enc_high.encode_channel(0, &ch0, &mut hi_b0),
                enc_high.encode_channel(1, &ch1, &mut hi_b1),
            ) {
                high_total_bytes += u0 + u1;
                high_ll_frames += 1;

                // Verify bit-exact decode of High effort output via independent ref_decoder.
                let mut hdr = Header::default();
                hdr.set_info(VERSION_INDEX, 1);
                hdr.enc_frm_len_provided = ch_budget as i32;
                let mut hdr_bytes = [0u8; 2];
                let mut usable = 0i32;
                enc_process_header(&mut hdr, 2, &mut usable, &mut hdr_bytes);

                let mut frame = Vec::with_capacity(2 + 2 * ch_budget);
                frame.extend_from_slice(&hdr_bytes);
                frame.extend_from_slice(&hi_b0);
                frame.extend_from_slice(&hi_b1);
                let dec = decode_packet(&frame, 1, &params).unwrap();
                assert!(dec[0].all_lossless());
                assert_eq!(dec[0].channels[0].pcm.as_deref().unwrap(), ch0.as_slice());
                assert_eq!(dec[0].channels[1].pcm.as_deref().unwrap(), ch1.as_slice());
            }
        }
    }

    assert_eq!(oracle_ll_frames, 80);
    assert!(
        high_ll_frames >= std_ll_frames,
        "High effort compressed fewer frames ({high_ll_frames}) than Standard ({std_ll_frames})"
    );
    assert!(
        high_ll_frames >= oracle_ll_frames,
        "High effort compressed fewer frames ({high_ll_frames}) than oracle ({oracle_ll_frames})"
    );
    assert!(
        high_total_bytes <= std_total_bytes,
        "High effort emitted more bytes ({high_total_bytes}) than Standard ({std_total_bytes})"
    );
}
