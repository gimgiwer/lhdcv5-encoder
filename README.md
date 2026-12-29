# lhdcv5-encoder

Rust implementation of the LHDC v5 Bluetooth A2DP encoder with lossless (`LLESS`) and uncompressed raw (`LLESS_RAW`) support, hybrid VBR/ABR switching, and a PipeWire/AOSP-compatible `liblhdcv5.so` C ABI.

## Layout

```text
├── build.rs                      # Emits cdylib SONAME=liblhdcv5.so
├── Cargo.toml                    # Crate config (cdylib, rlib, staticlib; rust >= 1.82)
├── include/lhdcv5BT.h            # Public C ABI header
├── lhdcv5.pc.in                  # pkg-config template (-llhdcv5)
├── docs/
│   ├── LOSSLESS_SPEC.md          # Bitstream, LPC, Rice/range coder, header, and scrambling spec
│   └── INTEGRATION_SPEC.md       # C ABI contract, bitrate tables, ABR/VBR state machine, PipeWire notes
├── src/
│   ├── lib.rs                    # Crate root and env_logger init
│   ├── ffi.rs                    # lhdcv5BT_* and lhdcv5_enc_ffi_* C ABI entry points
│   ├── lhdc_api.rs               # Public Rust encoder wrapper
│   ├── lhdc_api/
│   │   ├── cirbuf.rs             # Circular packet buffer
│   │   └── lhdc_api_internal.rs  # 15-entry bitrate tables, packetizer, AbrVbrState controller
│   ├── enc/
│   │   ├── context.rs            # Encoder state and lossless runtime flags
│   │   ├── process.rs            # Frame dispatch (compressed lossless, LLESS_RAW, lossy MDCT fallback)
│   │   └── process/tables.rs     # Quantization and MDCT tables
│   └── lhdc_enc/
│       ├── lhdc_enc_header.rs    # v1 (10-bit) and v2 (13-bit) frame header builders and rewriters
│       ├── lhdc_enc_freq_process.rs
│       ├── lhdc_enc_workspace.rs
│       └── lossless/             # mod.rs, arith.rs, dataout.rs, lpc.rs, nbyte_esti.rs, raw.rs
├── tests/
│   ├── ffi_abi.rs                # C ABI, handle lifecycle, error code, and PipeWire-style call checks
│   ├── lossless_roundtrip.rs     # Encode/decode bit-exact roundtrip and fallback recovery checks
│   ├── oracle_parity.rs          # Parity checks against reference bitstream expectations
│   ├── oracle_vectors.rs         # Decoder verification against 36 golden vectors
│   └── common/                   # Shared test decoder, signal generators, vector loader
└── tools/
    ├── oracle_driver.c           # C harness for offline ARM64 reference binary runs
    ├── oracle_encode.py          # Compiles oracle_driver on demand and generates golden vectors
    ├── verify_spec_decode.py     # Standalone Python decoder for manifest.json vector verification
    └── vectors/                  # 36 golden PCM/encoded vector pairs and manifest.json
```

## Build

```sh
cargo build --release
```

Outputs `target/release/liblhdcv5.so` (`SONAME=liblhdcv5.so`), `liblhdcv5.rlib`, and `liblhdcv5.a`.

### Optional AArch64 GNU/Linux cross-build

With the Rust `aarch64-unknown-linux-gnu` standard library, a matching GNU cross-linker and sysroot, and the locked dependencies already cached:

```sh
CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=aarch64-linux-gnu-gcc \
  RUSTFLAGS='-C target-cpu=generic' \
  cargo build --locked --offline --release --lib --target aarch64-unknown-linux-gnu
readelf --version-info target/aarch64-unknown-linux-gnu/release/liblhdcv5.so
```

Check the ELF's required symbol versions against the oldest sysroot you intend to support. One tested build linked `log10f@GLIBC_2.43` from its sysroot; that requirement belongs to that binary, not to the encoder. AArch64 GNU/Linux userspace testing under QEMU does not validate Android/Bionic or Bluetooth receiver hardware.

### pkg-config and C header

Generate `lhdcv5.pc` from `lhdcv5.pc.in` for your target prefix (for example `/usr`):

```sh
sed -e 's|@prefix@|/usr|g' \
    -e 's|@exec_prefix@|${prefix}|g' \
    -e 's|@libdir@|${prefix}/lib|g' \
    -e 's|@includedir@|${prefix}/include/lhdcv5|g' \
    -e 's|@VERSION@|0.1.0|g' \
    lhdcv5.pc.in > lhdcv5.pc
```

Install `target/release/liblhdcv5.so` into `libdir`, `include/lhdcv5BT.h` into `includedir`, and `lhdcv5.pc` into `pkgconfig`.

On Arch Linux, run `paru -Bi packaging/arch` from the repository root to build and install the library from `main`. The package includes the shared library, C header, and pkg-config metadata. If an earlier manual install left files in `/usr`, check who owns them with `pacman -Qo` and back up unmanaged files before replacing them. [Arch package recipe](packaging/arch/PKGBUILD)

The experimental continuous ABR controller is part of the PipeWire codec plugin. Apply and build the matching plugin patch separately. After installing the library or plugin, restart WirePlumber and reconnect the headset to load the new files. [PipeWire ABR build and verification](docs/INTEGRATION_SPEC.md#experimental-pipewire-abr)

### C ABI overview

[`include/lhdcv5BT.h`](include/lhdcv5BT.h) documents handle lifetime and buffer requirements. Serialize calls on each handle and do not use it after freeing it. Handle creation tries to register a global Rust logger using `RUST_LOG` and `RUST_LOG_STYLE`; an existing logger is left in place.

The header supports PipeWire's seven-argument init layout and exposes lossless extensions:

- `lhdcv5BT_init_encoder` uses the 7-parameter AOSP/PipeWire layout and interprets the 7th slot (`is_lossless_enable`) directly (`0` preserves lossy-only encoding).
- `lhdcv5BT_init_encoder_ex` takes eight arguments, with `frame_duration` before `bitrate_inx`. Do not use the unsuffixed Rust symbol with Savitech's eight-argument signature. The streaming encoder accepts only `frame_duration = 50`. A 240-sample frame lasts 5 ms at 48 kHz and about 5.44 ms at 44.1 kHz. The nominal packet interval can be 10 or 20 ms.
- Pass `LHDC_QUALITY_AUTO` (`13`) for adaptive bitrate. The Rust library treats `9` as fixed `HIGH2`, not a legacy AUTO alias. See [quality index mapping](docs/INTEGRATION_SPEC.md#13-quality-indices-and-vbr-bitrate-tables).
- `lhdcv5BT_set_bitrate_bps` sets continuous bps targets clamped to `[table[min]*1000, table[max]*1000]` (preserving `lhdcv5BT_get_bitrate` in kbps) and defers frame-size/packetizer and lossless transitions to packet boundaries.
- In lossy or compressed-lossless AUTO, call `lhdcv5BT_adjust_bitrate_with_capacity` on each feedback tick with the available LHDC throughput in bits per second after subtracting transport overhead. The encoder accounts for the two-byte LHDC header and fits equal channel payloads across the negotiated bitrate range. At 48 kHz with a 780,000 bit/s budget and a 665-byte MTU, a 5 ms frame can use 486 bytes (777,600 bit/s). Changes take effect at packet boundaries. With queue feedback alone, lossy AUTO probes one more byte per channel every four clear ticks below LOW and every ten thereafter. Each step adds 3,200 bit/s at 48 kHz or 2,940 bit/s at 44.1 kHz. An isolated queue spike pauses recovery. Sustained congestion cuts the rate, and a smaller transport budget takes effect at the next packet boundary. See [AUTO policy](docs/INTEGRATION_SPEC.md#rust-auto-policy). Lossless promotion still requires 300 clear readings with room for a full supported tier; a shrinking budget lowers the tier immediately for the next packet. RAW mode uses queue-only feedback.
- Lossless and MTU controls: `lhdcv5BT_set_lossless_enable`, `lhdcv5BT_get_lossless_status`, `lhdcv5BT_set_lossless_raw_enable`, `lhdcv5BT_get_lossless_raw_enabled`, and `lhdcv5BT_set_current_mtu`.
- Allocate an output buffer of at least the encoder MTU. With RAW fallback enabled, `lhdcv5BT_encode` reserves space for the largest possible packet before processing PCM, even if the frame eventually compresses. On `LHDC_FRET_BUF_NOT_ENOUGH` (`-11`), first check that the input contains a complete PCM frame. If the output buffer is too small, retry the same PCM with a larger buffer; this preserves queued frames and signal history.
- The MTU covers the whole packet, including the two-byte header of each stereo frame. `lhdcv5BT_get_bitrate` reports the clamped target. If the queued frames and the next frame cannot fit, `lhdcv5BT_set_current_mtu` keeps the previous MTU and returns an error. This can happen even on an increase that makes RAW fallback possible. Retry at the next packet boundary.
- Lossy encoding (`src/lhdc_enc/perceptual.rs`) keeps stock Savitech decoder framing while replacing the AOSP heuristic curve with Bark-band masking (SFM tonality, ISO 226 ATH, temporal post-masking, transient boost), beam-search ADM envelope selection, exact `arith::Encoder` rate-control bisection, dynamic bandwidth cutoff below 320 kbps, and overflow-free 1-bit refinement.

## Key improvements over stock AOSP

- **Perceptual lossy engine (`src/lhdc_enc/perceptual.rs`)**: Replaces AOSP's coarse bit-allocation heuristic with physical-Hz Bark scaling, asymmetric spreading, ISO 226/Terhardt ATH, SFM tonality, temporal post-masking, transient boost, stack beam-search ADM (`beam_width = 16`), exact `arith::Encoder` rate-control bisection, dynamic bandwidth cutoff below 320 kbps, and overflow-free 1-bit refinement. Across 156 configs (`44.1/48/96 kHz`, `16/24-bit`, `160–1000 kbps`) vs AOSP baseline: mean `+4.96 dB` G_SNR, `+1.18 dB` SEG_SNR, `-1.38 dB` NMR (`+16.52 dB` G_SNR on `48 kHz` 800–1000 kbps; `+7.84 dB` SEG_SNR / `-10.16 dB` NMR on `96 kHz / 24-bit`; up to `+35 dB` over Savitech's ARM64 binary on full-scale white noise). Peak release encode time stays at `328.64 µs` per 5 ms frame (`96 kHz / 24-bit / 1000 kbps`).
- **Continuous bitrate control (`lhdcv5BT_set_bitrate_bps`)**: Removes AOSP's fixed 500 → 900 kbps table gap (`600/700/800 kbps` and arbitrary bps targets work directly) and applies changes at packet boundaries. [Upstream PipeWire](docs/INTEGRATION_SPEC.md#31-capability-negotiation) needs a separate feedback hook for automatic rate changes.
- **Compressed `LLESS` + `LLESS_RAW` + TDAC recovery**: Implements Savitech's compressed LPC/Rice/range-coder lossless frames, uncompressed `LLESS_RAW` fallback, 13-bit v2 headers up to `6.4 Mbps`, `AbrVbrState` hybrid switching, and `lpc_mode = 1` TDAC crossfades across `lossy -> lossless` transitions.
- **C ABI checks**: Rejects null required pointers, misaligned handles, and overlapping PCM and packet buffers. A short buffer returns `LHDC_FRET_BUF_NOT_ENOUGH` (`-11`) without changing queued frames or signal history. The caller must still supply live handles and valid allocations.

## Stereo and spectral masking

At 48 kHz with 5 ms frames, the encoder limits the effect of spectral nulls on tonality. The logarithmic flatness calculation uses a power floor of one millionth of the band power divided by the number of bins in the analysis window. The encoder still measures signal energy from the original coefficients.

At 80–157 bytes per channel, the encoder checks how quickly the stereo difference changes after accounting for shared energy. It reduces masking more for a quiet, smooth stereo component over shared bass. A rapidly changing difference, such as a noisy cymbal over a bass drum, keeps the usual stereo weighting.

## Attack protection

The lossy encoder checks eight intervals per channel in each frame. A sharp increase in both signal power and first-difference energy after a quiet lead-in reduces the target spectral shifts to one quarter before ADM selection. At 48 kHz and 101–156 bytes per channel, the encoder scales the shifts by 3/16 for 16-bit input and 1/8 for 24-bit input. At 48 kHz and 80–250 bytes per channel, the detector also catches an onset in samples 16–30 when the first 15 samples are exactly zero. The detector uses no lookahead and changes no decoder syntax. Below 80 bytes per channel the encoder keeps its usual masking curve because reducing the shifts increased pre-echo in the 160 kbps test.

At 48 kHz and 80–156 bytes per channel, a sharp hit over sustained bass can also trigger a milder correction. After at least two 30-sample intervals with little high-frequency activity, the encoder checks for a rise in power and a strong first difference. It caps the shaping factor at 0.5 and keeps any lower stereo setting. An isolated attack later in the frame takes priority.

Run `cargo test --release --test lossy_quality attacks_over_bass_limit_error_before_onset` to check 72 tone bursts over continuous stereo bass. The test subtracts the original signal before summing squared errors in the 4 ms before each burst.

The design draws on [CELT transient analysis](https://github.com/xiph/opus/blob/main/celt/celt_encoder.c) and the [review of psychoacoustic models for perceptual coding](https://doi.org/10.3390/app9142854). The thresholds and shaping rule are specific to this encoder.

Run `cargo test --release --test lossy_quality attack_noise_before_onset -- --nocapture` to measure squared PCM error in the 4 ms before 24 synthetic attacks at 48 kHz, S16. Compared with `343f926`, the aggregate error fell by 31%, 25%, 23% and 23% at 256, 320, 400 and 500 kbps respectively. This test measures one artifact on synthetic material. It does not establish perceptual transparency.

## Quantizer refinement

For 5 ms frames at 48 kHz, the encoder estimates reconstruction error after the decoder spends the remaining bits on nonzero coefficients. It checks up to two coarser quantizer settings at 80–100 bytes per channel and one at 101–312 bytes. Each candidate must fit the current frame budget. On established 44.1/48 kHz history, it may trade a lower-boundary quantization step for exact spare-bit refinement only when both shaped and unshaped error decrease. The first frame and transient rises keep the original quantizer. The encoder reuses bit counts from the binary search only for the same channel, cutoff and quantizer offset after testing both symbol flags. It still checks alternate initial values when the frame format allows them.

## Verification

Run formatting, lints, unit tests, and integration tests:

```sh
cargo fmt --check
cargo clippy --all-targets -- -D warnings
cargo test --release
```

### Offline lossy measurements

The encoder scores quantization error after accounting for the refinement bits the decoder can spend. For 240-sample frames at 48 kHz it tries up to two coarser offsets at 80–100 bytes per channel and one at 101–312 bytes. At 44.1 kHz the corresponding ranges are 108–110 and 111–340 bytes. These choices only affect the encoder.

Use packed stereo s24le audio. The defaults are 48 kHz and 24 bits. Pass `--bits 16` or set `LHDC_TEST_BITS=16` for the Rust test to truncate the same S24 master to S16 before scoring. The Python tool uses the truncated master for the reference and for the optional 48 kHz Opus encode. For 44.1 kHz input, set `LHDC_TEST_RATE=44100` for the Rust test or pass `--sample-rate 44100` to the Python tool. The tool converts both signals to 48 kHz for ViSQOL and PEAQ after trimming the first and last 100 ms. The Rust test reports actual frame bitrate, SNR, Bark-weighted segmental SNR, estimated noise-to-mask ratio and stereo difference SNR at ten targets from 160 through 1000 kbps. It discards incomplete frames and aligns the reference with the decoded output, which lacks the final 96 overlap samples. Frame bitrate includes the two-byte LHDC header. Run the tests on separate tuning and evaluation clips.

```sh
LHDC_TEST_PCM=/path/to/clip.s24le cargo test --release --test lossy_quality measure_lossy_music -- --ignored --nocapture
```

For CSV output with ViSQOL-rs 0.4.1 and GstPEAQ, install their command-line tools and FFmpeg and provide the full-band model. The script runs Cargo offline, so build the project first. It resets the codec for each clip, uses temporary PCM and WAV files, and trims 100 ms from each end for the external metrics. ViSQOL uses a mono downmix and PEAQ uses stereo. Use clips of at least one second, ideally several seconds. Scores are objective estimates and do not establish perceptual transparency.

```sh
python3 tools/measure_music.py --model /path/to/model.txt --visqol /path/to/visqol --peaq /path/to/peaq clips/*.s24le > results.csv
```

Pass `--rates 64,96,128,160,320,500,1000,1400` to choose nominal LHDC rates for the offline encoder. The CSV still reports actual frame bitrate, and this test does not negotiate a receiver or MTU.

For a matched-rate Opus reference, add `--opus` with 48 kHz input and FFmpeg built with libopus. It encodes the same full frames as restricted-low-delay Opus at 5 ms, stereo, CBR, and matches the measured LHDC frame bitrate through 512 kbps to within one encoded byte per 5 ms. Opus packet sizes exclude Ogg framing; LHDC includes its two-byte frame header. Neither rate includes Bluetooth overhead. The same aligned sample interval and gain feed both metrics, with Ogg pre-skip and end trimming applied by the decoder. Rows above the Opus limit have empty Opus columns. This is a fixed-rate codec comparison, not a comparison of adaptive transport behavior or listening scores.

With 44.1 kHz input, `--sample-rate 44100 --opus` reports the lower and upper 5 ms Opus CBR rates around LHDC's actual bitrate. Each rate is at most one 5 ms packet byte away (1,600 bps); the `opus_floor_*` and `opus_ceil_*` CSV columns report the actual rates and their separate scores. If both endpoints coincide, they reuse one encode. Unavailable endpoints are left blank.

This is not native 44.1 kHz Opus: the source and valid LHDC output are resampled once with the same FFmpeg filter, from sample zero, into a common 48 kHz score domain. Less than one 5 ms frame may be dropped to end all three paths at a complete Opus frame. Both metrics then use the same gain and trim 100 ms from each end. The native LHDC diagnostics are unchanged; external LHDC scores can differ slightly from a 44.1 kHz run without `--opus`, which trims before resampling.

### Practical Opus 20 ms VBR reference

Add `--opus --opus-vbr20` to append a separate Opus `audio` comparison at 20 ms, using unconstrained VBR. It uses the same source-zero alignment, 48 kHz scoring interval and trim as the 5 ms comparison. The longer packets, encoder mode and rate control differ, so this is not an equal-latency comparison. The existing 5 ms columns and fixed-body JSON are unchanged.

The `opus_vbr20_*` columns include the actual codec payload rate over coded packet time, the signed gap from the measured LHDC rate, packet-size percentiles and Ogg trimming counts. `clip_payload_bps` instead divides those same bytes by unpadded input duration. Neither rate includes Ogg or Bluetooth framing. The tool checks the 20 ms coded duration independently of the shortened final presentation duration, and applies pre-skip and end trim once through Ogg decoding. The initial request may get one rate-only correction. Scores are reported only within the larger of 1,600 bps or 3% of LHDC's actual rate, with no interpolation; rows above the Opus request cap have no VBR result. These are engineering measurements, not listening scores.

### Fixed body windows

Add `--opus --body-sidecar windows.json body.json` to also save low- and high-band error measurements without changing the CSV. Choose the windows before running either codec. The plan lists clips in command-line order, with a unique ID for each clip and one to sixteen bodies per clip. Each body starts at a zero-based stereo sample index in the native source and lasts 40 ms.

```json
{"schema":1,"native_rate":44100,"clips":[{"id":"A","bodies":[{"id":"B1","start":7056}]}]}
```

With 44.1 kHz input, both ends of each half-open window are mapped to 48 kHz by rounding up after multiplying by 160/147. The tool rejects windows outside the shared 100 ms trim margins. It reads the aligned packed S24 PCM before the gain or S16 conversion used by the scoring programs. For `--bits 16`, the source is the same truncated master used for scoring.

The JSON records the native and comparison sample positions and the requested and measured frame bitrates. Each arm reports `sxx` (source power), `syy` (decoded power), `sxy_re` and `sxy_im` (real and imaginary parts of conjugate-source × decoded cross-power), and `sse` (error power). Powers are linear FS², measured with a symmetric Hann window and one-sided weights over 300–1500 Hz and 6300–12000 Hz. Mid is half the channel sum; side is half the difference. At 48 kHz there is one Opus arm. At 44.1 kHz the two roles share the same result when their rates coincide; unavailable arms are `null`. The output is a new file, written only after the run succeeds. The FFT uses the same bins and normalization as the earlier Goertzel projection. JSON numbers need not match older output bit for bit. Use an absolute tolerance for comparisons near zero.

### Transient comparisons

Mark onsets on the original stereo PCM before comparing encoders. Use zero-based sample positions per channel, not byte offsets. Run the first command on each revision with the same master and settings, changing `base` to `trial` for the second run. Use two empty output directories.

```sh
LHDC_TEST_PCM="$PWD/clip.s24le" LHDC_TEST_RATE=44100 LHDC_TEST_BITS=24 LHDC_QUALITY_DIR="$PWD/base" cargo test --release --test lossy_quality measure_lossy_music -- --ignored --nocapture
python3 tools/measure_transients.py clip.s24le base trial --sample-rate 44100 --bits 24 --onsets 8820 44100 > events.csv
```

The CSV pairs the same event and bitrate across both exports. It reports stereo and side `(L - R) / 2` RMS errors in dBFS. Positive deltas mean more error. Zero error reads as `-inf`, with zero delta if both errors vanish. Window labels use milliseconds relative to the onset. For example, `pre4-2` covers 4 to 2 ms before it. Sample counts round down at the native rate.

The tool checks the bitrate grid and decoded length (complete 240-sample frames minus 96 trailing samples). It cannot detect a time shift, wrong sample rate or different master from file lengths alone.

### Offline hybrid verification

At a negotiated compressed-lossless tier, the streaming encoder keeps the standard predictor and Rice parameter whenever they fit. If the channel exceeds its byte budget, the encoder retries with the same LPC analysis and overlap history. In mode 1, every predictor needs the first five warmup samples to fit their fields. If only a later sample overflows, the encoder tries a shorter predictor that codes that sample as a residual. A successful retry can avoid a larger RAW frame or a lossy fallback without changing the compressed frame budget or decoder syntax. AUTO still needs room for a full tier before promotion. At a manual target, the encoder can trim a frame to the MTU and still carry lossless PCM if compression fits. Neither behavior establishes receiver support.

Even at HIGH5, not every PCM block fits in a compressed lossless frame. For negotiated RAW fallback to work, a complete stereo RAW frame must fit the configured encoder MTU and the space reserved for the output packet. At either 44.1 or 48 kHz, that takes 962 bytes for 16-bit PCM or 1,442 bytes for 24-bit PCM, including the two-byte LHDC frame header but excluding [transport overhead](docs/INTEGRATION_SPEC.md#32-frame-size-and-transport-budget).

Set `LHDC_TEST_PCM` to a local file containing packed little-endian 24-bit stereo PCM at 48 kHz. The test reads the file into memory and processes complete 5 ms frames. It runs both the original PCM and a 16-bit truncation at five MTUs with HIGH5 and compressed lossless enabled.

```sh
LHDC_TEST_PCM=/path/to/audio.s24le cargo test --release --test lossless_roundtrip measure_hybrid_music -- --ignored --nocapture
```

The CSV rows count frames with two, one or zero lossless channels. The reference decoder checks every sample in every lossless channel against its input. Only frames with two lossless channels preserve the full stereo signal. The reported bitrate includes LHDC headers and excludes Bluetooth transport overhead.

Set `LHDC_HYBRID_DIAGNOSTICS=1` to add one numeric summary on stderr per depth and MTU, without changing the CSV. It reports actual packet and channel sizes, discarded partial-input bytes, emitted mode-0/mode-1/lossy lane counts, and verified mode-1 prefix samples. Prefix checks use the same lane's previous lossy frame's source PCM. RAW is disabled in this test. The summary does not identify why a lane fell back to lossy, and no PCM or packets are saved.

### Verification scope and hardware status

- **Lossy (historical verification)**: The third-party `WillyBilly06/LHDC-V5-Decoder` host decoder accepted 141 combinations (`44.1/48/96 kHz`, `16/24-bit`, `160–1000 kbps` and ABR). Separate tests ran the extracted Realme stock decoder `ovl[8]` (`BES-LHDC-5.2.0_231221_115112`) under Cortex-M33 Unicorn emulation. The earlier live A2DP check on Realme Buds Air 8 Pro covered only 48 kHz S24LE stereo (`pw-top ERR = 0`), not this encoder revision or all rates.
- **Lossless (`LLESS` / `LLESS_RAW`, verified in software only)**: The 36 checked-in Savitech ARM64 encoder vectors contain 160 compressed mode-0 frames, 16 RAW frames and 112 lossy frames. Independent Rust and Python decoders check frame kinds and sizes, and compare the compressed and RAW PCM with the input. A separate test checks that eight mode-1 channels from four [Savitech encoder fixtures](tools/vectors/vendor_mode1/README.md) decode to the expected zero overlap prefix and body. Tests of Rust output check mode-1 overlap and RAW PCM separately. None of these tests establishes stock receiver support. Realme Buds Air 8 Pro FW `1.1.0.90` advertises lossless flags, but the [traced playback path](https://github.com/gimgiwer/realme-buds-air8-pro-firmware/blob/b40ac9314ad632454e16332cf507cce85256076e/docs/lhdc-lossless.md) uses them for staging buffers without selecting a separate decoder. The extracted path rejected the sampled lossless vectors in emulation. This does not rule out other firmware paths or hardware revisions. See [receiver verification](docs/INTEGRATION_SPEC.md#33-receiver-verification).

Run standalone vector verification (no ARM64 emulator required):

```sh
python3 tools/verify_spec_decode.py
```

Regenerating `tools/vectors/` via `tools/oracle_encode.py --generate-vectors` compiles `tools/oracle_driver.c` with `aarch64-linux-gnu-gcc` and runs the reference shared library under `qemu-aarch64-static`.

## Documentation

- [LOSSLESS_SPEC.md](docs/LOSSLESS_SPEC.md): capability gates, header v1/v2 packing, byte-scrambling transform, LPC prediction, Golomb-Rice/range coding, and lossy fallback recovery.
- [INTEGRATION_SPEC.md](docs/INTEGRATION_SPEC.md): C ABI signatures, 15-entry VBR bitrate tables, `frame_per_packet` math, ABR/VBR state transitions, and module mapping.

## License

Licensed under the GNU General Public License v3.0 or later ([LICENSE](LICENSE)). Alternative or commercial licensing terms are available upon request for portions owned by the project author. Please contact [gimgiwer](https://github.com/gimgiwer). Upstream AOSP-derived files keep their Apache-2.0 notices and `src/kiss_fft.rs` retains its BSD-3-Clause notice; see [THIRD_PARTY_NOTICES](THIRD_PARTY_NOTICES).
