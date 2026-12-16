# LHDC v5 lossless bitstream specification

Bit-exact codec specification disassembled from `vendor_ref/aosp-lhdc-v525/libs/arm64-v8a/liblhdcv5.so` (`LHDC-V5_V5.2.5_p241018_b952a2`) and verified against 36 oracle test vectors in `tools/vectors/`.

## 1. Frame configuration and capability gates

Lossless encoding operates per channel on planar signed integer PCM (`i32`), derived from interleaved 16-bit (`ldrsh`), packed 24-bit LE, or 32-bit (`asr #8`) input samples.

### 1.1 Supported modes (`lhdc_enc_lossless_definition_type` and `lhdc_enc_lossless_enable_program`)

| Parameter | Condition | Notes |
| --- | --- | --- |
| Sample rate (`sr`) | `44100`, `48000`, `96000` Hz | `192000` Hz is rejected for lossless. `44100` Hz uses nominal rate `sr_nom = 48000` for frame sizing. |
| Bit depth (`bps`) | `16` or `24` bits/sample | `96000` Hz lossless requires `24`-bit resolution (`16`-bit at `96000` Hz returns `-7`). |
| Frame duration (`interval`) | `>= 25` (0.1 ms units) | Standard A2DP values: `50` (5.0 ms) or `25` (2.5 ms). |
| Per-channel bitrate (`bps_ch`) | `>= 200000` bit/s (`400000` bit/s stereo) | Checked as `(enc_pixel_size_byte * 80000) / interval >= 200000`. |
| Init flag (`ebuffer + 0x08`) | `>= 1` (16b 44.1/48k), `>= 2` (24b 44.1/48k), `> 3` (24b 96k) | Runtime enable (`ebuffer + 0x4c`) clears to `0` if any condition fails. |

### 1.2 Block and overlap sizes (`lhdc_enc_lossy_start`)

Let `sr_nom = 48000` when `sr == 44100`, otherwise `sr_nom = sr`.
- Frame samples per channel: `N = (sr_nom * interval) / 10000` (`240` for 44.1/48 kHz at 5.0 ms `interval = 50`, `480` for 96 kHz at 5.0 ms, `120` for 44.1/48 kHz at 2.5 ms `interval = 25`).
- Lossy-to-lossless overlap length (`M`, `ebuffer + 0x30`): mapped from `interval` (`25 -> 10`, `50 -> 20`, `75/100 -> 25` in 0.1 ms units):
  - `interval = 25` (2.5 ms): `M = 48` @ 44.1/48 kHz, `96` @ 96 kHz
  - `interval = 50` (5.0 ms): `M = 96` @ 44.1/48 kHz, `192` @ 96 kHz
  - `interval = 75` or `100`: `M = 120` @ 44.1/48 kHz, `240` @ 96 kHz

These lengths describe block geometry. The standalone Rust lossless encoder can use `interval = 25`, but the Rust streaming and C APIs currently require a 5 ms frame. The 2.5 ms geometry does not establish support in a given vendor build.

### 1.3 Stereo handling

`lhdc_v5_enc_encode` (`0x22b8c..0x22c28`) encodes channels independently in channel order (`ch0`, then `ch1`), each to its own byte-aligned slice of `enc_frm_len` bytes. No M/S, L/S, or R/S stereo decorrelation exists in `liblhdcv5.so`.

## 2. Outer frame header and channel scrambling

All multi-byte header fields are little-endian. A frame emitted by `lhdc_v5_enc_encode` consists of a 2-byte header (optionally followed by 2-byte LARC and 8-byte META extensions when enabled in lossy mode; both extensions are absent when lossless/raw is active) and two consecutive channel payloads: `[header][ch0][ch1]`.

### 2.1 Header formats (`enc_process_header` vs `enc_process_header_v2`)

| Condition | Header builder | Bit layout (`u16` little-endian) |
| --- | --- | --- |
| `raw_mode == 0 && !(lossless_enable != 0 && sr == 96000)` | `enc_process_header` (v1) | `[9:0]` = `enc_frm_len` (per-channel byte length, 10 bits), `[11:10]` = `version`, `[12]` = `JAS`, `[13]` = `AR`, `[14]` = `LARC`, `[15]` = `META`. |
| `raw_mode == 1 \|\| (lossless_enable != 0 && sr == 96000)` | `enc_process_header_v2` (v2) | `[9:0]` = `enc_frm_len[9:0]`, `[11:10]` = `version`, `[14:12]` = `enc_frm_len[12:10]` (13-bit per-channel length), `[15]` = `META`. |

Note: `arg8 == 0` in `lhdcv5_util_enc_process` (`0x0ede0`), so `lhdc_v5_enc_encode_hdr_per_ch` is never invoked in V5.2.5. Total outer frame bytes equal `2 + ch_num * enc_frm_len` (`2 + 2 * ch_len` for stereo).

### 2.2 Per-channel payload scrambling (`encoded_data_encrypt`)

Before concatenation into the output frame, `lhdc_v5_enc_encode` (`0x230f8..0x23210`) scrambles the first 8 bytes of every channel independently. This applies to compressed lossless, lossy MDCT, and `LLESS_RAW` frames whenever `ch_len >= 9`.

Given a channel buffer `ch[0..ch_len]`:
- Selector: `idx = ch[8] & 1`
- XOR mask: `XOR_MASK = [0xff, 0xe7, 0x7a, 0xb3, 0xda, 0xe5, 0xcd, 0x73]`
- Permutation table:
  - `PERM[0] = [4, 0, 1, 5, 7, 3, 2, 6]`
  - `PERM[1] = [6, 3, 7, 0, 2, 1, 4, 5]`

Encoder transform:
```
tmp[i] = ch[i] ^ XOR_MASK[i]     for i = 0..7
out[j] = tmp[PERM[idx][j]]       for j = 0..7
```

Decoder inverse:
```
tmp[PERM[idx][j]] = rx[j]        for j = 0..7
ch[i] = tmp[i] ^ XOR_MASK[i]     for i = 0..7
```

## 3. `LLESS_RAW` framing and mode discrimination

When `raw_mode == 1` (`ebuffer + 0x54 != 0`), `lhdc_v5_enc_encode` first attempts compressed lossless (`lhdc_enc_lossless_dataout_2`) on each channel.
- If every channel succeeds (`out_len > 0`), it outputs a compressed lossless frame with `is_lossless_raw = 0` (`ebuffer + 0x80 = 0`) and v2 header length `enc_pixel_size_byte`.
- If any channel fails (`out_len == 0` due to energy threshold or bit budget overflow), `lhdc_v5_enc_encode` (`0x22e10..0x230e8` and `0x23314`) packs raw PCM samples per channel, sets `is_lossless_raw = 1`, rewrites the v2 header length via `enc_modify_enc_frm_len_header_v2` to `ch_len_raw = ((bits + 7) >> 3) * N` per channel, scrambles `ch[0..7]` of each channel, and outputs `[2-byte v2 header][ch0][ch1]`.

Raw sample packing (per channel, `N` samples, little-endian):
- `16`-bit: `2` bytes per sample (`i16` two's complement LE), `480` bytes/ch at 48 kHz 5 ms (`962`-byte frame).
- `24`-bit: `3` bytes per sample (low 24 bits of `i32` LE), `720` bytes/ch at 48 kHz 5 ms (`1442`-byte frame).

Frame type discrimination at the decoder (after parsing `enc_frm_len` from header):
1. If `raw_mode_enabled` and `enc_frm_len == ((bits + 7) >> 3) * N`: frame is `LLESS_RAW` (unscramble `ch0[0..8]` and `ch1[0..8]`, unpack `N` raw LE samples per channel). The `v2` header has no separate raw flag bit (`version == 1` in both `0x05b5` compressed and `0x05e0` raw, `0x0690` compressed and `0x06d0` raw).
2. Otherwise, unscramble `ch0[0..8]` and `ch1[0..8]` and inspect bit `0` (MSB of `ch[0]`, `(ch[0] >> 7) & 1`):
   - `1`: compressed lossless channel.
   - `0`: lossy MDCT hybrid fallback channel.

## 4. Hybrid fallback conditions

A channel falls back from compressed lossless to lossy MDCT (or `LLESS_RAW` when `raw_mode == 1`) under any of these conditions:
1. `lossless_enable == 0` (`ebuffer + 0x4c == 0`).
2. Signal energy check (`lhdc_enc_lossless_dataout_2` at `0x1dd1c`): `avg_eng > segment_eng`, where `avg_eng` (`ebuffer + 0xb78`) is the weighted band energy from `lhdc_enc_cal_avg` and `segment_eng` (`ebuffer + 0x50`) is piecewise-linearly interpolated from `bps_ch` in `lhdc_enc_lossless_segment_eng_read`:
   - 44.1/48 kHz 16-bit (`<= 767,999` bps/ch, else `10000`): knots `[5910, 6370, 6600, 6900, 7215, 7520, 7680, 10000]`
   - 44.1/48 kHz 24-bit (`<= 1,019,999` bps/ch, else `9100`): knots `[6900, 7010, 7222, 7343, 7448, 7602, 7800, 9100]`
   - 96 kHz 24-bit (`<= 2,249,999` bps/ch, else `7800`): knots `[6800, 6905, 7005, 7205, 7305, 7405, 7505, 7800]`
3. Estimated bits from `lhdc_enc_lossless_nbyte_esti` exceed `max_bits_per_ch` (`ebuffer + 0x88 = enc_pixel_size_byte * 8`).
4. Base-4 symbol buffer overflows `max_arith_syms` (`ebuffer + 0x1c`).
5. `lpc_mode == 1` warmup sample overflows the reduced warmup bit width (`[3, 6, 7, 8, 9, 10, 10, 10]` for 16-bit or `[11, 14, 15, 16, 17, 18, 18, 18]` for 24-bit) at `0x1ce2c..0x1ce84`.
6. Bitstream packer overflow (`out_bits > enc_pixel_size_byte * 8 - 8` or write past `enc_pixel_size_byte`) in `lhdc_enc_lossless_dataout_1`.

When any channel falls back on a frame, `dataout_2` saves the last `M` PCM samples of the frame into per-channel overlap history (`slot 10/11`) and clears `ch_prev_was_lossless` (`ebuffer + 0x9f0 + ch * 24`) to `0` so the next lossless frame uses `lpc_mode = 1`. On lossless frames, `ch_prev_was_lossless` is set to `1`.

## 5. Compressed lossless encoder pipeline

### 5.1 Framing modes (`lpc_mode = 0` vs `lpc_mode = 1`)

- `lpc_mode = 0` (`ch_prev_was_lossless == 1`): encodes `L = N` current PCM samples `x[0..N-1]` directly (`ebuffer + 0xb80`).
- `lpc_mode = 1` (`ch_prev_was_lossless == 0`): prepends `M` overlap samples saved from the previous lossy frame, crossfaded with the TDAC overlap weights computed by `lhdc_enc_lossy_frequency_overlap` (`0x19a50`):
  - Let `s[i] = sin((pi / 2) * sin^2((pi / 2) * (i + 0.5) / M))`, `w_a[i] = s[i]^2`, `w_b[i] = s[i] * s[M - 1 - i]`.
  - Crossfaded prefix (`0x1b6e8..0x1b720`): `x_buf[i] = round_half_away_from_zero(w_a[i] * x_hist[i] - w_b[i] * x_hist[M - 1 - i])` for `i = 0..M-1`.
  - Followed by current `N` samples `x_cur[0..N-1]` at `x_buf[M..M+N-1]`, giving total block length `L = M + N`. On decode, the decoder reconstructs all `L` samples and discards the first `M` prefix samples, returning `x_buf[M..M+N-1]`.

### 5.2 Constant-signal fast path

If all `L` samples in `x_buf[0..L-1]` are equal (`0x1b7b0..0x1b818`), LPC estimation is bypassed:
- `P = 5`, `lpc_shift = 0`, `q_lpc = [1, 0, 0, 0, 0]`, `k_rice = 0`, all residuals `0`.

### 5.3 Windowing, autocorrelation, Levinson-Durbin, and LPC quantization

For non-constant signals (`0x1ba60..0x1cb04`):
1. **Symmetric Hann tapering (`lhdc_enc_lossless_start` / `lpc_hamm`)**: despite the `lpc_hamm` symbol name, `0x1b0b8..0x1b178` computes a Hann taper of half-length `half = floor((L / 2) * 0.5)`:
   - `win[i] = 0.5 * (1.0 - cos(2 * pi * i / (half - 1)))` for `i = 0..half-1`.
   - `win[0..half-1]` multiplies `x[0..half-1]`; `x[half..L-half-1]` has weight `1.0`; `win[half-1..0]` multiplies `x[L-half..L-1]`.
   - Arithmetic is `float32` for `16`-bit and `float64` (`double`) for `24`-bit.
2. **Autocorrelation and Levinson-Durbin**: computes lags `R[0..8]` over `0..L-1`, runs Levinson-Durbin for orders `1..8`. Stops early if prediction error rises (`E[m] >= E[m-1]`) once order `m >= 4` (giving `P = m + 1` in `5..8`, else `P = 8`).
3. **Quantization and clamping (`0x1c728..0x1c980`)**:
   - Let `a_max = max_{0 <= i < P} |a[i]|` (substituted with `0x3f7f0000` ~ `0.99609375` if `0.0`).
   - Computes power-of-two scale `lpc_shift = floor(log2(clamp(round(255.0 / a_max), 0, 256))) - 1` (or `-1` if `0`, truncated as `u8` when written to stream; `lpc_shift = 0` when `a_max > 255.0`).
   - Each coefficient `a[i]` (`i = 0..P-1`) is rounded half-away-from-zero after multiplying by `2^lpc_shift` (or dividing by `a_max / 255.0` before bit-shift scaling) and clamped to signed 9-bit `[-256, 255]`.
4. **Fixed-point prediction filter (`0x1ca74..0x1cc34`)**:
   - For `n = P .. L-1`:
     `pred[n] = (sum_{i=0}^{P-1} q_lpc[i] * x_buf[n - P + i]) >> lpc_shift`
     `q_lpc[0]` multiplies the oldest tap `x[n - P]`, `q_lpc[P - 1]` multiplies `x[n - 1]`, and `>>` is C signed arithmetic right shift (`asr`).
   - Residual: `res[n - P] = x_buf[n] - pred[n]` (`i32` without overflow clamping).

### 5.4 Residual zigzag, Rice split, and base-4 decomposition

Let `num_res = L - P`.
1. Signed-to-unsigned zigzag (`0x1cc94..0x1cc98`):
   - Encoder: `zz[j] = ((res[j] << 1) ^ (res[j] >> 31)) as u32`
   - Decoder: `res[j] = (zz[j] >> 1) ^ -(zz[j] & 1)` (arithmetic, `i32`)
2. Rice parameter `k_rice` (`0x1cca8..0x1ce1c`, `0x1b83c..0x1b844`):
   - `mean = sum(zz) / num_res`
   - If `mean == 0`, `k_rice = 0`; else `k_rice = floor(log2(mean))`.
3. Base-4 MSB-first quotient coding (`0x1b8d0..0x1ba5c`):
   - Each quotient `q[j] = zz[j] >> k_rice` is represented as `m[j] >= 1` base-4 (2-bit) digits `[d_0, d_1, ..., d_{m-1}]` from MSB to LSB, where `m[j] = 1` if `q[j] < 4`, else `ceil(bit_length(q[j]) / 2)`.
   - **Part 1 stream** (`num_res` groups in `0..num_res-1`): for each `j`, emit `(m[j] - 1)` escape symbols `4`, followed by the MSB 2-bit digit `d_0` (`0..3`). Total emitted Part 1 symbols = `sum(m[j])`.
   - **Part 2 stream** (horizontal bit-plane passes): repeat while any `j` has remaining digits (`rem[j] = m[j] - 1 > 0`): scan `j = 0..num_res-1`; whenever `rem[j] > 0`, emit the next 2-bit digit (`0..3`) MSB-to-LSB and decrement `rem[j]`.

### 5.5 Adaptive 32-bit unsigned range coder (`lhdc_enc_arith_*`)

All range coder arithmetic uses unsigned 32-bit wrapping integers (`u32`) with big-endian byte emission.

- **Initial models (`lhdc_enc_arith_symbol_num_program`)**:
  - Part 1 (5 symbols `0..4`): `init_freqs = [11, 9, 5, 2, 1]` (sum `28`).
  - Part 2 (4 symbols `0..3`): `init_freqs = [40, 12, 4, 1]` (sum `57`).
  - Transitioning from Part 1 to Part 2 re-initializes `freq`, `max_freq`, and `cdf`, leaving `low`, `range`, and the byte stream untouched.
- **CDF table computation (`0x17498..0x17624`, `0x17760..0x17854`)**:
  - `inv = 0x8000_0000 // sum(freq)` (32-bit unsigned integer floor division).
  - `cdf[0] = 0`; for `s = 0..M-1`: `cdf[s + 1] = ((inv * prefix_sum[s]) & 0xffffffff) >> 16`.
  - `max_freq[s] = freq[s] + (freq[s] >> 5)`.
- **Encoding a symbol `sym` (`0x17628..0x17854`)**:
  - `r_hi = range >> 15`
  - `off = (r_hi * cdf[sym]) & 0xffffffff`
  - `range = (r_hi * cdf[sym + 1] - off) & 0xffffffff`
  - `low_64 = low + off`; if `low_64 >= 0x1_0000_0000`, propagate carry `+1` backward through `0xff -> 0x00` bytes already written. `low = low_64 & 0xffffffff`.
  - While `(range >> 24) == 0`: emit `(low >> 24) & 0xff`, `low = (low << 8) & 0xffffffff`, `range = (range << 8) & 0xffffffff`.
  - Adapt: `freq[sym] += 1`. If `freq[sym] >= max_freq[sym]`, recompute `max_freq[i] = freq[i] + (freq[i] >> 5)` for all `i` and recompute `cdf`.
- **Encoder flush (`lhdc_enc_arith_clear`, `0x17b54..0x17c3c`)**:
  - If `range < 0x0200_0000`: add `0x0080_0000` to `low` (with carry propagation), set `range = 0x0000_8000` (emits **2** bytes).
  - Else: add `0x0100_0000` to `low` (with carry propagation), set `range = 0x0080_0000` (emits **1** byte).
  - Emit `(low >> 24) & 0xff`, shift `low <<= 8` and check `(old_range >> 16) & 0xff`; repeat while zero (`2` bytes if `range < 0x0200_0000`, `1` byte otherwise).
- **Decoder synchronization (`rewind_bytes`)**:
  - Decoder loads `code` from the first 4 bytes of the range stream, initializes `low = 0`, `range = 0xffffffff`, and decodes the exact sequence of Part 1 and Part 2 symbols by matching `((code - low) & 0xffffffff) < ((range >> 15) * cdf[s + 1]) & 0xffffffff` using the identical `range` updates and `(range >> 24) == 0` byte shifts.
  - Because `code` buffers 4 bytes ahead whereas `lhdc_enc_arith_clear` emits `flush_bytes = 2` (if `range < 0x0200_0000`) or `1` (otherwise) before ending byte output, the decoder rewinds its bitreader by `(4 - flush_bytes) * 8` bits immediately after the final symbol so the next bit aligns with `lpc_shift`.

## 6. Per-channel compressed bitstream layout (`lhdc_enc_lossless_dataout_1`)

All fields are packed **MSB-first** into big-endian 32-bit words via `lhdc_nbyte_program_3` / `lhdc_nbyte_program_clear` (`0x1d280..0x1dce0`). No byte alignment exists between fields.

| Order | Width (bits) | Signedness / Format | Field |
| --- | --- | --- | --- |
| 1 | `1` | `u1` | Lossless flag (`1` = lossless, `0` = lossy MDCT). |
| 2 | `1` | `u1` | `lpc_mode` (`0` = steady-state `L = N`, `1` = overlap transition `L = M + N`). |
| 3 | `2` | `u2` | `P - 5` (`P in {5, 6, 7, 8}`). |
| 4 | variable (`8 * arith_bytes`) | byte stream via range coder | Range-coded Part 1 + Part 2 base-4 quotient stream (`num_res = L - P` values). |
| 5 | `8` | `u8` | `lpc_shift` (`0..31`; masked low 8 bits). |
| 6 | `P * 9` | `P` x `i9` (two's complement) | `q_lpc[0..P-1]` (`[-256, 255]`, `q_lpc[0]` multiplies `x[n - P]`). Always present (`P >= 5`). |
| 7 | `4` (16-bit) or `5` (24-bit) | `u4` / `u5` | Rice remainder bit width `k_rice`. |
| 8 | `num_res * k_rice` | `num_res` x `u(k_rice)` | Rice LSBs `zz[j] & ((1 << k_rice) - 1)` for `j = 0..num_res-1`. Omitted (`0` bits) if `k_rice == 0`. |
| 9 | variable (`P` samples) | `P` x signed two's complement | Warmup samples `x_buf[0..P-1]`. When `lpc_mode == 0`: `P * bps` bits (`16` or `24` bits/sample). When `lpc_mode == 1`: per-sample bit widths `[3, 6, 7, 8, 9, 10, 10, 10][0..P-1]` (16-bit) or `[11, 14, 15, 16, 17, 18, 18, 18][0..P-1]` (24-bit). |
| 10 | remainder to `enc_frm_len * 8` | `0`-bits | `lhdc_nbyte_program_clear` flushes partial bits with `0`s; outer channel buffer is zero-padded to `enc_frm_len` bytes. |

### 6.1 Sample reconstruction

For each channel independently:
1. Decode `warmup[0..P-1]` and initialize `x[0..P-1] = warmup[0..P-1]`.
2. For `j = 0 .. num_res - 1`:
   - `zz = (q_vals[j] << k_rice) | lsbs[j]`
   - `res = (zz >> 1) ^ -(zz & 1)`
   - `pred = (sum_{i=0}^{P-1} q_lpc[i] * x[j + i]) >> lpc_shift`
   - `x[P + j] = pred + res`
3. If `lpc_mode == 0`, output `x[0..N-1]`. If `lpc_mode == 1`, discard the `M` crossfaded prefix samples and output `x[M..M+N-1]`.
