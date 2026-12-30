# LHDC v5 lossless integration specification

This document specifies the C ABI contract, hybrid ABR/VBR state machine, PipeWire BlueZ5 patch plan, and Rust module layout required to extend AOSP `liblhdcv5` with LHDC v5 lossless and lossless-raw support.

## 1. C ABI contract (`lhdcv5BT_*`)

The Rust library exports `lhdcv5BT_*` from `liblhdcv5.so` using [this crate's header](../include/lhdcv5BT.h). The table compares it with the vendor interfaces. A matching symbol name does not imply a matching function signature, in particular for `lhdcv5BT_init_encoder` (see Section 1.4).

### 1.1 Handle lifecycle and core encoding

| Symbol | This crate's Rust C ABI | Savitech V5.2.5 / V5.3.0.1 signature | Notes |
| --- | --- | --- | --- |
| `lhdcv5BT_get_handle` | `int32_t (uint32_t version, HANDLE_LHDC_BT *h)` | `int32_t (int32_t version, HANDLE_LHDC_BT *h)` | Allocates encoder context (`version = 1` for `VERSION_1`). |
| `lhdcv5BT_free_handle` | `int32_t (HANDLE_LHDC_BT h)` | `int32_t (HANDLE_LHDC_BT h)` | Frees encoder context. |
| `lhdcv5BT_get_block_Size` | `int32_t (HANDLE_LHDC_BT h, uint32_t *samples_per_frame)` | `int32_t (HANDLE_LHDC_BT h, int32_t *samples_per_frame)` | Returns PCM samples per channel in one frame (`240` at 44.1/48 kHz, `480` at 96 kHz, `960` at 192 kHz). |
| `lhdcv5BT_init_encoder` | `int32_t (h, uint32_t sr, uint32_t bits, uint32_t bitrate_inx, uint32_t mtu, uint32_t interval, uint32_t is_lossless_enable)` | V5.2.5 `.so`: reads 6 params (`h..interval`, hardcodes `frame_duration = 50`, `is_lossless_enable = 0` to `lhdcv5_util_init_encoder`). V5.2.5 header: 9 params, ending with `is_br128_enable`. Pinned AOSP17 header and source: 8 params, with `frame_duration` after `bits` and `is_lossless_enable` last. | ABI divergence; see Section 1.4. |
| `lhdcv5BT_encode` | `int32_t (h, void *in_pcm, uint32_t in_bytes, uint8_t *out, uint32_t out_buf_bytes, uint32_t *out_bytes, uint32_t *out_frames)` | Legacy 6-arg `(h, in_pcm, in_bytes, out, out_bytes, out_frames)` | Consumes one interleaved, signed little-endian stereo PCM frame: `4*N` bytes for S16 or `6*N` for packed S24, where `N` is the sample count per channel. Extra bytes do not encode another frame. `out_buf_bytes` is output capacity in bytes; the counters report emitted packet bytes and codec frames, or both zero while buffering. Short PCM or short output can return `LHDC_FRET_BUF_NOT_ENOUGH` (`-11`). |

### 1.2 Bitrate, MTU, and lossless control symbols

| Symbol | Purpose | Behavior across targets |
| --- | --- | --- |
| `lhdcv5BT_get_bitrate` | Query rounded target bitrate (kb/s), not the emitted bitrate | Required by PipeWire `a2dp-codec-lhdc.c` and AOSP. |
| `lhdcv5BT_set_bitrate` | Set active bitrate (`bitrate_inx`) | Required by PipeWire ABR and AOSP. |
| `lhdcv5BT_set_bitrate_bps` | Set the nominal stereo payload target in bit/s, excluding LHDC frame headers (`uint32_t bitrate_bps`) | Clamps non-zero values to `[table[min_inx]*1000, table[max_inx]*1000]`; rejects `0` with `-1`; updates `lossless_on` at `>= table[HIGH]*1000` when lossless is enabled. |
| `lhdcv5BT_set_max_bitrate` | Set ABR/VBR upper ceiling (`bitrate_inx`) | Clamps ceiling; AOSP Rust drops values above `1000`. |
| `lhdcv5BT_set_min_bitrate` | Set ABR/VBR lower floor (`bitrate_inx`) | Clamps floor. |
| `lhdcv5BT_adjust_bitrate` | Run internal ABR/VBR step from BT `queueLength` | The Savitech AOSP17 caller invokes it in AUTO. The pinned AOSP Rust caller records queue length but leaves the ABR call disabled; pinned upstream PipeWire has no codec feedback callback. |
| `lhdcv5BT_get_bitrate_inx` | Map kbps (`uint32_t`) to `LHDCV5_QUALITY_*` (`uint32_t *`) | Exported in V5.2.5 `liblhdcv5BT_enc.so` (`0x6020`) and V5.3.0.1. |
| `lhdcv5BT_set_target_bitrate_inx` | Apply concrete `bitrate_inx` directly (`0..12`) | Exported in V5.2.5 (`0x60d0`) and V5.3.0.1. |
| `lhdcv5BT_set_lossless_raw_enable` / `lhdcv5BT_get_lossless_raw_enabled` | Toggle and query lossless raw mode (`uint32_t enabled` / `uint32_t *enabled`) | Exported in V5.2.5 (`0x4260`, no-op stub) and V5.3.0.1 (`lhdcv5_util_set_lossless_raw_enabled`). |
| `lhdcv5BT_set_lossless_enable` / `lhdcv5BT_get_lossless_status` / `lhdcv5BT_set_current_mtu` | Explicit lossless enable (`uint32_t`), active status query (`uint32_t *`), and runtime MTU update (`uint32_t`) | Exposed in V5.3.0.1 (`lhdcv5BT_set_lossless_enable` / `get_lossless_status` / `set_current_mtu`). V5.2.5 wrapper activates lossless when `is_lossless_enable == 1` in `lhdcv5_util_init_encoder` + `lhdcv5_util_set_lossless_status(1)` upon ABR promotion. |
| `lhdcv5BT_set_abr_default_bitrate_inx` / `lhdcv5BT_set_abr_max_bitrate_inx` | Configure ABR initial and max index | Exported in V5.2.5 (`0x61f0`, `0x62b0`). |
| `lhdcv5BT_set_ext_func_state` | Legacy META/AR/LARC/GYRO2D toggle | Exported in V5.2.5 (`0x5ac0`), dropped in V5.3.0.1 (`V5.2.8_r1`). Stub to `0` when unused. |

### 1.3 Quality indices and VBR bitrate tables

`liblhdcv5.so` stores 15-entry `uint32_t` tables (indices `0..14`) mapping `LHDCV5_QUALITY_*` enums to kbps:

| Index | Enum name | 44.1k std | 48k / 96k / 192k std & 16-bit lossless | 24-bit `lless24` (44.1k / 48k / 192k) | 24-bit `lless24_96k` |
| --- | --- | --- | --- | --- | --- |
| `0` | `LHDCV5_QUALITY_LOW0` | `64` | `64` | `64` | `64` |
| `1` | `LHDCV5_QUALITY_LOW1` | `160` | `160` | `160` | `160` |
| `2` | `LHDCV5_QUALITY_LOW2` | `192` | `192` | `192` | `192` |
| `3` | `LHDCV5_QUALITY_LOW3` | `240` | `256` | `240` (44k) / `256` | `256` |
| `4` | `LHDCV5_QUALITY_LOW4` | `320` | `320` | `320` | `320` |
| `5` | `LHDCV5_QUALITY_LOW` | `400` | `400` | `400` | `400` |
| `6` | `LHDCV5_QUALITY_MID` | `480` | `500` | `480` (44k) / `500` | `500` |
| `7` | `LHDCV5_QUALITY_HIGH` | `900` | `900` | `1350` | `2700` |
| `8` | `LHDCV5_QUALITY_HIGH1` | `1000` | `1000` | `1500` | `3000` |
| `9` | `LHDCV5_QUALITY_HIGH2` | `1100` | `1100` | `1650` | `3300` |
| `10` | `LHDCV5_QUALITY_HIGH3` | `1200` | `1200` | `1800` | `3600` |
| `11` | `LHDCV5_QUALITY_HIGH4` | `1300` | `1300` | `1950` | `3900` |
| `12` | `LHDCV5_QUALITY_HIGH5` | `1400` | `1400` | `2100` | `4200` |
| `13` | `LHDCV5_QUALITY_AUTO` | `99999` | `99999` | `99999` | `99999` |
| `14` | `LHDCV5_QUALITY_UNLIMIT` | `1536000` | `1536000` | `1536000` | `1536000` |

**Stack setting and library index are different.** In [AOSP Android 17 (`c77db469`)](https://android.googlesource.com/platform/packages/modules/Bluetooth/+/c77db469de80f86660bc053bec4dee0c5d4b947c/system/stack/a2dp/a2dp_vendor_lhdcv5_encoder.cc#239), the caller translates `A2DP_LHDC_QUALITY_ABR = 9` to the [library's `LHDC_QUALITY_AUTO = 13`](https://android.googlesource.com/platform/packages/modules/Bluetooth/+/c77db469de80f86660bc053bec4dee0c5d4b947c/system/audio/codecs/lhdcv5/include/lhdcv5_api.h#143) before calling the seven-argument initializer. The Savitech AOSP17 caller at `9ec21b2` does the corresponding translation before its eight-argument call.

The pinned V5.2.5 prebuilt `liblhdcv5BT_enc.so` remaps a library argument of `9` to `13` in its initializer (`0x5cb4..0x5cbc`). **This crate does not alias `9` to AUTO.** Both Rust C init symbols and `lhdcv5BT_set_bitrate` interpret `9` as fixed `HIGH2` and `13` as `AUTO`. A caller that passes a literal `9` to request AUTO must translate it in the caller or rebuild against this header. A blanket remap in the library would break legitimate `HIGH2` requests.

### 1.4 `lhdcv5BT_init_encoder` signature reconciliation

At Savitech AOSP17 commit `9ec21b2`, `inc/lhdcv5BT.h`, `src/lhdcv5BT_enc.c`, and the Android caller `a2dp_vendor_lhdcv5_encoder.cc` agree on eight arguments:

```c
int32_t lhdcv5BT_init_encoder(
    HANDLE_LHDC_BT handle,
    uint32_t sampling_freq,
    uint32_t bits_per_sample,
    uint32_t frame_duration,     // 0.1 ms units; 25 for negotiated 2.5 ms
    uint32_t bitrate_inx,        // 0..13
    uint32_t mtu,                // encoder_mtu = bt_mtu - 14 (RTP 12B + LHDC 2B)
    uint32_t interval,           // encode interval in ms (10 or 20)
    uint32_t is_lossless_enable  // 0 or 1
);
```

The AOSP17 wrapper calls the eight-argument `lhdcv5_util_init_encoder` with `bitrate_inx` before `frame_duration`. The older V5.2.5 headers `inc/lhdcv5BT.h` and `include/lhdcv5_api.h` declare nine-argument wrapper and utility functions, both ending with `is_br128_enable`. `tools/oracle_driver.c` uses that older utility signature; the declarations do not establish the ABI of the older prebuilt wrapper.

The Rust library keeps the seven-argument ABI used by the pinned AOSP Rust caller and [upstream PipeWire](https://github.com/PipeWire/pipewire/blob/9badfb1aab321279029797b7881e4cb4e87e8493/spa/plugins/bluez5/a2dp-codec-lhdc.c#L409-L424): `lhdcv5BT_init_encoder(handle, sr, bits, bitrate_inx, mtu, interval, is_lossless_enable)`. Both callers pass zero in the last slot and stay lossy. PipeWire takes `LHDC_QUALITY_AUTO` from the header it was built against. Only pass one for a negotiated lossless configuration.

For the eight-argument layout, call the Rust symbol `lhdcv5BT_init_encoder_ex`. It inserts `frame_duration` before `bitrate_inx`. Do not bind a Savitech eight-argument call to the unsuffixed Rust symbol. Unlike the vendor API, the Rust streaming encoder accepts only `50`. Use `lhdcv5BT_get_block_Size` for the actual sample count. At 44.1 kHz, 240 samples take about 5.44 ms.

### 1.5 `frame_per_packet` calculation for `3-DH5`

Disassembly of `lhdcv5_encoder_init` (`0x134e0..0x13760` in `liblhdcv5.so`) gives the exact packetizer math:

1. Validate `mtu` in `[300, 8192]` (`0x13fdc`: `LHDCV5_MTU_2MBPS = 660`, `LHDCV5_MTU_3MBPS = 1023` in `v525/lhdcv5_api.h`).
2. `bytes_per_pcm_sample_pair = (bits >> 2) & ~1` (`4` for 16-bit, `6` for 24-bit, `8` for 32-bit); `bytes_per_pcm_frame = samples_per_frame * bytes_per_pcm_sample_pair`.
3. `pcm_frames_per_tick = floor((sample_rate * bytes_per_pcm_sample_pair * encode_interval_ms / 1000) / bytes_per_pcm_frame + 0.5)` (`20 ms / 5 ms = 4` frames per tick).
4. `encoded_frame_size = ((target_bitrate_bps >> 3) / (sample_rate * bytes_per_pcm_sample_pair)) * bytes_per_pcm_frame` (float bytes per 5 ms frame, where `target_bitrate_bps = kbps * 1000`).
5. `total_bytes_per_tick = floor(encoded_frame_size * pcm_frames_per_tick)`.
6. `num_packets = (mtu <= total_bytes_per_tick) ? (total_bytes_per_tick / mtu) : 1`.
7. `frame_per_packet = pcm_frames_per_tick / num_packets`, decremented while `encoded_frame_size * frame_per_packet > mtu`.
8. `max_encoded_frame_size = (encoded_frame_size * frame_per_packet < mtu) ? floor(encoded_frame_size) : (mtu / frame_per_packet)`.

**3-DH5 (`1021` / `1023` B) numbers for 48 kHz 5 ms lossless**:
- After 12-byte RTP header + 2-byte LHDC payload header (`14` B, matching `a2dp-codec-lhdc.c:607` and `test-a2dp-codec-lhdc.c:488`), `3-DH5` yields `encoder_mtu = 1007 B` (at `1021 B`) or `1009 B` (at `1023 B`), or `888 B` minimum usable encoder payload ceiling when `mtu >= 902 B`.
- At `1400 kbps` (`HIGH5` 16-bit VBR max): `encoded_frame_size = 875.0 B` (`+ 2 B` LHDC frame header in buffer; `877 B <= 888 B`). `frame_per_packet = 1`.
- At `1350 kbps` (`HIGH` 24-bit 48k VBR min): `encoded_frame_size = 843.75 B <= 888 B`. `frame_per_packet = 1`.
- At `2-DH5` (`679 B`, `encoder_mtu = 665 B`): only `900 kbps` (`562.5 B`) and `1000 kbps` (`625.0 B`) fit a 5 ms frame; `1100 kbps` (`687.5 B`) and all 24-bit lossless tiers (`>= 843.75 B`) exceed `665 B`.
- For `1500..2100 kbps` (24-bit 48k `HIGH1..HIGH5`) and `2700..4200 kbps` (24-bit 96k), encoded frames range from `937.5 B` to `2625.0 B`. Only up to `1650 kbps` (`1031.25 B`, borderline above `1007 B`) / `1500 kbps` (`937.5 B`) fits unfragmented `3-DH5`; higher bitrates require controller fragmentation or `mtu > 1021`.

## 2. Hybrid ABR and VBR state machine

`lhdcv5BT_adjust_bitrate(handle, queueLength)` implements a two-regime state machine switching between lossy ABR and lossless VBR (`liblhdcv5BT_enc.so` `0x49b0..0x5ab0`, `liblhdcv5.so` `0x1038c..0x11500`, `src/lhdcv5BT_abr.c`).

### Rust AUTO policy

The Rust packetizer divides the encoder MTU by the largest possible frame, including its two-byte header and any enabled RAW fallback that fits. The packet interval limits the number of frames. An MTU change can shorten a packet in progress but cannot add frames to it. The new MTU must fit the queued bytes plus the largest next frame allowed by either MTU. With 314 bytes queued and RAW enabled at 48 kHz S24, raising the MTU from 665 to 1442 bytes would allow a 1442-byte RAW frame. The setter rejects that increase until the packet drains. An MTU of 1756 bytes fits both frames. The formulas in section 1.5 and the transitions below describe the vendor implementation.

In lossy AUTO mode a nonempty queue starts a four-reading window. Each reading contributes at most three packets. On the next call a sum below four leaves the target unchanged, four through eight reduces it by 20%, and nine or more selects the recovery floor. The negotiated minimum still applies. A single spike cancels upward probing without forcing a downshift.

Queue-only recovery probes one extra byte per channel after four empty readings below LOW or ten at higher rates. With a transport budget the encoder lowers the target immediately when a frame would exceed the budget. For recovery it uses the lowest limit observed while the queue was clear and there was room for a larger frame. It waits for 100 such readings below LOW, or above MID when that limit gives at least 1/12 additional headroom. Other increases require 300 readings. At the end of the interval the target can follow the current limit if it is within one payload step of the lowest limit. An upward move from below MID stops at MID first. The packetizer applies changes at packet boundaries.

With lossless enabled, AUTO uses the same queue filter and byte steps while recovering to LOW. At 48 and 96 kHz it waits for 300 clear readings at or above LOW before requesting a supported lossless tier on the next clear tick. At 44.1 kHz, feedback alone does not promote to lossless. AUTO can probe up to one byte per channel below the HIGH frame size. With lossless enabled, `lhdcv5BT_set_bitrate_bps` can still activate a supported HIGH target without leaving AUTO. Check `lhdcv5BT_get_lossless_status` for the active mode rather than the rounded bitrate: at 44.1 kHz S16, both 899,999 and 900,000 bit/s report 900 kbps. Individual channels can still fall back to lossy coding.

In active lossless mode a nonempty queue starts a four-reading window. Each reading contributes at most 12 packets. A total of 24 or more switches the target back to LOW on the next tick. Resetting ABR clears both the queue history and the lossless statistics.

When the transport supplies capacity, the clean interval must also fit a full lossless tier on every reading. While waiting, lossy AUTO can use available capacity up to the frame size below HIGH. Promotion is capped at the lowest tier ceiling observed during the clean interval. An active compressed-lossless stream steps down to a fitting tier at the next packet boundary, or falls to lossy when HIGH no longer fits. A budget below the smallest allowed complete frame, including zero, returns `LHDC_FRET_INVALID_INPUT_PARAM` without changing state. Queue-only feedback does not retain the last capacity limit. Do not retry an infeasible hard cap as a queue-only update. Keep RAW on queue-only feedback because raw fallback can be larger than its nominal compressed frame.

Lossless promotion requires explicit opt-in, a supported format, and room for a complete HIGH frame under both the quality limit and MTU. Only enable it for a receiver known to decode lossless frames. The queue length does not measure available link throughput. If a transport already controls the bitrate, use its controller with the bitrate setters and leave the library's AUTO loop idle.

### 2.1 `lhdcv5_abr_para_t` state fields

Verified offsets inside `lhdcv5_abr_para_t` (`vendor_ref/aosp-lhdc-v525/include/lhdcv5_api.h` and `liblhdcv5.so`):

| Offset | Field | Meaning |
| --- | --- | --- |
| `+0x04` | `sampleRate` | Active sample rate (`44100`, `48000`, `96000`, `192000`) |
| `+0x08` | `bits_per_sample` | `16`, `24`, or `32` |
| `+0x0c` | `bits_per_sample_enc` | Effective codec bit depth (`16` or `24`) |
| `+0x10` | `upBitrateCnt` | ABR promote tick counter |
| `+0x14` | `upBitrateSum` | ABR promote queue sum (`sum(queueLength)`) |
| `+0x18` | `dnBitrateCnt` | ABR / VBR demote tick counter (`0..4`) |
| `+0x1c` | `dnBitrateSum` | ABR / VBR demote queue sum |
| `+0x20` | `lless_upBitrateSum` | Lossy frame count encoded during VBR UP window |
| `+0x24` | `lless_dnBitrateSum` | Lossless frame count encoded during VBR DN window |
| `+0x28` | `lless_upBitrateCnt` | Total frames encoded during VBR UP window |
| `+0x2c` | `lless_dnBitrateCnt` | Total frames encoded during VBR DN window |
| `+0x30` | `lless_upCheckBitrateCnt` | Ticks elapsed in VBR UP window |
| `+0x34` | `lless_dnCheckBitrateCnt` | Ticks elapsed in VBR DN window |
| `+0x38` | `lless_upRateTimeCnt` | VBR UP window length (default `100` ticks) |
| `+0x3c` | `lless_dnRateTimeCnt` | VBR DN window length (default `100` ticks) |
| `+0x40` | `lless_upLossyRatioTh` | `%` lossy frames threshold to lower bitrate (default `0`) |
| `+0x44` | `lless_dnLosslessRatioTh` | `%` lossless frames threshold to raise bitrate (default `100`) |
| `+0x48` | `lless_vbr_dbg_tick` | Wrapper VBR logging counter (prints stats every `50` ticks) |
| `+0x60` | `bitrate` | Active bitrate in kbps |
| `+0x64` | `bitrate_inx` | Configured quality index (`13` = `AUTO` required for ABR/VBR) |
| `+0x68` | `is_lless_enabled` | Negotiated lossless capability (`1` enabled) |
| `+0x6c` | `is_lless_on` | Current lossless runtime state (`1` in VBR, `0` in ABR) |
| `+0x70` | `is_lless_raw_enabled` | Lossless raw mode enabled (`1` active) |

Defaults set during `lhdcv5BT_init_encoder` when `quality == AUTO` (`0x5de8..0x5e84`): `lless_upLossyRatioTh = 0`, `lless_dnLosslessRatioTh = 100`, `lless_upRateTimeCnt = 100`, `lless_dnRateTimeCnt = 100`.

### 2.2 Frame accounting inside `lhdcv5_encoder_encode`

After encoding each frame (`liblhdcv5.so` `0x161dc..0x16778`):
- **Lossless raw (`is_lless_raw_enabled == 1`)**: `lhdc_v5_enc_check_frame_is_lossless_raw` verifies whether the encoded frame matched raw size. On mismatch (`raw_mismatch == 1`), `lhdcv5_encoder_encode` forces target bitrate to `HIGH5` (`12`), zeroes `lless_dnBitrateSum`, `lless_dnBitrateCnt`, and `lless_upCheckBitrateCnt`, and stops raw encoding for that step.
- **Standard lossless (`is_lless_raw_enabled == 0`)**: `lhdc_v5_enc_check_frame_ch_is_lossless` checks both channels `ch0` and `ch1`.
  - Both channels lossless (`ch0 == 1 && ch1 == 1`): `lless_dnBitrateSum += 1`, `lless_upBitrateCnt += 1`, `lless_dnBitrateCnt += 1`.
  - Otherwise (lossy fallback frame): `lless_upBitrateSum += 1`, `lless_upBitrateCnt += 1`, `lless_dnBitrateCnt += 1`.

### 2.3 Transitions and state machine diagram

```mermaid
stateDiagram-v2
    [*] --> LossyABR: "init_encoder (AUTO=13, lless_on=0)"
    LossyABR --> LossyABR: "dnBitrateCnt == 4 & queueSum > queueLenTh -> step down\nOR upBitrateCnt == 300 & queueSum == 0 -> step up"
    LossyABR --> LosslessVBR: "upBitrateCnt >= 300, bitrate >= 400 kbps,\nlless_enabled == 1, sr in {48k,96k}, bits in {16,24}\n-> set HIGH2 (1100 / 1650 / 400->VBR), lless_on=1"
    LosslessVBR --> LosslessVBR: "VBR/VBR+: DN losslessRatio >= 100% -> idx+1\nUP lossyRatio > 0% -> idx-1 (within VBR bounds)"
    LosslessVBR --> LossyABR: "dnBitrateCnt >= 4 & avg queueLength > queueLenTh\n-> set 400 kbps, reset counters, lless_on=0"
```

Key verified rules in `liblhdcv5BT_enc.so` and `src/lhdcv5BT_abr.c`:
1. **ABR -> VBR promotion** (`0x50a4..0x54d0`):
   - Preconditions: `bitrate_inx == AUTO (13)`, `is_lless_enabled == 1`, `sampleRate` is `48000` or `96000`, `bits_per_sample` is `16` or `24`, `upBitrateCnt >= 300`, `upBitrateSum == 0` (or below threshold), and current `bitrate >= 400 kbps` (`0x190`).
   - V5.2.5 picks `1100 kbps` (16-bit) or `1650 kbps` (24-bit) when entering lossless from `48 kHz` (`4d60..4d7c`), resets UP/DN/VBR counters, and calls `lhdcv5_util_set_lossless_status(handle, 1)`. V5.3.0.1 (`lhdcv5BT_abr.c`) promotes straight from `400 kbps` (`LOW`) using `LHDCV5_QUALITY_HIGH` (`900` / `1350`) or `HIGH2` (`1100` / `1650`) depending on `raw` / sample rate, and enters `vbr_plus_process` when `raw_enable == 1`.
2. **VBR -> ABR demotion** (`0x5658..0x5744`, `0x5960..0x5a74`):
   - Triggered when `dnBitrateCnt >= 4` (`ABR_DOWN_RATE_TIME_CNT`) and `dnBitrateSum / dnBitrateCnt > queueLenThreshold` (A2DP queue length threshold).
   - Steps directly back to `400 kbps` (`abr_table[0..max]` lookup >= `400`), resets all 4 counter pairs (`down`, `up`, `vbr_down`, `vbr_up`), and calls `lhdcv5_util_set_lossless_status(handle, 0)`.
3. **Inside VBR (`lhdcv5_util_vbr_process` @ `0x109d0`)**:
   - **Raise quality (DN check)**: runs when `lless_dnCheckBitrateCnt >= lless_dnRateTimeCnt` (`100`). Resets `lless_dnBitrateSum`, `lless_dnBitrateCnt`, `lless_dnCheckBitrateCnt`. Computes `losslessRatio = (lless_dnBitrateSum / lless_dnBitrateCnt) * 100.0`. If `losslessRatio >= float(lless_dnLosslessRatioTh)` (`100`), increments `bitrate_inx` by `+1` within `[min_vbr, max_vbr)` (`[900..1400)` for 48k 16-bit, `[1350..2100)` for 48k 24-bit, `[2700..4200)` for 96k 24-bit). Because `losslessRatio` stays `100%` if all frames fit losslessly, bitrate steps upward toward `HIGH5` to give headroom; once `>= 100%` fails (lossy frames appear), it stops climbing.
   - **Lower bitrate (UP check)**: runs when DN did not adjust and `lless_upCheckBitrateCnt >= lless_upRateTimeCnt` (`100`). Resets `lless_upBitrateSum`, `lless_upBitrateCnt`, `lless_upCheckBitrateCnt`. Computes `lossyRatio = (lless_upBitrateSum / lless_upBitrateCnt) * 100.0`. If `lossyRatio > float(lless_upLossyRatioTh)` (`0`), decrements `bitrate_inx` by `-1` within `(min_vbr, max_vbr]`, reducing the per-frame byte budget after observing lossy encoding. A smaller budget does not make an oversized lossless representation fit.
   - **VBR+ (`lhdcv5_util_vbr_plus_process` @ `0x1038c`, used in V5.3.0.1 when `raw_enable == 1`)**: skips the UP/lossy-ratio branch and only checks `lless_dnCheckBitrateCnt >= lless_dnRateTimeCnt`, stepping `bitrate_inx` by `-1` down from `HIGH5` inside `(min_vbr, max_vbr]` before resetting UP VBR counters.
   - Increments `lless_upCheckBitrateCnt` and `lless_dnCheckBitrateCnt` by `1` per call (`0x10e60`, `0x105a0`).

## 3. PipeWire integration and receiver verification

Recorded realme Buds Air8 Pro A2DP capabilities (FW `1.1.0.90`, 11-byte `a2dp_lhdc_v5_t`). These are peer advertisements, not the selected configuration or proof of playback:

`3a 05 00 00 35 4c 35 06 11 f7 80`

| Byte(s) | Field (`a2dp_lhdc_v5_t`) | Value | Decoded bits |
| --- | --- | --- | --- |
| `0..3` | `info.vendor_id` | `3a 05 00 00` | `0x0000053a` (Savitech) |
| `4..5` | `info.codec_id` | `35 4c` | `0x4c35` (LHDC v5) |
| `6` | `sampling_freq` | `0x35` | `44.1k (0x20) \| 48k (0x10) \| 96k (0x04) \| 192k (0x01)` |
| `7` | `bitrate_and_depth` | `0x06` | `minBR=64k (0x00) \| maxBR=1000k (0x00) \| 16b (0x04) \| 24b (0x02)` |
| `8` | `frame_len_and_version` | `0x11` | `FRAME_LEN_5MS (0x10) \| VERSION_1 (0x01)` |
| `9` | `features` | `0xf7` | `LLESS48K (0x80) \| LL (0x40) \| LLESS24BIT (0x20) \| LLESS96K (0x10) \| META (0x04) \| JAS (0x02) \| AR (0x01)` |
| `10` | `reserved` | `0x80` | `LLESS_RAW (0x80)` |

The [firmware trace](https://github.com/gimgiwer/realme-buds-air8-pro-firmware/blob/b40ac9314ad632454e16332cf507cce85256076e/docs/lhdc-lossless.md) follows the advertised flag into staging-buffer sizing. The registered slot-8 decoder chain does not select a separate lossless core on this path. The extracted core rejected the tested lossless vectors in emulation; working lossy playback on these earbuds does not validate compressed lossless or RAW.

### 3.1 Capability negotiation

[Upstream PipeWire’s LHDC v5 source plugin](https://github.com/PipeWire/pipewire/blob/9badfb1aab321279029797b7881e4cb4e87e8493/spa/plugins/bluez5/a2dp-codec-lhdc.c) negotiates only the `LL` low-latency feature, clears the reserved byte and initializes the encoder with `is_lossless = 0`. It also registers no `.abr_process` callback. Replacing the library alone enables neither lossless nor queue-driven adaptation. The experimental `feat/lhdc5-lossless` branch is separate; its 888-byte (48 kHz) and 1692-byte (96 kHz) encoder MTU gates are source policy, not codec limits.

The [PipeWire media sink](https://github.com/PipeWire/pipewire/blob/9badfb1aab321279029797b7881e4cb4e87e8493/spa/plugins/bluez5/media-sink.c#L844-L885) passes unsent bytes to a codec's feedback callback. The Rust [AUTO controller](#rust-auto-policy) needs queued packets. Supply a separate estimate of usable LHDC bit/s after transport overhead for capacity feedback. Use one controller per stream and report each measurement once.

A lossless-aware source must opt in as well as verify the receiver: select mutually supported rate/depth and lossless flags, leave unsupported AR/JAS/META/LARC features clear, and budget a complete frame at the selected tier. Keep RAW disabled for the initial test. RAW uses separate length-based framing and can require a larger packet than compressed lossless. Do not infer a lossless tier from the peer’s lossy bitrate field.

### Experimental PipeWire ABR

The `feat/lhdc5-lossless` branch has its own continuous bitrate controller. The MIT-licensed patch targets `8af729230ccf2bc58cd4d27baa4ef1cb2d18aa9c`. It applies the severe lossy reduction after a blocked send. If queue feedback already reduced the bitrate for that packet, the controller keeps that rate. [PipeWire patch](../contrib/pipewire/lhdc-abr-send-backoff.patch)

For lossy 48 kHz AUTO with a write MTU of at most 679 bytes and a ceiling above 500 kbps, the plugin starts at 500 kbps. At MTU 667 or 679, the first packet carries two 5 ms frames in 642 bytes including headers. Below the last congestion threshold, the controller can increase the target by 1/40 of the ceiling each second. It waits at least five seconds of safe queue before a step that increases packet frequency. At the congestion threshold it uses the longer adaptive backoff. Sustained congestion can trigger a reduction during startup. After a reduction, the controller waits 500 ms before another queue-driven cut.

From a PipeWire worktree at that commit, set `encoder_repo` to the path of your `lhdcv5-encoder` checkout. Install the encoder so Meson can find `lhdcv5.pc` and the continuous bitrate setter, then build and test the plugin.

```sh
git apply --check "$encoder_repo/contrib/pipewire/lhdc-abr-send-backoff.patch"
git apply "$encoder_repo/contrib/pipewire/lhdc-abr-send-backoff.patch"
meson setup build-lhdc -Dbluez5=enabled -Dbluez5-codec-lhdc=enabled -Dtests=enabled
meson compile -C build-lhdc spa-codec-bluez5-lhdc test-a2dp-codec-lhdc
meson test -C build-lhdc test-a2dp-codec-lhdc --print-errorlogs
```

Replace `libspa-codec-bluez5-lhdc.so` in the overlay already used by WirePlumber. Preserve the previous library for rollback. On a WirePlumber-managed desktop, `systemctl --user restart wireplumber.service` reloads the plugin and briefly interrupts playback. Reconnect the headset and use `wpctl inspect @DEFAULT_AUDIO_SINK@` to check `api.bluez5.codec = "lhdc_v5"`. The build tests cover the congestion callbacks and encoded packet sizes. Use playback on the target headset to assess multipoint dropouts.

### 3.2 Frame size and transport budget

The PipeWire RTP wrapper uses 12 bytes of RTP header and two bytes for LHDC frame count, latency and sequence, leaving `encoder_mtu = write_mtu - 14`. For a 48 or 96 kHz stereo 5 ms frame with a two-byte LHDC header, the Rust encoder uses `2 + 2 * floor(nominal_bps / 3200)` bytes. Each channel is rounded down separately. Size the packet using the negotiated media channel write MTU, not the controller ACL packet length or an EDR packet-type label.

| Stream | Nominal target | LHDC bytes per frame | Minimum write MTU with this wrapper |
| --- | ---: | ---: | ---: |
| 48 kHz S16 compressed | 900 kbps (HIGH) | 564 | 578 |
| 48 kHz S16 compressed | 1000 kbps (HIGH1) | 626 | 640 |
| 48 kHz S16 compressed | 1400 kbps (HIGH5) | 876 | 890 |
| 48 kHz S24 compressed | 1350 kbps (HIGH) | 844 | 858 |
| 48 kHz S24 compressed | 1500 kbps (HIGH1) | 938 | 952 |
| 48 kHz S24 compressed | 2100 kbps (HIGH5) | 1314 | 1328 |
| 48 kHz S16 RAW | 240 samples/channel | 962 | 976 |
| 48 kHz S24 RAW | 240 samples/channel | 1442 | 1456 |
| 96 kHz S24 compressed | 2700 kbps (HIGH) | 1688 | 1702 |

The recorded 679-byte write MTU leaves 665 bytes for LHDC, enough for one S16 HIGH or HIGH1 frame but not S24 HIGH. Fitting the frame does not prove that the receiver decodes it or that the link can sustain the bitrate. At 44.1 kHz, each frame still carries 240 samples, so the frame step is 2940 bit/s rather than 3200 bit/s; lossless AUTO promotion is not enabled at 44.1 kHz. Header v2 is used for active lossless with RAW enabled, or for negotiated 96 kHz lossless, regardless of frame size. See [the bitstream specification](LOSSLESS_SPEC.md#2-outer-frame-header-and-channel-scrambling).

### 3.3 Receiver verification

1. With a documented lossless receiver and a supported stock source, record both firmware versions and play local 48 kHz stereo S16 test audio. Capture AVDTP capabilities, the accepted configuration, media write MTU and actual media frames if the source exposes them. [BlueZ btmon](https://github.com/bluez/bluez/blob/master/doc/btmon.rst) and [Android HCI snoop logs](https://source.android.com/docs/core/connect/bluetooth/verifying_debugging) can capture the exchange. Hardware offload can leave media payloads out of a host trace. Keep raw logs local.
2. Keep the receiver on stock firmware. On a lossless-aware source using this library, record the encoder revision and capture the same information with RAW off and a fixed fitting tier. Use a low-level nonconstant stereo signal for compressed lossless and a louder or incompressible interval followed by the first signal to exercise fallback and recovery. Reassemble media packets, separate RTP and the two-byte LHDC media header, and use its frame count and the negotiated format to decode each codec frame. Check the MTU and both channel kinds. Compare decoded lossless samples with the PCM passed to the encoder. A lossless flag in `Get Capabilities`, an accepted configuration, or clean playback alone does not identify which frames were lossless.
3. Continuous playback with confirmed lossless frames tests receiver interoperability for that configuration. A bit-exact receiver result requires a digital PCM capture after the receiver’s decoder and before EQ, volume, or resampling; an HCI trace or microphone recording cannot provide it. Repeat for S24, RAW or other rates only where the stock pair actually negotiates the mode and the link has room. Test adaptive mode separately so a fallback cannot hide a decoder rejection.

## 4. Rust module layout and AOSP reconciliation

Base crate: `vendor_ref/aosp-liblhdcv5/aosp/` (`Cargo.toml`, `src/lib.rs`, `src/ffi.rs`, `src/lhdc_api.rs`, `src/lhdc_api/lhdc_api_internal.rs`, `src/enc/context.rs`, `src/enc/process.rs`, `src/lhdc_enc/`).

### 4.1 Mismatches between AOSP Rust and Savitech V5.2.5 / V5.3.0.1

| Area | AOSP Rust current behavior | Savitech V5.2.5 / V5.3.0.1 behavior | Reconciliation |
| --- | --- | --- | --- |
| **Frame header v1 vs v2** (`lhdc_enc_header.rs`) | Only `enc_process_header` (v1) exists. `set_hdr_info` omits `0x3ff` masking, so lengths `>= 1024` corrupt `VERSION` bits `[11:10]`. | `enc_process_header_v2` (`0x1a688`) and `enc_modify_enc_frm_len_header_v2` (`0x1a64c`) pack a **13-bit** length across bits `[9:0]` and `[14:12]` (repurposing `JAS`/`AR`/`LARC`), preserving `VERSION \| META` (`0x8c00`), then clear `[14:12]` (`&= 0x8fff`). | Fix `0x3ff` mask in v1; add `enc_process_header_v2` and `enc_modify_enc_frm_len_header_v2`; invoke v2 for lossless 96 kHz and raw PCM fallback. |
| **Bitrate cap** (`enc/process.rs`) | `lhdc_enc_init` and `lhdc_enc_set_bitrate` originally rejected `bitrate > 1000000`. | Supports up to `1400` kbps (16-bit), `2100` kbps (24-bit 48k), `4200` kbps (24-bit 96k), plus `UNLIMIT = 1536000`. | Cap raised to `6_400_000` bps in `lhdc_enc_init` and `lhdc_enc_set_bitrate`; bitrate table selection caps 192 kHz / 24-bit at `1400` kbps when lossless is inactive. |
| **Bitrate tables** (`lhdc_api_internal.rs`) | Android 17's library defines `HIGH2 = 9` and `AUTO = 13`; the stack's ABR setting `9` is a separate value (Section 1.3). | Full 15-entry tables (`LOW0..UNLIMIT`, `900..1400`, `1350..2100`, `2700..4200`); `AUTO = 13`. | `13 = AUTO`, `9..12 = HIGH2..HIGH5`. No `9` alias for AUTO. |
| **Context & workspace fields** (`enc/context.rs`, `lhdc_enc_workspace.rs`) | Only lossy quantization/header state; no lossless enable/raw flags, lossless LPC buffers, or raw PCM fallback path. | `Context` / `workspace` tracks `is_lossless_enable`, `is_lossless_on`, `is_lossless_raw`, `lhdcv5_abr_para_t` lossless/VBR counters, and circular output packet buffer (`cirbuf`). | `Context`, `AbrVbrState`, `CircularBuffer`, and `LosslessEncoder` wired in `enc/context.rs`, `lhdc_api_internal.rs`, `cirbuf.rs`, and `lhdc_enc/lossless/`. |
| **C ABI symbols** (`ffi.rs`, `include/lhdcv5BT.h`) | Exports 10 `lhdcv5BT_*` functions; `init_encoder` takes 7 args (ignores arg 7 `reserved`). | Adds `lhdcv5BT_set_lossless_raw_enable`, `lhdcv5BT_get_bitrate_inx`, `lhdcv5BT_set_target_bitrate_inx`, `lhdcv5BT_adjust_bitrate` (hybrid), `lhdcv5BT_set_abr_*`, V5.3.0.1 lossless enable/status getters. | Exports 23 `lhdcv5BT_*` shims in `src/ffi.rs` (`include/lhdcv5BT.h`, `lhdcv5.pc.in`, `build.rs` SONAME `liblhdcv5.so`) with null, handle-alignment and PCM/output-overlap checks; callers must supply live handles and valid storage; interprets arg 7 of `lhdcv5BT_init_encoder` as `is_lossless_enable` and exports `lhdcv5BT_init_encoder_ex` and `lhdcv5BT_set_bitrate_bps`. |

### 4.2 Rust module layout

```text
├── build.rs                         # Sets cdylib SONAME=liblhdcv5.so
├── include/lhdcv5BT.h               # Self-contained C ABI header (23 lhdcv5BT_* declarations)
├── lhdcv5.pc.in                     # pkg-config template (-llhdcv5)
└── src/
    ├── lib.rs
    ├── ffi.rs                       # Non-panicking lhdcv5BT_* C ABI shims and lhdcv5_enc_ffi_* exports
    ├── lhdc_api.rs                  # Public Rust API: init, init_encoder_ex, encode, lossless toggles, ABR/VBR
    ├── lhdc_api/
    │   ├── cirbuf.rs                # Fixed-capacity circular buffer for framed Bluetooth packets
    │   └── lhdc_api_internal.rs     # 15-entry bitrate tables, 3-DH5 packetizer, AbrVbrState VBR/VBR+ engine
    ├── enc/
    │   ├── context.rs               # Extended with lossless_enable, lossless_on, lossless_raw, LosslessEncoder, frame stats
    │   ├── mod.rs
    │   └── process.rs               # Raised bitrate limit (6_400_000), lossless branch, raw PCM pack, header rewrite
    └── lhdc_enc/
        ├── lhdc_enc_header.rs       # Fixed 0x3ff mask in v1, enc_process_header_v2, enc_modify_enc_frm_len_header_v2
        ├── lhdc_enc_workspace.rs    # Workspace extensions for lossless buffers and per-channel masking history
        ├── perceptual.rs            # Bark/SFM/ATH psychoacoustics, beam-search ADM, exact rate control, RDO/deadzone
        └── lossless/
            ├── mod.rs               # LosslessEncoder entry point, frame-fit check, LPC/entropy dispatch
            ├── arith.rs             # Multi-level asymmetric Golomb-Rice / range coder bitpacker
            ├── dataout.rs           # Entropy stream serialization (dataout_1 / dataout_2)
            ├── lpc.rs               # LPC windowing, autocorrelation/diff estimation, coefficient quantization
            ├── nbyte_esti.rs        # Lossless byte-budget estimator
            └── raw.rs               # Raw 16-bit / 24-bit PCM packing and MTU size check
```

### 4.3 Frame header reconciliation details (`lhdc_enc_header.rs`)

The Rust streaming encoder uses one two-byte outer header per frame. These three cases follow the vendor header layout:
1. **V1 header (`enc_process_header`, `0x1a54c`)**: Used when neither V2 condition below applies, including compressed lossless at 44.1/48 kHz with RAW inactive.
   - Pack `enc_frm_len_usable & 0x03ff` into `hdr.info[9:0]`. Write `hdr.info` as 2 little-endian bytes (`[lo, hi]`).
2. **V2 header (`enc_process_header_v2`, `0x1a688`)**: Used when lossless is active with RAW enabled, even if the frame compresses, or when lossless capability is enabled at 96 kHz, including lossy fallback.
   - Preserve `META | VERSION` (`hdr.info & 0x8c00`), pack `len[9:0]` at bits `[9:0]`, pack `(len >> 10) & 0x7` at bits `[14:12]`.
   - Write 2 LE bytes to `encoded_frame[0..2]`, then clear bits `[14:12]` in stored `hdr.info` (`hdr.info &= 0x8fff`).
3. **RAW PCM length rewrite (`enc_modify_enc_frm_len_header_v2`, `0x1a64c`)**:
   - When the encoder emits RAW PCM, it writes per-channel `new_len = ((bits + 7) >> 3) * samples_per_frame` (`480` at 48 kHz 16-bit, `720` at 48 kHz 24-bit) using the same V2 packing. The lower-level frame encoder also uses this rewrite when its configured width equals a fitting RAW width. The vendor fallback at `0x23314..0x23344` uses the same rewrite.
   - `LLESS_RAW` frames do not set a distinct header flag bit (`VERSION = 1` in both `0x05b5` and `0x05e0`, `0x0690` and `0x06d0`), and `encoded_data_encrypt` runs on the first 8 bytes of each raw channel. When `raw_mode_enabled` is set, raw vs compressed lossless frames are distinguished by per-channel length (`new_len == ((bits + 7) >> 3) * samples_per_frame`), whereas compressed lossless vs lossy fallback uses bit `0` (MSB of byte `0` of unscrambled channel bytes: `1` = lossless, `0` = lossy MDCT).

**Vendor-only per-channel header (`lhdc_v5_enc_encode_hdr_per_ch`, `0x23350`)**: With nonzero `arg8` (`is_hdr_per_ch`), the vendor encoder writes `[hdr][ch0][hdr][ch1]` and returns `(hdr_size + ch_len) * ch_num`. The V5.2.5 utility wrapper passes zero, and the Rust encoder does not emit this layout.

### 4.4 Perceptual lossy pipeline (`perceptual.rs`)

The Rust encoder emits LHDC v5 lossy framing and replaces the AOSP/Savitech lossy heuristics. Earlier sampled outputs decoded in stock-core emulation; this does not verify all rates or receivers on the current revision.
- **Lossless gate isolation**: `mdct_and_avg_eng` computes MDCT bins into per-channel `raw_mdct[ch]` and runs stock `cal_avg_eng` so `lossy_fdata_ave <= segment_eng` gating stays unchanged; perceptual shaping runs only on lossy channels.
- **Psychoacoustic model & beam-search ADM**: computes physical-Hz Bark bands (`khz` actual vs `khz_calc`, skipping inactive 5 ms tail bands above `pixel_num`), asymmetric Bark spreading, SFM tonality, ISO 226/Terhardt ATH, temporal post-masking, and transient onset boosts, then searches `(first_idx in 8..=22, jump[])` through the exact `ADM -> zero-mean -> 4-tap moving_average -> clamp` decoder operator.
- **Exact rate control & refinement**: `measure_lossy_channel_bits` bisects `offset_size` against exact `arith::Encoder` byte cost (testing `symbol_flag` in `{0, 1}`, optimizing `init_bn`, applying `jump_level_top` for both 16-bit and 24-bit, and pulling `valid` cutoff down smoothly under bit starvation), and `lhdc_enc_lossy_nbyte_out` writes overflow-free 1-bit `u64` refinement bits plus exact tail zero-padding.
- **Historical verification (`tests/lossy_quality.rs`, `tests/common/lossy_decoder.rs`)**: The standalone Rust decoder decoded all 14 Savitech ARM64 oracle lossy vectors without desyncs. Earlier release benchmarks covered 156 rows (`44.1 / 48 / 96 kHz`, `16 / 24-bit`, `160–1000 kbps`): mean global SNR improved by `4.96 dB` over AOSP, and NMR dropped by `3.82 dB` on `48 kHz 160–500 kbps` non-tone signals and by `10.16 dB` on `96 kHz 24-bit` non-tone signals. Peak encode time was below `0.33 ms/frame` in that benchmark.
