/*
 * Copyright (C) 2025 The Android Open Source Project
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef _LHDCV5BT_H_
#define _LHDCV5BT_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct lhdc_cb_t lhdc_cb_t;
typedef struct lhdc_cb_t *HANDLE_LHDC_BT;
typedef HANDLE_LHDC_BT HANDLE_LHDCV5_BT;
typedef int32_t STATUS_LHDC_BT;

#define LHDC_SR_44100HZ 44100
#define LHDC_SR_48000HZ 48000
#define LHDC_SR_96000HZ 96000
#define LHDC_SR_192000HZ 192000

#define LHDCV5_SR_44100HZ LHDC_SR_44100HZ
#define LHDCV5_SR_48000HZ LHDC_SR_48000HZ
#define LHDCV5_SR_96000HZ LHDC_SR_96000HZ
#define LHDCV5_SR_192000HZ LHDC_SR_192000HZ

#define LHDCBT_SMPL_FMT_S16 16
#define LHDCBT_SMPL_FMT_S24 24
#define LHDCV5BT_SMPL_FMT_S16 LHDCBT_SMPL_FMT_S16
#define LHDCV5BT_SMPL_FMT_S24 LHDCBT_SMPL_FMT_S24

#define LHDC_FRAME_2P5MS 25
#define LHDC_FRAME_5MS 50
#define LHDC_FRAME_10MS 100
#define LHDCV5_FRAME_2P5MS LHDC_FRAME_2P5MS
#define LHDCV5_FRAME_5MS LHDC_FRAME_5MS
#define LHDCV5_FRAME_10MS LHDC_FRAME_10MS

#define LHDC_ENC_INTERVAL_10MS 10
#define LHDC_ENC_INTERVAL_20MS 20
#define LHDCV5_ENC_INTERVAL_10MS LHDC_ENC_INTERVAL_10MS
#define LHDCV5_ENC_INTERVAL_20MS LHDC_ENC_INTERVAL_20MS

#define LHDC_QUALITY_LOW0 0
#define LHDC_QUALITY_LOW1 1
#define LHDC_QUALITY_LOW2 2
#define LHDC_QUALITY_LOW3 3
#define LHDC_QUALITY_LOW4 4
#define LHDC_QUALITY_LOW 5
#define LHDC_QUALITY_MID 6
#define LHDC_QUALITY_HIGH 7
#define LHDC_QUALITY_HIGH1 8
#define LHDC_QUALITY_HIGH2 9
#define LHDC_QUALITY_HIGH3 10
#define LHDC_QUALITY_HIGH4 11
#define LHDC_QUALITY_HIGH5 12
#define LHDC_QUALITY_MAX_BITRATE 12
#define LHDC_QUALITY_AUTO 13
#define LHDC_QUALITY_UNLIMIT 14
#define LHDC_QUALITY_CTRL_RESET_ABR 128
#define LHDC_QUALITY_CTRL_END 129
#define LHDC_QUALITY_INVALID 130

#define LHDCV5_QUALITY_LOW0 LHDC_QUALITY_LOW0
#define LHDCV5_QUALITY_LOW1 LHDC_QUALITY_LOW1
#define LHDCV5_QUALITY_LOW2 LHDC_QUALITY_LOW2
#define LHDCV5_QUALITY_LOW3 LHDC_QUALITY_LOW3
#define LHDCV5_QUALITY_LOW4 LHDC_QUALITY_LOW4
#define LHDCV5_QUALITY_LOW LHDC_QUALITY_LOW
#define LHDCV5_QUALITY_MID LHDC_QUALITY_MID
#define LHDCV5_QUALITY_HIGH LHDC_QUALITY_HIGH
#define LHDCV5_QUALITY_HIGH1 LHDC_QUALITY_HIGH1
#define LHDCV5_QUALITY_HIGH2 LHDC_QUALITY_HIGH2
#define LHDCV5_QUALITY_HIGH3 LHDC_QUALITY_HIGH3
#define LHDCV5_QUALITY_HIGH4 LHDC_QUALITY_HIGH4
#define LHDCV5_QUALITY_HIGH5 LHDC_QUALITY_HIGH5
#define LHDCV5_QUALITY_MAX_BITRATE LHDC_QUALITY_MAX_BITRATE
#define LHDCV5_QUALITY_AUTO LHDC_QUALITY_AUTO
#define LHDCV5_QUALITY_UNLIMIT LHDC_QUALITY_UNLIMIT
#define LHDCV5_QUALITY_CTRL_RESET_ABR LHDC_QUALITY_CTRL_RESET_ABR
#define LHDCV5_QUALITY_CTRL_END LHDC_QUALITY_CTRL_END
#define LHDCV5_QUALITY_INVALID LHDC_QUALITY_INVALID

#define LHDC_MTU_MIN 300
#define LHDC_MTU_2MBPS 660
#define LHDC_MTU_3MBPS 1023
#define LHDC_MTU_MHDT_4DH5 1392
#define LHDC_MTU_MHDT_6DH5 2089
#define LHDC_MTU_MHDT_8DH5 2820
#define LHDC_MTU_MAX 8192

#define LHDCV5_MTU_MIN LHDC_MTU_MIN
#define LHDCV5_MTU_2MBPS LHDC_MTU_2MBPS
#define LHDCV5_MTU_3MBPS LHDC_MTU_3MBPS
#define LHDCV5_MTU_MHDT_4DH5 LHDC_MTU_MHDT_4DH5
#define LHDCV5_MTU_MHDT_6DH5 LHDC_MTU_MHDT_6DH5
#define LHDCV5_MTU_MHDT_8DH5 LHDC_MTU_MHDT_8DH5
#define LHDCV5_MTU_MAX LHDC_MTU_MAX

#define LHDC_VERSION_1 1
#define LHDC_VERSION_INVALID 2
#define LHDCV5_VERSION_1 LHDC_VERSION_1
#define LHDCV5_VERSION_INVALID LHDC_VERSION_INVALID

#define LHDC_ENC_TYPE_UNKNOWN 0
#define LHDC_ENC_TYPE_LHDC 1
#define LHDC_ENC_TYPE_INVALID 2

#define LHDC_LLESS_DISABLED 0
#define LHDC_LLESS_ENABLED 1
#define LHDC_LLESS_OFF 0
#define LHDC_LLESS_ON 1
#define LHDC_LLESS_RAW_DISABLED 0
#define LHDC_LLESS_RAW_ENABLED 1

#define LHDCV5_LLESS_DISABLED LHDC_LLESS_DISABLED
#define LHDCV5_LLESS_ENABLED LHDC_LLESS_ENABLED
#define LHDCV5_LLESS_OFF LHDC_LLESS_OFF
#define LHDCV5_LLESS_ON LHDC_LLESS_ON
#define LHDCV5_LLESS_RAW_DISABLED LHDC_LLESS_RAW_DISABLED
#define LHDCV5_LLESS_RAW_ENABLED LHDC_LLESS_RAW_ENABLED

#define LHDC_FRET_SUCCESS 0
#define LHDC_FRET_INVALID_INPUT_PARAM -1
#define LHDC_FRET_INVALID_HANDLE_CB -2
#define LHDC_FRET_INVALID_HANDLE_PARA -3
#define LHDC_FRET_INVALID_HANDLE_ENC -4
#define LHDC_FRET_INVALID_HANDLE_CBUF -5
#define LHDC_FRET_INVALID_HANDLE_AR -6
#define LHDC_FRET_INVALID_CODEC -7
#define LHDC_FRET_CODEC_NOT_READY -8
#define LHDC_FRET_AR_NOT_READY -9
#define LHDC_FRET_ERROR -10
#define LHDC_FRET_BUF_NOT_ENOUGH -11

#define LHDCV5_FRET_SUCCESS LHDC_FRET_SUCCESS
#define LHDCV5_FRET_INVALID_INPUT_PARAM LHDC_FRET_INVALID_INPUT_PARAM
#define LHDCV5_FRET_INVALID_HANDLE_CB LHDC_FRET_INVALID_HANDLE_CB
#define LHDCV5_FRET_INVALID_HANDLE_PARA LHDC_FRET_INVALID_HANDLE_PARA
#define LHDCV5_FRET_INVALID_HANDLE_ENC LHDC_FRET_INVALID_HANDLE_ENC
#define LHDCV5_FRET_INVALID_HANDLE_CBUF LHDC_FRET_INVALID_HANDLE_CBUF
#define LHDCV5_FRET_INVALID_HANDLE_AR LHDC_FRET_INVALID_HANDLE_AR
#define LHDCV5_FRET_INVALID_CODEC LHDC_FRET_INVALID_CODEC
#define LHDCV5_FRET_CODEC_NOT_READY LHDC_FRET_CODEC_NOT_READY
#define LHDCV5_FRET_AR_NOT_READY LHDC_FRET_AR_NOT_READY
#define LHDCV5_FRET_ERROR LHDC_FRET_ERROR
#define LHDCV5_FRET_BUF_NOT_ENOUGH LHDC_FRET_BUF_NOT_ENOUGH

/*
 * Use only live handles from lhdcv5BT_get_handle. Serialize all calls on a
 * handle, including getters, encode, reinitialization and free. Free it once.
 * Checks for null and alignment cannot establish that a handle is still live.
 * Pass writable storage for output arguments.
 */
int32_t lhdcv5BT_get_handle(uint32_t version, HANDLE_LHDC_BT *handle);

int32_t lhdcv5BT_free_handle(HANDLE_LHDC_BT handle);

/* Returns the PCM sample count per channel in one codec frame. */
int32_t lhdcv5BT_get_block_Size(HANDLE_LHDC_BT handle, uint32_t *samples_per_frame);

/*
 * 7-parameter AOSP/PipeWire layout: `is_lossless_enable` repurposes the
 * legacy `reserved` slot (0 preserves lossy-only encoding).
 */
int32_t lhdcv5BT_init_encoder(HANDLE_LHDC_BT handle, uint32_t sampling_freq,
                              uint32_t bits_per_sample, uint32_t bitrate_inx, uint32_t mtu,
                              uint32_t interval, uint32_t is_lossless_enable);

int32_t lhdcv5BT_init_encoder_ex(HANDLE_LHDC_BT handle, uint32_t sampling_freq,
                                 uint32_t bits_per_sample, uint32_t frame_duration,
                                 uint32_t bitrate_inx, uint32_t mtu, uint32_t interval,
                                 uint32_t is_lossless_enable);

/*
 * Pass one frame of signed, interleaved little-endian stereo PCM. For N samples
 * per channel from lhdcv5BT_get_block_Size, supply 4*N bytes for S16 or 6*N for
 * packed S24 (three bytes per sample, not a 32-bit slot). Extra input bytes do
 * not encode another frame. out_buf_bytes is the output capacity in bytes.
 *
 * Encode borrows both buffers until it returns. Keep initialized PCM unchanged
 * and keep the output buffer exclusively writable for the full declared
 * lengths. Each buffer must be within one allocation, and the two must not
 * overlap. Use separate writable counters outside both buffers to keep both
 * results. Output may be uninitialized. On success, read only the packet prefix
 * reported in p_out_bytes. p_out_frames counts the codec frames in that packet.
 * Both counts are zero when a successful call buffers a frame without emitting
 * a packet. LHDC_FRET_BUF_NOT_ENOUGH can indicate short PCM or short output.
 */
int32_t lhdcv5BT_encode(HANDLE_LHDC_BT handle, void *p_in_pcm, uint32_t pcm_bytes,
                        uint8_t *p_out_buf, uint32_t out_buf_bytes, uint32_t *p_out_bytes,
                        uint32_t *p_out_frames);

/* Reports the rounded target in kb/s, not the emitted codec rate. */
int32_t lhdcv5BT_get_bitrate(HANDLE_LHDC_BT handle, uint32_t *bitrate);

int32_t lhdcv5BT_set_bitrate(HANDLE_LHDC_BT handle, uint32_t bitrate_inx);

/* Sets a stereo payload target in bit/s, excluding LHDC frame headers. */
int32_t lhdcv5BT_set_bitrate_bps(HANDLE_LHDC_BT handle, uint32_t bitrate_bps);

int32_t lhdcv5BT_set_max_bitrate(HANDLE_LHDC_BT handle, uint32_t max_bitrate_inx);

int32_t lhdcv5BT_set_min_bitrate(HANDLE_LHDC_BT handle, uint32_t min_bitrate_inx);

/*
 * Use on every non-RAW AUTO tick. queueLen counts packets waiting in the
 * caller's transport queue. Supply usable codec capacity in bit/s, including
 * LHDC frame headers, after reserving transport overhead and any margin.
 * Changes apply from the next packet. Budgets below the minimum return an
 * error without changing the rate.
 */
int32_t lhdcv5BT_adjust_bitrate_with_capacity(HANDLE_LHDC_BT handle,
                                              uint32_t queueLen,
                                              uint32_t capacity_bps);

/* queueLen counts packets waiting in the caller's transport queue. */
int32_t lhdcv5BT_adjust_bitrate(HANDLE_LHDC_BT handle, uint32_t queueLen);

int32_t lhdcv5BT_get_bitrate_inx(HANDLE_LHDC_BT handle, uint32_t bitrate, uint32_t *bitrate_inx);

int32_t lhdcv5BT_set_target_bitrate_inx(HANDLE_LHDC_BT handle, uint32_t bitrate_inx);

int32_t lhdcv5BT_set_abr_default_bitrate_inx(HANDLE_LHDC_BT handle, uint32_t bitrate_inx);

int32_t lhdcv5BT_set_abr_max_bitrate_inx(HANDLE_LHDC_BT handle, uint32_t max_bitrate_inx);

int32_t lhdcv5BT_set_ext_func_state(HANDLE_LHDC_BT handle, uint32_t ext_func, uint32_t enabled,
                                    void *para, uint32_t para_len);

int32_t lhdcv5BT_set_lossless_enable(HANDLE_LHDC_BT handle, uint32_t enabled);

int32_t lhdcv5BT_get_lossless_status(HANDLE_LHDC_BT handle, uint32_t *status);

int32_t lhdcv5BT_set_lossless_raw_enable(HANDLE_LHDC_BT handle, uint32_t enabled);

int32_t lhdcv5BT_get_lossless_raw_enabled(HANDLE_LHDC_BT handle, uint32_t *enabled);

int32_t lhdcv5BT_set_current_mtu(HANDLE_LHDC_BT handle, uint32_t mtu);

#ifdef __cplusplus
}
#endif

#endif /* _LHDCV5BT_H_ */
