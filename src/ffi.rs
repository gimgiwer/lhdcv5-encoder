// Copyright (C) 2025, The Android Open Source Project
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

use crate::lhdc_api::*;
use std::mem::MaybeUninit;
use std::slice::{from_raw_parts, from_raw_parts_mut};

#[allow(non_camel_case_types)]
pub type HANDLE_LHDC_BT = *const Context;

#[allow(non_camel_case_types)]
pub type STATUS_LHDC_BT = i32;

#[no_mangle]
pub extern "C" fn lhdcv5_enc_ffi_init() {
    crate::init_logging();
}

fn to_lhdc_fret<T>(res: Result<T>) -> STATUS_LHDC_BT {
    match res {
        Ok(_) => LHDC_FRET_SUCCESS,
        Err(Error::InvalidInputParam) => LHDC_FRET_INVALID_INPUT_PARAM,
        Err(Error::InvalidCodec) => LHDC_FRET_INVALID_CODEC,
        Err(Error::Internal(lhdc_api_internal::Error::BufTooSmall)) => LHDC_FRET_BUF_NOT_ENOUGH,
        Err(Error::Internal(lhdc_api_internal::Error::CodecNotReady)) => LHDC_FRET_CODEC_NOT_READY,
        Err(Error::Internal(lhdc_api_internal::Error::InvalidCodec)) => LHDC_FRET_INVALID_CODEC,
        Err(Error::Internal(lhdc_api_internal::Error::InvalidInputParam)) => {
            LHDC_FRET_INVALID_INPUT_PARAM
        }
        Err(Error::Internal(_)) => LHDC_FRET_ERROR,
    }
}

/// # Safety
///
/// `handle` must be null or a valid, live, properly aligned pointer returned by
/// `lhdcv5BT_get_handle` or `lhdcv5_enc_ffi_get_handle`, with no concurrent
/// mutable access for the duration of the returned borrow.
unsafe fn ctx_ref<'a>(handle: HANDLE_LHDC_BT) -> std::result::Result<&'a Context, STATUS_LHDC_BT> {
    if handle.is_null() || !handle.is_aligned() {
        return Err(LHDC_FRET_INVALID_HANDLE_CB);
    }
    // SAFETY: Caller guarantees `handle` is live and unaliased mutably.
    Ok(unsafe { &*handle })
}

/// # Safety
///
/// `handle` must be null or a valid, live, properly aligned pointer returned by
/// `lhdcv5BT_get_handle` or `lhdcv5_enc_ffi_get_handle`, with exclusive access
/// for the duration of the returned borrow.
unsafe fn ctx_mut<'a>(
    handle: HANDLE_LHDC_BT,
) -> std::result::Result<&'a mut Context, STATUS_LHDC_BT> {
    if handle.is_null() || !handle.is_aligned() {
        return Err(LHDC_FRET_INVALID_HANDLE_CB);
    }
    // SAFETY: Caller guarantees `handle` is live and exclusively borrowed.
    Ok(unsafe { &mut *handle.cast_mut() })
}

fn validate_bool_flag(v: u32) -> std::result::Result<bool, STATUS_LHDC_BT> {
    match v {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(LHDC_FRET_INVALID_INPUT_PARAM),
    }
}

/// # Safety
///
/// `out` must be null or point to writable `size_of::<T>()` bytes.
unsafe fn write_scalar<T>(out: *mut T, value: T) -> std::result::Result<(), STATUS_LHDC_BT> {
    if out.is_null() {
        return Err(LHDC_FRET_INVALID_INPUT_PARAM);
    }
    // SAFETY: `out` checked non-null; `write_unaligned` avoids alignment UB.
    unsafe {
        out.write_unaligned(value);
    }
    Ok(())
}

/// # Safety
///
/// A non-null `handle` must be live and exclusively accessible. Non-null
/// buffers must be valid for the declared lengths in single allocations.
/// PCM must be initialized and readable; output may be uninitialized, but
/// must be writable and accessible only through this call until it returns.
/// Non-null counters must point to writable `u32`-sized storage.
unsafe fn encode_ffi_common(
    handle: HANDLE_LHDC_BT,
    in_pcm: *const u8,
    in_pcm_len: usize,
    out_buf: *mut u8,
    out_buf_len: usize,
    written_bytes: *mut u32,
    written_frames: *mut u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    if in_pcm.is_null() || out_buf.is_null() || written_bytes.is_null() || written_frames.is_null()
    {
        return LHDC_FRET_INVALID_INPUT_PARAM;
    }
    if in_pcm_len > isize::MAX as usize || out_buf_len > isize::MAX as usize {
        return LHDC_FRET_INVALID_INPUT_PARAM;
    }
    let in_start = in_pcm as usize;
    let out_start = out_buf as usize;
    let Some(in_end) = in_start.checked_add(in_pcm_len) else {
        return LHDC_FRET_INVALID_INPUT_PARAM;
    };
    let Some(out_end) = out_start.checked_add(out_buf_len) else {
        return LHDC_FRET_INVALID_INPUT_PARAM;
    };
    if !(in_end <= out_start || out_end <= in_start) {
        return LHDC_FRET_INVALID_INPUT_PARAM;
    }

    // SAFETY: The ranges are non-null, bounded and disjoint. The caller
    // provides initialized PCM and exclusive writable output storage.
    let pcm = unsafe { from_raw_parts(in_pcm, in_pcm_len) };
    // SAFETY: MaybeUninit<u8> permits the caller's unwritten output bytes.
    let out = unsafe { from_raw_parts_mut(out_buf.cast::<MaybeUninit<u8>>(), out_buf_len) };

    let mut out_bytes_val: u32 = 0;
    let mut out_frames_val: u32 = 0;
    let status =
        to_lhdc_fret(cb.enc_process_uninit(pcm, out, &mut out_bytes_val, &mut out_frames_val));

    // Write scalars from locals after encoding to prevent aliasing UB if pointers coincide.
    if let Err(e) = unsafe { write_scalar(written_bytes, out_bytes_val) } {
        return e;
    }
    if let Err(e) = unsafe { write_scalar(written_frames, out_frames_val) } {
        return e;
    }
    status
}

/// # Safety
///
/// `handle` must be a valid writable pointer to `HANDLE_LHDC_BT`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5_enc_ffi_get_handle(
    version: u32,
    handle: *mut HANDLE_LHDC_BT,
) -> STATUS_LHDC_BT {
    if handle.is_null() {
        return LHDC_FRET_INVALID_INPUT_PARAM;
    }
    match Context::new(version) {
        Ok(cb) => {
            // SAFETY: `handle` checked non-null; `write_unaligned` handles arbitrary alignment.
            unsafe {
                handle.write_unaligned(Box::into_raw(Box::new(cb)));
            }
            LHDC_FRET_SUCCESS
        }
        Err(e) => to_lhdc_fret::<()>(Err(e)),
    }
}

/// # Safety
///
/// `handle` must be a value previously returned by `lhdcv5_enc_ffi_get_handle`,
/// and not yet released by `lhdcv5_enc_ffi_free_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5_enc_ffi_free_handle(handle: HANDLE_LHDC_BT) -> STATUS_LHDC_BT {
    if handle.is_null() || !handle.is_aligned() {
        return LHDC_FRET_INVALID_HANDLE_CB;
    }
    // SAFETY: `handle` was allocated via `Box::into_raw` and has not been freed.
    drop(unsafe { Box::from_raw(handle.cast_mut()) });
    LHDC_FRET_SUCCESS
}

/// # Safety
///
/// `handle` must be a value previously returned by `lhdcv5_enc_ffi_get_handle`,
/// and not yet released by `lhdcv5_enc_ffi_free_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5_enc_ffi_init_encoder(
    handle: HANDLE_LHDC_BT,
    sampling_freq: u32,
    bits_per_sample: u32,
    bitrate_inx: u32,
    mtu: u32,
    interval: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.init_encoder(
        sampling_freq,
        bits_per_sample,
        bitrate_inx,
        LHDC_FRAME_5MS,
        mtu,
        interval,
    ))
}

/// Returns current quality status.
///
/// # Safety
///
/// `handle` must be a value previously returned by `lhdcv5_enc_ffi_get_handle`,
/// and not yet released by `lhdcv5_enc_ffi_free_handle`. `quality_status` must
/// be a valid writable pointer.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5_enc_ffi_get_quality_mode(
    handle: HANDLE_LHDC_BT,
    quality_status: *mut u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_ref(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    if let Err(e) = unsafe { write_scalar(quality_status, cb.quality_status()) } {
        return e;
    }
    LHDC_FRET_SUCCESS
}

/// Returns current (last) bitrate.
///
/// # Safety
///
/// `handle` must be a value previously returned by `lhdcv5_enc_ffi_get_handle`,
/// and not yet released by `lhdcv5_enc_ffi_free_handle`. `bitrate` must
/// be a valid writable pointer.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5_enc_ffi_get_last_bitrate(
    handle: HANDLE_LHDC_BT,
    bitrate: *mut u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_ref(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    if let Err(e) = unsafe { write_scalar(bitrate, cb.last_bitrate()) } {
        return e;
    }
    LHDC_FRET_SUCCESS
}

/// # Safety
///
/// `handle` must be a value previously returned by `lhdcv5_enc_ffi_get_handle`,
/// and not yet released by `lhdcv5_enc_ffi_free_handle`. `bitrate_inx` must
/// be a valid writable pointer.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5_enc_ffi_get_bitrate_index(
    handle: HANDLE_LHDC_BT,
    bitrate: u32,
    bitrate_inx: *mut u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_ref(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    if bitrate_inx.is_null() {
        return LHDC_FRET_INVALID_INPUT_PARAM;
    }
    let ret = cb.get_target_bitrate_inx(bitrate);
    if let Ok(inx) = ret {
        if let Err(e) = unsafe { write_scalar(bitrate_inx, inx) } {
            return e;
        }
    }
    to_lhdc_fret(ret)
}

/// # Safety
///
/// `handle` must be a value previously returned by `lhdcv5_enc_ffi_get_handle`,
/// and not yet released by `lhdcv5_enc_ffi_free_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5_enc_ffi_set_bitrate_index(
    handle: HANDLE_LHDC_BT,
    bitrate_inx: u32,
    upd_qual_status: bool,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.set_target_bitrate_inx(bitrate_inx, upd_qual_status))
}

/// # Safety
///
/// `handle` must be a value previously returned by `lhdcv5_enc_ffi_get_handle`,
/// and not yet released by `lhdcv5_enc_ffi_free_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5_enc_ffi_set_max_bitrate(
    handle: HANDLE_LHDC_BT,
    max_bitrate_inx: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.set_max_bitrate_inx(max_bitrate_inx))
}

/// # Safety
///
/// `handle` must be a value previously returned by `lhdcv5_enc_ffi_get_handle`,
/// and not yet released by `lhdcv5_enc_ffi_free_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5_enc_ffi_set_min_bitrate(
    handle: HANDLE_LHDC_BT,
    min_bitrate_inx: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.set_min_bitrate_inx(min_bitrate_inx))
}

/// # Safety
///
/// `handle` must be a value previously returned by `lhdcv5_enc_ffi_get_handle`,
/// and not yet released by `lhdcv5_enc_ffi_free_handle`. `samples_per_frame` must
/// be a valid writable pointer.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5_enc_ffi_get_block_size(
    handle: HANDLE_LHDC_BT,
    samples_per_frame: *mut u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_ref(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    if samples_per_frame.is_null() {
        return LHDC_FRET_INVALID_INPUT_PARAM;
    }
    let ret = cb.get_block_size();
    if let Ok(block_size) = ret {
        if let Err(e) = unsafe { write_scalar(samples_per_frame, block_size) } {
            return e;
        }
    }
    to_lhdc_fret(ret)
}

/// # Safety
///
/// `handle` must be a value previously returned by `lhdcv5_enc_ffi_get_handle`,
/// and not yet released by `lhdcv5_enc_ffi_free_handle`. `written_bytes` and
/// `written_frames` must be valid writable pointers.
/// PCM must point to `in_pcm_len` initialized bytes; output must point to
/// `out_buf_len` exclusively writable bytes, which need not be initialized.
/// Each buffer must be within one allocation, and they must not overlap.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5_enc_ffi_encode(
    handle: HANDLE_LHDC_BT,
    in_pcm: *const u8,
    in_pcm_len: usize,
    out_buf: *mut u8,
    out_buf_len: usize,
    written_bytes: *mut u32,
    written_frames: *mut u32,
) -> STATUS_LHDC_BT {
    unsafe {
        encode_ffi_common(
            handle,
            in_pcm,
            in_pcm_len,
            out_buf,
            out_buf_len,
            written_bytes,
            written_frames,
        )
    }
}

/// # Safety
///
/// `handle` must be a valid writable pointer to `HANDLE_LHDC_BT`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_get_handle(
    version: u32,
    handle: *mut HANDLE_LHDC_BT,
) -> STATUS_LHDC_BT {
    if version != LHDC_VERSION_1 {
        return LHDC_FRET_ERROR;
    }
    if handle.is_null() {
        return LHDC_FRET_INVALID_INPUT_PARAM;
    }
    crate::init_logging();
    match Context::new(version) {
        Ok(cb) => {
            // SAFETY: `handle` checked non-null; `write_unaligned` handles arbitrary alignment.
            unsafe {
                handle.write_unaligned(Box::into_raw(Box::new(cb)));
            }
            LHDC_FRET_SUCCESS
        }
        Err(e) => to_lhdc_fret::<()>(Err(e)),
    }
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle` and not yet freed.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_free_handle(handle: HANDLE_LHDC_BT) -> STATUS_LHDC_BT {
    if handle.is_null() || !handle.is_aligned() {
        return LHDC_FRET_INVALID_HANDLE_CB;
    }
    // SAFETY: `handle` was allocated via `Box::into_raw` in `lhdcv5BT_get_handle`.
    drop(unsafe { Box::from_raw(handle.cast_mut()) });
    LHDC_FRET_SUCCESS
}

/// # Safety
///
/// `handle` must be valid; `samples_per_frame` must be a valid writable pointer.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_get_block_Size(
    handle: HANDLE_LHDC_BT,
    samples_per_frame: *mut u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_ref(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    if samples_per_frame.is_null() {
        return LHDC_FRET_INVALID_INPUT_PARAM;
    }
    match cb.get_block_size() {
        Ok(sz) if sz > 0 => {
            if let Err(e) = unsafe { write_scalar(samples_per_frame, sz) } {
                return e;
            }
            LHDC_FRET_SUCCESS
        }
        Ok(_) => LHDC_FRET_ERROR,
        Err(e) => to_lhdc_fret::<()>(Err(e)),
    }
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_init_encoder(
    handle: HANDLE_LHDC_BT,
    sampling_freq: u32,
    bits_per_sample: u32,
    bitrate_inx: u32,
    mtu: u32,
    interval: u32,
    is_lossless_enable: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    let ll = match validate_bool_flag(is_lossless_enable) {
        Ok(b) => b,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.init_encoder_ex(
        sampling_freq,
        bits_per_sample,
        bitrate_inx,
        LHDC_FRAME_5MS,
        mtu,
        interval,
        ll,
    ))
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn lhdcv5BT_init_encoder_ex(
    handle: HANDLE_LHDC_BT,
    sampling_freq: u32,
    bits_per_sample: u32,
    frame_duration: u32,
    bitrate_inx: u32,
    mtu: u32,
    interval: u32,
    is_lossless_enable: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    let ll = match validate_bool_flag(is_lossless_enable) {
        Ok(b) => b,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.init_encoder_ex(
        sampling_freq,
        bits_per_sample,
        bitrate_inx,
        frame_duration,
        mtu,
        interval,
        ll,
    ))
}

/// # Safety
///
/// `handle` must be live and exclusively accessible. PCM must point to
/// `pcm_bytes` initialized readable bytes. Output must point to `out_buf_bytes`
/// exclusively writable bytes, which need not be initialized. Each buffer
/// must be within one allocation, and they must not overlap. Both counters
/// must point to writable `u32`-sized storage.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_encode(
    handle: HANDLE_LHDC_BT,
    p_in_pcm: *const std::ffi::c_void,
    pcm_bytes: u32,
    p_out_buf: *mut u8,
    out_buf_bytes: u32,
    p_out_bytes: *mut u32,
    p_out_frames: *mut u32,
) -> STATUS_LHDC_BT {
    unsafe {
        encode_ffi_common(
            handle,
            p_in_pcm.cast::<u8>(),
            pcm_bytes as usize,
            p_out_buf,
            out_buf_bytes as usize,
            p_out_bytes,
            p_out_frames,
        )
    }
}

/// # Safety
///
/// `handle` must be valid; `bitrate` must be a valid writable pointer.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_get_bitrate(
    handle: HANDLE_LHDC_BT,
    bitrate: *mut u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_ref(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    if let Err(e) = unsafe { write_scalar(bitrate, cb.last_bitrate()) } {
        return e;
    }
    LHDC_FRET_SUCCESS
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_set_bitrate(
    handle: HANDLE_LHDC_BT,
    bitrate_inx: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    if bitrate_inx == LHDC_QUALITY_CTRL_RESET_ABR {
        return to_lhdc_fret(cb.reset_abr());
    }
    if bitrate_inx <= LHDC_QUALITY_AUTO {
        return to_lhdc_fret(cb.set_target_bitrate_inx(bitrate_inx, true));
    }
    LHDC_FRET_ERROR
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_set_bitrate_bps(
    handle: HANDLE_LHDC_BT,
    bitrate_bps: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.set_bitrate_bps(bitrate_bps))
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_set_max_bitrate(
    handle: HANDLE_LHDC_BT,
    max_bitrate_inx: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.set_max_bitrate_inx(max_bitrate_inx))
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_set_min_bitrate(
    handle: HANDLE_LHDC_BT,
    min_bitrate_inx: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.set_min_bitrate_inx(min_bitrate_inx))
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_adjust_bitrate(
    handle: HANDLE_LHDC_BT,
    queue_len: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.adjust_bitrate(queue_len))
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_adjust_bitrate_with_capacity(
    handle: HANDLE_LHDC_BT,
    queue_len: u32,
    capacity_bps: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.adjust_bitrate_with_capacity(queue_len, capacity_bps))
}

/// # Safety
///
/// `handle` must be valid; `bitrate_inx` must be a valid writable pointer.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_get_bitrate_inx(
    handle: HANDLE_LHDC_BT,
    bitrate: u32,
    bitrate_inx: *mut u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_ref(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    if bitrate_inx.is_null() {
        return LHDC_FRET_INVALID_INPUT_PARAM;
    }
    match cb.get_target_bitrate_inx(bitrate) {
        Ok(inx) => {
            if let Err(e) = unsafe { write_scalar(bitrate_inx, inx) } {
                return e;
            }
            LHDC_FRET_SUCCESS
        }
        Err(e) => to_lhdc_fret::<()>(Err(e)),
    }
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_set_target_bitrate_inx(
    handle: HANDLE_LHDC_BT,
    bitrate_inx: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    if bitrate_inx > LHDC_QUALITY_MAX_BITRATE {
        return LHDC_FRET_INVALID_INPUT_PARAM;
    }
    to_lhdc_fret(cb.set_target_bitrate_inx(bitrate_inx, false))
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_set_abr_default_bitrate_inx(
    handle: HANDLE_LHDC_BT,
    bitrate_inx: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.set_abr_default_bitrate_inx(bitrate_inx))
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_set_abr_max_bitrate_inx(
    handle: HANDLE_LHDC_BT,
    max_bitrate_inx: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.set_abr_max_bitrate_inx(max_bitrate_inx))
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_set_ext_func_state(
    handle: HANDLE_LHDC_BT,
    _ext_func: u32,
    _enabled: u32,
    _para: *mut std::ffi::c_void,
    _para_len: u32,
) -> STATUS_LHDC_BT {
    if unsafe { ctx_ref(handle) }.is_err() {
        return LHDC_FRET_INVALID_HANDLE_CB;
    }
    LHDC_FRET_SUCCESS
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_set_lossless_enable(
    handle: HANDLE_LHDC_BT,
    enabled: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    let on = match validate_bool_flag(enabled) {
        Ok(b) => b,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.set_lossless_enable(on))
}

/// # Safety
///
/// `handle` must be valid; `status` must be a valid writable pointer.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_get_lossless_status(
    handle: HANDLE_LHDC_BT,
    status: *mut u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_ref(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    if let Err(e) = unsafe { write_scalar(status, cb.lossless_status()) } {
        return e;
    }
    LHDC_FRET_SUCCESS
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_set_lossless_raw_enable(
    handle: HANDLE_LHDC_BT,
    enabled: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    let on = match validate_bool_flag(enabled) {
        Ok(b) => b,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.set_lossless_raw_enable(on))
}

/// # Safety
///
/// `handle` must be valid; `enabled` must be a valid writable pointer.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_get_lossless_raw_enabled(
    handle: HANDLE_LHDC_BT,
    enabled: *mut u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_ref(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    if let Err(e) = unsafe { write_scalar(enabled, cb.lossless_raw_enabled()) } {
        return e;
    }
    LHDC_FRET_SUCCESS
}

/// # Safety
///
/// `handle` must be a valid handle returned by `lhdcv5BT_get_handle`.
#[no_mangle]
pub unsafe extern "C" fn lhdcv5BT_set_current_mtu(
    handle: HANDLE_LHDC_BT,
    mtu: u32,
) -> STATUS_LHDC_BT {
    let cb = match unsafe { ctx_mut(handle) } {
        Ok(c) => c,
        Err(e) => return e,
    };
    to_lhdc_fret(cb.set_current_mtu(mtu))
}
