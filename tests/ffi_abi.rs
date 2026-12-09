mod common;

use common::ref_decoder::{decode_packet, StreamParams};
use common::signals::{frame_ch, sine_stereo, white_noise};
use common::vectors::pack_pcm;
use lhdcv5 as _;
use std::ffi::c_void;
use std::ptr;
use std::time::Instant;

type HandleLhdcBt = *mut c_void;
type StatusLhdcBt = i32;

const LHDC_SR_48000HZ: u32 = 48000;
const LHDC_SR_96000HZ: u32 = 96000;
const LHDC_SR_192000HZ: u32 = 192000;
const LHDCBT_SMPL_FMT_S16: u32 = 16;
const LHDCBT_SMPL_FMT_S24: u32 = 24;
const LHDC_FRAME_5MS: u32 = 50;
const LHDC_ENC_INTERVAL_20MS: u32 = 20;
const LHDC_VERSION_1: u32 = 1;

const LHDC_QUALITY_LOW0: u32 = 0;
const LHDC_QUALITY_LOW2: u32 = 2;
const LHDC_QUALITY_LOW: u32 = 5;
const LHDC_QUALITY_HIGH1: u32 = 8;
const LHDC_QUALITY_HIGH2: u32 = 9;
const LHDC_QUALITY_HIGH5: u32 = 12;
const LHDC_QUALITY_AUTO: u32 = 13;
const LHDC_QUALITY_CTRL_RESET_ABR: u32 = 128;

const LHDC_FRET_SUCCESS: i32 = 0;
const LHDC_FRET_INVALID_INPUT_PARAM: i32 = -1;
const LHDC_FRET_INVALID_HANDLE_CB: i32 = -2;
const LHDC_FRET_CODEC_NOT_READY: i32 = -8;
const LHDC_FRET_ERROR: i32 = -10;
const LHDC_FRET_BUF_NOT_ENOUGH: i32 = -11;

extern "C" {
    fn lhdcv5BT_get_handle(version: u32, handle: *mut HandleLhdcBt) -> StatusLhdcBt;
    fn lhdcv5BT_free_handle(handle: HandleLhdcBt) -> StatusLhdcBt;
    fn lhdcv5BT_get_block_Size(handle: HandleLhdcBt, samples_per_frame: *mut u32) -> StatusLhdcBt;
    fn lhdcv5BT_init_encoder(
        handle: HandleLhdcBt,
        sampling_freq: u32,
        bits_per_sample: u32,
        bitrate_inx: u32,
        mtu: u32,
        interval: u32,
        is_lossless_enable: u32,
    ) -> StatusLhdcBt;
    fn lhdcv5BT_init_encoder_ex(
        handle: HandleLhdcBt,
        sampling_freq: u32,
        bits_per_sample: u32,
        frame_duration: u32,
        bitrate_inx: u32,
        mtu: u32,
        interval: u32,
        is_lossless_enable: u32,
    ) -> StatusLhdcBt;
    fn lhdcv5BT_encode(
        handle: HandleLhdcBt,
        p_in_pcm: *const c_void,
        pcm_bytes: u32,
        p_out_buf: *mut u8,
        out_buf_bytes: u32,
        p_out_bytes: *mut u32,
        p_out_frames: *mut u32,
    ) -> StatusLhdcBt;
    fn lhdcv5BT_get_bitrate(handle: HandleLhdcBt, bitrate: *mut u32) -> StatusLhdcBt;
    fn lhdcv5BT_set_bitrate(handle: HandleLhdcBt, bitrate_inx: u32) -> StatusLhdcBt;
    fn lhdcv5BT_set_max_bitrate(handle: HandleLhdcBt, max_bitrate_inx: u32) -> StatusLhdcBt;
    fn lhdcv5BT_set_min_bitrate(handle: HandleLhdcBt, min_bitrate_inx: u32) -> StatusLhdcBt;
    fn lhdcv5BT_adjust_bitrate(handle: HandleLhdcBt, queue_len: u32) -> StatusLhdcBt;
    fn lhdcv5BT_get_bitrate_inx(
        handle: HandleLhdcBt,
        bitrate: u32,
        bitrate_inx: *mut u32,
    ) -> StatusLhdcBt;
    fn lhdcv5BT_set_target_bitrate_inx(handle: HandleLhdcBt, bitrate_inx: u32) -> StatusLhdcBt;
    fn lhdcv5BT_set_abr_default_bitrate_inx(handle: HandleLhdcBt, bitrate_inx: u32)
        -> StatusLhdcBt;
    fn lhdcv5BT_set_abr_max_bitrate_inx(handle: HandleLhdcBt, max_bitrate_inx: u32)
        -> StatusLhdcBt;
    fn lhdcv5BT_set_ext_func_state(
        handle: HandleLhdcBt,
        ext_func: u32,
        enabled: u32,
        para: *mut c_void,
        para_len: u32,
    ) -> StatusLhdcBt;
    fn lhdcv5BT_set_lossless_enable(handle: HandleLhdcBt, enabled: u32) -> StatusLhdcBt;
    fn lhdcv5BT_get_lossless_status(handle: HandleLhdcBt, status: *mut u32) -> StatusLhdcBt;
    fn lhdcv5BT_set_lossless_raw_enable(handle: HandleLhdcBt, enabled: u32) -> StatusLhdcBt;
    fn lhdcv5BT_get_lossless_raw_enabled(handle: HandleLhdcBt, enabled: *mut u32) -> StatusLhdcBt;
    fn lhdcv5BT_set_current_mtu(handle: HandleLhdcBt, mtu: u32) -> StatusLhdcBt;

    // Legacy lhdcv5_enc_ffi_* symbols
    fn lhdcv5_enc_ffi_init();
    fn lhdcv5_enc_ffi_get_handle(version: u32, handle: *mut HandleLhdcBt) -> StatusLhdcBt;
    fn lhdcv5_enc_ffi_free_handle(handle: HandleLhdcBt) -> StatusLhdcBt;
    fn lhdcv5_enc_ffi_init_encoder(
        handle: HandleLhdcBt,
        sampling_freq: u32,
        bits_per_sample: u32,
        bitrate_inx: u32,
        mtu: u32,
        interval: u32,
    ) -> StatusLhdcBt;
    fn lhdcv5_enc_ffi_get_quality_mode(
        handle: HandleLhdcBt,
        quality_status: *mut u32,
    ) -> StatusLhdcBt;
    fn lhdcv5_enc_ffi_get_last_bitrate(handle: HandleLhdcBt, bitrate: *mut u32) -> StatusLhdcBt;
    fn lhdcv5_enc_ffi_get_bitrate_index(
        handle: HandleLhdcBt,
        bitrate: u32,
        bitrate_inx: *mut u32,
    ) -> StatusLhdcBt;
    fn lhdcv5_enc_ffi_set_bitrate_index(
        handle: HandleLhdcBt,
        bitrate_inx: u32,
        upd_qual_status: bool,
    ) -> StatusLhdcBt;
    fn lhdcv5_enc_ffi_set_max_bitrate(handle: HandleLhdcBt, max_bitrate_inx: u32) -> StatusLhdcBt;
    fn lhdcv5_enc_ffi_set_min_bitrate(handle: HandleLhdcBt, min_bitrate_inx: u32) -> StatusLhdcBt;
    fn lhdcv5_enc_ffi_get_block_size(
        handle: HandleLhdcBt,
        samples_per_frame: *mut u32,
    ) -> StatusLhdcBt;
    fn lhdcv5_enc_ffi_encode(
        handle: HandleLhdcBt,
        in_pcm: *const u8,
        in_pcm_len: usize,
        out_buf: *mut u8,
        out_buf_len: usize,
        written_bytes: *mut u32,
        written_frames: *mut u32,
    ) -> StatusLhdcBt;
}

struct HandleGuard(HandleLhdcBt);

impl HandleGuard {
    fn new() -> Self {
        let mut h: HandleLhdcBt = ptr::null_mut();
        let rc = unsafe { lhdcv5BT_get_handle(LHDC_VERSION_1, &mut h) };
        assert_eq!(rc, LHDC_FRET_SUCCESS);
        assert!(!h.is_null());
        Self(h)
    }

    fn as_ptr(&self) -> HandleLhdcBt {
        self.0
    }
}

impl Drop for HandleGuard {
    fn drop(&mut self) {
        if !self.0.is_null() {
            let rc = unsafe { lhdcv5BT_free_handle(self.0) };
            assert_eq!(rc, LHDC_FRET_SUCCESS);
            self.0 = ptr::null_mut();
        }
    }
}

#[test]
fn ffi_null_guards_error_codes_and_repeated_alloc_free() {
    let dummy_in = [0u8; 960];
    let mut dummy_out = [0u8; 4096];
    let mut scalar = 0u32;
    let mut scalar2 = 0u32;
    let unaligned = ptr::dangling::<c_void>().wrapping_byte_add(1).cast_mut();

    unsafe {
        let mut h: HandleLhdcBt = ptr::null_mut();
        assert_eq!(lhdcv5BT_get_handle(2, &mut h), LHDC_FRET_ERROR);
        assert_eq!(
            lhdcv5BT_get_handle(LHDC_VERSION_1, ptr::null_mut()),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_free_handle(ptr::null_mut()),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(lhdcv5BT_free_handle(unaligned), LHDC_FRET_INVALID_HANDLE_CB);

        // Null & unaligned handle checks across lhdcv5BT_*
        assert_eq!(
            lhdcv5BT_get_block_Size(ptr::null_mut(), &mut scalar),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5BT_get_block_Size(unaligned, &mut scalar),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5BT_init_encoder(ptr::null_mut(), 48000, 16, 8, 1000, 20, 0),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5BT_encode(
                ptr::null_mut(),
                dummy_in.as_ptr().cast(),
                960,
                dummy_out.as_mut_ptr(),
                4096,
                &mut scalar,
                &mut scalar2,
            ),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5BT_get_bitrate(ptr::null_mut(), &mut scalar),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5BT_set_bitrate(ptr::null_mut(), 5),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5BT_get_bitrate_inx(ptr::null_mut(), 1000, &mut scalar),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5BT_get_lossless_status(ptr::null_mut(), &mut scalar),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5BT_get_lossless_raw_enabled(ptr::null_mut(), &mut scalar),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5BT_adjust_bitrate(ptr::null_mut(), 0),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5BT_set_lossless_raw_enable(ptr::null_mut(), 1),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5BT_set_current_mtu(ptr::null_mut(), 1000),
            LHDC_FRET_INVALID_HANDLE_CB
        );

        // Live uninitialized handle checks: CODEC_NOT_READY (-8) and null scalar args (-1)
        let g = HandleGuard::new();
        assert_eq!(
            lhdcv5BT_get_block_Size(g.as_ptr(), &mut scalar),
            LHDC_FRET_CODEC_NOT_READY
        );
        assert_eq!(
            lhdcv5BT_get_block_Size(g.as_ptr(), ptr::null_mut()),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                dummy_in.as_ptr().cast(),
                960,
                dummy_out.as_mut_ptr(),
                4096,
                &mut scalar,
                &mut scalar2,
            ),
            LHDC_FRET_CODEC_NOT_READY
        );
        assert_eq!(
            lhdcv5BT_get_bitrate(g.as_ptr(), ptr::null_mut()),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(lhdcv5BT_set_bitrate(g.as_ptr(), 14), LHDC_FRET_ERROR);
        assert_eq!(lhdcv5BT_set_bitrate(g.as_ptr(), 129), LHDC_FRET_ERROR);
        assert_eq!(
            lhdcv5BT_get_bitrate_inx(g.as_ptr(), 1000, ptr::null_mut()),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_get_bitrate_inx(g.as_ptr(), 2_000_000, &mut scalar),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_get_lossless_status(g.as_ptr(), ptr::null_mut()),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_get_lossless_raw_enabled(g.as_ptr(), ptr::null_mut()),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_set_lossless_enable(g.as_ptr(), 2),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_set_lossless_raw_enable(g.as_ptr(), 2),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_init_encoder(g.as_ptr(), 48000, 16, 8, 1000, 20, 2),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_init_encoder(g.as_ptr(), 12345, 16, 8, 1000, 20, 0),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_adjust_bitrate(g.as_ptr(), 0),
            LHDC_FRET_INVALID_INPUT_PARAM
        );

        // Null pointer args to lhdcv5BT_encode after init -> INVALID_INPUT_PARAM (-1)
        assert_eq!(
            lhdcv5BT_init_encoder(
                g.as_ptr(),
                LHDC_SR_48000HZ,
                LHDCBT_SMPL_FMT_S16,
                LHDC_QUALITY_HIGH5,
                1000,
                LHDC_ENC_INTERVAL_20MS,
                1,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                ptr::null(),
                960,
                dummy_out.as_mut_ptr(),
                4096,
                &mut scalar,
                &mut scalar2,
            ),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                dummy_in.as_ptr().cast(),
                960,
                ptr::null_mut(),
                4096,
                &mut scalar,
                &mut scalar2,
            ),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                dummy_in.as_ptr().cast(),
                960,
                dummy_out.as_mut_ptr(),
                4096,
                ptr::null_mut(),
                &mut scalar2,
            ),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                dummy_in.as_ptr().cast(),
                960,
                dummy_out.as_mut_ptr(),
                4096,
                &mut scalar,
                ptr::null_mut(),
            ),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        // Undersized input and output buffers -> BUF_NOT_ENOUGH (-11)
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                dummy_in.as_ptr().cast(),
                100,
                dummy_out.as_mut_ptr(),
                4096,
                &mut scalar,
                &mut scalar2,
            ),
            LHDC_FRET_BUF_NOT_ENOUGH
        );
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                dummy_in.as_ptr().cast(),
                960,
                dummy_out.as_mut_ptr(),
                10,
                &mut scalar,
                &mut scalar2,
            ),
            LHDC_FRET_BUF_NOT_ENOUGH
        );
    }

    for _ in 0..100 {
        let g = HandleGuard::new();
        let mut block = 0u32;
        unsafe {
            assert_eq!(
                lhdcv5BT_init_encoder(
                    g.as_ptr(),
                    LHDC_SR_48000HZ,
                    LHDCBT_SMPL_FMT_S16,
                    LHDC_QUALITY_HIGH5,
                    1000,
                    LHDC_ENC_INTERVAL_20MS,
                    1,
                ),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(
                lhdcv5BT_get_block_Size(g.as_ptr(), &mut block),
                LHDC_FRET_SUCCESS
            );
        }
        assert_eq!(block, 240);
    }
}

#[test]
fn ffi_legacy_enc_ffi_lifecycle_and_error_codes() {
    let mut h: HandleLhdcBt = ptr::null_mut();
    let mut scalar = 0u32;
    let mut scalar2 = 0u32;
    let pcm = [0u8; 960];
    let mut out = [0u8; 4096];

    unsafe {
        lhdcv5_enc_ffi_init();
        assert_eq!(lhdcv5_enc_ffi_get_handle(2, &mut h), LHDC_FRET_ERROR);
        assert_eq!(
            lhdcv5_enc_ffi_get_handle(LHDC_VERSION_1, ptr::null_mut()),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5_enc_ffi_free_handle(ptr::null_mut()),
            LHDC_FRET_INVALID_HANDLE_CB
        );

        assert_eq!(
            lhdcv5_enc_ffi_get_handle(LHDC_VERSION_1, &mut h),
            LHDC_FRET_SUCCESS
        );
        assert!(!h.is_null());

        // Null handle checks
        assert_eq!(
            lhdcv5_enc_ffi_init_encoder(ptr::null_mut(), 48000, 16, 8, 1000, 20),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5_enc_ffi_get_quality_mode(ptr::null_mut(), &mut scalar),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5_enc_ffi_get_last_bitrate(ptr::null_mut(), &mut scalar),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5_enc_ffi_get_bitrate_index(ptr::null_mut(), 1000, &mut scalar),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5_enc_ffi_set_bitrate_index(ptr::null_mut(), 5, true),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5_enc_ffi_set_max_bitrate(ptr::null_mut(), 8),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5_enc_ffi_set_min_bitrate(ptr::null_mut(), 2),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5_enc_ffi_get_block_size(ptr::null_mut(), &mut scalar),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5_enc_ffi_encode(
                ptr::null_mut(),
                pcm.as_ptr(),
                pcm.len(),
                out.as_mut_ptr(),
                out.len(),
                &mut scalar,
                &mut scalar2,
            ),
            LHDC_FRET_INVALID_HANDLE_CB
        );

        // Uninitialized handle checks -> CODEC_NOT_READY (-8) and INVALID_INPUT_PARAM (-1)
        assert_eq!(
            lhdcv5_enc_ffi_get_block_size(h, &mut scalar),
            LHDC_FRET_CODEC_NOT_READY
        );
        assert_eq!(
            lhdcv5_enc_ffi_encode(
                h,
                pcm.as_ptr(),
                pcm.len(),
                out.as_mut_ptr(),
                out.len(),
                &mut scalar,
                &mut scalar2,
            ),
            LHDC_FRET_CODEC_NOT_READY
        );
        assert_eq!(
            lhdcv5_enc_ffi_get_quality_mode(h, ptr::null_mut()),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5_enc_ffi_get_last_bitrate(h, ptr::null_mut()),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5_enc_ffi_get_bitrate_index(h, 1000, ptr::null_mut()),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5_enc_ffi_get_bitrate_index(h, 2_000_000, &mut scalar),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5_enc_ffi_get_block_size(h, ptr::null_mut()),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5_enc_ffi_set_bitrate_index(h, 99, true),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5_enc_ffi_set_max_bitrate(h, 0),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5_enc_ffi_set_min_bitrate(h, 12),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5_enc_ffi_init_encoder(h, 12345, 16, 8, 1000, 20),
            LHDC_FRET_INVALID_INPUT_PARAM
        );

        // Initialize and exercise full legacy lifecycle
        assert_eq!(
            lhdcv5_enc_ffi_init_encoder(h, 48000, 16, LHDC_QUALITY_HIGH1, 1000, 20),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5_enc_ffi_get_block_size(h, &mut scalar),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(scalar, 240);
        assert_eq!(
            lhdcv5_enc_ffi_get_quality_mode(h, &mut scalar),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(scalar, LHDC_QUALITY_HIGH1);
        assert_eq!(
            lhdcv5_enc_ffi_get_last_bitrate(h, &mut scalar),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(scalar, 1000);
        assert_eq!(
            lhdcv5_enc_ffi_get_bitrate_index(h, 900, &mut scalar),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(scalar, 7);
        assert_eq!(
            lhdcv5_enc_ffi_set_max_bitrate(h, LHDC_QUALITY_HIGH1),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5_enc_ffi_set_min_bitrate(h, LHDC_QUALITY_LOW2),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5_enc_ffi_set_bitrate_index(h, LHDC_QUALITY_LOW, true),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5_enc_ffi_get_last_bitrate(h, &mut scalar),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(scalar, 400);

        // Null ptr and small buffer checks on lhdcv5_enc_ffi_encode (HIGH1 -> frame_per_packet = 1)
        assert_eq!(
            lhdcv5_enc_ffi_set_bitrate_index(h, LHDC_QUALITY_HIGH1, true),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5_enc_ffi_encode(
                h,
                ptr::null(),
                pcm.len(),
                out.as_mut_ptr(),
                out.len(),
                &mut scalar,
                &mut scalar2,
            ),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5_enc_ffi_encode(
                h,
                pcm.as_ptr(),
                100,
                out.as_mut_ptr(),
                out.len(),
                &mut scalar,
                &mut scalar2,
            ),
            LHDC_FRET_BUF_NOT_ENOUGH
        );
        assert_eq!(
            lhdcv5_enc_ffi_encode(
                h,
                pcm.as_ptr(),
                pcm.len(),
                out.as_mut_ptr(),
                10,
                &mut scalar,
                &mut scalar2,
            ),
            LHDC_FRET_BUF_NOT_ENOUGH
        );
        assert_eq!(
            lhdcv5_enc_ffi_encode(
                h,
                pcm.as_ptr(),
                pcm.len(),
                out.as_mut_ptr(),
                out.len(),
                &mut scalar,
                &mut scalar2,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(scalar2, 1);
        assert_eq!(lhdcv5_enc_ffi_free_handle(h), LHDC_FRET_SUCCESS);
    }
}

#[test]
fn ffi_encode_aliasing_and_overlap_guards() {
    let g = HandleGuard::new();
    let sine = sine_stereo(2, 240, 16, 1000.0, 2300.0, 0.5);
    let pcm_bytes = pack_pcm(&sine[..480], 16);
    let mut buf = vec![0u8; 4096];
    buf[..pcm_bytes.len()].copy_from_slice(&pcm_bytes);
    let mut scalar = 0u32;
    let mut out_bytes = 0u32;
    let mut out_frames = 0u32;

    unsafe {
        assert_eq!(
            lhdcv5BT_init_encoder(
                g.as_ptr(),
                LHDC_SR_48000HZ,
                LHDCBT_SMPL_FMT_S16,
                LHDC_QUALITY_HIGH5,
                1000,
                LHDC_ENC_INTERVAL_20MS,
                1,
            ),
            LHDC_FRET_SUCCESS
        );

        // Overlapping input/output regions must be rejected safely with INVALID_INPUT_PARAM (-1)
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                buf.as_ptr().cast(),
                pcm_bytes.len() as u32,
                buf.as_mut_ptr(),
                2048,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                buf.as_ptr().cast(),
                pcm_bytes.len() as u32,
                buf.as_mut_ptr().add(128),
                2048,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5_enc_ffi_encode(
                g.as_ptr(),
                buf.as_ptr().add(64),
                pcm_bytes.len(),
                buf.as_mut_ptr(),
                1024,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_INVALID_INPUT_PARAM
        );

        // Aliasing p_out_bytes == p_out_frames must not panic or UB; sequential write leaves out_frames
        let mut out = [0u8; 4096];
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                pcm_bytes.as_ptr().cast(),
                pcm_bytes.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut scalar,
                &mut scalar,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(scalar, 1);

        let pcm_bytes2 = pack_pcm(&sine[480..960], 16);
        assert_eq!(
            lhdcv5_enc_ffi_encode(
                g.as_ptr(),
                pcm_bytes2.as_ptr(),
                pcm_bytes2.len(),
                out.as_mut_ptr(),
                out.len(),
                &mut scalar,
                &mut scalar,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(scalar, 1);
    }
}

#[test]
fn ffi_buf_too_small_does_not_corrupt_or_drop_buffered_frames() {
    // 1. Single-frame-per-packet lossless mode: failed BufTooSmall retry encodes exact PCM
    {
        let g = HandleGuard::new();
        let sine = sine_stereo(2, 240, 16, 1000.0, 2300.0, 0.5);
        let f0 = pack_pcm(&sine[..480], 16);
        let f1 = pack_pcm(&sine[480..960], 16);
        let mut out = [0u8; 4096];
        let mut out_bytes = 0u32;
        let mut out_frames = 0u32;

        unsafe {
            assert_eq!(
                lhdcv5BT_init_encoder(
                    g.as_ptr(),
                    LHDC_SR_48000HZ,
                    LHDCBT_SMPL_FMT_S16,
                    LHDC_QUALITY_HIGH5,
                    1000,
                    LHDC_ENC_INTERVAL_20MS,
                    1,
                ),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(
                lhdcv5BT_encode(
                    g.as_ptr(),
                    f0.as_ptr().cast(),
                    f0.len() as u32,
                    out.as_mut_ptr(),
                    10,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_BUF_NOT_ENOUGH
            );
            assert_eq!(
                lhdcv5BT_encode(
                    g.as_ptr(),
                    f0.as_ptr().cast(),
                    f0.len() as u32,
                    out.as_mut_ptr(),
                    out.len() as u32,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_SUCCESS
            );
        }
        assert_eq!(out_frames, 1);
        let params = StreamParams {
            sr: 48000,
            bps: 16,
            interval: 50,
            raw_mode: false,
            lossless_enable: true,
        };
        let dec0 = decode_packet(&out[..out_bytes as usize], 1, &params).unwrap();
        assert_eq!(
            dec0[0].channels[0].pcm.as_deref().unwrap(),
            frame_ch(&sine, 240, 0, 0).as_slice()
        );
        assert_eq!(
            dec0[0].channels[1].pcm.as_deref().unwrap(),
            frame_ch(&sine, 240, 0, 1).as_slice()
        );

        unsafe {
            assert_eq!(
                lhdcv5BT_encode(
                    g.as_ptr(),
                    f1.as_ptr().cast(),
                    f1.len() as u32,
                    out.as_mut_ptr(),
                    out.len() as u32,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_SUCCESS
            );
        }
        assert_eq!(out_frames, 1);
        let dec1 = decode_packet(&out[..out_bytes as usize], 1, &params).unwrap();
        assert_eq!(
            dec1[0].channels[0].pcm.as_deref().unwrap(),
            frame_ch(&sine, 240, 1, 0).as_slice()
        );
        assert_eq!(
            dec1[0].channels[1].pcm.as_deref().unwrap(),
            frame_ch(&sine, 240, 1, 1).as_slice()
        );
    }

    // 2. Multi-frame-per-packet mode (LOW 400 kbps, 252 B/frame, 3 frames/packet at MTU=1000):
    //    BufTooSmall on the 3rd frame must preserve the 2 buffered frames and emit all 3 on retry.
    {
        let g = HandleGuard::new();
        let sine = sine_stereo(3, 240, 16, 1000.0, 2300.0, 0.5);
        let mut out = [0u8; 4096];
        let mut out_bytes = 0u32;
        let mut out_frames = 0u32;

        unsafe {
            assert_eq!(
                lhdcv5BT_init_encoder(
                    g.as_ptr(),
                    LHDC_SR_48000HZ,
                    LHDCBT_SMPL_FMT_S16,
                    LHDC_QUALITY_LOW,
                    1000,
                    LHDC_ENC_INTERVAL_20MS,
                    0,
                ),
                LHDC_FRET_SUCCESS
            );
            for f in 0..2 {
                let pcm_bytes = pack_pcm(&sine[f * 480..(f + 1) * 480], 16);
                assert_eq!(
                    lhdcv5BT_encode(
                        g.as_ptr(),
                        pcm_bytes.as_ptr().cast(),
                        pcm_bytes.len() as u32,
                        out.as_mut_ptr(),
                        out.len() as u32,
                        &mut out_bytes,
                        &mut out_frames,
                    ),
                    LHDC_FRET_SUCCESS
                );
                assert_eq!(out_frames, 0, "expected buffering on frame {f}");
            }

            let f2 = pack_pcm(&sine[2 * 480..3 * 480], 16);
            assert_eq!(
                lhdcv5BT_encode(
                    g.as_ptr(),
                    f2.as_ptr().cast(),
                    f2.len() as u32,
                    out.as_mut_ptr(),
                    64,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_BUF_NOT_ENOUGH
            );
            assert_eq!(
                lhdcv5BT_encode(
                    g.as_ptr(),
                    f2.as_ptr().cast(),
                    f2.len() as u32,
                    out.as_mut_ptr(),
                    out.len() as u32,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(out_frames, 3, "all 3 buffered frames must flush on retry");
            assert!(out_bytes <= 1000);
        }
    }
}

#[test]
fn ffi_lossy_lossless_raw_96k_and_192k_cap() {
    // 1. Lossy mode (is_lossless_enable = 0)
    {
        let g = HandleGuard::new();
        unsafe {
            assert_eq!(
                lhdcv5BT_init_encoder(
                    g.as_ptr(),
                    LHDC_SR_48000HZ,
                    LHDCBT_SMPL_FMT_S16,
                    LHDC_QUALITY_HIGH1,
                    1000,
                    LHDC_ENC_INTERVAL_20MS,
                    0,
                ),
                LHDC_FRET_SUCCESS
            );
            let mut status = 99u32;
            let mut br = 0u32;
            assert_eq!(
                lhdcv5BT_get_lossless_status(g.as_ptr(), &mut status),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(status, 0);
            assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
            assert_eq!(br, 1000);

            let pcm = sine_stereo(2, 240, 16, 1000.0, 2300.0, 0.5);
            let mut out = [0u8; 4096];
            let mut out_bytes = 0u32;
            let mut out_frames = 0u32;
            let raw_pcm = pack_pcm(&pcm[..480], 16);
            assert_eq!(
                lhdcv5BT_encode(
                    g.as_ptr(),
                    raw_pcm.as_ptr().cast::<c_void>(),
                    raw_pcm.len() as u32,
                    out.as_mut_ptr(),
                    out.len() as u32,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(out_frames, 1);
            let params = StreamParams {
                sr: 48000,
                bps: 16,
                interval: 50,
                raw_mode: false,
                lossless_enable: false,
            };
            let dec = decode_packet(&out[..out_bytes as usize], 1, &params).unwrap();
            assert!(dec[0].all_lossy());
        }
    }

    // 2. Lossless 16b & 24b + LLESS_RAW
    for (bps, mtu, expected_br) in [
        (LHDCBT_SMPL_FMT_S16, 1000u32, 1400u32),
        (LHDCBT_SMPL_FMT_S24, 2089u32, 2100u32),
    ] {
        let g = HandleGuard::new();
        unsafe {
            assert_eq!(
                lhdcv5BT_init_encoder(
                    g.as_ptr(),
                    LHDC_SR_48000HZ,
                    bps,
                    LHDC_QUALITY_HIGH5,
                    mtu,
                    LHDC_ENC_INTERVAL_20MS,
                    1,
                ),
                LHDC_FRET_SUCCESS
            );
            let mut status = 0u32;
            let mut br = 0u32;
            assert_eq!(
                lhdcv5BT_get_lossless_status(g.as_ptr(), &mut status),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(status, 1);
            assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
            assert_eq!(br, expected_br);

            let sine = sine_stereo(4, 240, bps, 1000.0, 2300.0, 0.5);
            let mut out = [0u8; 8192];
            let params_ll = StreamParams {
                sr: 48000,
                bps,
                interval: 50,
                raw_mode: false,
                lossless_enable: true,
            };
            for f in 0..4 {
                let pcm_bytes = pack_pcm(&sine[f * 480..(f + 1) * 480], bps);
                let mut out_bytes = 0u32;
                let mut out_frames = 0u32;
                assert_eq!(
                    lhdcv5BT_encode(
                        g.as_ptr(),
                        pcm_bytes.as_ptr().cast::<c_void>(),
                        pcm_bytes.len() as u32,
                        out.as_mut_ptr(),
                        out.len() as u32,
                        &mut out_bytes,
                        &mut out_frames,
                    ),
                    LHDC_FRET_SUCCESS
                );
                assert_eq!(out_frames, 1);
                assert!(out_bytes <= mtu);
                let dec = decode_packet(&out[..out_bytes as usize], 1, &params_ll).unwrap();
                assert!(dec[0].all_lossless());
                assert_eq!(
                    dec[0].channels[0].pcm.as_deref().unwrap(),
                    frame_ch(&sine, 240, f, 0).as_slice()
                );
                assert_eq!(
                    dec[0].channels[1].pcm.as_deref().unwrap(),
                    frame_ch(&sine, 240, f, 1).as_slice()
                );
            }

            // Enable LLESS_RAW and feed white noise -> exact raw recovery
            assert_eq!(
                lhdcv5BT_set_lossless_raw_enable(g.as_ptr(), 1),
                LHDC_FRET_SUCCESS
            );
            let mut raw_flag = 0u32;
            assert_eq!(
                lhdcv5BT_get_lossless_raw_enabled(g.as_ptr(), &mut raw_flag),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(raw_flag, 1);

            let noise = white_noise(2, 240, bps, 0xA11C_E001);
            let params_raw = StreamParams {
                sr: 48000,
                bps,
                interval: 50,
                raw_mode: true,
                lossless_enable: true,
            };
            for f in 0..2 {
                let pcm_bytes = pack_pcm(&noise[f * 480..(f + 1) * 480], bps);
                let mut out_bytes = 0u32;
                let mut out_frames = 0u32;
                assert_eq!(
                    lhdcv5BT_encode(
                        g.as_ptr(),
                        pcm_bytes.as_ptr().cast::<c_void>(),
                        pcm_bytes.len() as u32,
                        out.as_mut_ptr(),
                        out.len() as u32,
                        &mut out_bytes,
                        &mut out_frames,
                    ),
                    LHDC_FRET_SUCCESS
                );
                assert_eq!(out_frames, 1);
                assert!(out_bytes <= mtu);
                let dec = decode_packet(&out[..out_bytes as usize], 1, &params_raw).unwrap();
                assert!(dec[0].all_raw());
                assert_eq!(
                    dec[0].channels[0].pcm.as_deref().unwrap(),
                    frame_ch(&noise, 240, f, 0).as_slice()
                );
                assert_eq!(
                    dec[0].channels[1].pcm.as_deref().unwrap(),
                    frame_ch(&noise, 240, f, 1).as_slice()
                );
            }
        }
    }

    // 3. 96 kHz 24-bit lossless via lhdcv5BT_init_encoder_ex (v2 13-bit header)
    {
        let g = HandleGuard::new();
        unsafe {
            assert_eq!(
                lhdcv5BT_init_encoder_ex(
                    g.as_ptr(),
                    LHDC_SR_96000HZ,
                    LHDCBT_SMPL_FMT_S24,
                    LHDC_FRAME_5MS,
                    LHDC_QUALITY_HIGH5,
                    2820,
                    LHDC_ENC_INTERVAL_20MS,
                    1,
                ),
                LHDC_FRET_SUCCESS
            );
            let mut block = 0u32;
            let mut br = 0u32;
            assert_eq!(
                lhdcv5BT_get_block_Size(g.as_ptr(), &mut block),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(block, 480);
            assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
            assert_eq!(br, 4200);

            let sine96 = sine_stereo(2, 480, 24, 1000.0, 3100.0, 0.45);
            let mut out = [0u8; 8192];
            let params96 = StreamParams {
                sr: 96000,
                bps: 24,
                interval: 50,
                raw_mode: false,
                lossless_enable: true,
            };
            for f in 0..2 {
                let pcm_bytes = pack_pcm(&sine96[f * 960..(f + 1) * 960], 24);
                let mut out_bytes = 0u32;
                let mut out_frames = 0u32;
                assert_eq!(
                    lhdcv5BT_encode(
                        g.as_ptr(),
                        pcm_bytes.as_ptr().cast::<c_void>(),
                        pcm_bytes.len() as u32,
                        out.as_mut_ptr(),
                        out.len() as u32,
                        &mut out_bytes,
                        &mut out_frames,
                    ),
                    LHDC_FRET_SUCCESS
                );
                assert_eq!(out_frames, 1);
                assert!(out_bytes <= 2820);
                let dec = decode_packet(&out[..out_bytes as usize], 1, &params96).unwrap();
                assert!(dec[0].all_lossless());
                assert_eq!(
                    dec[0].channels[0].pcm.as_deref().unwrap(),
                    frame_ch(&sine96, 480, f, 0).as_slice()
                );
                assert_eq!(
                    dec[0].channels[1].pcm.as_deref().unwrap(),
                    frame_ch(&sine96, 480, f, 1).as_slice()
                );
            }
        }
    }

    // 4. 192 kHz / 24-bit with lossless flag enabled caps at 1400 kbps (not 2100 kbps)
    {
        let g = HandleGuard::new();
        unsafe {
            assert_eq!(
                lhdcv5BT_init_encoder(
                    g.as_ptr(),
                    LHDC_SR_192000HZ,
                    LHDCBT_SMPL_FMT_S24,
                    LHDC_QUALITY_HIGH5,
                    2089,
                    LHDC_ENC_INTERVAL_20MS,
                    1,
                ),
                LHDC_FRET_SUCCESS
            );
            let mut status = 99u32;
            let mut br = 0u32;
            let mut inx = 99u32;
            assert_eq!(
                lhdcv5BT_get_lossless_status(g.as_ptr(), &mut status),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(status, 0, "192 kHz must not activate lossless");
            assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
            assert_eq!(br, 1400, "192 kHz / 24-bit must cap at 1400 kbps, got {br}");
            assert_eq!(
                lhdcv5BT_get_bitrate_inx(g.as_ptr(), 1400, &mut inx),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(inx, LHDC_QUALITY_HIGH5);
        }
    }
}

#[test]
fn ffi_bitrate_mtu_clamping_reset_abr_and_raw_congestion_demotion() {
    let g = HandleGuard::new();
    unsafe {
        assert_eq!(
            lhdcv5BT_init_encoder(
                g.as_ptr(),
                LHDC_SR_48000HZ,
                LHDCBT_SMPL_FMT_S16,
                LHDC_QUALITY_AUTO,
                1000,
                LHDC_ENC_INTERVAL_20MS,
                1,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_ext_func_state(g.as_ptr(), 0, 0, ptr::null_mut(), 0),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_abr_default_bitrate_inx(g.as_ptr(), LHDC_QUALITY_LOW),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_abr_max_bitrate_inx(g.as_ptr(), LHDC_QUALITY_HIGH5),
            LHDC_FRET_SUCCESS
        );

        // AUTO starts in lossy ABR at 400 kbps (lless_on = 0)
        let mut status = 99u32;
        let mut br = 0u32;
        assert_eq!(
            lhdcv5BT_get_lossless_status(g.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 0);
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 400);

        // 300 clean ticks reach cnt=300; tick 301 triggers promotion from LossyABR -> LosslessVBR
        for _ in 0..301 {
            assert_eq!(lhdcv5BT_adjust_bitrate(g.as_ptr(), 0), LHDC_FRET_SUCCESS);
        }
        assert_eq!(
            lhdcv5BT_get_lossless_status(g.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 1);
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert!(
            br >= 900,
            "expected VBR bitrate >= 900 kbps after promotion, got {br}"
        );

        // RESET_ABR while lossless VBR is active resets to VBR default (HIGH2 = 1100 kbps)
        assert_eq!(
            lhdcv5BT_set_target_bitrate_inx(g.as_ptr(), LHDC_QUALITY_HIGH5),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 1400);
        assert_eq!(
            lhdcv5BT_set_bitrate(g.as_ptr(), LHDC_QUALITY_CTRL_RESET_ABR),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 1100, "RESET_ABR in VBR must reset to HIGH2 (1100 kbps)");

        // 4 congested ticks reach cnt=4; tick 5 triggers demotion from LosslessVBR -> LossyABR (400 kbps)
        for _ in 0..5 {
            assert_eq!(lhdcv5BT_adjust_bitrate(g.as_ptr(), 20), LHDC_FRET_SUCCESS);
        }
        assert_eq!(
            lhdcv5BT_get_lossless_status(g.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 0);
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 400);

        // LLESS_RAW enabled: promote back to lossless, then verify congestion demotes to 400 kbps
        assert_eq!(
            lhdcv5BT_set_lossless_raw_enable(g.as_ptr(), 1),
            LHDC_FRET_SUCCESS
        );
        for _ in 0..301 {
            assert_eq!(lhdcv5BT_adjust_bitrate(g.as_ptr(), 0), LHDC_FRET_SUCCESS);
        }
        assert_eq!(
            lhdcv5BT_get_lossless_status(g.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 1);
        for _ in 0..5 {
            assert_eq!(lhdcv5BT_adjust_bitrate(g.as_ptr(), 20), LHDC_FRET_SUCCESS);
        }
        assert_eq!(
            lhdcv5BT_get_lossless_status(g.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 0, "LLESS_RAW must demote on ABR queue congestion");
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 400);

        // RESET_ABR in LossyABR after moving target to LOW2 resets to abr_default (LOW = 400 kbps)
        assert_eq!(
            lhdcv5BT_set_target_bitrate_inx(g.as_ptr(), LHDC_QUALITY_LOW2),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 192);
        assert_eq!(
            lhdcv5BT_set_bitrate(g.as_ptr(), LHDC_QUALITY_CTRL_RESET_ABR),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(
            br, 400,
            "RESET_ABR in LossyABR must reset to abr_default (400 kbps)"
        );

        // Bitrate clamping with max/min bounds + get_bitrate_inx / set_target_bitrate_inx
        assert_eq!(
            lhdcv5BT_set_max_bitrate(g.as_ptr(), LHDC_QUALITY_HIGH2),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_min_bitrate(g.as_ptr(), LHDC_QUALITY_LOW2),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_bitrate(g.as_ptr(), LHDC_QUALITY_HIGH5),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(
            br, 1100,
            "HIGH5 must clamp to max_bitrate HIGH2 (1100 kbps)"
        );

        assert_eq!(
            lhdcv5BT_set_bitrate(g.as_ptr(), LHDC_QUALITY_LOW0),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 192, "LOW0 must clamp to min_bitrate LOW2 (192 kbps)");

        let mut inx = 99u32;
        assert_eq!(
            lhdcv5BT_get_bitrate_inx(g.as_ptr(), 1100, &mut inx),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(inx, LHDC_QUALITY_HIGH2);
        assert_eq!(
            lhdcv5BT_set_target_bitrate_inx(g.as_ptr(), LHDC_QUALITY_HIGH2),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 1100);

        // MTU validation and clamping
        assert_eq!(
            lhdcv5BT_set_current_mtu(g.as_ptr(), 299),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(
            lhdcv5BT_set_current_mtu(g.as_ptr(), 8193),
            LHDC_FRET_INVALID_INPUT_PARAM
        );
        assert_eq!(lhdcv5BT_set_current_mtu(g.as_ptr(), 660), LHDC_FRET_SUCCESS);
        assert_eq!(
            lhdcv5BT_set_lossless_enable(g.as_ptr(), 0),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_get_lossless_status(g.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 0);
    }
}

#[test]
fn ffi_release_timing_under_half_ms_per_5ms_frame() {
    let g = HandleGuard::new();
    let frames = 200usize;
    let sine = sine_stereo(1, 240, 24, 1000.0, 2300.0, 0.5);
    let pcm_bytes = pack_pcm(&sine, 24);
    let mut out = [0u8; 4096];

    unsafe {
        assert_eq!(
            lhdcv5BT_init_encoder(
                g.as_ptr(),
                LHDC_SR_48000HZ,
                LHDCBT_SMPL_FMT_S24,
                LHDC_QUALITY_HIGH5,
                1392,
                LHDC_ENC_INTERVAL_20MS,
                1,
            ),
            LHDC_FRET_SUCCESS
        );

        let mut out_bytes = 0u32;
        let mut out_frames = 0u32;
        // Warmup
        for _ in 0..8 {
            assert_eq!(
                lhdcv5BT_encode(
                    g.as_ptr(),
                    pcm_bytes.as_ptr().cast::<c_void>(),
                    pcm_bytes.len() as u32,
                    out.as_mut_ptr(),
                    out.len() as u32,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_SUCCESS
            );
        }

        let t0 = Instant::now();
        for _ in 0..frames {
            assert_eq!(
                lhdcv5BT_encode(
                    g.as_ptr(),
                    pcm_bytes.as_ptr().cast::<c_void>(),
                    pcm_bytes.len() as u32,
                    out.as_mut_ptr(),
                    out.len() as u32,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_SUCCESS
            );
        }
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let avg_ms = elapsed_ms / frames as f64;
        eprintln!(
            "24b/48k lossless encode avg: {avg_ms:.4} ms/frame ({frames} frames in {elapsed_ms:.2} ms)"
        );
        #[cfg(not(debug_assertions))]
        assert!(
            avg_ms < 0.5,
            "release-mode encode too slow: {avg_ms:.4} ms/frame >= 0.5 ms"
        );
    }
}
