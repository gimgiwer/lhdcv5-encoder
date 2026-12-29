mod common;

use common::ref_decoder::{decode_packet, ChannelKind, StreamParams};
use common::signals::{frame_ch, sine_stereo, white_noise};
use common::vectors::pack_pcm;
use lhdcv5 as _;
use std::ffi::c_void;
use std::mem::MaybeUninit;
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
const LHDC_QUALITY_HIGH: u32 = 7;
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
    fn lhdcv5BT_set_bitrate_bps(handle: HandleLhdcBt, bitrate_bps: u32) -> StatusLhdcBt;
    fn lhdcv5BT_set_max_bitrate(handle: HandleLhdcBt, max_bitrate_inx: u32) -> StatusLhdcBt;
    fn lhdcv5BT_set_min_bitrate(handle: HandleLhdcBt, min_bitrate_inx: u32) -> StatusLhdcBt;
    fn lhdcv5BT_adjust_bitrate(handle: HandleLhdcBt, queue_len: u32) -> StatusLhdcBt;
    fn lhdcv5BT_adjust_bitrate_with_capacity(
        handle: HandleLhdcBt,
        queue_len: u32,
        capacity_bps: u32,
    ) -> StatusLhdcBt;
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
    let mut aligned = 0u32;
    let unaligned = ptr::from_mut(&mut aligned).wrapping_byte_add(1).cast();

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
fn ffi_writes_only_the_emitted_prefix_of_uninitialized_output() {
    // At 48 kHz, LOW emits two 252-byte frames for a 10 ms packet.
    const PACKET_BYTES: usize = 504;
    const GUARD_BYTES: usize = 32;
    let g = HandleGuard::new();
    let pcm = pack_pcm(&sine_stereo(2, 240, 16, 1000.0, 2300.0, 0.5), 16);
    let mut out = [MaybeUninit::<u8>::uninit(); PACKET_BYTES + GUARD_BYTES];
    out[PACKET_BYTES..].fill(MaybeUninit::new(0xA5));
    let out_ptr = out.as_mut_ptr().cast::<u8>();

    // SAFETY: The guard owns this live handle; the parameters below configure it.
    assert_eq!(
        unsafe {
            lhdcv5BT_init_encoder(
                g.as_ptr(),
                LHDC_SR_48000HZ,
                LHDCBT_SMPL_FMT_S16,
                LHDC_QUALITY_LOW,
                PACKET_BYTES as u32,
                10,
                0,
            )
        },
        LHDC_FRET_SUCCESS
    );

    let encode = |frame: usize, cap: usize| {
        let input = &pcm[frame * 960..(frame + 1) * 960];
        let (mut bytes, mut frames) = (u32::MAX, u32::MAX);
        // SAFETY: Input, output and counters are live, disjoint allocations;
        // cap fits out, and the handle is reused only after each call returns.
        let status = unsafe {
            lhdcv5BT_encode(
                g.as_ptr(),
                input.as_ptr().cast(),
                input.len() as u32,
                out_ptr,
                cap as u32,
                &mut bytes,
                &mut frames,
            )
        };
        (status, bytes, frames)
    };

    assert_eq!(encode(0, 0), (LHDC_FRET_SUCCESS, 0, 0));
    assert_eq!(
        encode(1, PACKET_BYTES - 1),
        (LHDC_FRET_BUF_NOT_ENOUGH, 0, 0)
    );
    let (status, bytes, frames) = encode(1, PACKET_BYTES + GUARD_BYTES);
    assert_eq!((status, bytes, frames), (LHDC_FRET_SUCCESS, 504, 2));

    // SAFETY: The successful call initialized the reported 504-byte prefix.
    let packet = unsafe { std::slice::from_raw_parts(out_ptr, bytes as usize) };
    let params = StreamParams {
        sr: LHDC_SR_48000HZ,
        bps: 16,
        interval: 50,
        raw_mode: false,
        lossless_enable: false,
    };
    assert_eq!(decode_packet(packet, 2, &params).unwrap().len(), 2);

    // SAFETY: The test initialized the guard bytes before the call.
    let guard = unsafe { std::slice::from_raw_parts(out_ptr.add(PACKET_BYTES), GUARD_BYTES) };
    assert_eq!(guard, [0xA5; GUARD_BYTES]);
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
fn ffi_reset_abr_uses_the_next_packet_mode() {
    for (sr, step) in [(44_100, 2940), (48_000, 3200)] {
        for (bits, high, default_vbr) in [(16, 900_000, 1_100_000), (24, 1_350_000, 1_650_000)] {
            let params = StreamParams::new(sr, bits, false);
            for (origin, next) in [(false, true), (true, false), (false, false), (true, true)] {
                // Change the target after a drain, during a packet, or just before a drain.
                // In the last case, reset after the drain but before admitting the next frame.
                for (before_change_drain, before_reset_drain, ceiling) in [
                    (true, false, LHDC_QUALITY_HIGH5),
                    (false, false, LHDC_QUALITY_HIGH5),
                    (false, true, LHDC_QUALITY_HIGH5),
                    (true, false, LHDC_QUALITY_HIGH),
                    (false, false, LHDC_QUALITY_HIGH),
                    (false, true, LHDC_QUALITY_HIGH),
                ] {
                    let g = HandleGuard::new();
                    // SAFETY: The guard owns the handle; PCM and encoded buffers are disjoint.
                    unsafe {
                        assert_eq!(
                            lhdcv5BT_init_encoder(
                                g.as_ptr(),
                                sr,
                                bits,
                                LHDC_QUALITY_AUTO,
                                4096,
                                10,
                                1
                            ),
                            LHDC_FRET_SUCCESS
                        );
                        assert_eq!(
                            lhdcv5BT_set_abr_default_bitrate_inx(g.as_ptr(), LHDC_QUALITY_LOW2),
                            LHDC_FRET_SUCCESS
                        );
                        assert_eq!(
                            lhdcv5BT_set_max_bitrate(g.as_ptr(), ceiling),
                            LHDC_FRET_SUCCESS
                        );
                        let starting_bps = if origin { high } else { 192_000 };
                        assert_eq!(
                            lhdcv5BT_set_bitrate_bps(g.as_ptr(), starting_bps),
                            LHDC_FRET_SUCCESS
                        );

                        let samples = |i| [51 + 3 * i, -33 - i];
                        let encode = |i| {
                            let pcm = pack_pcm(&samples(i).repeat(240), bits);
                            let mut out = [0; 4096];
                            let (mut bytes, mut frames) = (0, 0);
                            assert_eq!(
                                lhdcv5BT_encode(
                                    g.as_ptr(),
                                    pcm.as_ptr().cast(),
                                    pcm.len() as u32,
                                    out.as_mut_ptr(),
                                    out.len() as u32,
                                    &mut bytes,
                                    &mut frames
                                ),
                                LHDC_FRET_SUCCESS
                            );
                            (out, bytes, frames)
                        };
                        let check = |i, bps, compressed| {
                            let (out, bytes, frames) = encode(i);
                            let channel_bytes = bps / step;
                            assert_eq!(
                                (bytes, frames),
                                (2 * (2 + 2 * channel_bytes), 2),
                                "{sr} Hz, {bits} bits, {origin}->{next}, ceiling={ceiling}, reset before drain: {}",
                                !before_change_drain && !before_reset_drain
                            );
                            let decoded =
                                decode_packet(&out[..bytes as usize], frames as usize, &params)
                                    .unwrap();
                            for (frame, i) in decoded.into_iter().zip(i - 1..=i) {
                                assert_eq!(frame.ch_len, channel_bytes as usize);
                                if compressed {
                                    for (channel, sample) in frame.channels.iter().zip(samples(i)) {
                                        assert_eq!(
                                            channel.pcm.as_deref(),
                                            Some(&[sample; 240][..])
                                        );
                                    }
                                } else {
                                    assert!(frame.all_lossy());
                                }
                            }
                        };
                        let (_, bytes, frames) = encode(0);
                        assert_eq!((bytes, frames), (0, 0));
                        if before_change_drain {
                            check(1, starting_bps, origin);
                        }
                        if next != origin {
                            assert_eq!(
                                lhdcv5BT_set_bitrate_bps(
                                    g.as_ptr(),
                                    if next { high } else { 400_000 }
                                ),
                                LHDC_FRET_SUCCESS
                            );
                        }
                        if before_reset_drain {
                            check(1, starting_bps, origin);
                        }
                        assert_eq!(
                            lhdcv5BT_set_bitrate(g.as_ptr(), LHDC_QUALITY_CTRL_RESET_ABR),
                            LHDC_FRET_SUCCESS
                        );
                        if !before_change_drain && !before_reset_drain {
                            check(1, starting_bps, origin);
                        }
                        let (_, bytes, frames) = encode(2);
                        assert_eq!((bytes, frames), (0, 0));
                        let vbr = if ceiling == LHDC_QUALITY_HIGH {
                            high
                        } else {
                            default_vbr
                        };
                        check(3, if next { vbr } else { 192_000 }, next);
                    }
                }
            }
        }
    }
}

#[test]
fn ffi_fixed_reset_below_high_keeps_active_mode() {
    enum Case {
        ResetOnly,
        HighThenResetQueued,
        HighThenResetAfterDrain,
        Promote { enable_capability: bool },
        TurnOff,
    }

    const MTU: usize = 665;
    const GUARD: usize = 4;
    const MID: usize = 156;
    const LOW: usize = 125;
    const fn packet_bytes(width: usize) -> usize {
        2 * (2 + 2 * width)
    }

    let params = StreamParams::new(48_000, 24, false);
    let sample = |i| [17 + i, -31 - 2 * i];
    let check = |packet: &[u8], first, width, compressed| {
        let decoded = decode_packet(packet, 2, &params).unwrap();
        for (i, frame) in (first..).zip(decoded) {
            assert_eq!(
                (frame.header_len, frame.ch_len, frame.version),
                (2, width, 1)
            );
            if compressed {
                for (lane, value) in frame.channels.iter().zip(sample(i)) {
                    assert!(matches!(
                        lane.kind,
                        ChannelKind::Lossless { lpc_mode: 0, .. }
                    ));
                    assert_eq!(lane.pcm.as_deref(), Some(&[value; 240][..]));
                }
            } else {
                assert!(frame.all_lossy());
            }
        }
    };

    let run = |case| {
        let g = HandleGuard::new();
        let h = g.as_ptr();
        let origin = !matches!(case, Case::Promote { .. });
        let queued_enable = matches!(
            case,
            Case::Promote {
                enable_capability: true
            }
        );
        let origin_on = u32::from(origin);
        let old_width = if origin { MID } else { LOW };
        let next_width = if matches!(case, Case::TurnOff) {
            LOW
        } else {
            MID
        };
        let reset_kbps = if next_width == MID { 500 } else { 400 };

        // SAFETY: Each run owns a live handle and uses disjoint PCM, output, and count buffers.
        unsafe {
            let state = || {
                let (mut rate, mut active, mut raw) = (0, 99, 99);
                assert_eq!(lhdcv5BT_get_bitrate(h, &mut rate), LHDC_FRET_SUCCESS);
                assert_eq!(
                    lhdcv5BT_get_lossless_status(h, &mut active),
                    LHDC_FRET_SUCCESS
                );
                assert_eq!(
                    lhdcv5BT_get_lossless_raw_enabled(h, &mut raw),
                    LHDC_FRET_SUCCESS
                );
                (rate, active, raw)
            };
            let reset = |expected| {
                assert_eq!(
                    lhdcv5BT_set_bitrate(h, LHDC_QUALITY_CTRL_RESET_ABR),
                    LHDC_FRET_SUCCESS
                );
                assert_eq!(state(), expected);
            };
            let request = |bps, current_mode| {
                assert_eq!(lhdcv5BT_set_bitrate_bps(h, bps), LHDC_FRET_SUCCESS);
                assert_eq!(state(), (bps / 1000, current_mode, 0));
            };
            let encode = |i, expected| {
                let pcm = pack_pcm(&sample(i).repeat(240), 24);
                let mut out = [0xa5; MTU + 2 * GUARD];
                let (mut bytes, mut frames) = (999, 999);
                assert_eq!(
                    lhdcv5BT_encode(
                        h,
                        pcm.as_ptr().cast(),
                        pcm.len() as u32,
                        out[GUARD..GUARD + MTU].as_mut_ptr(),
                        MTU as u32,
                        &mut bytes,
                        &mut frames,
                    ),
                    LHDC_FRET_SUCCESS
                );
                assert_eq!((bytes as usize, frames), expected, "frame {i}");
                let end = GUARD + bytes as usize;
                assert!(out[..GUARD].iter().chain(&out[end..]).all(|&b| b == 0xa5));
                out[GUARD..end].to_vec()
            };

            let quality = if origin {
                LHDC_QUALITY_HIGH
            } else {
                LHDC_QUALITY_LOW
            };
            assert_eq!(
                lhdcv5BT_init_encoder(
                    h,
                    48_000,
                    24,
                    quality,
                    MTU as u32,
                    10,
                    u32::from(!queued_enable)
                ),
                LHDC_FRET_SUCCESS
            );
            if origin {
                assert_eq!(state(), (1350, 1, 0));
                reset((500, 1, 0));
            } else {
                assert_eq!(state(), (400, 0, 0));
            }
            assert!(encode(0, (0, 0)).is_empty());
            if queued_enable {
                assert_eq!(lhdcv5BT_set_lossless_enable(h, 1), LHDC_FRET_SUCCESS);
            }
            match case {
                Case::HighThenResetQueued | Case::Promote { .. } => request(1_350_000, origin_on),
                Case::TurnOff => request(320_000, origin_on),
                Case::ResetOnly | Case::HighThenResetAfterDrain => {}
            }
            let reset_after_drain = matches!(case, Case::HighThenResetAfterDrain);
            if !reset_after_drain {
                reset((reset_kbps, origin_on, 0));
            }

            let old = encode(1, (packet_bytes(old_width), 2));
            assert_eq!(state().1, origin_on);
            check(&old, 0, old_width, origin);
            if reset_after_drain {
                request(1_350_000, 1);
                reset((500, 1, 0));
            }

            assert!(encode(2, (0, 0)).is_empty());
            let admitted = state();
            let next = encode(3, (packet_bytes(next_width), 2));
            assert_eq!(state(), admitted, "mode changed inside the next packet");
            if queued_enable {
                // A canceled promotion must leave the deferred capability enabled.
                request(1_350_000, 1);
            }
            (old, next, admitted)
        }
    };

    let (old_a, next_a, state_a) = run(Case::ResetOnly);
    let (old_b, next_b, state_b) = run(Case::HighThenResetQueued);
    let (old_c, next_c, state_c) = run(Case::HighThenResetAfterDrain);
    assert!(
        old_a == old_b && old_a == old_c,
        "reset changed the admitted packet"
    );
    assert_eq!((state_a, state_c), ((500, 1, 0), (500, 1, 0)));
    assert_eq!(
        state_b, state_a,
        "queued HIGH must not demote an active fixed stream"
    );
    assert!(
        next_a == next_b && next_a == next_c,
        "queued reset changed the next packet"
    );
    check(&next_a, 2, MID, true);

    for enable_capability in [false, true] {
        let (_, next, state) = run(Case::Promote { enable_capability });
        assert_eq!(state, (500, 0, 0), "reset revived a canceled promotion");
        check(&next, 2, MID, false);
    }
    let (_, next, state) = run(Case::TurnOff);
    assert_eq!(state, (400, 0, 0), "reset ignored the queued demotion");
    check(&next, 2, LOW, false);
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

#[test]
fn ffi_auto_finishes_admitted_raw_packet_before_disabling_raw() {
    let g = HandleGuard::new();
    let raw = StreamParams::new(48000, 16, true);
    let compressed = StreamParams::new(48000, 16, false);
    let noise = white_noise(2, 240, 16, 0x5241_5701);
    let mut out = [0; 1924];
    // SAFETY: The guard owns the handle and each encode uses disjoint full-size buffers.
    unsafe {
        let init = || {
            assert_eq!(
                lhdcv5BT_init_encoder(g.as_ptr(), 48000, 16, LHDC_QUALITY_HIGH, 1924, 10, 1),
                LHDC_FRET_SUCCESS
            );
        };
        let state = || {
            let (mut lossless, mut raw) = (0, 0);
            assert_eq!(
                lhdcv5BT_get_lossless_status(g.as_ptr(), &mut lossless),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(
                lhdcv5BT_get_lossless_raw_enabled(g.as_ptr(), &mut raw),
                LHDC_FRET_SUCCESS
            );
            (lossless, raw)
        };
        let set_raw = |enabled| {
            assert_eq!(
                lhdcv5BT_set_lossless_raw_enable(g.as_ptr(), enabled),
                LHDC_FRET_SUCCESS
            );
        };
        let enter_auto = || {
            assert_eq!(
                lhdcv5BT_set_bitrate(g.as_ptr(), LHDC_QUALITY_AUTO),
                LHDC_FRET_SUCCESS
            );
        };
        let mut encode = |index: usize| {
            let pcm = pack_pcm(&noise[index * 480..(index + 1) * 480], 16);
            let (mut bytes, mut frames) = (0, 0);
            assert_eq!(
                lhdcv5BT_encode(
                    g.as_ptr(),
                    pcm.as_ptr().cast(),
                    pcm.len() as u32,
                    out.as_mut_ptr(),
                    out.len() as u32,
                    &mut bytes,
                    &mut frames,
                ),
                LHDC_FRET_SUCCESS
            );
            (frames, out[..bytes as usize].to_vec())
        };

        for disable_lossless in [false, true] {
            init();
            set_raw(1);
            assert_eq!(state(), (1, 1));
            assert_eq!(encode(0), (0, vec![]));
            if disable_lossless {
                assert_eq!(
                    lhdcv5BT_set_lossless_enable(g.as_ptr(), 0),
                    LHDC_FRET_SUCCESS
                );
                enter_auto();
                set_raw(0);
            } else {
                set_raw(0);
                enter_auto();
            }
            let mut rate = 0;
            assert_eq!(
                lhdcv5BT_get_bitrate(g.as_ptr(), &mut rate),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(rate, 400);
            let (frames, wire) = encode(1);
            assert_eq!((frames, wire.len()), (2, 1924));
            for (f, frame) in decode_packet(&wire, 2, &raw).unwrap().iter().enumerate() {
                assert!(frame.all_raw());
                for (ch, channel) in frame.channels.iter().enumerate() {
                    assert_eq!(
                        channel.pcm.as_deref().unwrap(),
                        frame_ch(&noise, 240, f, ch)
                    );
                }
            }
            assert_eq!(state(), (1, 1));

            assert_eq!(encode(0), (0, vec![]));
            assert_eq!(state(), (0, 0));
            let (frames, wire) = encode(1);
            assert_eq!((frames, wire.len()), (2, 504));
            let lossy = StreamParams {
                lossless_enable: !disable_lossless,
                ..compressed
            };
            assert!(decode_packet(&wire, 2, &lossy)
                .unwrap()
                .iter()
                .all(|f| f.all_lossy()));
        }

        init();
        assert_eq!(encode(0), (0, vec![]));
        set_raw(1);
        assert_eq!(
            lhdcv5BT_set_lossless_enable(g.as_ptr(), 0),
            LHDC_FRET_SUCCESS
        );
        init();
        assert_eq!(encode(0), (0, vec![]));
        assert_eq!(state(), (1, 0));
        let (frames, wire) = encode(1);
        assert_eq!((frames, wire.len()), (2, 1128));
        assert!(decode_packet(&wire, 2, &compressed)
            .unwrap()
            .iter()
            .all(|f| f.all_lossy()));
        enter_auto();
        assert_eq!(state(), (0, 0));
    }
}

#[test]
fn ffi_capacity_auto_tracks_every_lossy_frame_size() {
    // Both rates carry 240 samples. The 64–1400 kbps range spans these channel lengths.
    for (sr, pair_bps, first, last) in [(44100, 2940, 21, 476), (48000, 3200, 20, 437)] {
        for bits in [16, 24] {
            let g = HandleGuard::new();
            let pcm = pack_pcm(&sine_stereo(1, 240, bits, 440.0, 880.0, 0.3), bits);
            let params = StreamParams {
                lossless_enable: false,
                ..StreamParams::new(sr, bits, false)
            };
            let mut out = [0; 1000];
            // SAFETY: The guard owns the handle. All buffers are disjoint and passed at full size.
            unsafe {
                assert_eq!(
                    lhdcv5BT_init_encoder(g.as_ptr(), sr, bits, LHDC_QUALITY_AUTO, 1000, 10, 0),
                    LHDC_FRET_SUCCESS
                );
                assert_eq!(
                    lhdcv5BT_set_bitrate_bps(g.as_ptr(), 1_400_000),
                    LHDC_FRET_SUCCESS
                );
                for ch_bytes in (first..=last).rev() {
                    let capacity = (ch_bytes + 1) * pair_bps;
                    assert_eq!(
                        lhdcv5BT_adjust_bitrate_with_capacity(g.as_ptr(), 0, capacity),
                        LHDC_FRET_SUCCESS
                    );
                    let frame_bytes = 2 + 2 * ch_bytes;
                    let expected = if frame_bytes <= 500 { 2 } else { 1 };
                    let (mut bytes, mut frames) = (0, 0);
                    for n in 1..=expected {
                        assert_eq!(
                            lhdcv5BT_encode(
                                g.as_ptr(),
                                pcm.as_ptr().cast(),
                                pcm.len() as u32,
                                out.as_mut_ptr(),
                                out.len() as u32,
                                &mut bytes,
                                &mut frames,
                            ),
                            LHDC_FRET_SUCCESS
                        );
                        if n < expected {
                            assert_eq!((bytes, frames), (0, 0));
                        }
                    }
                    assert_eq!(
                        (bytes, frames),
                        (frame_bytes * expected, expected),
                        "{sr} Hz, {bits} bits, {capacity} bps"
                    );
                    for frame in
                        decode_packet(&out[..bytes as usize], frames as usize, &params).unwrap()
                    {
                        assert_eq!(frame.ch_len, ch_bytes as usize);
                        assert!(frame.all_lossy());
                    }
                }
            }
        }
    }
}

#[test]
fn ffi_capacity_recovery_needs_room_for_a_complete_channel_pair() {
    for (sr, pair_bps) in [(44_100, 2940), (48_000, 3200)] {
        let baseline = 2 + 2 * (899_999 / pair_bps);
        let faster = 2 + 2 * (1_100_000 / pair_bps);
        let exact_budget = |bytes| bytes * (pair_bps / 2);
        for packet_frames in [1, 2] {
            for prior_ticks in [100, 145, 299] {
                for add_pair in [false, true] {
                    let g = HandleGuard::new();
                    let handle = g.as_ptr();
                    let pcm = [0u8; 960];
                    let mut out = [0; 1536];
                    // SAFETY: The guard owns the handle; PCM and output buffers are disjoint.
                    unsafe {
                        assert_eq!(
                            lhdcv5BT_init_encoder(
                                handle,
                                sr,
                                16,
                                LHDC_QUALITY_AUTO,
                                768 * packet_frames,
                                10,
                                0,
                            ),
                            LHDC_FRET_SUCCESS
                        );
                        assert_eq!(lhdcv5BT_set_bitrate_bps(handle, 899_999), LHDC_FRET_SUCCESS);
                        let mut nominal = 0;
                        assert_eq!(
                            lhdcv5BT_get_bitrate(handle, &mut nominal),
                            LHDC_FRET_SUCCESS
                        );
                        assert_eq!(nominal, 900);

                        let mut tick = |budget| {
                            assert_eq!(
                                lhdcv5BT_adjust_bitrate_with_capacity(handle, 0, budget),
                                LHDC_FRET_SUCCESS
                            );
                            let (mut bytes, mut count) = (0, 0);
                            for frame in 1..=packet_frames {
                                assert_eq!(
                                    lhdcv5BT_encode(
                                        handle,
                                        pcm.as_ptr().cast(),
                                        pcm.len() as u32,
                                        out.as_mut_ptr(),
                                        out.len() as u32,
                                        &mut bytes,
                                        &mut count,
                                    ),
                                    LHDC_FRET_SUCCESS
                                );
                                if frame < packet_frames {
                                    assert_eq!((bytes, count), (0, 0));
                                }
                            }
                            assert_eq!(count, packet_frames);
                            assert_eq!(bytes % count, 0);
                            let width = bytes / count;
                            assert_eq!(
                                width as usize,
                                2 + 2 * (u16::from_le_bytes([out[0], out[1]]) as usize & 1023)
                            );
                            assert!(exact_budget(width) <= budget);
                            width
                        };

                        let prior_budget = exact_budget(baseline + 2 * u32::from(add_pair));
                        for i in 0..prior_ticks {
                            // Stay within the same complete-byte-pair budget despite jitter.
                            assert_eq!(tick(prior_budget + i * 37 % pair_bps), baseline);
                        }
                        let high_budget = exact_budget(faster);
                        assert_eq!(tick(high_budget), baseline);
                        assert_eq!(
                            tick(high_budget),
                            if add_pair && prior_ticks == 299 {
                                baseline + 2
                            } else {
                                baseline
                            },
                            "{sr} Hz, {packet_frames} frames, {prior_ticks} prior reports"
                        );
                        // A short optimistic excursion must not consume a full recovery window.
                        assert_eq!(tick(exact_budget(baseline)), baseline);
                        for _ in 0..100 {
                            assert_eq!(tick(high_budget), baseline);
                        }
                        assert_eq!(tick(high_budget), faster);
                    }
                }
            }
        }
    }
}

#[test]
fn ffi_lossless_packets_fill_the_maximum_mtu() {
    let g = HandleGuard::new();
    let params = StreamParams::new(96_000, 24, false);
    let mut out = [0; 8192];
    // SAFETY: The guard owns the handle; the input and output slices are disjoint.
    unsafe {
        assert_eq!(
            lhdcv5BT_init_encoder(g.as_ptr(), 96_000, 24, LHDC_QUALITY_HIGH5, 8192, 20, 1),
            LHDC_FRET_SUCCESS
        );
        let encode = |pcm: &[u8], out: &mut [u8]| {
            let (mut bytes, mut frames) = (777, 777);
            let status = lhdcv5BT_encode(
                g.as_ptr(),
                pcm.as_ptr().cast(),
                pcm.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut bytes,
                &mut frames,
            );
            (status, bytes, frames)
        };
        for (i, (bps, frame_bytes, frames)) in [
            (4_092_800, 2560, 3),
            (4_096_000, 2562, 3),
            (4_200_000, 2626, 3),
            (3_273_600, 2048, 4),
        ]
        .into_iter()
        .enumerate()
        {
            assert_eq!(lhdcv5BT_set_bitrate_bps(g.as_ptr(), bps), LHDC_FRET_SUCCESS);
            let packet_bytes = frame_bytes * frames;
            let samples = |f| {
                let left = 17 + i as i32 * 10 + f as i32;
                [left, -left - 3]
            };
            for f in 0..frames {
                let pcm = pack_pcm(&samples(f).repeat(480), 24);
                let (bytes, count) = if f + 1 == frames {
                    assert_eq!(
                        lhdcv5BT_set_current_mtu(g.as_ptr(), 8193),
                        LHDC_FRET_INVALID_INPUT_PARAM
                    );
                    out.fill(0xa5);
                    assert_eq!(
                        encode(&pcm, &mut out[..packet_bytes as usize - 1]),
                        (LHDC_FRET_BUF_NOT_ENOUGH, 0, 0)
                    );
                    assert!(out.iter().all(|&byte| byte == 0xa5));
                    (packet_bytes, frames)
                } else {
                    (0, 0)
                };
                assert_eq!(
                    encode(&pcm, &mut out),
                    (LHDC_FRET_SUCCESS, bytes, count),
                    "{bps} bps, frame {f}, packet {packet_bytes} bytes"
                );
            }
            let decoded =
                decode_packet(&out[..packet_bytes as usize], frames as usize, &params).unwrap();
            for (f, frame) in decoded.iter().enumerate() {
                assert_eq!(frame.ch_len * 2 + 2, frame_bytes as usize);
                for (channel, sample) in frame.channels.iter().zip(samples(f as u32)) {
                    assert_eq!(channel.pcm.as_deref(), Some(&[sample; 480][..]));
                }
            }
        }
        assert_eq!(
            lhdcv5BT_set_bitrate(g.as_ptr(), LHDC_QUALITY_AUTO),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(lhdcv5BT_set_current_mtu(g.as_ptr(), 300), LHDC_FRET_SUCCESS);
        let pcm = pack_pcm(&[0; 960], 24);
        assert_eq!(encode(&pcm, &mut out[..300]), (LHDC_FRET_SUCCESS, 252, 1));
        assert!(decode_packet(&out[..252], 1, &params).unwrap()[0].all_lossy());
    }
}

#[test]
fn ffi_max_bitrate_preserves_admitted_lossless_promotion() {
    for (bits, high_bps, high_bytes) in [(16, 900_000, 614), (24, 1_350_000, 920)] {
        let params = StreamParams::new(44_100, bits, false);
        for partial in [false, true] {
            for max in [None, Some(LHDC_QUALITY_HIGH), Some(LHDC_QUALITY_LOW)] {
                let g = HandleGuard::new();
                // SAFETY: The guard owns the handle. The PCM and packet buffers are disjoint.
                unsafe {
                    assert_eq!(
                        lhdcv5BT_init_encoder(
                            g.as_ptr(),
                            44_100,
                            bits,
                            LHDC_QUALITY_AUTO,
                            2048,
                            10,
                            1
                        ),
                        LHDC_FRET_SUCCESS
                    );
                    let samples = |i| [32 + i, -51 - 2 * i];
                    let encode = |i, out: &mut [u8]| {
                        let pcm = pack_pcm(&samples(i).repeat(240), bits);
                        let (mut bytes, mut frames) = (0, 0);
                        assert_eq!(
                            lhdcv5BT_encode(
                                g.as_ptr(),
                                pcm.as_ptr().cast(),
                                pcm.len() as u32,
                                out.as_mut_ptr(),
                                out.len() as u32,
                                &mut bytes,
                                &mut frames
                            ),
                            LHDC_FRET_SUCCESS
                        );
                        (bytes, frames)
                    };
                    let lossless_status = || {
                        let mut active = 99;
                        assert_eq!(
                            lhdcv5BT_get_lossless_status(g.as_ptr(), &mut active),
                            LHDC_FRET_SUCCESS
                        );
                        active
                    };
                    let mut out = [0; 2048];
                    if partial {
                        assert_eq!(encode(0, &mut out), (0, 0));
                    }
                    assert_eq!(
                        lhdcv5BT_set_bitrate_bps(g.as_ptr(), high_bps + 150_000),
                        LHDC_FRET_SUCCESS
                    );
                    if let Some(max) = max {
                        assert_eq!(lhdcv5BT_set_max_bitrate(g.as_ptr(), max), LHDC_FRET_SUCCESS);
                    }
                    // Capacity includes each frame header; 240 samples at 44.1 kHz.
                    let capacity = high_bytes * 1470;
                    assert_eq!(
                        lhdcv5BT_adjust_bitrate_with_capacity(g.as_ptr(), 0, capacity),
                        LHDC_FRET_SUCCESS
                    );
                    if partial {
                        assert_eq!(encode(1, &mut out), (548, 2));
                        assert_eq!(lossless_status(), 0);
                        assert!(decode_packet(&out[..548], 2, &params)
                            .unwrap()
                            .iter()
                            .all(|f| f.ch_len == 136 && f.all_lossy()));
                    }
                    let promotes = max != Some(LHDC_QUALITY_LOW);
                    let frame_bytes = if promotes { high_bytes } else { 274 };
                    assert_eq!(encode(2, &mut out), (0, 0));
                    let actual = encode(3, &mut out);
                    assert_eq!(
                        actual,
                        (2 * frame_bytes, 2),
                        "{bits} bits, partial={partial}, {max:?}"
                    );
                    assert_eq!(lossless_status(), u32::from(promotes));
                    let decoded = decode_packet(&out[..actual.0 as usize], 2, &params).unwrap();
                    for (i, frame) in decoded.into_iter().enumerate() {
                        assert_eq!(frame.ch_len * 2 + 2, frame_bytes as usize);
                        if promotes {
                            for (channel, sample) in
                                frame.channels.iter().zip(samples(2 + i as i32))
                            {
                                assert_eq!(channel.pcm.as_deref(), Some(&[sample; 240][..]));
                            }
                        } else {
                            assert!(frame.all_lossy());
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn ffi_set_bitrate_bps_granularity_headers_and_clamping() {
    unsafe {
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(ptr::null_mut(), 600_000),
            LHDC_FRET_INVALID_HANDLE_CB
        );
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(1usize as HandleLhdcBt, 600_000),
            LHDC_FRET_INVALID_HANDLE_CB
        );
    }

    let g = HandleGuard::new();
    let pcm_48k_16b = pack_pcm(&sine_stereo(1, 240, 16, 440.0, 880.0, 0.3), 16);
    let mut out = [0u8; 4096];

    unsafe {
        assert_eq!(
            lhdcv5BT_init_encoder(
                g.as_ptr(),
                LHDC_SR_48000HZ,
                LHDCBT_SMPL_FMT_S16,
                LHDC_QUALITY_LOW,
                1023,
                LHDC_ENC_INTERVAL_20MS,
                0,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(g.as_ptr(), 0),
            LHDC_FRET_INVALID_INPUT_PARAM
        );

        // Lossy-only mode (lossless=0): 600k..1000k must produce exact per-ch frame lengths and stay lossy
        for (bps, expected_kbps, expected_ch_len) in [
            (600_000u32, 600u32, 187usize),
            (603_200, 603, 188),
            (700_000, 700, 218),
            (800_000, 800, 250),
            (900_000, 900, 281),
            (1_000_000, 1000, 312),
        ] {
            assert_eq!(lhdcv5BT_set_bitrate_bps(g.as_ptr(), bps), LHDC_FRET_SUCCESS);
            let mut br = 0u32;
            let mut status = 99u32;
            assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
            assert_eq!(br, expected_kbps);
            assert_eq!(
                lhdcv5BT_get_lossless_status(g.as_ptr(), &mut status),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(status, 0, "lossless=0 must keep lossless_status=0 at {bps}");

            let mut out_bytes = 0u32;
            let mut out_frames = 0u32;
            let mut flushed = false;
            for _ in 0..4 {
                assert_eq!(
                    lhdcv5BT_encode(
                        g.as_ptr(),
                        pcm_48k_16b.as_ptr().cast::<c_void>(),
                        pcm_48k_16b.len() as u32,
                        out.as_mut_ptr(),
                        out.len() as u32,
                        &mut out_bytes,
                        &mut out_frames,
                    ),
                    LHDC_FRET_SUCCESS
                );
                if out_frames > 0 {
                    let expected_frame = 2 + 2 * expected_ch_len;
                    assert_eq!(out_bytes as usize, expected_frame * out_frames as usize);
                    let hdr = u16::from_le_bytes([out[0], out[1]]);
                    assert_eq!((hdr & 0x03ff) as usize, expected_ch_len);
                    flushed = true;
                    break;
                }
            }
            assert!(flushed, "expected flushed packet at {bps} bps");
        }

        // Clamping below min (64k) and above max (1400k, or capped by set_max_bitrate)
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(g.as_ptr(), 25_000),
            LHDC_FRET_SUCCESS
        );
        let mut br = 0u32;
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 64);

        assert_eq!(
            lhdcv5BT_set_bitrate_bps(g.as_ptr(), 5_000_000),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 1400);

        assert_eq!(
            lhdcv5BT_set_max_bitrate(g.as_ptr(), LHDC_QUALITY_HIGH1),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 1000);
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(g.as_ptr(), 1_200_000),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 1000);

        // Moving from intermediate 600 kbps to indexed HIGH (7 = 900 kbps) must update both bitrate and encoded frame length (187 -> 281)
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(g.as_ptr(), 600_000),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 600);
        let mut out_bytes = 0u32;
        let mut out_frames = 0u32;
        for _ in 0..4 {
            assert_eq!(
                lhdcv5BT_encode(
                    g.as_ptr(),
                    pcm_48k_16b.as_ptr().cast::<c_void>(),
                    pcm_48k_16b.len() as u32,
                    out.as_mut_ptr(),
                    out.len() as u32,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_SUCCESS
            );
            if out_frames > 0 {
                assert_eq!(u16::from_le_bytes([out[0], out[1]]) & 0x03ff, 187);
                break;
            }
        }
        assert!(out_frames > 0);
        assert_eq!(
            lhdcv5BT_set_target_bitrate_inx(g.as_ptr(), 7),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 900);
        out_frames = 0;
        for _ in 0..4 {
            assert_eq!(
                lhdcv5BT_encode(
                    g.as_ptr(),
                    pcm_48k_16b.as_ptr().cast::<c_void>(),
                    pcm_48k_16b.len() as u32,
                    out.as_mut_ptr(),
                    out.len() as u32,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_SUCCESS
            );
            if out_frames > 0 {
                assert_eq!(u16::from_le_bytes([out[0], out[1]]) & 0x03ff, 281);
                break;
            }
        }
        assert!(out_frames > 0);

        // Sub-kbps min floor clamping: min=LOW (400k) -> 399_600 clamps up to 400_000 (125 B/ch)
        assert_eq!(
            lhdcv5BT_set_min_bitrate(g.as_ptr(), LHDC_QUALITY_LOW),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(g.as_ptr(), 399_600),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(lhdcv5BT_get_bitrate(g.as_ptr(), &mut br), LHDC_FRET_SUCCESS);
        assert_eq!(br, 400);
        out_frames = 0;
        for _ in 0..4 {
            assert_eq!(
                lhdcv5BT_encode(
                    g.as_ptr(),
                    pcm_48k_16b.as_ptr().cast::<c_void>(),
                    pcm_48k_16b.len() as u32,
                    out.as_mut_ptr(),
                    out.len() as u32,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_SUCCESS
            );
            if out_frames > 0 {
                assert_eq!(u16::from_le_bytes([out[0], out[1]]) & 0x03ff, 125);
                break;
            }
        }
        assert!(out_frames > 0);
    }

    // 192 kHz / S24 / lossless=1 clamps above 1_400_000 and keeps lossless disabled
    let g192 = HandleGuard::new();
    unsafe {
        assert_eq!(
            lhdcv5BT_init_encoder(
                g192.as_ptr(),
                LHDC_SR_192000HZ,
                LHDCBT_SMPL_FMT_S24,
                LHDC_QUALITY_LOW,
                2089,
                LHDC_ENC_INTERVAL_20MS,
                1,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(g192.as_ptr(), 2_000_000),
            LHDC_FRET_SUCCESS
        );
        let mut br = 0u32;
        let mut status = 99u32;
        assert_eq!(
            lhdcv5BT_get_bitrate(g192.as_ptr(), &mut br),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(br, 1400);
        assert_eq!(
            lhdcv5BT_get_lossless_status(g192.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 0);
    }

    // 44.1 kHz continuous bps check (600_000 -> 204 B/ch)
    let g44 = HandleGuard::new();
    let pcm_44k = pack_pcm(&sine_stereo(1, 240, 16, 440.0, 880.0, 0.25), 16);
    unsafe {
        assert_eq!(
            lhdcv5BT_init_encoder(
                g44.as_ptr(),
                44100,
                LHDCBT_SMPL_FMT_S16,
                LHDC_QUALITY_LOW,
                1023,
                LHDC_ENC_INTERVAL_20MS,
                0,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(g44.as_ptr(), 600_000),
            LHDC_FRET_SUCCESS
        );
        let mut out_bytes = 0u32;
        let mut out_frames = 0u32;
        for _ in 0..4 {
            assert_eq!(
                lhdcv5BT_encode(
                    g44.as_ptr(),
                    pcm_44k.as_ptr().cast::<c_void>(),
                    pcm_44k.len() as u32,
                    out.as_mut_ptr(),
                    out.len() as u32,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_SUCCESS
            );
            if out_frames > 0 {
                let hdr = u16::from_le_bytes([out[0], out[1]]);
                assert_eq!((hdr & 0x03ff) as usize, 204);
                break;
            }
        }
        assert!(out_frames > 0);
    }
}

#[test]
fn ffi_set_bitrate_bps_midstream_fpp_switch_and_lossless_threshold() {
    // 1. Mid-stream 500_000 (2 frames/pkt) <-> 600_000 (1 frame/pkt) on 2-DH5 MTU=665
    let g = HandleGuard::new();
    let pcm_16b = pack_pcm(&sine_stereo(1, 240, 16, 440.0, 660.0, 0.35), 16);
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
                665,
                LHDC_ENC_INTERVAL_20MS,
                0,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(g.as_ptr(), 500_000),
            LHDC_FRET_SUCCESS
        );

        // Frame 1 queues in cbuf (frame_per_packet = 2 at 500k -> 314*2 = 628 <= 665)
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                pcm_16b.as_ptr().cast::<c_void>(),
                pcm_16b.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 0);
        assert_eq!(out_bytes, 0);

        // Switch mid-packet to 600_000 (376 B/frame -> 1 frame/pkt on 665 B MTU)
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(g.as_ptr(), 600_000),
            LHDC_FRET_SUCCESS
        );

        // Frame 2 completes the old 500k 2-frame packet without exceeding MTU=665
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                pcm_16b.as_ptr().cast::<c_void>(),
                pcm_16b.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 2);
        assert_eq!(out_bytes, 628);
        assert!(out_bytes <= 665);
        assert_eq!(u16::from_le_bytes([out[0], out[1]]) & 0x03ff, 156);
        assert_eq!(u16::from_le_bytes([out[314], out[315]]) & 0x03ff, 156);

        // Frame 3 switches cleanly to 600k (1 frame/pkt, 187 B/ch)
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                pcm_16b.as_ptr().cast::<c_void>(),
                pcm_16b.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 1);
        assert_eq!(out_bytes, 376);
        assert_eq!(u16::from_le_bytes([out[0], out[1]]) & 0x03ff, 187);

        // Switch back 600k -> 500k (2 frames/pkt)
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(g.as_ptr(), 500_000),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                pcm_16b.as_ptr().cast::<c_void>(),
                pcm_16b.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 0);
        assert_eq!(
            lhdcv5BT_encode(
                g.as_ptr(),
                pcm_16b.as_ptr().cast::<c_void>(),
                pcm_16b.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 2);
        assert_eq!(out_bytes, 628);
    }

    // 2. S16 lossless threshold (900_000) vs lossy AIMD below 900_000
    let gs16 = HandleGuard::new();
    let sine16 = sine_stereo(2, 240, 16, 440.0, 880.0, 0.05);
    unsafe {
        assert_eq!(
            lhdcv5BT_init_encoder(
                gs16.as_ptr(),
                LHDC_SR_48000HZ,
                LHDCBT_SMPL_FMT_S16,
                LHDC_QUALITY_LOW,
                1023,
                LHDC_ENC_INTERVAL_20MS,
                1,
            ),
            LHDC_FRET_SUCCESS
        );
        let mut status = 99u32;
        for bps in [600_000u32, 800_000, 896_800] {
            assert_eq!(
                lhdcv5BT_set_bitrate_bps(gs16.as_ptr(), bps),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(
                lhdcv5BT_get_lossless_status(gs16.as_ptr(), &mut status),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(status, 0, "S16 {bps} bps must stay lossy");
        }
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(gs16.as_ptr(), 900_000),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_get_lossless_status(gs16.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 1, "S16 900_000 bps must activate lossless");
        let params16 = StreamParams {
            sr: 48000,
            bps: 16,
            interval: 50,
            raw_mode: false,
            lossless_enable: true,
        };
        let mut got_ll16 = false;
        for f in 0..2 {
            let pcm_s16 = pack_pcm(&sine16[f * 480..(f + 1) * 480], 16);
            assert_eq!(
                lhdcv5BT_encode(
                    gs16.as_ptr(),
                    pcm_s16.as_ptr().cast::<c_void>(),
                    pcm_s16.len() as u32,
                    out.as_mut_ptr(),
                    out.len() as u32,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(out_frames, 1);
            let dec = decode_packet(&out[..out_bytes as usize], 1, &params16).unwrap();
            if dec[0].all_lossless() {
                got_ll16 = true;
            }
        }
        assert!(got_ll16, "expected lossless frame at S16 900_000 bps");
    }

    // 3. S24 48kHz lossless threshold (1_350_000) vs lossy intermediate (900k / 1000k / 1340k)
    let gs24 = HandleGuard::new();
    let sine24 = sine_stereo(2, 240, 24, 500.0, 1200.0, 0.005);
    unsafe {
        assert_eq!(
            lhdcv5BT_init_encoder(
                gs24.as_ptr(),
                LHDC_SR_48000HZ,
                LHDCBT_SMPL_FMT_S24,
                LHDC_QUALITY_LOW,
                1023,
                LHDC_ENC_INTERVAL_20MS,
                1,
            ),
            LHDC_FRET_SUCCESS
        );
        let mut status = 99u32;
        for bps in [600_000u32, 900_000, 1_000_000, 1_340_000] {
            assert_eq!(
                lhdcv5BT_set_bitrate_bps(gs24.as_ptr(), bps),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(
                lhdcv5BT_get_lossless_status(gs24.as_ptr(), &mut status),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(status, 0, "S24 {bps} bps must stay lossy below 1_350_000");
        }
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(gs24.as_ptr(), 1_350_000),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_get_lossless_status(gs24.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 1, "S24 1_350_000 bps must activate lossless");
        let params24 = StreamParams {
            sr: 48000,
            bps: 24,
            interval: 50,
            raw_mode: false,
            lossless_enable: true,
        };
        let mut got_ll24 = false;
        for f in 0..2 {
            let pcm_s24 = pack_pcm(&sine24[f * 480..(f + 1) * 480], 24);
            assert_eq!(
                lhdcv5BT_encode(
                    gs24.as_ptr(),
                    pcm_s24.as_ptr().cast::<c_void>(),
                    pcm_s24.len() as u32,
                    out.as_mut_ptr(),
                    out.len() as u32,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(out_frames, 1);
            let dec = decode_packet(&out[..out_bytes as usize], 1, &params24).unwrap();
            if dec[0].all_lossless() {
                assert_eq!(
                    dec[0].channels[0].pcm.as_deref().unwrap(),
                    frame_ch(&sine24, 240, f, 0).as_slice()
                );
                got_ll24 = true;
            }
        }
        assert!(got_ll24, "expected lossless frame at S24 1_350_000 bps");

        // Drop back below 1_350_000 -> lossless_status returns to 0 and emits lossy frame
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(gs24.as_ptr(), 1_000_000),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_get_lossless_status(gs24.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 0);
        let pcm_s24 = pack_pcm(&sine24[0..480], 24);
        for _ in 0..4 {
            assert_eq!(
                lhdcv5BT_encode(
                    gs24.as_ptr(),
                    pcm_s24.as_ptr().cast::<c_void>(),
                    pcm_s24.len() as u32,
                    out.as_mut_ptr(),
                    out.len() as u32,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_SUCCESS
            );
            if out_frames > 0 {
                assert_eq!(u16::from_le_bytes([out[0], out[1]]) & 0x03ff, 312);
                break;
            }
        }
        assert!(out_frames > 0);
    }

    // 4. 96 kHz S24 threshold (2_700_000) vs 1_000_000
    let gs96 = HandleGuard::new();
    unsafe {
        assert_eq!(
            lhdcv5BT_init_encoder_ex(
                gs96.as_ptr(),
                LHDC_SR_96000HZ,
                LHDCBT_SMPL_FMT_S24,
                LHDC_FRAME_5MS,
                LHDC_QUALITY_LOW,
                2820,
                LHDC_ENC_INTERVAL_20MS,
                1,
            ),
            LHDC_FRET_SUCCESS
        );
        let mut status = 99u32;
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(gs96.as_ptr(), 1_000_000),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_get_lossless_status(gs96.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 0);
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(gs96.as_ptr(), 2_700_000),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_get_lossless_status(gs96.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 1);
    }

    // 5. set_max_bitrate(LOW) clears lossless_status after set_bitrate_bps(1_000_000);
    //    AUTO mode with lossless disabled keeps lossless_status == 0 on set_max_bitrate(HIGH2)
    let gcap = HandleGuard::new();
    unsafe {
        assert_eq!(
            lhdcv5BT_init_encoder(
                gcap.as_ptr(),
                LHDC_SR_48000HZ,
                LHDCBT_SMPL_FMT_S16,
                LHDC_QUALITY_LOW,
                1023,
                LHDC_ENC_INTERVAL_20MS,
                1,
            ),
            LHDC_FRET_SUCCESS
        );
        let mut status = 99u32;
        let mut br = 0u32;
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(gcap.as_ptr(), 1_000_000),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_get_lossless_status(gcap.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 1);
        assert_eq!(
            lhdcv5BT_set_max_bitrate(gcap.as_ptr(), LHDC_QUALITY_LOW),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_get_bitrate(gcap.as_ptr(), &mut br),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(br, 400);
        assert_eq!(
            lhdcv5BT_get_lossless_status(gcap.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 0);

        let gauto = HandleGuard::new();
        assert_eq!(
            lhdcv5BT_init_encoder(
                gauto.as_ptr(),
                LHDC_SR_48000HZ,
                LHDCBT_SMPL_FMT_S16,
                LHDC_QUALITY_AUTO,
                1023,
                LHDC_ENC_INTERVAL_20MS,
                1,
            ),
            LHDC_FRET_SUCCESS
        );
        // Set ABR default to HIGH5 (1400k) and re-select AUTO while lossless remains disabled.
        assert_eq!(
            lhdcv5BT_set_abr_default_bitrate_inx(gauto.as_ptr(), LHDC_QUALITY_HIGH5),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_bitrate(gauto.as_ptr(), LHDC_QUALITY_AUTO),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_get_bitrate(gauto.as_ptr(), &mut br),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(br, 1400);
        assert_eq!(
            lhdcv5BT_get_lossless_status(gauto.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 0);
        // set_max_bitrate(HIGH2=1100k) clamps the target while lossless remains disabled.
        assert_eq!(
            lhdcv5BT_set_max_bitrate(gauto.as_ptr(), LHDC_QUALITY_HIGH2),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_get_bitrate(gauto.as_ptr(), &mut br),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(br, 1100);
        assert_eq!(
            lhdcv5BT_get_lossless_status(gauto.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 0);

        // Same AUTO pre-promotion check for set_min_bitrate clamping up (LOW0 64k -> LOW 400k)
        let gauto_min = HandleGuard::new();
        assert_eq!(
            lhdcv5BT_init_encoder(
                gauto_min.as_ptr(),
                LHDC_SR_48000HZ,
                LHDCBT_SMPL_FMT_S16,
                LHDC_QUALITY_AUTO,
                1023,
                LHDC_ENC_INTERVAL_20MS,
                1,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_abr_default_bitrate_inx(gauto_min.as_ptr(), LHDC_QUALITY_LOW0),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_bitrate(gauto_min.as_ptr(), LHDC_QUALITY_AUTO),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_get_bitrate(gauto_min.as_ptr(), &mut br),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(br, 64);
        assert_eq!(
            lhdcv5BT_set_min_bitrate(gauto_min.as_ptr(), LHDC_QUALITY_LOW),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_get_bitrate(gauto_min.as_ptr(), &mut br),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(br, 400);
        assert_eq!(
            lhdcv5BT_get_lossless_status(gauto_min.as_ptr(), &mut status),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(status, 0);
    }

    // 6. Mid-packet lossless threshold crossing (500k -> 900k and 900k -> 600k with fpp == 2 on interval=10, MTU=2000)
    let gmix = HandleGuard::new();
    // Use 0.01 amplitude so the 96-sample lpc_mode=1 TDAC transition fits inside 900 kbps (281 B/ch).
    let sine_mix = sine_stereo(4, 240, 16, 440.0, 880.0, 0.01);
    let params_ll16 = StreamParams {
        sr: 48000,
        bps: 16,
        interval: 50,
        raw_mode: false,
        lossless_enable: true,
    };
    unsafe {
        assert_eq!(
            lhdcv5BT_init_encoder(
                gmix.as_ptr(),
                LHDC_SR_48000HZ,
                LHDCBT_SMPL_FMT_S16,
                LHDC_QUALITY_LOW,
                2000,
                10,
                1,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(gmix.as_ptr(), 500_000),
            LHDC_FRET_SUCCESS
        );
        let f0 = pack_pcm(&sine_mix[0..480], 16);
        let f1 = pack_pcm(&sine_mix[480..960], 16);
        let f2 = pack_pcm(&sine_mix[960..1440], 16);
        let f3 = pack_pcm(&sine_mix[1440..1920], 16);

        // Queue frame 1 at 500k (lossy, fpp=2)
        assert_eq!(
            lhdcv5BT_encode(
                gmix.as_ptr(),
                f0.as_ptr().cast::<c_void>(),
                f0.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 0);

        // Cross up into lossless mid-packet (500k -> 900k)
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(gmix.as_ptr(), 900_000),
            LHDC_FRET_SUCCESS
        );

        // Frame 2 must flush queued 2-frame packet purely as 500k lossy (156 B/ch * 2)
        assert_eq!(
            lhdcv5BT_encode(
                gmix.as_ptr(),
                f1.as_ptr().cast::<c_void>(),
                f1.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 2);
        assert_eq!(out_bytes, 628);
        let dec_500 = decode_packet(&out[..out_bytes as usize], 2, &params_ll16).unwrap();
        assert!(dec_500.iter().all(|f| f.all_lossy()));

        // Next 2 frames switch atomically to 900k lossless (281 B/ch * 2)
        assert_eq!(
            lhdcv5BT_encode(
                gmix.as_ptr(),
                f2.as_ptr().cast::<c_void>(),
                f2.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 0);
        assert_eq!(
            lhdcv5BT_encode(
                gmix.as_ptr(),
                f3.as_ptr().cast::<c_void>(),
                f3.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 2);
        assert_eq!(out_bytes, 1128);
        let dec_900 = decode_packet(&out[..out_bytes as usize], 2, &params_ll16).unwrap();
        assert!(dec_900.iter().all(|f| f.all_lossless()));
        for ch in 0..2 {
            assert!(matches!(
                dec_900[0].channels[ch].kind,
                ChannelKind::Lossless { lpc_mode: 1, .. }
            ));
            assert!(matches!(
                dec_900[1].channels[ch].kind,
                ChannelKind::Lossless { lpc_mode: 0, .. }
            ));
        }

        // Now queue 1 lossless frame at 900k, then drop mid-packet to 600k lossy
        assert_eq!(
            lhdcv5BT_encode(
                gmix.as_ptr(),
                f2.as_ptr().cast::<c_void>(),
                f2.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 0);
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(gmix.as_ptr(), 600_000),
            LHDC_FRET_SUCCESS
        );

        // Frame completes the queued 900k lossless packet purely lossless (no mixed v1/v2 or lossy/lossless packet)
        assert_eq!(
            lhdcv5BT_encode(
                gmix.as_ptr(),
                f3.as_ptr().cast::<c_void>(),
                f3.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 2);
        assert_eq!(out_bytes, 1128);
        let dec_900_fin = decode_packet(&out[..out_bytes as usize], 2, &params_ll16).unwrap();
        assert!(dec_900_fin.iter().all(|f| f.all_lossless()));

        // Subsequent 2 frames run purely 600k lossy (187 B/ch -> 376*2 = 752)
        assert_eq!(
            lhdcv5BT_encode(
                gmix.as_ptr(),
                f0.as_ptr().cast::<c_void>(),
                f0.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 0);
        assert_eq!(
            lhdcv5BT_encode(
                gmix.as_ptr(),
                f1.as_ptr().cast::<c_void>(),
                f1.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 2);
        assert_eq!(out_bytes, 752);
        let dec_600 = decode_packet(&out[..out_bytes as usize], 2, &params_ll16).unwrap();
        assert!(dec_600.iter().all(|f| f.all_lossy()));
    }

    // 7. LLESS_RAW with MTU=1800 (between 2*877=1754 and 2*962=1924): must clamp fpp=1 so MTU-sized buffer never fails
    let graw = HandleGuard::new();
    let noise16 = white_noise(2, 240, 16, 0xBEEF_1800);
    let mut out_1800 = [0u8; 1800];
    let params_raw16 = StreamParams {
        sr: 48000,
        bps: 16,
        interval: 50,
        raw_mode: true,
        lossless_enable: true,
    };
    unsafe {
        assert_eq!(
            lhdcv5BT_init_encoder(
                graw.as_ptr(),
                LHDC_SR_48000HZ,
                LHDCBT_SMPL_FMT_S16,
                LHDC_QUALITY_HIGH5,
                1800,
                LHDC_ENC_INTERVAL_20MS,
                1,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_lossless_raw_enable(graw.as_ptr(), 1),
            LHDC_FRET_SUCCESS
        );
        for f in 0..2 {
            let pcm = pack_pcm(&noise16[f * 480..(f + 1) * 480], 16);
            assert_eq!(
                lhdcv5BT_encode(
                    graw.as_ptr(),
                    pcm.as_ptr().cast::<c_void>(),
                    pcm.len() as u32,
                    out_1800.as_mut_ptr(),
                    out_1800.len() as u32,
                    &mut out_bytes,
                    &mut out_frames,
                ),
                LHDC_FRET_SUCCESS
            );
            assert_eq!(out_frames, 1);
            assert_eq!(out_bytes, 962);
            let dec = decode_packet(&out_1800[..out_bytes as usize], 1, &params_raw16).unwrap();
            assert!(dec[0].all_raw());
        }
    }

    // 8. Mid-packet (!input_cbuf.is_empty()) lhdcv5BT_set_bitrate_bps -> lhdcv5BT_set_lossless_raw_enable toggle (both 0->1 and 1->0)
    let gpraw = HandleGuard::new();
    let wn6 = white_noise(6, 240, 16, 0xCAFE_BEEF);
    let params_v1 = StreamParams {
        sr: 48000,
        bps: 16,
        interval: 50,
        raw_mode: false,
        lossless_enable: true,
    };
    let params_v2_raw = StreamParams {
        sr: 48000,
        bps: 16,
        interval: 50,
        raw_mode: true,
        lossless_enable: true,
    };
    unsafe {
        assert_eq!(
            lhdcv5BT_init_encoder(
                gpraw.as_ptr(),
                LHDC_SR_48000HZ,
                LHDCBT_SMPL_FMT_S16,
                LHDC_QUALITY_LOW,
                2000,
                10,
                1,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(gpraw.as_ptr(), 900_000),
            LHDC_FRET_SUCCESS
        );

        let f0 = pack_pcm(&wn6[0..480], 16);
        let f1 = pack_pcm(&wn6[480..960], 16);
        let f2 = pack_pcm(&wn6[960..1440], 16);
        let f3 = pack_pcm(&wn6[1440..1920], 16);
        let f4 = pack_pcm(&wn6[1920..2400], 16);
        let f5 = pack_pcm(&wn6[2400..2880], 16);

        // Frame 0 queues in cbuf at 900k lossy (281 B/ch, raw=0)
        assert_eq!(
            lhdcv5BT_encode(
                gpraw.as_ptr(),
                f0.as_ptr().cast::<c_void>(),
                f0.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 0);

        // Mid-packet step up to 1400k + enable lossless_raw -> must defer until packet flushes
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(gpraw.as_ptr(), 1_400_000),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_lossless_raw_enable(gpraw.as_ptr(), 1),
            LHDC_FRET_SUCCESS
        );

        // Frame 1 finishes the queued 900k v1 lossy packet (2 * 564 = 1128 B, no raw mixed in)
        assert_eq!(
            lhdcv5BT_encode(
                gpraw.as_ptr(),
                f1.as_ptr().cast::<c_void>(),
                f1.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 2);
        assert_eq!(out_bytes, 1128);
        let dec0 = decode_packet(&out[..out_bytes as usize], 2, &params_v1).unwrap();
        assert!(dec0.iter().all(|f| f.all_lossy()));

        // Next packet activates 1400k + raw=1 atomically: Frame 2 emits 962 B raw and queues in cbuf
        assert_eq!(
            lhdcv5BT_encode(
                gpraw.as_ptr(),
                f2.as_ptr().cast::<c_void>(),
                f2.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 0);

        // Mid-packet disable lossless_raw + step down to 1000k -> must defer across open 2-frame raw packet
        assert_eq!(
            lhdcv5BT_set_lossless_raw_enable(gpraw.as_ptr(), 0),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(
            lhdcv5BT_set_bitrate_bps(gpraw.as_ptr(), 1_000_000),
            LHDC_FRET_SUCCESS
        );

        // Frame 3 finishes the open 2-frame raw packet (2 * 962 = 1924 <= 2000)
        assert_eq!(
            lhdcv5BT_encode(
                gpraw.as_ptr(),
                f3.as_ptr().cast::<c_void>(),
                f3.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 2);
        assert_eq!(out_bytes, 1924);
        let dec1 = decode_packet(&out[..out_bytes as usize], 2, &params_v2_raw).unwrap();
        assert!(dec1.iter().all(|f| f.all_raw()));

        // Frames 4 & 5 switch cleanly to 1000k raw=0 lossy (2 * 626 = 1252)
        assert_eq!(
            lhdcv5BT_encode(
                gpraw.as_ptr(),
                f4.as_ptr().cast::<c_void>(),
                f4.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 0);
        assert_eq!(
            lhdcv5BT_encode(
                gpraw.as_ptr(),
                f5.as_ptr().cast::<c_void>(),
                f5.len() as u32,
                out.as_mut_ptr(),
                out.len() as u32,
                &mut out_bytes,
                &mut out_frames,
            ),
            LHDC_FRET_SUCCESS
        );
        assert_eq!(out_frames, 2);
        assert_eq!(out_bytes, 1252);
        let dec2 = decode_packet(&out[..out_bytes as usize], 2, &params_v1).unwrap();
        assert!(dec2.iter().all(|f| f.all_lossy()));
    }
}
