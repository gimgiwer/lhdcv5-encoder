mod common;

use common::ref_decoder::{decode_packet, StreamParams};
use common::signals::{sine_stereo, white_noise};
use common::vectors::pack_pcm;
use lhdcv5::lhdc_api::{LHDC_QUALITY_AUTO, LHDC_QUALITY_HIGH5, LHDC_QUALITY_LOW, LHDC_VERSION_1};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::ffi::c_void;
use std::hint::black_box;
use std::ptr;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Counts {
    alloc: usize,
    zeroed: usize,
    realloc: usize,
    dealloc: usize,
}

enum Operation {
    Alloc,
    Zeroed,
    Realloc,
    Dealloc,
}

thread_local! {
    static COUNTING: Cell<Option<Counts>> = const { Cell::new(None) };
}

fn record(op: Operation) {
    // No heap work or panics in allocator hooks, including during TLS teardown.
    let _ = COUNTING.try_with(|cell| {
        if let Some(mut counts) = cell.get() {
            let count = match op {
                Operation::Alloc => &mut counts.alloc,
                Operation::Zeroed => &mut counts.zeroed,
                Operation::Realloc => &mut counts.realloc,
                Operation::Dealloc => &mut counts.dealloc,
            };
            *count = count.saturating_add(1);
            cell.set(Some(counts));
        }
    });
}

struct CountedSystem;

// SAFETY: Each method forwards the caller's exact pointer and layout (and new
// size for realloc) to System, without changing its ownership or semantics.
unsafe impl GlobalAlloc for CountedSystem {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        record(Operation::Alloc);
        unsafe { System.alloc(layout) }
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        record(Operation::Zeroed);
        unsafe { System.alloc_zeroed(layout) }
    }

    unsafe fn realloc(&self, p: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        record(Operation::Realloc);
        unsafe { System.realloc(p, layout, size) }
    }

    unsafe fn dealloc(&self, p: *mut u8, layout: Layout) {
        record(Operation::Dealloc);
        unsafe { System.dealloc(p, layout) }
    }
}

#[global_allocator]
static ALLOCATOR: CountedSystem = CountedSystem;

struct CountingGuard;

impl Drop for CountingGuard {
    fn drop(&mut self) {
        let _ = COUNTING.try_with(|cell| cell.set(None));
    }
}

fn count_calls<T>(call: impl FnOnce() -> T) -> (T, Counts) {
    COUNTING.with(|cell| {
        assert!(cell.get().is_none());
        cell.set(Some(Counts::default()));
    });
    let _guard = CountingGuard;
    let result = call();
    (result, COUNTING.with(Cell::take).unwrap())
}

fn check_counter() {
    let (_, empty) = count_calls(|| ());
    assert_eq!(empty, Counts::default());

    let small = Layout::from_size_align(32, 8).unwrap();
    let large = Layout::from_size_align(64, 8).unwrap();
    // SAFETY: both allocations are nonempty; we check each returned pointer,
    // pass the original layout to realloc, and deallocate with the live layouts.
    let (observed, counts) = count_calls(|| unsafe {
        let p = black_box(std::alloc::alloc(small));
        let z = black_box(std::alloc::alloc_zeroed(small));
        if p.is_null() || z.is_null() {
            std::alloc::handle_alloc_error(small);
        }
        p.write_volatile(0xa6);
        let p = black_box(std::alloc::realloc(p, small, large.size()));
        if p.is_null() {
            std::alloc::handle_alloc_error(large);
        }
        let observed = (p.read_volatile(), z.read_volatile());
        std::alloc::dealloc(p, large);
        std::alloc::dealloc(z, small);
        observed
    });
    assert_eq!(observed, (0xa6, 0));
    assert_eq!(
        counts,
        Counts {
            alloc: 1,
            zeroed: 1,
            realloc: 1,
            dealloc: 2,
        }
    );
}

type Handle = *mut c_void;
const N: usize = 240;
const CANARY: u8 = 0xa7;
const GUARD: usize = 8;
const FORMATS: [(u32, u32); 4] = [(44_100, 16), (44_100, 24), (48_000, 16), (48_000, 24)];

extern "C" {
    fn lhdcv5BT_get_handle(version: u32, handle: *mut Handle) -> i32;
    fn lhdcv5BT_free_handle(handle: Handle) -> i32;
    fn lhdcv5BT_init_encoder(
        handle: Handle,
        rate: u32,
        bits: u32,
        quality: u32,
        mtu: u32,
        interval: u32,
        lossless: u32,
    ) -> i32;
    fn lhdcv5BT_set_bitrate_bps(handle: Handle, bitrate: u32) -> i32;
    fn lhdcv5BT_adjust_bitrate_with_capacity(handle: Handle, queue: u32, capacity: u32) -> i32;
    fn lhdcv5BT_set_lossless_raw_enable(handle: Handle, enabled: u32) -> i32;
    fn lhdcv5BT_encode(
        handle: Handle,
        pcm: *const c_void,
        pcm_bytes: u32,
        out: *mut u8,
        capacity: u32,
        bytes: *mut u32,
        frames: *mut u32,
    ) -> i32;
}

#[derive(Clone, Copy)]
enum Expected {
    Short,
    Buffered,
    Packet(usize, usize), // per-channel width, frame count
}

struct Encoder {
    handle: Handle,
    rate: u32,
    bits: u32,
}

impl Encoder {
    fn new((rate, bits): (u32, u32), quality: u32, mtu: u32, interval: u32, ll: bool) -> Self {
        let mut handle = ptr::null_mut();
        // SAFETY: The handle output is writable and lives through the call.
        assert_eq!(
            unsafe { lhdcv5BT_get_handle(LHDC_VERSION_1, &mut handle) },
            0
        );
        let enc = Self { handle, rate, bits };
        // SAFETY: The encoder exclusively owns the live handle.
        assert_eq!(
            unsafe { lhdcv5BT_init_encoder(handle, rate, bits, quality, mtu, interval, ll.into()) },
            0,
        );
        enc
    }

    fn set_width87(&mut self) {
        // The bps setter specifies payload bits, without the 2-byte frame header.
        assert_eq!(
            unsafe { lhdcv5BT_set_bitrate_bps(self.handle, 87 * self.rate / 15) },
            0,
        );
    }

    fn capacity(&mut self, width: u32) {
        // Link capacity includes the v1 header, unlike the bps setter.
        assert_eq!(
            unsafe {
                lhdcv5BT_adjust_bitrate_with_capacity(self.handle, 0, (width + 1) * self.rate / 15)
            },
            0,
        );
    }

    fn use_raw(&mut self) {
        assert_eq!(
            unsafe { lhdcv5BT_set_lossless_raw_enable(self.handle, 1) },
            0
        );
    }

    fn encode(&mut self, pcm: &[u8], capacity: usize, expected: Expected, phase: &str) -> Vec<u8> {
        assert_eq!(pcm.len(), 2 * N * (self.bits as usize / 8));
        let mut out = [CANARY; 2090 + 2 * GUARD];
        let out_ptr = out[GUARD..GUARD + capacity].as_mut_ptr();
        let (mut bytes, mut frames) = (u32::MAX, u32::MAX);
        // SAFETY: Live exclusive handle, complete PCM frame, a separate
        // writable output range and two distinct writable counters.
        let (status, counts) = count_calls(|| unsafe {
            lhdcv5BT_encode(
                self.handle,
                pcm.as_ptr().cast(),
                pcm.len() as u32,
                out_ptr,
                capacity as u32,
                &mut bytes,
                &mut frames,
            )
        });
        let (rate, bits) = (self.rate, self.bits);
        assert_eq!(counts, Counts::default(), "{phase} at {rate} Hz / S{bits}");
        let geometry = match expected {
            Expected::Short => (-11, 0, 0),
            Expected::Buffered => (0, 0, 0),
            Expected::Packet(w, n) => (0, ((2 + 2 * w) * n) as u32, n as u32),
        };
        assert_eq!(
            (status, bytes, frames),
            geometry,
            "{phase} at {rate} Hz / S{bits}"
        );
        let end = GUARD + bytes as usize;
        assert!(out[..GUARD].iter().chain(&out[end..]).all(|&b| b == CANARY));
        out[GUARD..end].to_vec()
    }

    fn check_lossy(&self, packet: &[u8], width: usize, frames: usize) {
        let params = StreamParams {
            lossless_enable: false,
            ..StreamParams::new(self.rate, self.bits, false)
        };
        for frame in decode_packet(packet, frames, &params).unwrap() {
            assert_eq!((frame.version, frame.ch_len), (1, width));
            assert!(frame.all_lossy());
        }
    }

    fn check_exact(&self, packet: &[u8], pcm: &[i32], width: usize, raw: bool) {
        let params = StreamParams::new(self.rate, self.bits, raw);
        let decoded = decode_packet(packet, 1, &params).unwrap();
        let frame = &decoded[0];
        assert_eq!((frame.version, frame.ch_len), (1, width));
        assert!(if raw {
            frame.all_raw()
        } else {
            frame.all_lossless()
        });
        for (i, ch) in frame.channels.iter().enumerate() {
            assert!(ch
                .pcm
                .as_deref()
                .unwrap()
                .iter()
                .eq(pcm.iter().skip(i).step_by(2)));
        }
    }
}

impl Drop for Encoder {
    fn drop(&mut self) {
        // SAFETY: This encoder exclusively owns the handle and frees it once.
        let status = unsafe { lhdcv5BT_free_handle(self.handle) };
        debug_assert_eq!(status, 0);
    }
}

fn release_pcm(rate: u32, bits: u32) -> [Vec<u8>; 7] {
    use std::f64::consts::TAU;

    // Same deterministic release and position as cancelled_capacity_probe_preserves_masking.
    std::array::from_fn(|frame| {
        let samples: Vec<_> = (0..N)
            .flat_map(|i| {
                let j = frame * N + i;
                let t = j as f64 / f64::from(rate);
                let tone = |hz: f64, phase: f64| (TAU * hz * t + phase).sin();
                let release = if j < 864 { 1.0 } else { 0.045 };
                let value = 0.11 * tone(231.0, 0.18)
                    + release * (0.37 * tone(4651.0, 0.37) + 0.25 * tone(8479.0, 1.03));
                let full = f64::from((1 << (bits - 1)) - 1);
                [(value * full).round() as i32; 2]
            })
            .collect();
        pack_pcm(&samples, bits)
    })
}

fn check_geometry([control, cancelled, admitted, retry]: &mut [Encoder; 4]) {
    use Expected::{Buffered, Packet, Short};

    let pcm = release_pcm(control.rate, control.bits);
    for (i, frame) in pcm[..4].iter().enumerate() {
        let expected = if i % 2 == 0 { Buffered } else { Packet(74, 2) };
        let packet = control.encode(frame, 300, expected, "initial W74");
        for peer in [&mut *cancelled, &mut *admitted, &mut *retry] {
            assert_eq!(
                peer.encode(frame, 300, expected, "initial W74 peer"),
                packet
            );
        }
        if i % 2 == 1 {
            control.check_lossy(&packet, 74, 2);
        }
    }

    for peer in [&mut *control, &mut *cancelled, &mut *admitted, &mut *retry] {
        for _ in 0..101 {
            peer.capacity(75);
        }
    }

    retry.encode(&pcm[4], 151, Short, "W75 short before retry");
    let packet = retry.encode(&pcm[4], 300, Packet(75, 1), "admit W75 on retry");
    retry.check_lossy(&packet, 75, 1);
    assert_eq!(
        admitted.encode(&pcm[4], 300, Packet(75, 1), "admit W75"),
        packet
    );
    for peer in [&mut *retry, &mut *admitted] {
        peer.capacity(74);
        peer.encode(&pcm[5], 300, Buffered, "return to W74, first frame");
    }
    let packet = retry.encode(&pcm[6], 300, Packet(74, 2), "return to W74, flush");
    retry.check_lossy(&packet, 74, 2);
    assert_eq!(
        admitted.encode(&pcm[6], 300, Packet(74, 2), "return to W74, control"),
        packet
    );

    cancelled.encode(&pcm[4], 151, Short, "W75 short before cancellation");
    for peer in [&mut *cancelled, &mut *control] {
        peer.capacity(74);
        peer.encode(&pcm[4], 300, Buffered, "cancel W75, first W74 frame");
    }
    let packet = cancelled.encode(&pcm[5], 300, Packet(74, 2), "cancel W75, flush W74");
    cancelled.check_lossy(&packet, 74, 2);
    assert_eq!(
        control.encode(&pcm[5], 300, Packet(74, 2), "cancel W75, control"),
        packet
    );
}

#[test]
fn initialized_encoder_does_not_use_the_rust_allocator_during_encode() {
    use Expected::{Buffered, Packet};

    let mut fixed = FORMATS.map(|format| {
        let mut enc = Encoder::new(format, LHDC_QUALITY_LOW, 352, 10, false);
        enc.set_width87();
        enc
    });
    let mut auto = FORMATS.map(|format| {
        std::array::from_fn(|_| {
            let mut enc = Encoder::new(format, LHDC_QUALITY_AUTO, 300, 10, false);
            enc.capacity(74);
            enc
        })
    });
    let mut lossless =
        [(16, 1000, 437, 480), (24, 2089, 656, 720)].map(|(bits, mtu, width, raw_width)| {
            (
                Encoder::new((48_000, bits), LHDC_QUALITY_HIGH5, mtu, 20, true),
                mtu,
                width,
                raw_width,
            )
        });

    // Handle setup can install the process-wide logger. This test owns its
    // executable, and we count core calls only with logging disabled.
    log::set_max_level(log::LevelFilter::Off);
    assert_eq!(log::max_level(), log::LevelFilter::Off);
    check_counter();

    for enc in &mut fixed {
        let pcm = sine_stereo(6, N, enc.bits, 1000.0, 2300.0, 0.5);
        for (i, frame) in pcm.chunks_exact(2 * N).enumerate() {
            let expected = if i % 2 == 0 { Buffered } else { Packet(87, 2) };
            let packet = enc.encode(&pack_pcm(frame, enc.bits), 352, expected, "fixed W87");
            if i % 2 == 1 {
                enc.check_lossy(&packet, 87, 2);
            }
        }
    }
    for row in &mut auto {
        check_geometry(row);
    }
    for (enc, mtu, width, raw_width) in &mut lossless {
        let sine = sine_stereo(4, N, enc.bits, 1000.0, 2300.0, 0.5);
        for frame in sine.chunks_exact(2 * N) {
            let packet = enc.encode(
                &pack_pcm(frame, enc.bits),
                *mtu as usize,
                Packet(*width, 1),
                "compressed",
            );
            enc.check_exact(&packet, frame, *width, false);
        }
        enc.use_raw();
        let noise = white_noise(2, N, enc.bits, 0xA11C_E001);
        for frame in noise.chunks_exact(2 * N) {
            let packet = enc.encode(
                &pack_pcm(frame, enc.bits),
                *mtu as usize,
                Packet(*raw_width, 1),
                "RAW",
            );
            enc.check_exact(&packet, frame, *raw_width, true);
        }
    }
}
