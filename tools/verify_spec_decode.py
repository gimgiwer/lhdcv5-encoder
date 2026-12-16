#!/usr/bin/env python3
"""Pure bit-level LHDC v5 lossless decoder built directly from docs/LOSSLESS_SPEC.md.

Verifies compressed lossless and LLESS_RAW samples against the input PCM.
A hybrid frame can have one lossless channel and one lossy channel.
"""

from __future__ import annotations

import argparse
import json
import pathlib
import struct
import sys
from collections.abc import Sequence

XOR_MASK = (0xFF, 0xE7, 0x7A, 0xB3, 0xDA, 0xE5, 0xCD, 0x73)
PERM = (
    (4, 0, 1, 5, 7, 3, 2, 6),
    (6, 3, 7, 0, 2, 1, 4, 5),
)

INIT_FREQS_PART1 = (11, 9, 5, 2, 1)
INIT_FREQS_PART2 = (40, 12, 4, 1)

WARMUP_WIDTHS_16B = (3, 6, 7, 8, 9, 10, 10, 10)
WARMUP_WIDTHS_24B = (11, 14, 15, 16, 17, 18, 18, 18)


def nominal_rate(sr: int) -> int:
    return 48000 if sr == 44100 else sr


def overlap_samples(sr: int, interval: int) -> int:
    if interval == 25:
        ov_01ms = 10
    elif interval == 50:
        ov_01ms = 20
    elif interval in (75, 100):
        ov_01ms = 25
    else:
        ov_01ms = 0
    return (nominal_rate(sr) * ov_01ms) // 10000


def parse_outer_header(frame: bytes, raw_mode: bool, lossless_enable: bool, sr: int) -> tuple[int, int, int]:
    """Parse 2-byte LE header (v1 or v2) returning (hdr_len, ch_len, version)."""
    u16 = struct.unpack_from("<H", frame, 0)[0]
    version = (u16 >> 10) & 0x3
    use_v2 = raw_mode or (lossless_enable and sr == 96000)
    if use_v2:
        ch_len = (u16 & 0x3FF) | (((u16 >> 12) & 0x7) << 10)
        ext_len = 0
    else:
        ch_len = u16 & 0x3FF
        larc = (u16 >> 14) & 0x1
        meta = (u16 >> 15) & 0x1
        ext_len = (2 if larc else 0) + (8 if meta else 0)
    return 2 + ext_len, ch_len, version


def unscramble_channel(buf: bytes) -> bytes:
    """Invert encoded_data_encrypt on buf[0..8] using buf[8] & 1."""
    if len(buf) < 9:
        return buf
    out = bytearray(buf)
    perm = PERM[out[8] & 1]
    tmp = [0] * 8
    for j in range(8):
        tmp[perm[j]] = out[j]
    for i in range(8):
        out[i] = tmp[i] ^ XOR_MASK[i]
    return bytes(out)


class BitReader:
    """MSB-first unaligned bit reader over a channel byte slice."""

    def __init__(self, data: bytes) -> None:
        self.data = data
        self.bitpos = 0
        self.total_bits = len(data) * 8

    def read_bits(self, n: int) -> int:
        if n == 0:
            return 0
        if self.bitpos + n > self.total_bits:
            raise ValueError(f"bitstream underrun at bit {self.bitpos} (+{n} > {self.total_bits})")
        val = 0
        for _ in range(n):
            byte = self.data[self.bitpos >> 3]
            bit = (byte >> (7 - (self.bitpos & 7))) & 1
            val = (val << 1) | bit
            self.bitpos += 1
        return val

    def read_sbits(self, n: int) -> int:
        v = self.read_bits(n)
        sign_bit = 1 << (n - 1)
        if v & sign_bit:
            v -= 1 << n
        return v

    def remaining_bits(self) -> int:
        return self.total_bits - self.bitpos


class RangeDecoder:
    """32-bit unsigned range decoder matching lhdc_enc_arith_*."""

    def __init__(self, br: BitReader) -> None:
        self.br = br
        self.low = 0
        self.range = 0xFFFFFFFF
        self.code = br.read_bits(32)
        self.freq: list[int] = []
        self.max_freq: list[int] = []
        self.cdf: list[int] = []

    def set_model(self, init_freqs: Sequence[int]) -> None:
        self.freq = list(init_freqs)
        self.max_freq = [f + (f >> 5) for f in self.freq]
        self._recompute_cdf()

    def _recompute_cdf(self) -> None:
        total = sum(self.freq)
        inv = 0x80000000 // total
        cdf = [0]
        acc = 0
        for f in self.freq:
            acc += f
            cdf.append(((inv * acc) & 0xFFFFFFFF) >> 16)
        self.cdf = cdf

    def decode_symbol(self) -> int:
        r_hi = self.range >> 15
        rel = (self.code - self.low) & 0xFFFFFFFF
        sym = len(self.freq) - 1
        for i in range(len(self.freq)):
            hi = (r_hi * self.cdf[i + 1]) & 0xFFFFFFFF
            if rel < hi:
                sym = i
                break

        off = (r_hi * self.cdf[sym]) & 0xFFFFFFFF
        new_range = ((r_hi * self.cdf[sym + 1]) - off) & 0xFFFFFFFF
        self.low = (self.low + off) & 0xFFFFFFFF
        self.range = new_range

        while (self.range >> 24) == 0:
            next_b = self.br.read_bits(8)
            self.code = ((self.code << 8) | next_b) & 0xFFFFFFFF
            self.low = (self.low << 8) & 0xFFFFFFFF
            self.range = (self.range << 8) & 0xFFFFFFFF

        self.freq[sym] += 1
        if self.freq[sym] >= self.max_freq[sym]:
            self.max_freq = [f + (f >> 5) for f in self.freq]
            self._recompute_cdf()
        return sym

    def finish(self) -> None:
        flush_bytes = 2 if self.range < 0x02000000 else 1
        rewind_bytes = 4 - flush_bytes
        self.br.bitpos -= rewind_bytes * 8


def signed_i32(value: int) -> int:
    return ((value + 0x8000_0000) & 0xFFFF_FFFF) - 0x8000_0000


def decode_compressed_lossless_channel(
    ch_bytes: bytes, n_samples: int, overlap_len: int, bps: int
) -> list[int] | None:
    """Decode one compressed lossless channel, or return None if lossy (bit 0 == 0)."""
    br = BitReader(ch_bytes)
    if br.read_bits(1) == 0:
        return None

    lpc_mode = br.read_bits(1)
    order = br.read_bits(2) + 5
    block_len = n_samples + (overlap_len if lpc_mode == 1 else 0)
    num_res = block_len - order

    rd = RangeDecoder(br)
    rd.set_model(INIT_FREQS_PART1)

    q_vals = [0] * num_res
    rem_digits = [0] * num_res
    for j in range(num_res):
        esc = 0
        while True:
            sym = rd.decode_symbol()
            if sym == 4:
                esc += 1
            else:
                q_vals[j] = sym
                rem_digits[j] = esc
                break

    rd.set_model(INIT_FREQS_PART2)
    while any(r > 0 for r in rem_digits):
        for j in range(num_res):
            if rem_digits[j] > 0:
                sym = rd.decode_symbol()
                q_vals[j] = (q_vals[j] << 2) | sym
                rem_digits[j] -= 1

    rd.finish()

    lpc_shift = br.read_bits(8)
    q_lpc = [br.read_sbits(9) for _ in range(order)]
    k_bits = 5 if bps == 24 else 4
    k_rice = br.read_bits(k_bits)
    lsbs = [br.read_bits(k_rice) if k_rice > 0 else 0 for _ in range(num_res)]

    if lpc_mode == 0:
        warmup = [br.read_sbits(bps) for _ in range(order)]
    else:
        widths = WARMUP_WIDTHS_24B if bps == 24 else WARMUP_WIDTHS_16B
        warmup = [br.read_sbits(widths[i]) for i in range(order)]

    # Verify trailing padding bits inside channel buffer are strictly zero.
    rem = br.remaining_bits()
    if rem > 0:
        tail = br.read_bits(rem)
        if tail != 0:
            raise ValueError(f"non-zero trailing padding bits ({rem} bits): 0x{tail:x}")

    x = list(warmup) + [0] * num_res
    for j in range(num_res):
        zz = (q_vals[j] << k_rice) | lsbs[j]
        if zz > 0xFFFF_FFFF:
            raise ValueError(f"residual {j}: zigzag value exceeds u32")
        res = (zz >> 1) ^ -(zz & 1)
        acc = sum(q_lpc[i] * x[j + i] for i in range(order))
        # Wrap before the arithmetic shift and again when adding the residual.
        pred = signed_i32(acc) >> lpc_shift
        x[order + j] = signed_i32(pred + res)

    return x[overlap_len:] if lpc_mode == 1 else x


def decode_raw_channel(ch_bytes: bytes, n_samples: int, bps: int) -> list[int]:
    """Decode one LLESS_RAW channel."""
    sample_bytes = (bps + 7) >> 3
    expected_len = n_samples * sample_bytes
    if len(ch_bytes) != expected_len:
        raise ValueError(f"raw length mismatch: got {len(ch_bytes)}, expected {expected_len}")
    return [
        int.from_bytes(ch_bytes[i * sample_bytes : (i + 1) * sample_bytes], "little", signed=True)
        for i in range(n_samples)
    ]


def read_pcm_frame(pcm_bytes: bytes, frame_idx: int, n_samples: int, bps: int) -> tuple[list[int], list[int]]:
    if bps == 16:
        samples = struct.unpack_from(f"<{n_samples * 2}h", pcm_bytes, frame_idx * n_samples * 4)
        return list(samples[0::2]), list(samples[1::2])
    base = frame_idx * n_samples * 6
    left: list[int] = []
    right: list[int] = []
    for i in range(n_samples):
        off = base + i * 6
        left.append(int.from_bytes(pcm_bytes[off : off + 3], "little", signed=True))
        right.append(int.from_bytes(pcm_bytes[off + 3 : off + 6], "little", signed=True))
    return left, right


def verify_manifest(vectors_dir: pathlib.Path) -> int:
    manifest = json.loads((vectors_dir / "manifest.json").read_text())
    n_samples = int(manifest["samples_per_frame_per_ch"])
    interval = int(manifest["frame_duration_0p1ms"])

    total_frames = 0
    lossless_frames = 0
    raw_frames = 0
    lossy_frames = 0
    mixed_frames = 0
    failures: list[str] = []

    for entry in manifest["vectors"]:
        mode = entry["mode"]
        sig = entry["signal"]
        sr = int(entry["sr"])
        expected_samples = nominal_rate(sr) * interval // 10000
        if n_samples != expected_samples:
            failures.append(
                f"{mode}/{sig}: {sr} Hz at interval {interval} needs {expected_samples} "
                f"samples per frame per channel, manifest declares {n_samples}"
            )
            continue
        bps = int(entry["bits"])
        ll_status = bool(entry["lossless_status"])
        raw_mode = bool(entry["lossless_raw"])
        raw_ch_bytes = n_samples * ((bps + 7) >> 3)
        ov_len = overlap_samples(sr, interval)

        enc_bytes = (vectors_dir / entry["encoded_file"]).read_bytes()
        pcm_bytes = (vectors_dir / entry["pcm_file"]).read_bytes()
        expected_bytes = len(entry["frame_sizes"]) * 2 * raw_ch_bytes
        if len(pcm_bytes) < expected_bytes:
            failures.append(
                f"{mode}/{sig}: reference PCM has {len(pcm_bytes)} bytes, needs {expected_bytes}"
            )
            continue

        off = 0
        frame_kinds: list[str] = []
        vec_max_err = 0

        for fidx, fsz in enumerate(entry["frame_sizes"]):
            total_frames += 1
            frame = enc_bytes[off : off + fsz]
            off += fsz

            hdr_len, ch_len, _ver = parse_outer_header(frame, raw_mode, ll_status, sr)
            if hdr_len + 2 * ch_len != fsz:
                failures.append(f"{mode}/{sig} f{fidx}: hdr_len={hdr_len}+2*{ch_len} != {fsz}")
                continue

            ch0 = unscramble_channel(frame[hdr_len : hdr_len + ch_len])
            ch1 = unscramble_channel(frame[hdr_len + ch_len : hdr_len + 2 * ch_len])

            if raw_mode and ch_len == raw_ch_bytes:
                dec0 = decode_raw_channel(ch0, n_samples, bps)
                dec1 = decode_raw_channel(ch1, n_samples, bps)
                ref0, ref1 = read_pcm_frame(pcm_bytes, fidx, n_samples, bps)
                err0 = max(abs(a - b) for a, b in zip(dec0, ref0))
                err1 = max(abs(a - b) for a, b in zip(dec1, ref1))
                vec_max_err = max(vec_max_err, err0, err1)
                raw_frames += 1
                frame_kinds.append("RAW")
            else:
                flags = (ch0[0] >> 7, ch1[0] >> 7)
                n_lossless = sum(flags)
                if not ll_status or n_lossless == 0:
                    if n_lossless:
                        failures.append(f"{mode}/{sig} f{fidx}: lossy vector has lossless flag b={flags}")
                    lossy_frames += 1
                    frame_kinds.append("LOSSY")
                else:
                    reference = read_pcm_frame(pcm_bytes, fidx, n_samples, bps)
                    for payload, is_lossless, expected in zip((ch0, ch1), flags, reference):
                        if is_lossless:
                            decoded = decode_compressed_lossless_channel(payload, n_samples, ov_len, bps)
                            assert decoded is not None
                            err = max(abs(a - b) for a, b in zip(decoded, expected))
                            vec_max_err = max(vec_max_err, err)
                    if n_lossless == 2:
                        lossless_frames += 1
                        frame_kinds.append("LL")
                    else:
                        mixed_frames += 1
                        frame_kinds.append("MIXED")

        if off != len(enc_bytes):
            failures.append(f"{mode}/{sig}: trailing bytes {len(enc_bytes) - off}")

        if vec_max_err != 0:
            failures.append(f"{mode}/{sig}: non-zero max_abs_err={vec_max_err}")

        # Verify expected mode semantics across known test classes.
        if mode.startswith("lossy_") and set(frame_kinds) != {"LOSSY"}:
            failures.append(f"{mode}/{sig}: expected LOSSY, got {set(frame_kinds)}")
        elif mode == "lless_48k_16b" or mode == "lless_48k_24b":
            expected = {"LOSSY"} if sig == "white_noise" else {"LL"}
            if set(frame_kinds) != expected:
                failures.append(f"{mode}/{sig}: expected {expected}, got {set(frame_kinds)}")
        elif mode in ("lless_raw_48k_16b", "lless_raw_48k_24b"):
            expected = {"RAW"} if sig == "white_noise" else {"LL"}
            if set(frame_kinds) != expected:
                failures.append(f"{mode}/{sig}: expected {expected}, got {set(frame_kinds)}")

        print(
            f"{mode:18s} {sig:20s} sr={sr} bps={bps} "
            f"kinds={sorted(set(frame_kinds))} max_abs_err={vec_max_err}"
        )

    mixed_summary = f" mixed={mixed_frames}" if mixed_frames else ""
    print(
        f"\nSUMMARY: vectors={len(manifest['vectors'])} total_frames={total_frames} "
        f"lossless={lossless_frames} raw={raw_frames} lossy={lossy_frames}{mixed_summary} failures={len(failures)}"
    )
    if failures:
        for msg in failures:
            print(f"FAIL: {msg}", file=sys.stderr)
        return 1
    return 0


def main() -> int:
    default_dir = pathlib.Path(__file__).resolve().parent / "vectors"
    ap = argparse.ArgumentParser(description="Verify LHDC v5 lossless spec against oracle vectors.")
    ap.add_argument("--vectors", type=pathlib.Path, default=default_dir, help="Path to tools/vectors directory")
    args = ap.parse_args()
    return verify_manifest(args.vectors)


if __name__ == "__main__":
    raise SystemExit(main())
