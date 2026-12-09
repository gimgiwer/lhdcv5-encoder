#!/usr/bin/env python3
"""Offline ARM64 LHDC v5.2.5 oracle runner and golden vector generator."""

import argparse
import hashlib
import json
import math
import os
import random
import shutil
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TOOLS_DIR = ROOT / "tools"
DRIVER_SRC = TOOLS_DIR / "oracle_driver.c"
DRIVER_BIN = TOOLS_DIR / "oracle_driver"
DEFAULT_LIB = ROOT / "vendor_ref" / "aosp-lhdc-v525" / "libs" / "arm64-v8a" / "liblhdcv5.so"
VECTORS_DIR = TOOLS_DIR / "vectors"

FRAMES_PER_SIGNAL = 8
SAMPLES_PER_FRAME_5MS_48K = 240  # 5ms @ 48 kHz


def ensure_driver() -> Path:
    if (
        not DRIVER_BIN.exists()
        or DRIVER_SRC.stat().st_mtime > DRIVER_BIN.stat().st_mtime
    ):
        cc = shutil.which("aarch64-linux-gnu-gcc")
        if not cc:
            raise RuntimeError("aarch64-linux-gnu-gcc not found in PATH")
        subprocess.check_call(
            [cc, "-O2", "-Wall", "-Wextra", "-static", str(DRIVER_SRC), "-lm", "-o", str(DRIVER_BIN)]
        )
    return DRIVER_BIN


def run_oracle(
    in_pcm: Path,
    out_bin: Path,
    meta_json: Path,
    sr: int = 48000,
    bits: int = 16,
    bitrate_inx: int = 12,
    frame_dur: int = 50,
    mtu: int = 1000,
    interval: int = 20,
    lossless: int = 1,
    lossless_status: int = 1,
    lossless_raw: int = 0,
    vbr: int = 0,
    lib_path: Path = DEFAULT_LIB,
    verbose: bool = False,
) -> dict:
    driver = ensure_driver()
    qemu = shutil.which("qemu-aarch64-static") or shutil.which("qemu-aarch64")
    if not qemu:
        raise RuntimeError("qemu-aarch64-static not found in PATH")

    cmd = [
        qemu,
        str(driver),
        "--lib", str(lib_path),
        "--sr", str(sr),
        "--bits", str(bits),
        "--bitrate-inx", str(bitrate_inx),
        "--frame-dur", str(frame_dur),
        "--mtu", str(mtu),
        "--interval", str(interval),
        "--lossless", str(lossless),
        "--lossless-status", str(lossless_status),
        "--lossless-raw", str(lossless_raw),
        "--vbr", str(vbr),
        "--in", str(in_pcm),
        "--out", str(out_bin),
        "--meta", str(meta_json),
    ]
    if verbose:
        cmd.append("--verbose")

    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(
            f"oracle_driver failed (rc={proc.returncode}):\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
        )
    with open(meta_json, "r", encoding="utf-8") as f:
        meta = json.load(f)
    if verbose:
        meta["log_stderr"] = proc.stderr
    return meta


def pack_sample(val: int, bits: int) -> bytes:
    if bits == 16:
        v = max(-32768, min(32767, val))
        return struct.pack("<h", v)
    elif bits == 24:
        v = max(-8388608, min(8388607, val)) & 0xFFFFFF
        return bytes((v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF))
    else:
        raise ValueError(f"Unsupported bits: {bits}")


def generate_signal(name: str, sr: int, bits: int, n_frames: int = FRAMES_PER_SIGNAL) -> bytes:
    total_samples = SAMPLES_PER_FRAME_5MS_48K * n_frames
    full_pos = 32767 if bits == 16 else 8388607
    full_neg = -32768 if bits == 16 else -8388608
    scale_dc = 1000 if bits == 16 else (1000 << 8)
    scale_sine = 16000 if bits == 16 else (16000 << 8)
    rng = random.Random(0x4C484443)  # deterministic seed "LHDC"

    buf = bytearray()
    for i in range(total_samples):
        frame_idx = i // SAMPLES_PER_FRAME_5MS_48K
        in_frame = i % SAMPLES_PER_FRAME_5MS_48K

        if name == "silence":
            l, r = 0, 0
        elif name == "dc_offset":
            l, r = scale_dc, -scale_dc
        elif name == "sine_mono_1k":
            v = int(round(scale_sine * math.sin(2.0 * math.pi * 1000.0 * i / sr)))
            l, r = v, v
        elif name == "sine_stereo_uncorr":
            l = int(round(scale_sine * math.sin(2.0 * math.pi * 1000.0 * i / sr)))
            r = int(round(scale_sine * math.sin(2.0 * math.pi * 2300.0 * i / sr)))
        elif name == "impulse_fullscale":
            if frame_idx == 0 and in_frame == 0:
                l, r = full_pos, full_neg
            elif frame_idx == 1 and in_frame < 120:
                l, r = full_pos, full_neg
            elif frame_idx == 2 and in_frame < 16:
                l = full_pos if (in_frame % 2 == 0) else full_neg
                r = full_neg if (in_frame % 2 == 0) else full_pos
            elif frame_idx >= 3 and in_frame == 0:
                l, r = full_pos, full_neg
            else:
                l, r = 0, 0
        elif name == "white_noise":
            l = rng.randint(full_neg, full_pos)
            r = rng.randint(full_neg, full_pos)
        else:
            raise ValueError(f"Unknown signal: {name}")

        buf += pack_sample(l, bits)
        buf += pack_sample(r, bits)
    return bytes(buf)


def sha256_hex(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def generate_vectors(lib_path: Path) -> None:
    if VECTORS_DIR.exists():
        shutil.rmtree(VECTORS_DIR)
    VECTORS_DIR.mkdir(parents=True, exist_ok=True)

    signals = [
        "silence",
        "dc_offset",
        "sine_mono_1k",
        "sine_stereo_uncorr",
        "impulse_fullscale",
        "white_noise",
    ]

    configs = [
        # 48 kHz / 16-bit modes
        {
            "mode": "lossy_1000k",
            "sr": 48000,
            "bits": 16,
            "bitrate_inx": 8,  # HIGH1 = 1000 kbps
            "mtu": 1000,
            "lossless": 0,
            "lossless_status": 0,
            "lossless_raw": 0,
        },
        {
            "mode": "lless_48k_16b",
            "sr": 48000,
            "bits": 16,
            "bitrate_inx": 12,  # HIGH5 = 1400 kbps -> 876 B max frame
            "mtu": 1000,
            "lossless": 1,
            "lossless_status": 1,
            "lossless_raw": 0,
        },
        {
            "mode": "lless_raw_48k_16b",
            "sr": 48000,
            "bits": 16,
            "bitrate_inx": 12,  # HIGH5 = 1400 kbps (962 B raw on overflow)
            "mtu": 1000,
            "lossless": 1,
            "lossless_status": 1,
            "lossless_raw": 1,
        },
        # 48 kHz / 24-bit modes (verified supported by liblhdcv5.so)
        {
            "mode": "lossy_1000k_24b",
            "sr": 48000,
            "bits": 24,
            "bitrate_inx": 8,  # HIGH1 = 1000 kbps when lossless=0 -> 626 B frame
            "mtu": 1000,
            "lossless": 0,
            "lossless_status": 0,
            "lossless_raw": 0,
        },
        {
            "mode": "lless_48k_24b",
            "sr": 48000,
            "bits": 24,
            "bitrate_inx": 12,  # HIGH5 = 2100 kbps -> 1314 B frame
            "mtu": 1392,        # LHDCV5_MTU_MHDT_4DH5
            "lossless": 1,
            "lossless_status": 1,
            "lossless_raw": 0,
        },
        {
            "mode": "lless_raw_48k_24b",
            "sr": 48000,
            "bits": 24,
            "bitrate_inx": 12,  # HIGH5 = 2100 kbps (1442 B raw on overflow)
            "mtu": 2089,        # LHDCV5_MTU_MHDT_6DH5 (raw 24b = 1442 B > 1392)
            "lossless": 1,
            "lossless_status": 1,
            "lossless_raw": 1,
        },
    ]

    pcm_cache = {}
    for bits in (16, 24):
        pcm_dir = VECTORS_DIR / f"pcm_48k_{bits}b"
        pcm_dir.mkdir(parents=True, exist_ok=True)
        for sig in signals:
            pcm_bytes = generate_signal(sig, 48000, bits, FRAMES_PER_SIGNAL)
            pcm_path = pcm_dir / f"{sig}.pcm"
            pcm_path.write_bytes(pcm_bytes)
            pcm_cache[(bits, sig)] = {
                "path": pcm_path,
                "rel_path": str(pcm_path.relative_to(VECTORS_DIR)),
                "bytes": len(pcm_bytes),
                "sha256": sha256_hex(pcm_bytes),
            }

    manifest = {
        "oracle_library": str(lib_path.relative_to(ROOT)),
        "library_sha256": sha256_hex(lib_path.read_bytes()),
        "frame_duration_0p1ms": 50,
        "encode_interval_ms": 20,
        "frames_per_signal": FRAMES_PER_SIGNAL,
        "samples_per_frame_per_ch": SAMPLES_PER_FRAME_5MS_48K,
        "pcm_inputs": {
            f"48k_{bits}b/{sig}": {
                "file": pcm_cache[(bits, sig)]["rel_path"],
                "bits": bits,
                "sr": 48000,
                "channels": 2,
                "bytes": pcm_cache[(bits, sig)]["bytes"],
                "sha256": pcm_cache[(bits, sig)]["sha256"],
            }
            for bits in (16, 24)
            for sig in signals
        },
        "vectors": [],
    }

    for cfg in configs:
        mode = cfg["mode"]
        bits = cfg["bits"]
        mode_dir = VECTORS_DIR / mode
        mode_dir.mkdir(parents=True, exist_ok=True)

        for sig in signals:
            pcm_info = pcm_cache[(bits, sig)]
            out_bin = mode_dir / f"{sig}.bin"
            meta_json = mode_dir / f"{sig}.meta.json"

            meta = run_oracle(
                in_pcm=pcm_info["path"],
                out_bin=out_bin,
                meta_json=meta_json,
                sr=cfg["sr"],
                bits=bits,
                bitrate_inx=cfg["bitrate_inx"],
                frame_dur=50,
                mtu=cfg["mtu"],
                interval=20,
                lossless=cfg["lossless"],
                lossless_status=cfg["lossless_status"],
                lossless_raw=cfg["lossless_raw"],
                vbr=0,
                lib_path=lib_path,
            )

            enc_bytes = out_bin.read_bytes()
            assert len(enc_bytes) > 0, f"Empty output for {mode}/{sig}"
            assert meta["total_written"] == len(enc_bytes)

            frames = []
            for c in meta["calls"]:
                off = c["offset"]
                sz = c["written"]
                chunk = enc_bytes[off : off + sz]
                nz = sum(1 for b in chunk if b != 0)
                frames.append({
                    "frame_idx": c["call_idx"],
                    "offset": off,
                    "size": sz,
                    "nonzero_bytes": nz,
                    "hdr_u16_le": int.from_bytes(chunk[:2], "little") if sz >= 2 else None,
                    "head_hex": chunk[:16].hex(),
                    "sha256": sha256_hex(chunk),
                })

            manifest["vectors"].append({
                "mode": mode,
                "signal": sig,
                "pcm_key": f"48k_{bits}b/{sig}",
                "pcm_file": pcm_info["rel_path"],
                "encoded_file": str(out_bin.relative_to(VECTORS_DIR)),
                "meta_file": str(meta_json.relative_to(VECTORS_DIR)),
                "sr": cfg["sr"],
                "bits": bits,
                "bitrate_inx": cfg["bitrate_inx"],
                "mtu": cfg["mtu"],
                "lossless_init": cfg["lossless"],
                "lossless_status": cfg["lossless_status"],
                "lossless_raw": cfg["lossless_raw"],
                "total_bytes": len(enc_bytes),
                "sha256": sha256_hex(enc_bytes),
                "frame_sizes": [f["size"] for f in frames],
                "frames": frames,
            })

    manifest_path = VECTORS_DIR / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(f"Generated {len(manifest['vectors'])} vectors in {VECTORS_DIR}")


def main() -> int:
    ap = argparse.ArgumentParser(description="LHDC v5.2.5 ARM64 Oracle Runner")
    ap.add_argument("--generate-vectors", action="store_true", help="Generate golden test vectors in tools/vectors/")
    ap.add_argument("--lib", type=Path, default=DEFAULT_LIB)
    ap.add_argument("--in", dest="in_pcm", type=Path)
    ap.add_argument("--out", dest="out_bin", type=Path)
    ap.add_argument("--meta", dest="meta_json", type=Path)
    ap.add_argument("--sr", type=int, default=48000)
    ap.add_argument("--bits", type=int, default=16)
    ap.add_argument("--bitrate-inx", type=int, default=12)
    ap.add_argument("--frame-dur", type=int, default=50)
    ap.add_argument("--mtu", type=int, default=1000)
    ap.add_argument("--interval", type=int, default=20)
    ap.add_argument("--lossless", type=int, default=1)
    ap.add_argument("--lossless-status", type=int, default=1)
    ap.add_argument("--lossless-raw", type=int, default=0)
    ap.add_argument("--vbr", type=int, default=0)
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()

    if args.generate_vectors:
        generate_vectors(args.lib)
        return 0

    if not args.in_pcm or not args.out_bin:
        ap.error("Specify --generate-vectors or both --in and --out")

    meta_path = args.meta_json or args.out_bin.with_suffix(".meta.json")
    meta = run_oracle(
        in_pcm=args.in_pcm,
        out_bin=args.out_bin,
        meta_json=meta_path,
        sr=args.sr,
        bits=args.bits,
        bitrate_inx=args.bitrate_inx,
        frame_dur=args.frame_dur,
        mtu=args.mtu,
        interval=args.interval,
        lossless=args.lossless,
        lossless_status=args.lossless_status,
        lossless_raw=args.lossless_raw,
        vbr=args.vbr,
        lib_path=args.lib,
        verbose=args.verbose,
    )
    print(json.dumps(meta, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
