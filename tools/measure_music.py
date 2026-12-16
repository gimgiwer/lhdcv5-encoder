#!/usr/bin/env python3
"""Compare LHDC bitrates on local 44.1 or 48 kHz stereo s24le clips."""

import argparse
import csv
import math
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path


def score(command: list[str], label: str) -> float:
    for attempt in range(2):
        try:
            result = subprocess.run(
                command, check=True, stdout=subprocess.PIPE, text=True, timeout=90
            )
            break
        except subprocess.TimeoutExpired:
            if attempt:
                raise
            print(f"Retrying {command[0]} after timeout", file=sys.stderr)
    match = re.search(re.escape(label) + r":\s*(\S+)", result.stdout)
    if not match or not math.isfinite(value := float(match[1])):
        raise ValueError(f"Missing or invalid {label} from {command[0]}")
    return value


def wav(
    source: Path, folder: Path, name: str, channels: int, samples: int, rate: int
) -> str:
    path = folder / f"{name}-{channels}.wav"
    trim = rate // 10
    # Drop 100 ms at each end and use equal gain for the reference and decoded audio.
    subprocess.run(
        [
            "ffmpeg",
            "-nostdin",
            "-y",
            "-loglevel",
            "error",
            "-f",
            "s24le",
            "-ar",
            str(rate),
            "-ac",
            "2",
            "-i",
            str(source),
            "-af",
            f"atrim=start_sample={trim}:end_sample={samples - trim},volume=0.91552734375,aresample=48000",
            "-ac",
            str(channels),
            "-c:a",
            "pcm_s16le",
            str(path),
        ],
        check=True,
        timeout=60,
    )
    return str(path)


# Opus uses one 5 ms frame per packet here. A one-byte difference is 1600 bps.
DEFAULT_RATES = (160, 256, 320, 400, 500, 600, 700, 800, 900, 1000)

OPUS_FRAME_SAMPLES = 240
OPUS_MAX_BPS = 512_000
OPUS_BYTE_BPS = 8 * 48_000 // OPUS_FRAME_SAMPLES


def opus_reference(
    clip: Path, folder: Path, target_bps: int, samples: int
) -> tuple[Path, int]:
    """Encode the same complete input frames and use Ogg's delay compensation."""
    frames, remainder = divmod(samples + 96, OPUS_FRAME_SAMPLES)
    if remainder or not 0 < target_bps <= OPUS_MAX_BPS:
        raise ValueError("Invalid 48 kHz Opus comparison target or frame count")
    source_samples = frames * OPUS_FRAME_SAMPLES
    stream = folder / "reference.opus"
    decoded = folder / "opus.s24le"
    ffmpeg = ["ffmpeg", "-nostdin", "-loglevel", "error", "-y"]
    subprocess.run(
        [
            *ffmpeg,
            "-f",
            "s24le",
            "-ar",
            "48000",
            "-ac",
            "2",
            "-i",
            str(clip),
            "-af",
            f"atrim=end_sample={source_samples}",
            "-c:a",
            "libopus",
            "-application",
            "lowdelay",
            "-frame_duration",
            "5",
            "-vbr",
            "off",
            "-b:a",
            str(target_bps),
            str(stream),
        ],
        check=True,
        timeout=120,
    )
    sizes = subprocess.check_output(
        [
            "ffprobe",
            "-v",
            "error",
            "-select_streams",
            "a:0",
            "-show_entries",
            "packet=size",
            "-of",
            "csv=p=0",
            str(stream),
        ],
        text=True,
        timeout=60,
    )
    # ffprobe may include packet side-data names on the same line.
    packet_sizes = [int(line.split(",", 1)[0]) for line in sizes.splitlines() if line]
    if len(packet_sizes) < frames or len(set(packet_sizes)) != 1:
        raise ValueError("Opus did not produce constant-size CBR packets")
    actual_bps = packet_sizes[0] * OPUS_BYTE_BPS
    if abs(target_bps - actual_bps) > OPUS_BYTE_BPS:
        raise ValueError(f"Unmatched bitrate: LHDC={target_bps}, Opus={actual_bps}")
    subprocess.run(
        [*ffmpeg, "-i", str(stream), "-c:a", "pcm_s24le", "-f", "s24le", str(decoded)],
        check=True,
        timeout=120,
    )
    if decoded.stat().st_size != source_samples * 6:
        raise ValueError(
            "Decoded Opus length does not match the input after delay compensation"
        )
    return decoded, actual_bps


def external_scores(
    pcm: Path,
    folder: Path,
    name: str,
    samples: int,
    rate: int,
    model: Path,
    visqol: str,
    peaq: str,
    mono: str,
    stereo: str,
) -> list[str]:
    mos = score(
        [
            visqol,
            "--reference_file",
            mono,
            "--degraded_file",
            wav(pcm, folder, name, 1, samples, rate),
            "fullband",
            "--similarity_to_quality_model",
            str(model),
        ],
        "MOS-LQO",
    )
    odg = score(
        [peaq, stereo, wav(pcm, folder, name, 2, samples, rate)],
        "Objective Difference Grade",
    )
    return [str(mos), str(odg)]


def truncate_to_s16(master_path: Path, destination: Path) -> None:
    """Truncate packed S24 to S16 while preserving its three-byte samples."""
    with master_path.open("rb") as master, destination.open("wb") as quantized:
        while chunk := master.read(192 * 1024):
            pcm = bytearray(chunk)
            pcm[::3] = bytes(len(pcm) // 3)
            quantized.write(pcm)


def measure(
    clip: Path,
    folder: Path,
    model: Path,
    visqol: str,
    peaq: str,
    rate: int,
    compare_opus: bool = False,
    *,
    bits: int = 24,
    rates: tuple[int, ...] = DEFAULT_RATES,
) -> list[list[str]]:
    length = clip.stat().st_size
    if length % 6 or length < rate * 6:
        raise ValueError(
            f"Expected at least one second of complete stereo samples in {clip}"
        )
    samples = length // 1440 * 240 - 96
    source = clip
    if bits == 16:
        # Keep the S24 container; truncate exactly as the Rust input path does.
        source = folder / "reference-s16-in-s24.s24le"
        truncate_to_s16(clip, source)
    env = dict(
        os.environ,
        LHDC_TEST_RATE=str(rate),
        LHDC_TEST_PCM=str(source.resolve()),
        LHDC_TEST_BITS=str(bits),
        LHDC_TEST_KBPS=",".join(map(str, rates)),
        LHDC_QUALITY_DIR=str(folder),
    )
    run = subprocess.run(
        [
            "cargo",
            "test",
            "--offline",
            "--locked",
            "--release",
            "--test",
            "lossy_quality",
            "measure_lossy_music",
            "--",
            "--ignored",
            "--nocapture",
        ],
        cwd=Path(__file__).resolve().parents[1],
        env=env,
        check=True,
        text=True,
        stdout=subprocess.PIPE,
        timeout=180 + length * len(rates) // 240000,
    )
    mono = wav(source, folder, "reference", 1, samples, rate)
    stereo = wav(source, folder, "reference", 2, samples, rate)
    rows = []
    for line in run.stdout.splitlines():
        if not re.match(r"^\d+,", line):
            continue
        row = line.split(",")
        if len(row) != 6 or not all(math.isfinite(float(x)) for x in row):
            raise ValueError(f"Invalid Rust measurement {line}")
        name = row[0]
        pcm = folder / f"{name}.s24le"
        if pcm.stat().st_size != samples * 6:
            raise ValueError(f"Unexpected decoded length at {name} kbps")
        scores = external_scores(
            pcm, folder, name, samples, rate, model, visqol, peaq, mono, stereo
        )
        opus = []
        if compare_opus:
            if (target_bps := int(row[1])) <= OPUS_MAX_BPS:
                decoded, actual_bps = opus_reference(
                    source, folder, target_bps, samples
                )
                opus = [
                    str(actual_bps),
                    *external_scores(
                        decoded,
                        folder,
                        "opus",
                        samples,
                        rate,
                        model,
                        visqol,
                        peaq,
                        mono,
                        stereo,
                    ),
                ]
            else:
                opus = ["", "", ""]
        rows.append([clip.name, *row, *scores, *opus])
    if tuple(int(row[1]) for row in rows) != rates:
        raise ValueError(f"Missing or unexpected bitrate measurements for {clip}")
    return rows


def parse_rates(value: str) -> tuple[int, ...]:
    try:
        rates = tuple(int(item) for item in value.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            "use comma-separated integer rates in kbps"
        ) from exc
    if len(set(rates)) != len(rates) or any(not 64 <= rate <= 1400 for rate in rates):
        raise argparse.ArgumentTypeError(
            "rates must be distinct and between 64 and 1400 kbps"
        )
    return rates


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clips", nargs="+", type=Path)
    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--visqol", default="visqol")
    parser.add_argument("--peaq", default="peaq")
    parser.add_argument(
        "--sample-rate", type=int, choices=(44100, 48000), default=48000
    )
    parser.add_argument(
        "--opus",
        action="store_true",
        help="compare 5 ms Opus CBR up to 512 kbps at 48 kHz",
    )
    parser.add_argument(
        "--bits",
        type=int,
        choices=(16, 24),
        default=24,
        help="PCM depth measured from a packed S24 master",
    )
    parser.add_argument(
        "--rates",
        type=parse_rates,
        default=DEFAULT_RATES,
        help="comma-separated nominal LHDC rates in kbps (default: 160 through 1000)",
    )
    args = parser.parse_args()
    if args.opus and args.sample_rate != 48000:
        parser.error("--opus requires 48 kHz PCM to avoid an unequal resampling step")
    writer = csv.writer(sys.stdout)
    writer.writerow(
        [
            "clip",
            "kbps",
            "encoded_bps",
            "snr_db",
            "bark_snr_db",
            "nmr_db",
            "side_snr_db",
            "visqol_mono",
            "peaq_stereo",
        ]
        + (
            ["opus_encoded_bps", "opus_visqol_mono", "opus_peaq_stereo"]
            if args.opus
            else []
        )
    )
    for clip in args.clips:
        with tempfile.TemporaryDirectory() as work:
            writer.writerows(
                measure(
                    clip,
                    Path(work),
                    args.model,
                    args.visqol,
                    args.peaq,
                    args.sample_rate,
                    args.opus,
                    bits=args.bits,
                    rates=args.rates,
                )
            )
            sys.stdout.flush()


if __name__ == "__main__":
    main()
