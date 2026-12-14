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


def measure(
    clip: Path, folder: Path, model: Path, visqol: str, peaq: str, rate: int
) -> list[list[str]]:
    length = clip.stat().st_size
    if length % 6 or length < rate * 6:
        raise ValueError(
            f"Expected at least one second of complete stereo samples in {clip}"
        )
    samples = length // 1440 * 240 - 96
    env = dict(
        os.environ,
        LHDC_TEST_RATE=str(rate),
        LHDC_TEST_PCM=str(clip.resolve()),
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
        timeout=180 + length // 24000,
    )
    mono = wav(clip, folder, "reference", 1, samples, rate)
    stereo = wav(clip, folder, "reference", 2, samples, rate)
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
        rows.append([clip.name, *row, str(mos), str(odg)])
    if len(rows) != 10:
        raise ValueError(f"Expected ten bitrate measurements, got {len(rows)}")
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clips", nargs="+", type=Path)
    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--visqol", default="visqol")
    parser.add_argument("--peaq", default="peaq")
    parser.add_argument(
        "--sample-rate", type=int, choices=(44100, 48000), default=48000
    )
    args = parser.parse_args()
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
                )
            )
            sys.stdout.flush()


if __name__ == "__main__":
    main()
