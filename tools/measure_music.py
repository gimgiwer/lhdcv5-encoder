#!/usr/bin/env python3
"""Compare LHDC bitrates on local 44.1 or 48 kHz stereo s24le clips."""

from __future__ import annotations

import argparse
import csv
import math
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import TYPE_CHECKING, TypedDict

if TYPE_CHECKING:
    if __package__:
        from .body_moments import BodyCapture
    else:
        from body_moments import BodyCapture


class OptionalMeasureArgs(TypedDict, total=False):
    body: BodyCapture
    compare_vbr20: bool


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


def opus_bracket(target_bps: int) -> tuple[int | None, int | None]:
    """The adjacent 5 ms CBR rates, or no comparison above the Opus limit."""
    if not 0 < target_bps <= OPUS_MAX_BPS:
        return None, None
    lower, remainder = divmod(target_bps, OPUS_BYTE_BPS)
    floor = lower * OPUS_BYTE_BPS
    ceil = floor + (OPUS_BYTE_BPS if remainder else 0)
    return floor or None, ceil if ceil <= OPUS_MAX_BPS else None


def common_48k_samples(native_samples: int) -> int:
    # Preserve a common interval and stop at a complete Opus frame. There is
    # no extra scoring padding; at most 239 whole 48 kHz samples are discarded.
    return (native_samples * 160 // (147 * OPUS_FRAME_SAMPLES)) * OPUS_FRAME_SAMPLES


def resample_441(
    source: Path, destination: Path, native_samples: int, samples: int
) -> None:
    """Resample the same native prefix for the source and LHDC, before trim/gain."""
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
            "44100",
            "-ac",
            "2",
            "-i",
            str(source),
            "-af",
            f"atrim=end_sample={native_samples},aresample=48000:dither_method=none,atrim=end_sample={samples}",
            "-c:a",
            "pcm_s24le",
            "-f",
            "s24le",
            str(destination),
        ],
        check=True,
        timeout=60,
    )
    if destination.stat().st_size != samples * 6:
        raise ValueError(f"Unexpected common-domain sample count in {destination}")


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
    body: BodyCapture | None = None,
    compare_vbr20: bool = False,
) -> list[list[str]]:
    if compare_vbr20:
        if not compare_opus:
            raise ValueError("20 ms Opus VBR requires the 5 ms comparison")
        if __package__:
            from .opus_vbr20 import compare as vbr20_reference
        else:
            from opus_vbr20 import compare as vbr20_reference
    length = clip.stat().st_size
    if length % 6 or length < rate * 6:
        raise ValueError(
            f"Expected at least one second of complete stereo samples in {clip}"
        )
    samples = length // 1440 * 240 - 96
    bracket = compare_opus and rate == 44100
    score_samples = common_48k_samples(samples) if bracket else samples
    if body is not None:
        if not compare_opus:
            raise ValueError("Body measurements require Opus")
        body.prepare(rate, score_samples, samples)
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
    reference, score_rate = source, rate
    if bracket:
        score_rate = 48000
        reference = folder / "reference-48k.s24le"
        resample_441(source, reference, samples, score_samples)
    if body is not None:
        body.reference = body.spectra(reference)

    mono = wav(reference, folder, "reference", 1, score_samples, score_rate)
    stereo = wav(reference, folder, "reference", 2, score_samples, score_rate)

    def metrics(pcm: Path, name: str) -> list[str]:
        return external_scores(
            pcm,
            folder,
            name,
            score_samples,
            score_rate,
            model,
            visqol,
            peaq,
            mono,
            stereo,
        )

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
        if bracket:
            common_pcm = folder / f"{name}-48k.s24le"
            resample_441(pcm, common_pcm, samples, score_samples)
            pcm = common_pcm
        scores = metrics(pcm, name)
        target_bps = int(row[1]) if compare_opus else 0
        arms = {}
        if body is not None:
            arms["lhdc"] = body.arm(pcm, target_bps, int(name) * 1000)
        opus = []
        if bracket:
            values: dict[int | None, list[str]] = {None: ["", "", ""]}
            body_arms: dict[int | None, dict[str, object] | None] = {None: None}
            endpoints = opus_bracket(target_bps)
            for endpoint in endpoints:
                if endpoint not in values:
                    # Score each arm before opus_reference overwrites its PCM.
                    assert endpoint is not None
                    decoded, actual_bps = opus_reference(
                        reference, folder, endpoint, score_samples - 96
                    )
                    if actual_bps != endpoint:
                        raise ValueError(
                            f"Expected {endpoint} bps Opus CBR, got {actual_bps}"
                        )
                    if body is not None:
                        body_arms[endpoint] = body.arm(decoded, actual_bps, endpoint)
                    values[endpoint] = [
                        str(actual_bps),
                        *metrics(decoded, f"opus-{endpoint}"),
                    ]
                opus.extend(values[endpoint])
            if body is not None:
                arms["opus_floor"], arms["opus_ceil"] = (
                    body_arms[e] for e in endpoints
                )
        elif compare_opus:
            if target_bps <= OPUS_MAX_BPS:
                decoded, actual_bps = opus_reference(
                    source, folder, target_bps, samples
                )
                if body is not None:
                    arms["opus"] = body.arm(decoded, actual_bps, target_bps)
                opus = [str(actual_bps), *metrics(decoded, "opus")]
            else:
                if body is not None:
                    arms["opus"] = None
                opus = ["", "", ""]
        if body is not None:
            body.rates.append({"kbps": int(name), "arms": arms})
        if compare_vbr20:
            vbr20 = vbr20_reference(
                reference,
                folder,
                target_bps,
                score_samples if bracket else samples + 96,
                OPUS_MAX_BPS,
            )
            opus.extend(vbr20.csv_fields())
            opus.extend(
                metrics(vbr20.decoded, f"opus-vbr20-{name}")
                if vbr20.decoded is not None
                else ["", ""]
            )
        rows.append([clip.name, *row, *scores, *opus])
    if tuple(int(row[1]) for row in rows) != rates:
        raise ValueError(f"Missing or unexpected bitrate measurements for {clip}")
    if body is not None:
        body.reference.clear()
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
        help="compare 5 ms Opus CBR; at 44.1 kHz resample both paths and bracket the rate",
    )
    parser.add_argument(
        "--opus-vbr20",
        action="store_true",
        help="add a separate practical 20 ms Opus audio VBR reference with --opus",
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
    parser.add_argument(
        "--body-sidecar",
        nargs=2,
        type=Path,
        metavar=("PLAN", "OUTPUT"),
        help="write fixed 40 ms band moments to a new JSON file with --opus",
    )
    args = parser.parse_args()
    if args.opus_vbr20 and not args.opus:
        parser.error("--opus-vbr20 requires --opus")
    bodies: list[BodyCapture | None] = [None] * len(args.clips)
    if args.body_sidecar:
        if not args.opus:
            parser.error("--body-sidecar requires --opus")
        if __package__:
            from .body_moments import BodyCapture, load_plan, write_sidecar
        else:
            from body_moments import BodyCapture, load_plan, write_sidecar

        plan, output = args.body_sidecar
        try:
            bodies = [
                BodyCapture(p)
                for p in load_plan(plan, output, args.sample_rate, len(args.clips))
            ]
        except (OSError, ValueError) as err:
            parser.error(str(err))
    opus_fields = []
    if args.opus:
        prefixes = (
            ("opus",) if args.sample_rate == 48000 else ("opus_floor", "opus_ceil")
        )
        opus_fields = [
            f"{prefix}_{field}"
            for prefix in prefixes
            for field in ("encoded_bps", "visqol_mono", "peaq_stereo")
        ]
    if args.opus_vbr20:
        if __package__:
            from .opus_vbr20 import FIELDS as VBR20_FIELDS
        else:
            from opus_vbr20 import FIELDS as VBR20_FIELDS

        opus_fields += [
            f"opus_vbr20_{field}"
            for field in (*VBR20_FIELDS, "visqol_mono", "peaq_stereo")
        ]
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
        + opus_fields
    )
    for clip, body in zip(args.clips, bodies, strict=True):
        optional: OptionalMeasureArgs = {}
        if body is not None:
            optional["body"] = body
        if args.opus_vbr20:
            optional["compare_vbr20"] = True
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
                    **optional,
                )
            )
            sys.stdout.flush()
    if args.body_sidecar:
        write_sidecar(
            output,
            args.sample_rate,
            args.bits,
            [body.result() for body in bodies if body is not None],
        )


if __name__ == "__main__":
    main()
