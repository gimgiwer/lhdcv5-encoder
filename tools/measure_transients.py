"""Compare two untrimmed LHDC_QUALITY_DIR exports at fixed source onsets."""

import argparse
import csv
import math
import sys
from pathlib import Path
from typing import BinaryIO


def read_pcm(
    stream: BinaryIO, start: int, count: int, bits: int, *, master: bool = False
) -> list[int]:
    stream.seek(start * 6)
    raw = stream.read(count * 6)
    if len(raw) != count * 6:
        raise ValueError(f"Short read in {stream.name}")
    if bits == 16 and not master and any(raw[::3]):
        raise ValueError(f"Nonzero low bytes in S16 export: {stream.name}")
    return [
        int.from_bytes(raw[i : i + 3], "little", signed=True) >> (24 - bits)
        for i in range(0, len(raw), 3)
    ]


def error_dbfs(source: list[int], decoded: list[int], bits: int) -> tuple[float, float]:
    error = [a - b for a, b in zip(decoded, source, strict=True)]
    power = sum(x * x for x in error) / len(error)
    # The stereo side signal is (L - R) / 2.
    side = sum((l - r) ** 2 for l, r in zip(error[::2], error[1::2])) / (2 * len(error))

    def db(mse: float) -> float:
        return 10 * math.log10(mse / (1 << (bits - 1)) ** 2) if mse else -math.inf

    return db(power), db(side)


def delta(base: float, trial: float) -> float:
    return 0.0 if base == trial else trial - base


def compare(
    master: Path, base: Path, trial: Path, rate: int, bits: int, onsets: list[int]
) -> None:
    length = master.stat().st_size
    if length % 6 or length < 3 * 240 * 6:
        raise ValueError("Expected at least three frames of packed stereo s24le")
    # The test decoder drops the final overlap, not a delay at the front.
    samples = length // (240 * 6) * 240 - 96
    half, one, two, four = rate // 2000, rate // 1000, rate // 500, rate // 250
    if sorted(set(onsets)) != onsets or any(
        t < four or t + four > samples for t in onsets
    ):
        raise ValueError(
            "Onsets must increase and have 4 ms of decoded audio on each side"
        )

    def exports(folder: Path) -> dict[int, Path]:
        files = {}
        for path in folder.glob("*.s24le"):
            if not path.stem.isdecimal():
                continue
            kbps = int(path.stem)
            if kbps in files or path.stat().st_size != 6 * samples:
                raise ValueError(
                    f"Expected one export of {samples} stereo samples at {kbps} kbps in {folder}"
                )
            files[kbps] = path
        return files

    old, new = exports(base), exports(trial)
    if not old or old.keys() != new.keys():
        raise ValueError("Expected the same nonempty bitrate grid in both directories")

    spans = [
        ("pre4", -four, 0),
        ("pre2", -two, 0),
        ("pre1", -one, 0),
        ("pre4-2", -four, -two),
        ("pre2-0.5", -two, -half),
        ("pre0.5", -half, 0),
        ("post1", 0, one),
        ("post2", 0, two),
        ("post4", 0, four),
    ]
    writer = csv.writer(sys.stdout)
    writer.writerow(
        [
            "sample_rate",
            "bits",
            "kbps",
            "onset",
            "window",
            "changed",
            "base_dbfs",
            "trial_dbfs",
            "delta_db",
            "base_side_dbfs",
            "trial_side_dbfs",
            "side_delta_db",
        ]
    )
    for kbps in sorted(old):
        with (
            master.open("rb") as src,
            old[kbps].open("rb") as a,
            new[kbps].open("rb") as b,
        ):
            for t in onsets:
                reference = read_pcm(src, t - four, 2 * four, bits, master=True)
                before = read_pcm(a, t - four, 2 * four, bits)
                after = read_pcm(b, t - four, 2 * four, bits)
                for name, start, end in spans:
                    region = slice(2 * (four + start), 2 * (four + end))
                    x, sx = error_dbfs(reference[region], before[region], bits)
                    y, sy = error_dbfs(reference[region], after[region], bits)
                    scores = x, y, delta(x, y), sx, sy, delta(sx, sy)
                    writer.writerow(
                        [
                            rate,
                            bits,
                            kbps,
                            t,
                            name,
                            int(before[region] != after[region]),
                            *(f"{score:.6f}" for score in scores),
                        ]
                    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("master", type=Path, help="original packed stereo s24le file")
    parser.add_argument("base", type=Path)
    parser.add_argument("trial", type=Path)
    parser.add_argument(
        "--sample-rate", type=int, choices=(44100, 48000), required=True
    )
    parser.add_argument("--bits", type=int, choices=(16, 24), required=True)
    parser.add_argument(
        "--onsets",
        nargs="+",
        type=int,
        required=True,
        help="increasing zero-based stereo sample indices",
    )
    args = parser.parse_args()
    try:
        compare(
            args.master, args.base, args.trial, args.sample_rate, args.bits, args.onsets
        )
    except (ValueError, OSError) as e:
        parser.error(str(e))


if __name__ == "__main__":
    main()
