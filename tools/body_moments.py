"""Fixed-window stereo band moments for measure_music."""

import cmath
import json
import math
import os
import re
import tempfile
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

BINS = (*range(12, 61), *range(252, 481))
BAND_SPLIT = 49
PHASES = 15
FFT_BITS = 7
FFT_SIZE = 1 << FFT_BITS
BODY_SAMPLES = PHASES * FFT_SIZE


@dataclass(frozen=True)
class Body:
    id: str
    start: int


@dataclass(frozen=True)
class BodyPlan:
    id: str
    bodies: tuple[Body, ...]


def load_plan(plan: Path, output: Path, rate: int, clips: int) -> list[BodyPlan]:
    def unique_keys(pairs: list[tuple[str, object]]) -> dict[str, object]:
        result = dict(pairs)
        if len(result) != len(pairs):
            raise ValueError("Duplicate key in body plan")
        return result

    def alias(value: object) -> str:
        if not isinstance(value, str) or not re.fullmatch(
            r"[a-zA-Z0-9_-]{1,32}", value
        ):
            raise ValueError(
                "Body and clip IDs must use 1–32 ASCII letters, digits, _ or -"
            )
        return value

    if output.exists() or output.is_symlink() or not output.parent.is_dir():
        raise ValueError("Body output must be a new file in an existing directory")
    data = json.loads(plan.read_bytes(), object_pairs_hook=unique_keys)
    if (
        not isinstance(data, dict)
        or data.keys() != {"schema", "native_rate", "clips"}
        or type(data["schema"]) is not int
        or data["schema"] != 1
        or type(data["native_rate"]) is not int
        or data["native_rate"] != rate
        or not isinstance(data["clips"], list)
        or len(data["clips"]) != clips
    ):
        raise ValueError("Body plan must match the sample rate and clip count")
    result = []
    for clip in data["clips"]:
        if (
            not isinstance(clip, dict)
            or clip.keys() != {"id", "bodies"}
            or not isinstance(clip["bodies"], list)
            or not 1 <= len(clip["bodies"]) <= 16
        ):
            raise ValueError("Each clip must have an ID and 1–16 bodies")
        bodies = []
        for body in clip["bodies"]:
            if (
                not isinstance(body, dict)
                or body.keys() != {"id", "start"}
                or type(body["start"]) is not int
                or body["start"] < 0
            ):
                raise ValueError("Each body needs an ID and a nonnegative sample index")
            bodies.append(Body(alias(body["id"]), body["start"]))
        if len({b.id for b in bodies}) != len(bodies) or len(
            {b.start for b in bodies}
        ) != len(bodies):
            raise ValueError("Duplicate body ID or sample index")
        result.append(BodyPlan(alias(clip["id"]), tuple(bodies)))
    if len({p.id for p in result}) != len(result):
        raise ValueError("Duplicate clip ID")
    return result


@lru_cache(maxsize=1)
def _window() -> tuple[list[float], float]:
    n = BODY_SAMPLES
    hann = [0.5 * (1 - math.cos(math.tau * i / (n - 1))) for i in range(n)]
    return hann, 2 / (n * math.fsum(w * w for w in hann))


@lru_cache(maxsize=1)
def _projection_plan():
    roots = tuple(
        cmath.exp(-1j * math.tau * k / BODY_SAMPLES) for k in range(BODY_SAMPLES)
    )
    permutation = tuple(
        int(f"{j:0{FFT_BITS}b}"[::-1], 2) * PHASES for j in range(FFT_SIZE)
    )
    stages = []
    for level in range(FFT_BITS):
        half = 1 << level
        stride = BODY_SAMPLES // (2 * half)
        stages.append((half, roots[: half * stride : stride]))
    selected = tuple(
        (k % FFT_SIZE, tuple(roots[(k * r) % BODY_SAMPLES] for r in range(PHASES)))
        for k in BINS
    )
    return permutation, tuple(stages), selected


def project(samples: list[float]) -> list[complex]:
    if len(samples) != BODY_SAMPLES:
        raise ValueError(f"Expected a {BODY_SAMPLES}-sample body")
    permutation, stages, selected = _projection_plan()
    # Split n = 15*m + r. The DFT of each stride uses k % 128;
    # the remaining phase depends only on k and r.
    residues = []
    for r in range(PHASES):
        values = [samples[r + j] for j in permutation]
        for half, weights in stages:
            for start in range(0, FFT_SIZE, 2 * half):
                for left, w in enumerate(weights, start):
                    right = left + half
                    a, b = values[left], w * values[right]
                    values[left], values[right] = a + b, a - b
        residues.append(values)
    return [
        sum((w * values[j] for w, values in zip(weights, residues, strict=True)), 0j)
        for j, weights in selected
    ]


def compare(x: list[complex], y: list[complex], weight: float) -> dict[str, float]:
    sxx = weight * math.fsum(a.real**2 + a.imag**2 for a in x)
    syy = weight * math.fsum(b.real**2 + b.imag**2 for b in y)
    cross = [a.conjugate() * b for a, b in zip(x, y, strict=True)]
    re = weight * math.fsum(z.real for z in cross)
    im = weight * math.fsum(z.imag for z in cross)
    sse = weight * math.fsum(abs(b - a) ** 2 for a, b in zip(x, y, strict=True))
    if (
        not all(map(math.isfinite, (sxx, syy, re, im, sse)))
        or abs(sse - (sxx + syy - 2 * re)) > 1e-12 * (sxx + syy)
        or math.hypot(re, im) > math.sqrt(sxx * syy) * (1 + 1e-12)
    ):
        raise ValueError("Inconsistent body moments")
    return {"sxx": sxx, "syy": syy, "sxy_re": re, "sxy_im": im, "sse": sse}


class BodyCapture:
    def __init__(self, plan: BodyPlan) -> None:
        self.plan = plan
        self.windows: list[dict[str, int | str]] = []
        self.starts: list[int] = []
        self.rates: list[dict[str, object]] = []
        self.reference: list[tuple[list[complex], list[complex]]] = []

    def prepare(self, native_rate: int, samples: int, native_samples: int) -> None:
        self.native_samples = native_samples
        self.samples = samples
        self.n = BODY_SAMPLES
        span = native_rate // 25
        for body in self.plan.bodies:
            a = body.start if native_rate == 48000 else (160 * body.start + 146) // 147
            if (
                body.start + span > native_samples
                or not 4800 <= a <= samples - 4800 - self.n
            ):
                raise ValueError(
                    f"Body {self.plan.id}/{body.id} is outside the scoring interval"
                )
            self.starts.append(a)
            self.windows.append(
                {
                    "id": body.id,
                    "native_start": body.start,
                    "native_length": span,
                    "start": a,
                    "length": self.n,
                }
            )

    def spectra(self, pcm: Path) -> list[tuple[list[complex], list[complex]]]:
        hann, _ = _window()
        result = []
        with pcm.open("rb") as stream:
            for a in self.starts:
                stream.seek(6 * a)
                data = stream.read(6 * self.n)
                if len(data) != 6 * self.n:
                    raise ValueError(f"Incomplete body PCM for clip {self.plan.id}")
                mid, side = [], []
                for i, w in enumerate(hann):
                    start = 6 * i
                    left = int.from_bytes(
                        data[start : start + 3], "little", signed=True
                    )
                    right = int.from_bytes(
                        data[start + 3 : start + 6], "little", signed=True
                    )
                    mid.append((left + right) * (w / 2**24))
                    side.append((left - right) * (w / 2**24))
                result.append((project(mid), project(side)))
        return result

    def arm(self, pcm: Path, actual: int, target: int) -> dict[str, object]:
        _, weight = _window()
        records = []
        for body, source, output in zip(
            self.plan.bodies, self.reference, self.spectra(pcm), strict=True
        ):
            for view, x, y in zip(("mid", "side"), source, output, strict=True):
                for band, region in (
                    ("lf", slice(0, BAND_SPLIT)),
                    ("hf", slice(BAND_SPLIT, None)),
                ):
                    records.append(
                        {
                            "id": body.id,
                            "view": view,
                            "band": band,
                            **compare(x[region], y[region], weight),
                        }
                    )
        return {"requested_bps": target, "encoded_bps": actual, "moments": records}

    def result(self) -> dict[str, object]:
        return {
            "id": self.plan.id,
            "comparison_rate": 48000,
            "native_usable_samples": self.native_samples,
            "comparison_samples": self.samples,
            "trim_samples": 4800,
            "bodies": self.windows,
            "rates": self.rates,
        }


def write_sidecar(
    output: Path, rate: int, bits: int, results: list[dict[str, object]]
) -> None:
    data = json.dumps(
        {"schema": 1, "native_rate": rate, "bits": bits, "clips": results},
        allow_nan=False,
        indent=2,
    )
    # Publish only a complete file and fail if another writer took the name.
    with tempfile.NamedTemporaryFile(dir=output.parent) as tmp:
        tmp.write(data.encode("ascii") + b"\n")
        tmp.flush()
        os.link(tmp.name, output)
