"""Fixed-window stereo band moments for measure_music."""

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


@lru_cache(maxsize=2)
def kernel(n: int) -> tuple[list[float], list[complex], float]:
    hann = [0.5 * (1 - math.cos(math.tau * i / (n - 1))) for i in range(n)]
    angles = [math.tau * k / n for k in BINS]
    return (
        hann,
        [complex(math.cos(x), math.sin(x)) for x in angles],
        2 / (n * math.fsum(w * w for w in hann)),
    )


def project(samples: list[float], phase: list[complex]) -> list[complex]:
    result = []
    for z in phase:
        p = q = 0.0
        c = 2 * z.real
        for v in samples:
            p, q = v + c * p - q, p
        # The integer-bin Goertzel phase returns the exp(-iωn) DFT.
        result.append(z * p - q)
    return result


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
        self.n = 1920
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
        hann, phase, _ = kernel(self.n)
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
                result.append((project(mid, phase), project(side, phase)))
        return result

    def arm(self, pcm: Path, actual: int, target: int) -> dict[str, object]:
        _, _, weight = kernel(self.n)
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
