"""Fixed-body projection, clock and endpoint checks."""

import cmath
import io
import json
import math
import random
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from body_moments import (
    BINS,
    Body,
    BodyCapture,
    BodyPlan,
    _projection_plan,
    compare,
    load_plan,
    project,
    write_sidecar,
)
from measure_music import common_48k_samples, main, measure


def impulse(samples: int, pos: int, left: int, right: int) -> bytes:
    data = bytearray(samples * 6)
    data[pos * 6 : (pos + 1) * 6] = left.to_bytes(
        3, "little", signed=True
    ) + right.to_bytes(3, "little", signed=True)
    return bytes(data)


def plan_file(path: Path, rate: int, starts: tuple[int, ...] = (4411,)) -> None:
    path.write_text(
        json.dumps(
            {
                "schema": 1,
                "native_rate": rate,
                "clips": [
                    {"id": f"C{i}", "bodies": [{"id": "B", "start": s}]}
                    for i, s in enumerate(starts)
                ],
            }
        ),
        encoding="utf-8",
    )


class BodyMomentsTest(unittest.TestCase):
    def test_selected_bins_match_signed_direct_dft(self) -> None:
        n = 1920
        self.assertEqual(BINS, (*range(12, 61), *range(252, 481)))
        rng = random.Random(180317)
        x = [
            (rng.randrange(-(2**23), 2**23) / 2**23)
            * (0.5 * (1 - math.cos(math.tau * i / (n - 1))))
            for i in range(n)
        ]
        # Direct sum with a centered angle, independent of the FFT's strides.
        roots = [
            cmath.exp(1j * math.tau * ((-j + n // 2) % n - n // 2) / n)
            for j in range(n)
        ]
        tol = 16 * sys.float_info.epsilon * math.fsum(map(abs, x))
        for k, got in zip(BINS, project(x), strict=True):
            terms = [v * roots[(k * i) % n] for i, v in enumerate(x)]
            want = complex(
                math.fsum(z.real for z in terms), math.fsum(z.imag for z in terms)
            )
            with self.subTest(bin=k):
                self.assertLessEqual(abs(got - want), tol)

    def test_direct_band_error_at_one_lsb_and_near_zero(self) -> None:
        n = 1920
        weight = 16 / (3 * n * (n - 1))
        rng = random.Random(180317)
        pcm = [rng.randrange(-(2**23), 2**23) for _ in range(n)]
        j = 913
        hann = [0.5 * (1 - math.cos(math.tau * i / (n - 1))) for i in range(n)]
        a = [v * w / 2**23 for v, w in zip(pcm, hann, strict=True)]
        pcm[j] += 1
        b = [v * w / 2**23 for v, w in zip(pcm, hann, strict=True)]

        # Odd multiples of bin 240 lie outside both measured bands.
        null = [0.125, 0.125, 0.0, -0.125, -0.125, -0.125, 0.0, 0.125] * (n // 8)
        perturbed = null.copy()
        perturbed[958] = 2.0**-46
        x, y = project(a), project(b)
        x_null, y_null = project(null), project(perturbed)
        zero = project([0.0] * n)
        self.assertEqual(zero, [0j] * len(BINS))
        self.assertEqual(compare(x, x, weight)["sse"], 0)
        self.assertEqual(compare(x, zero, weight)["syy"], 0)

        for region in (slice(49), slice(49, None)):
            bins = len(BINS[region])
            # An impulse has equal power in every unweighted DFT bin.
            want = weight * bins * (hann[j] / 2**23) ** 2
            row = compare(x[region], y[region], weight)
            self.assertTrue(math.isclose(row["sse"], want, rel_tol=1e-7))

            row = compare(x_null[region], y_null[region], weight)
            want = weight * bins * (2.0**-46) ** 2
            self.assertLess(row["sxx"], 1e-31)
            self.assertLess(abs(row["sse"] - want), 1e-33)

    def test_signed_phase_with_absolute_ceil_mapped_window(self) -> None:
        cap = BodyCapture(BodyPlan("A", (Body("B", 4411),)))
        cap.prepare(44100, 48000, 44100)
        self.assertEqual(
            cap.windows,
            [
                {
                    "id": "B",
                    "native_start": 4411,
                    "native_length": 1764,
                    "start": 4802,
                    "length": 1920,
                }
            ],
        )
        with tempfile.TemporaryDirectory() as work:
            folder = Path(work)
            pos = 4802 + 271
            source, shifted, empty = [folder / x for x in ("src", "shifted", "empty")]
            source.write_bytes(impulse(48000, pos, 2**21, -(2**22)))
            y = bytearray(impulse(48000, pos + 1, 2**21, -(2**22)))
            y[4801 * 6 : 4802 * 6] = (2**22).to_bytes(3, "little", signed=True) * 2
            shifted.write_bytes(y)
            empty.write_bytes(bytes(48000 * 6))
            cap.reference = cap.spectra(source)
            results = cap.arm(shifted, 129600, 129600)["moments"]
            zero_error = cap.arm(source, 129360, 128000)["moments"]
            zero_signal = cap.arm(empty, 129360, 128000)["moments"]

        n, j = 1920, 271
        h = [0.5 * (1 - math.cos(math.tau * i / (n - 1))) for i in range(n)]
        w = 2 / (n * math.fsum(t * t for t in h))
        for row, same, zero in zip(results, zero_error, zero_signal, strict=True):
            bins = range(12, 61) if row["band"] == "lf" else range(252, 481)
            amp = -1 / 8 if row["view"] == "mid" else 3 / 8
            x = [amp * h[j] * cmath.exp(-1j * math.tau * j * k / n) for k in bins]
            y = [
                amp * h[j + 1] * cmath.exp(-1j * math.tau * (j + 1) * k / n)
                for k in bins
            ]
            xy = w * sum(a.conjugate() * b for a, b in zip(x, y, strict=True))
            self.assertLess(xy.imag, 0)
            for key, expected in {
                "sxx": w * sum(abs(a) ** 2 for a in x),
                "syy": w * sum(abs(b) ** 2 for b in y),
                "sxy_re": xy.real,
                "sxy_im": xy.imag,
                "sse": w * sum(abs(b - a) ** 2 for a, b in zip(x, y, strict=True)),
            }.items():
                with self.subTest(view=row["view"], band=row["band"], key=key):
                    self.assertTrue(math.isclose(row[key], expected, rel_tol=1e-10))
            self.assertEqual(same["sse"], 0)
            self.assertEqual(zero["syy"], 0)
            self.assertTrue(math.isclose(zero["sse"], zero["sxx"], rel_tol=1e-14))

    def test_opt_in_and_opt_off_share_arm_calls_and_csv_rows(self) -> None:
        native = 184 * 240 - 96
        common = common_48k_samples(native)
        rates = (128, 233, 508, 600)
        csv_result = (
            "128,129360,1,1,1,1\n233,235200,1,1,1,1\n"
            "508,509100,1,1,1,1\n600,602700,1,1,1,1\n"
        )
        marker = 4802 + 271
        with tempfile.TemporaryDirectory() as work:
            folder = Path(work)
            clip = folder / "test.s24le"
            clip.write_bytes(bytes((native + 133) * 6))
            for kbps in rates:
                (folder / f"{kbps}.s24le").write_bytes(bytes(native * 6))

            def pretend_resample(src: Path, dst: Path, n: int, c: int) -> None:
                self.assertEqual((n, c), (native, common))
                dst.write_bytes(impulse(common, marker, 2**21, -(2**21)))

            def pretend_opus(
                src: Path, dest: Path, bps: int, samples: int
            ) -> tuple[Path, int]:
                self.assertEqual(src, folder / "reference-48k.s24le")
                self.assertEqual(samples + 96, common)
                out = dest / "opus.s24le"
                # Every endpoint overwrites the same name with a different side.
                out.write_bytes(impulse(common, marker, bps * 8, -bps * 8))
                return out, bps

            output = []
            body = BodyCapture(BodyPlan("C", (Body("B", 4411),)))
            for options in ({}, {"body": body}):
                with (
                    patch("measure_music.OPUS_MAX_BPS", 510000),
                    patch(
                        "measure_music.subprocess.run",
                        return_value=subprocess.CompletedProcess(
                            [], 0, stdout=csv_result
                        ),
                    ) as cargo,
                    patch(
                        "measure_music.resample_441", side_effect=pretend_resample
                    ) as resample,
                    patch("measure_music.wav", side_effect=["ref-mono", "ref-stereo"]),
                    patch(
                        "measure_music.external_scores", return_value=["2", "3"]
                    ) as score,
                    patch(
                        "measure_music.opus_reference", side_effect=pretend_opus
                    ) as opus,
                    patch(
                        "body_moments._projection_plan", wraps=_projection_plan
                    ) as fft_plan,
                ):
                    output.append(
                        measure(
                            clip,
                            folder,
                            Path("model"),
                            "visqol",
                            "peaq",
                            44100,
                            True,
                            bits=16,
                            rates=rates,
                            **options,
                        )
                    )
                    self.assertEqual(bool(fft_plan.call_count), bool(options))
                    self.assertEqual(
                        [x.args[2] for x in opus.call_args_list],
                        [128000, 129600, 235200, 508800],
                    )
                    self.assertEqual(
                        (cargo.call_count, resample.call_count, score.call_count),
                        (1, 5, 8),
                    )
                    self.assertEqual(
                        resample.call_args_list[0].args[0].name,
                        "reference-s16-in-s24.s24le",
                    )
        self.assertEqual(output[0], output[1])
        self.assertEqual(
            [r[9:] for r in output[1]],
            [
                ["128000", "2", "3", "129600", "2", "3"],
                ["235200", "2", "3", "235200", "2", "3"],
                ["508800", "2", "3", "", "", ""],
                [""] * 6,
            ],
        )
        first, equal, lower_only, beyond = [rate["arms"] for rate in body.rates]
        lo = first["opus_floor"]
        hi = first["opus_ceil"]
        self.assertEqual((lo["encoded_bps"], hi["encoded_bps"]), (128000, 129600))
        for x, y in zip(lo["moments"], hi["moments"], strict=True):
            if x["view"] == "side":
                self.assertGreater(x["syy"], 0)
                self.assertAlmostEqual(y["syy"] / x["syy"], (129600 / 128000) ** 2)
            else:
                self.assertEqual(x["syy"], 0)
        self.assertIs(equal["opus_floor"], equal["opus_ceil"])
        self.assertEqual(lower_only["opus_floor"]["encoded_bps"], 508800)
        self.assertIsNone(lower_only["opus_ceil"])
        self.assertIsNone(beyond["opus_floor"])
        self.assertIsNone(beyond["opus_ceil"])

    def test_cli_writes_new_sidecar_and_keeps_48k_actual_rate(self) -> None:
        frames = 200
        native = frames * 240 - 96
        marker = 6000 + 100
        with tempfile.TemporaryDirectory() as work:
            folder = Path(work)
            clip, plan, output = [
                folder / name for name in ("source.s24le", "plan.json", "body.json")
            ]
            clip.write_bytes(impulse(native + 137, marker, -(2**21), 2**21))
            plan_file(plan, 48000, (6000,))
            (folder / "160.s24le").write_bytes(impulse(native, marker, -(2**21), 2**21))
            (folder / "opus.s24le").write_bytes(
                impulse(native + 96, marker, -(2**20), 2**20)
            )

            with (
                patch("measure_music.tempfile.TemporaryDirectory") as temporary,
                patch(
                    "sys.argv",
                    [
                        "measure_music",
                        "--model",
                        "model",
                        "--rates",
                        "160",
                        "--opus",
                        "--body-sidecar",
                        str(plan),
                        str(output),
                        str(clip),
                    ],
                ),
                patch(
                    "measure_music.subprocess.run",
                    return_value=subprocess.CompletedProcess(
                        [], 0, stdout="160,163200,1,1,1,1\n"
                    ),
                ),
                patch("measure_music.wav", side_effect=["ref-mono", "ref-stereo"]),
                patch("measure_music.external_scores", return_value=["2", "3"]),
                patch(
                    "measure_music.opus_reference",
                    return_value=(folder / "opus.s24le", 161600),
                ) as opus,
                patch("sys.stdout", new_callable=io.StringIO) as stdout,
            ):
                temporary.return_value.__enter__.return_value = folder
                main()
            self.assertEqual(opus.call_args.args[2:], (163200, native))
            self.assertTrue(stdout.getvalue().splitlines()[-1].endswith(",161600,2,3"))
            doc = json.loads(output.read_text())
            self.assertEqual(
                (doc["schema"], doc["native_rate"], doc["bits"]), (1, 48000, 24)
            )
            (case,) = doc["clips"]
            self.assertEqual(case["id"], "C0")
            self.assertEqual(case["comparison_samples"], native)
            self.assertEqual(case["bodies"][0]["start"], 6000)
            (row,) = case["rates"]
            self.assertEqual(set(row["arms"]), {"lhdc", "opus"})
            arm = row["arms"]["opus"]
            self.assertEqual(
                (arm["requested_bps"], arm["encoded_bps"]), (163200, 161600)
            )
            for m in arm["moments"]:
                self.assertTrue(math.isclose(m["sse"], 0.25 * m["sxx"], rel_tol=1e-12))
            prior = output.read_bytes()
            with self.assertRaises(FileExistsError):
                write_sidecar(output, 48000, 24, [])
            self.assertEqual(output.read_bytes(), prior)

    def test_validation_precedes_encode_and_output(self) -> None:
        with tempfile.TemporaryDirectory() as work:
            folder = Path(work)
            plan, output, clip = [
                folder / name for name in ("plan.json", "out.json", "clip")
            ]
            clip.write_bytes(bytes(44880 * 6))
            plan_file(plan, 44100, (4411, 4409))
            with self.assertRaisesRegex(ValueError, "clip count"):
                load_plan(plan, output, 44100, 1)
            with self.assertRaisesRegex(ValueError, "sample rate"):
                load_plan(plan, output, 48000, 2)
            with self.assertRaisesRegex(ValueError, "new file"):
                load_plan(plan, plan, 44100, 2)
            for bad in (True, -1, 4411.0):
                changed = json.loads(plan.read_text())
                changed["clips"][0]["bodies"][0]["start"] = bad
                wrong = folder / "wrong.json"
                wrong.write_text(json.dumps(changed))
                with (
                    self.subTest(bad=bad),
                    self.assertRaisesRegex(ValueError, "sample index"),
                ):
                    load_plan(wrong, output, 44100, 2)
            plan_file(plan, 44100, (4411, 1))
            _, body = [BodyCapture(x) for x in load_plan(plan, output, 44100, 2)]
            with (
                patch("measure_music.subprocess.run") as cargo,
                self.assertRaisesRegex(ValueError, "outside the scoring interval"),
            ):
                measure(
                    clip,
                    folder,
                    Path("model"),
                    "visqol",
                    "peaq",
                    44100,
                    True,
                    body=body,
                )
            cargo.assert_not_called()
            self.assertFalse(output.exists())

            with (
                patch(
                    "sys.argv",
                    [
                        "measure_music",
                        "--model",
                        "model",
                        "--sample-rate",
                        "44100",
                        "--opus",
                        "--body-sidecar",
                        str(plan),
                        str(output),
                        str(clip),
                        str(clip),
                    ],
                ),
                patch(
                    "measure_music.measure",
                    side_effect=[[], ValueError("later clip failed")],
                ) as run,
                patch("sys.stdout"),
                self.assertRaisesRegex(ValueError, "later clip failed"),
            ):
                main()
            self.assertEqual(run.call_count, 2)
            self.assertFalse(output.exists())
