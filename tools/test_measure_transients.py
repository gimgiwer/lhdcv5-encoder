"""Paired checks for the untrimmed LHDC test decoder output."""

import csv
import io
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


def stereo(left: int, right: int) -> bytes:
    return left.to_bytes(3, "little", signed=True) + right.to_bytes(
        3, "little", signed=True
    )


class TransientTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        work = Path(tmp.name)
        self.master = work / "source.s24le"
        self.base = work / "base" / "320.s24le"
        self.trial = work / "trial" / "320.s24le"
        self.master.write_bytes(bytes((960 + 37) * 6))
        for path in (self.base, self.trial):
            path.parent.mkdir()
            path.write_bytes(bytes(864 * 6))

    def command(self, *onsets, rate=44100, bits=24):
        return subprocess.run(
            [
                sys.executable,
                str(Path(__file__).with_name("measure_transients.py")),
                str(self.master),
                str(self.base.parent),
                str(self.trial.parent),
                "--sample-rate",
                str(rate),
                "--bits",
                str(bits),
                "--onsets",
                *map(str, onsets),
            ],
            check=False,
            capture_output=True,
            text=True,
            timeout=10,
        )

    def scores(self, *onsets, **kwargs):
        run = self.command(*onsets, **kwargs)
        self.assertEqual(run.returncode, 0, run.stderr)
        rows = list(csv.DictReader(io.StringIO(run.stdout)))
        self.assertEqual({r["kbps"] for r in rows}, {"320"})
        return {(int(r["onset"]), r["window"]): r for r in rows}

    def test_pairs_rates_by_filename(self):
        self.base.with_name("1000.s24le").write_bytes(bytes(864 * 6))
        self.trial.with_name("1000.s24le").write_bytes(stereo(-1, 1) * 864)
        run = self.command(400)
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertEqual(
            [
                (r["kbps"], r["changed"])
                for r in csv.DictReader(io.StringIO(run.stdout))
                if r["window"] == "pre4"
            ],
            [("320", "0"), ("1000", "1")],
        )

    def test_paired_outlier_survives_an_overall_improvement(self):
        # The louder event improves enough to hide the second regression in a sum.
        for path, errors in [
            (self.base, (1 << 20, 1 << 17)),
            (self.trial, (1 << 19, 1 << 18)),
        ]:
            with path.open("r+b") as f:
                for offset, e in zip((175, 687), errors):
                    f.seek(6 * offset)
                    f.write(stereo(e, -e))
        rows = self.scores(176, 688)
        first = rows[176, "pre0.5"]
        self.assertEqual(first["kbps"], "320")
        self.assertEqual(first["changed"], "1")
        self.assertEqual(rows[176, "pre2-0.5"]["changed"], "0")
        self.assertAlmostEqual(
            float(first["base_dbfs"]), 10 * math.log10(1 / (64 * 22)), places=5
        )
        self.assertEqual(first["base_dbfs"], first["base_side_dbfs"])
        self.assertAlmostEqual(float(rows[176, "pre4"]["delta_db"]), -6.0206, places=4)
        self.assertAlmostEqual(float(rows[688, "pre4"]["delta_db"]), 6.0206, places=4)
        self.assertAlmostEqual(
            float(rows[688, "pre1"]["side_delta_db"]), 6.0206, places=4
        )
        self.assertEqual(float(rows[688, "post4"]["delta_db"]), 0.0)

    def test_s16_reference_uses_signed_truncation_and_mono_cancels(self):
        self.master.write_bytes(stereo(-1, 255) * 960)
        for path in (self.base, self.trial):
            path.write_bytes(stereo(-256, 0) * 864)
        with self.trial.open("r+b") as f:
            f.seek(6 * 192)
            f.write(stereo(0, 256))
        rows = self.scores(192, rate=48000, bits=16)
        post = rows[192, "post4"]
        self.assertEqual(float(rows[192, "pre4"]["trial_dbfs"]), -math.inf)
        self.assertEqual(float(post["base_dbfs"]), -math.inf)
        self.assertAlmostEqual(
            float(post["trial_dbfs"]), 10 * math.log10(1 / (192 * 32768**2)), places=5
        )
        self.assertEqual(float(post["delta_db"]), math.inf)
        self.assertEqual(float(post["trial_side_dbfs"]), -math.inf)

    def test_equal_error_energy_does_not_hide_a_changed_channel(self):
        for path, pair in [(self.base, (-8388608, 0)), (self.trial, (0, -8388608))]:
            with path.open("r+b") as f:
                f.seek(6 * (400 - 176))
                f.write(stereo(*pair))
        rows = self.scores(400)
        early = rows[400, "pre4-2"]
        self.assertEqual(early["changed"], "1")
        self.assertEqual(rows[400, "pre2"]["changed"], "0")
        self.assertEqual(float(early["delta_db"]), 0.0)
        self.assertAlmostEqual(
            float(early["base_dbfs"]), -10 * math.log10(2 * 88), places=5
        )
        self.assertAlmostEqual(
            float(early["trial_side_dbfs"]), -10 * math.log10(4 * 88), places=5
        )

    def assert_invalid(self, message, *onsets, **kwargs):
        run = self.command(*onsets, **kwargs)
        self.assertEqual(run.returncode, 2)
        self.assertIn(message, run.stderr)

    def test_rejects_incomplete_windows_and_mismatched_exports(self):
        for onsets in [(175,), (689,), (400, 400)]:
            with self.subTest(onsets=onsets):
                self.assert_invalid("Onsets must increase", *onsets)
        self.trial.write_bytes(bytes(960 * 6))
        self.assert_invalid("864 stereo samples", 400)
        self.trial.write_bytes(stereo(1, 0) * 864)
        self.assert_invalid("Nonzero low bytes", 400, bits=16)
        self.trial.rename(self.trial.with_name("400.s24le"))
        self.assert_invalid("same nonempty bitrate grid", 400)
        self.master.write_bytes(bytes(960 * 6 + 1))
        self.assert_invalid("packed stereo", 400)


if __name__ == "__main__":
    unittest.main()
