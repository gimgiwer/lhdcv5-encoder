"""Optional regression tests for the FFmpeg/libopus comparison."""

import argparse
import math
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from measure_music import main, opus_reference, parse_rates, truncate_to_s16


def has_libopus() -> bool:
    if not shutil.which("ffmpeg") or not shutil.which("ffprobe"):
        return False
    return "libopus" in subprocess.check_output(
        ["ffmpeg", "-hide_banner", "-encoders"], text=True
    )


class MeasureMusicTest(unittest.TestCase):
    def test_cli_enables_optional_comparison(self):
        with (
            patch(
                "sys.argv", ["measure_music", "--model", "model.txt", "--opus", "clip"]
            ),
            patch("measure_music.measure", return_value=[]) as measure,
            patch("sys.stdout"),
        ):
            main()
        self.assertIs(measure.call_args.args[-1], True)

    def test_cli_preserves_order_for_a_custom_rate_grid(self):
        with (
            patch(
                "sys.argv",
                ["measure_music", "--model", "model", "--rates", "1400,64,320", "clip"],
            ),
            patch("measure_music.measure", return_value=[]) as measure,
            patch("sys.stdout"),
        ):
            main()
        self.assertEqual(measure.call_args.kwargs["rates"], (1400, 64, 320))
        for bad in ("", "63,320", "1401", "320,320", "bogus"):
            with self.subTest(bad=bad), self.assertRaises(argparse.ArgumentTypeError):
                parse_rates(bad)

    def test_s16_reference_preserves_signed_samples_across_chunks(self):
        samples = [-8_388_608, -257, -256, -1, 0, 1, 255, 256, 8_388_607] * 8000
        with tempfile.TemporaryDirectory() as work:
            folder = Path(work)
            source, output = folder / "in", folder / "out"
            source.write_bytes(
                b"".join(x.to_bytes(3, "little", signed=True) for x in samples)
            )
            truncate_to_s16(source, output)
            self.assertEqual(
                output.read_bytes(),
                b"".join(
                    ((x >> 8) * 256).to_bytes(3, "little", signed=True) for x in samples
                ),
            )

    @unittest.skipUnless(has_libopus(), "FFmpeg with libopus and ffprobe required")
    def test_opus_rate_and_delay_with_incomplete_final_frame(self):
        source_frames = 10 * 240
        onset = 720
        impulse = [0] * (source_frames + 37)
        for i in range(96):
            impulse[onset + i] = round(3_000_000 * math.cos(2 * math.pi * i / 13))
        with tempfile.TemporaryDirectory() as work:
            folder = Path(work)
            clip = folder / "test.s24le"
            clip.write_bytes(
                b"".join(x.to_bytes(3, "little", signed=True) * 2 for x in impulse)
            )
            for expected in [163_200, 502_400]:
                with self.subTest(target=expected):
                    decoded, rate = opus_reference(
                        clip, folder, expected, source_frames - 96
                    )
                    self.assertEqual(rate, expected)
                    raw = decoded.read_bytes()
                    self.assertEqual(len(raw), source_frames * 6)
                    left = [
                        int.from_bytes(raw[i : i + 3], "little", signed=True)
                        for i in range(0, len(raw), 6)
                    ]
                    lag = max(
                        range(-120, 121),
                        key=lambda d: sum(
                            impulse[i] * left[i + d] for i in range(onset, onset + 96)
                        ),
                    )
                    self.assertEqual(lag, 0)
