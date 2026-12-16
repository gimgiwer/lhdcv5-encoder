"""Optional regression tests for the FFmpeg/libopus comparison."""

import math
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from measure_music import main, opus_reference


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
