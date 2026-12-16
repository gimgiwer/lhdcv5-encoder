"""Optional regression tests for the FFmpeg/libopus comparison."""

import argparse
import csv
import io
import math
import shutil
import subprocess
import tempfile
import unittest
import wave
from pathlib import Path
from unittest.mock import patch

from measure_music import (
    common_48k_samples,
    main,
    measure,
    opus_bracket,
    opus_reference,
    parse_rates,
    resample_441,
    truncate_to_s16,
    wav,
)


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

    def test_opus_columns_are_rate_specific(self):
        for rate, prefixes in (
            (48000, ("opus",)),
            (44100, ("opus_floor", "opus_ceil")),
        ):
            with (
                self.subTest(rate=rate),
                patch(
                    "sys.argv",
                    [
                        "measure_music",
                        "--model",
                        "model",
                        "--sample-rate",
                        str(rate),
                        "--opus",
                        "clip",
                    ],
                ),
                patch("measure_music.measure", return_value=[]),
                patch("sys.stdout", new_callable=io.StringIO) as stdout,
            ):
                main()
                (header,) = csv.reader(io.StringIO(stdout.getvalue()))
                self.assertEqual(len(header), 9 + 3 * len(prefixes))
                self.assertEqual(
                    header[9:],
                    [
                        f"{p}_{field}"
                        for p in prefixes
                        for field in ("encoded_bps", "visqol_mono", "peaq_stereo")
                    ],
                )

    def test_vbr20_cli_is_additive_and_requires_cbr_flag(self):
        for rate in (44100, 48000):
            snapshots = []
            for flags in ([], ["--opus"], ["--opus", "--opus-vbr20"]):
                with (
                    patch(
                        "sys.argv",
                        [
                            "measure_music",
                            "--model",
                            "model",
                            "--sample-rate",
                            str(rate),
                            *flags,
                            "clip",
                        ],
                    ),
                    patch("measure_music.measure", return_value=[]) as measure,
                    patch("sys.stdout", new_callable=io.StringIO) as stdout,
                ):
                    main()
                    snapshots.append(stdout.getvalue().encode())
                    self.assertEqual(
                        measure.call_args.kwargs.get("compare_vbr20"),
                        True if len(flags) == 2 else None,
                    )
            assert all(row.endswith(b"\r\n") for row in snapshots)
            self.assertTrue(snapshots[1].startswith(snapshots[0][:-2] + b",opus"))
            self.assertTrue(
                snapshots[2].startswith(snapshots[1][:-2] + b",opus_vbr20_status,")
            )
            self.assertTrue(
                snapshots[2].endswith(
                    b",opus_vbr20_visqol_mono,opus_vbr20_peaq_stereo\r\n"
                )
            )
        with (
            patch(
                "sys.argv",
                ["measure_music", "--model", "model", "--opus-vbr20", "clip"],
            ),
            patch("sys.stderr", new_callable=io.StringIO) as stderr,
            self.assertRaises(SystemExit),
        ):
            main()
        self.assertIn("--opus-vbr20 requires --opus", stderr.getvalue())

    def test_vbr20_keeps_native_source_prefix_and_old_scores(self):
        from opus_vbr20 import FIELDS, Comparison

        for rate, frames in ((44100, 185), (48000, 202)):
            native = frames * 240 - 96
            score_extent = common_48k_samples(native) if rate == 44100 else native
            input_extent = score_extent if rate == 44100 else frames * 240
            with tempfile.TemporaryDirectory() as work:
                folder = Path(work)
                clip = folder / "test.s24le"
                clip.write_bytes(bytes((frames * 240 + 37) * 6))
                (folder / "160.s24le").write_bytes(bytes(native * 6))
                with (
                    patch(
                        "measure_music.subprocess.run",
                        return_value=subprocess.CompletedProcess(
                            [], 0, stdout="160,163200,1,1,1,1\n"
                        ),
                    ),
                    patch("measure_music.resample_441"),
                    patch("measure_music.wav", return_value="ref"),
                    patch(
                        "measure_music.external_scores", return_value=["2", "3"]
                    ) as score,
                    patch(
                        "measure_music.opus_reference",
                        return_value=(Path("cbr"), 163200),
                    ) as cbr,
                    patch(
                        "opus_vbr20.compare", return_value=Comparison("unmatched")
                    ) as vbr,
                ):
                    rows = []
                    for enabled in (False, True):
                        rows.extend(
                            measure(
                                clip,
                                folder,
                                Path("model"),
                                "visqol",
                                "peaq",
                                rate,
                                True,
                                rates=(160,),
                                compare_vbr20=enabled,
                            )
                        )
                    vbr.assert_called_once_with(
                        folder / "reference-48k.s24le" if rate == 44100 else clip,
                        folder,
                        163200,
                        input_extent,
                        512000,
                    )
                    self.assertEqual(cbr.call_count, 2)
                    self.assertTrue(
                        all(
                            call.args[3:5] == (score_extent, 48000)
                            for call in score.call_args_list
                        )
                    )
                    self.assertEqual(rows[1][: len(rows[0])], rows[0])
                    self.assertEqual(
                        rows[1][len(rows[0]) :],
                        ["unmatched", "0", *([""] * len(FIELDS))],
                    )

    def test_opus_bracket(self):
        self.assertEqual(opus_bracket(149_940), (148_800, 150_400))
        self.assertEqual(opus_bracket(320_000), (320_000, 320_000))
        self.assertEqual(opus_bracket(511_999), (510_400, 512_000))
        self.assertEqual(opus_bracket(512_001), (None, None))
        with patch("measure_music.OPUS_MAX_BPS", 510_000):
            self.assertEqual(opus_bracket(509_100), (508_800, None))

    def test_44100_measure_uses_common_domain_and_dedupes(self):
        frames = 184 * 240
        native = frames - 96
        common = common_48k_samples(native)
        with tempfile.TemporaryDirectory() as work:
            folder = Path(work)
            clip = folder / "test.s24le"
            clip.write_bytes(bytes((frames + 97) * 6))
            for kbps in (147, 233, 600):
                (folder / f"{kbps}.s24le").write_bytes(bytes(native * 6))
            csv_result = "147,149940,1,1,1,1\n233,235200,1,1,1,1\n600,602700,1,1,1,1\n"

            def pretend_opus(source, directory, bps, samples):
                self.assertEqual(source, folder / "reference-48k.s24le")
                self.assertEqual(directory, folder)
                self.assertEqual(samples + 96, common)
                return directory / "opus.s24le", bps

            with (
                patch(
                    "measure_music.subprocess.run",
                    return_value=subprocess.CompletedProcess([], 0, stdout=csv_result),
                ),
                patch("measure_music.resample_441") as resample,
                patch(
                    "measure_music.wav", side_effect=["ref-mono", "ref-stereo"]
                ) as wave_out,
                patch(
                    "measure_music.external_scores", return_value=["2", "3"]
                ) as score,
                patch("measure_music.opus_reference", side_effect=pretend_opus) as opus,
            ):
                rows = measure(
                    clip,
                    folder,
                    Path("model"),
                    "visqol",
                    "peaq",
                    44100,
                    True,
                    bits=16,
                    rates=(147, 233, 600),
                )

            self.assertEqual(
                [x.args[2] for x in opus.call_args_list], [148800, 150400, 235200]
            )
            self.assertEqual(
                [r[9:] for r in rows],
                [
                    ["148800", "2", "3", "150400", "2", "3"],
                    ["235200", "2", "3", "235200", "2", "3"],
                    [""] * 6,
                ],
            )
            self.assertEqual(
                resample.call_args_list[0].args[0],
                folder / "reference-s16-in-s24.s24le",
            )
            self.assertEqual(len(resample.call_args_list), 4)
            self.assertTrue(
                all(x.args[-2:] == (native, common) for x in resample.call_args_list)
            )
            self.assertTrue(
                all(x.args[-2:] == (common, 48000) for x in wave_out.call_args_list)
            )
            self.assertTrue(
                all(x.args[3:5] == (common, 48000) for x in score.call_args_list)
            )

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
            for expected in [163_200, 502_400, 512_000]:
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

    @unittest.skipUnless(has_libopus(), "FFmpeg with libopus and ffprobe required")
    def test_44100_opus_alignment_after_common_resample_and_trim(self):
        native = 64 * 240 - 96
        common = common_48k_samples(native)
        self.assertGreater(native * 160 // 147 - common, 0)
        markers = (147 * 36, 147 * 42, 147 * 51)
        amplitudes = (
            (3_110_271, -1_410_513),
            (-2_940_913, 994_105),
            (1_744_446, -2_212_808),
        )
        raw = bytearray((native + 133) * 6)
        for t, stereo in zip(markers, amplitudes, strict=True):
            raw[6 * t : 6 * (t + 1)] = b"".join(
                x.to_bytes(3, "little", signed=True) for x in stereo
            )

        def sample(data, t, ch, depth):
            i = depth * (2 * t + ch)
            return int.from_bytes(data[i : i + depth], "little", signed=True)

        def check_onsets(pcm, trim, depth):
            for onset, stereo in zip(markers, amplitudes, strict=True):
                t = onset * 160 // 147 - trim
                for ch, level in enumerate(stereo):
                    with self.subTest(onset=onset, channel=ch, trim=trim, depth=depth):
                        # Check each signed peak, not just output length.
                        k = max(
                            range(t - 120, t + 121),
                            key=lambda k: abs(sample(pcm, k, ch, depth)),
                        )
                        self.assertEqual(k, t)
                        self.assertGreater(sample(pcm, k, ch, depth) * level, 0)

        with tempfile.TemporaryDirectory() as work:
            folder = Path(work)
            source, s16, ref, lh = (
                folder / f"{name}.s24le" for name in ("source", "s16", "ref", "lh")
            )
            source.write_bytes(raw)
            truncate_to_s16(source, s16)
            lh_source = folder / "lh-input.s24le"
            lh_source.write_bytes(s16.read_bytes()[: native * 6])
            resample_441(s16, ref, native, common)
            resample_441(lh_source, lh, native, common)
            self.assertEqual(ref.read_bytes(), lh.read_bytes())
            self.assertEqual(len(ref.read_bytes()), common * 6)
            check_onsets(ref.read_bytes(), 0, 3)
            for target in opus_bracket(149_940):
                assert target is not None
                dec, actual = opus_reference(ref, folder, target, common - 96)
                self.assertEqual(actual, target)
                check_onsets(dec.read_bytes(), 0, 3)
                for name, pcm in (("ref", ref), ("opus", dec)):
                    wav_path = wav(pcm, folder, name, 2, common, 48000)
                    with wave.open(wav_path, "rb") as wf:
                        self.assertEqual(wf.getframerate(), 48000)
                        self.assertEqual(wf.getnframes(), common - 9600)
                        check_onsets(wf.readframes(wf.getnframes()), 4800, 2)
