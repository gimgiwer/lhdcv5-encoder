"""Fixed-packet accounting and rate-only selection tests."""

import io
import subprocess
import unittest
from fractions import Fraction
from pathlib import Path
from unittest.mock import patch

from opus_vbr20 import (
    FIELDS,
    MAX_PROBE_LINE,
    Stats,
    bounded_lines,
    compare,
    encode,
    packet_info,
    summarize,
)

STREAM = [
    "streams.stream.0.index=0",
    'streams.stream.0.codec_name="opus"',
    'streams.stream.0.sample_rate="48000"',
    "streams.stream.0.channels=2",
    'streams.stream.0.time_base="1/48000"',
]


def fixture() -> list[str]:
    rows = []
    for i, size in enumerate((240, 420, 360, 600)):
        prefix = f"packets.packet.{i}."
        rows.extend(
            [
                f"{prefix}stream_index=0",
                f"{prefix}pts={960 * i - 312}",
                f"{prefix}duration={912 if i == 3 else 960}",
                f'{prefix}size="{size}"',
                rf'{prefix}data="\n00000000: fc89 00ab                                ....\n"',
            ]
        )
        if i in (0, 3):
            rows.append(
                f"{prefix}side_data_list.side_data.0.skip_samples={312 * (i == 0)}"
            )
            rows.append(
                f"{prefix}side_data_list.side_data.0.discard_padding={48 * (i == 3)}"
            )
    return [*rows, *STREAM]


def stats_at(rate: int) -> Stats:
    return Stats(4, rate // 100, 240, 360, 600, 600, 0, 0, 4, 4, 312, 48, 3480)


class OpusVbr20Test(unittest.TestCase):
    def test_exact_coded_rate_distribution_and_trimmed_clip_cost(self):
        actual = summarize(iter(fixture()), 3480)
        self.assertEqual(actual, stats_at(162000))
        self.assertEqual(actual.encoded_bps, 162000)
        self.assertEqual(actual.encoded_bps - 164640, -2640)
        self.assertEqual(actual.clip_payload_bps, Fraction(5_184_000, 29))
        self.assertNotEqual(actual.encoded_bps, actual.clip_payload_bps)

    def test_duration_is_from_toc_even_at_eos(self):
        for toc, second, result in (
            (12, None, (960, "silk", True)),
            (104, None, (960, "hybrid", False)),
            (241, None, (960, "celt", False)),
            (235, 4, (960, "celt", False)),
            (252, None, (960, "celt", True)),
        ):
            with self.subTest(toc=toc):
                self.assertEqual(packet_info(toc, second), result)
        for second in (None, 0, 63):
            with self.assertRaises(ValueError):
                packet_info(255, second)
        self.assertRaisesRegex(
            ValueError,
            "480 coded|got 480",
            summarize,
            (
                r.replace("fc89", "f489")
                if r.startswith("packets.packet.3.data")
                else r
                for r in fixture()
            ),
            3480,
        )

    def test_timing_and_bounds_fail_closed(self):
        for find, replace in (
            ("pts=-312", "pts=-311"),
            ("duration=960", "duration=959"),
            ("discard_padding=48", "discard_padding=47"),
            ('size="420"', 'size="99999"'),
            ("skip_samples=312", "skip_samples=0"),
            ("packets.packet.1.", "packets.packet.5."),
        ):
            with self.subTest(find=find), self.assertRaises(ValueError):
                summarize((r.replace(find, replace) for r in fixture()), 3480)
        with self.assertRaisesRegex(ValueError, "source extent|Too many"):
            summarize(fixture(), 3481)
        with self.assertRaisesRegex(ValueError, "64 KiB"):
            list(bounded_lines(io.BytesIO(b"x" * (MAX_PROBE_LINE + 1))))
        self.assertEqual(list(bounded_lines(io.BytesIO(b"pts=-312\n"))), ["pts=-312\n"])

    def test_flat_stream_annotations_do_not_replace_required_fields(self):
        rows = fixture()
        expected = summarize(rows, 3480)
        annotations = [
            'streams.stream.0.tags.encoder="Lavc/libopus"',
            "streams.stream.0.disposition.default=0",
        ]
        self.assertEqual(summarize(rows + annotations, 3480), expected)
        for malformed in (
            rows + ['streams.stream.1.codec_name="opus"'],
            rows + ['streams.stream.0.arbitrary_field="opus"'],
            [r for r in rows if r != "streams.stream.0.index=0"] + annotations,
            [r.replace("stream_index=0", "stream_index=1") for r in rows],
        ):
            with self.assertRaises(ValueError):
                summarize(malformed, 3480)

    def test_missing_first_skip_does_not_assume_zero(self):
        lines = [
            (r.rsplit("=", 1)[0] + "=" + str(int(r.rsplit("=", 1)[1]) + 312))
            if ".pts=" in r
            else r
            for r in fixture()
            if not r.endswith("skip_samples=312")
        ]
        # With missing skip interpreted as zero, the entire timeline and length match.
        with self.assertRaisesRegex(ValueError, "pre-skip metadata"):
            summarize(lines, 3792)

    def test_unsafe_to_treat_rate_as_monotone(self):
        with (
            patch(
                "opus_vbr20.encode", side_effect=[stats_at(187000), stats_at(193000)]
            ) as enc,
            patch("opus_vbr20.subprocess.run") as decode,
        ):
            result = compare(Path("s"), Path("w"), 163200, 3480, 512000)
        correct = (2 * 163200**2 + 187000) // (2 * 187000)
        self.assertEqual([x.args[2] for x in enc.call_args_list], [163200, correct])
        self.assertEqual(result.status, "unmatched")
        self.assertEqual(result.requested_bps, 163200)
        self.assertEqual(result.first_bps, 187000)
        self.assertEqual(result.gap_bps, 23800)
        self.assertEqual(len(result.csv_fields()), len(FIELDS))
        self.assertIsNone(result.decoded)
        decode.assert_not_called()
        with patch(
            "opus_vbr20.encode", side_effect=[stats_at(180000), stats_at(146400)]
        ):
            tied = compare(Path("s"), Path("w"), 163200, 3480, 512000)
        self.assertEqual(tied.requested_bps, 163200)

    def test_selected_stream_is_decoded_once_and_length_checked(self):
        with (
            patch(
                "opus_vbr20.encode", side_effect=[stats_at(180000), stats_at(164000)]
            ) as enc,
            patch("opus_vbr20.subprocess.run") as decode,
            patch("pathlib.Path.stat") as stat,
        ):
            stat.return_value.st_size = 3480 * 6
            result = compare(Path("s"), Path("w"), 163200, 3480, 512000)
        self.assertEqual(result.status, "within_tolerance")
        wanted = enc.call_args_list[-1].args[2]
        self.assertEqual(result.requested_bps, wanted)
        decode.assert_called_once()
        self.assertEqual(
            Path(decode.call_args.args[0][decode.call_args.args[0].index("-i") + 1]),
            Path("w/reference-vbr20-1.opus"),
        )
        self.assertEqual(result.gap_bps, 800)
        for count, fails in ((3480, False), (3479, True)):
            with (
                self.subTest(count=count),
                patch("opus_vbr20.encode", return_value=stats_at(163200)) as enc,
                patch("opus_vbr20.subprocess.run"),
                patch("pathlib.Path.stat") as stat,
            ):
                stat.return_value.st_size = count * 6
                if fails:
                    with self.assertRaisesRegex(ValueError, "length"):
                        compare(Path("s"), Path("w"), 163200, 3480, 512000)
                else:
                    self.assertEqual(
                        compare(Path("s"), Path("w"), 163200, 3480, 512000).attempts, 1
                    )
                enc.assert_called_once()

    def test_over_cap_null_encodes_nothing(self):
        with patch("opus_vbr20.encode") as enc:
            result = compare(Path("s"), Path("w"), 512001, 3480, 512000)
        enc.assert_not_called()
        self.assertIsNone(result.decoded)
        self.assertEqual(
            result.csv_fields(),
            ["above_opus_target_cap", "0", *([""] * (len(FIELDS) - 2))],
        )

    def test_encode_uses_explicit_float_rate_and_profile(self):
        with (
            patch(
                "opus_vbr20.subprocess.run",
                return_value=subprocess.CompletedProcess([], 0),
            ) as run,
            patch("opus_vbr20.probe", return_value=stats_at(162000)) as probe,
        ):
            encode(Path("s"), Path("v.opus"), 164640, 3480)
        args = run.call_args.args[0]
        for option, value in (
            ("-b:a", "164640"),
            ("-frame_duration", "20"),
            ("-vbr", "on"),
            ("-application", "audio"),
            ("-sample_fmt", "flt"),
            ("-af", "atrim=end_sample=3480"),
        ):
            self.assertEqual(args[args.index(option) + 1], value)
        probe.assert_called_once_with(Path("v.opus"), 3480)
