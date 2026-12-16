"""Measure a separate 20 ms libopus audio/VBR reference."""

from __future__ import annotations

import re
import subprocess
from collections import Counter
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
from fractions import Fraction
from threading import Event, Timer
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from pathlib import Path
    from typing import IO

CLOCK = 48_000
FRAME = 960
# FFmpeg's libopus packet buffer for a single coupled stream.
MAX_PACKET_BYTES = 1275 * 6 + 7
# A full ffprobe hex+ASCII dump of one such packet fits on one flat-writer line.
MAX_PROBE_LINE = 64 * 1024
FIELDS = (
    "status",
    "attempts",
    "first_bps",
    "requested_bps",
    "encoded_bps",
    "gap_bps",
    "packet_count",
    "packet_bytes_total",
    "packet_min_bytes",
    "packet_p50_bytes",
    "packet_p95_bytes",
    "packet_max_bytes",
    "silk_packets",
    "hybrid_packets",
    "celt_packets",
    "stereo_packets",
    "pre_skip_samples",
    "end_discard_samples",
    "input_samples",
    "clip_payload_bps",
)
PACKET_LINE = re.compile(r"packets\.packet\.(\d+)\.(.+)")
STREAM_LINE = re.compile(r"streams\.stream\.0\.(.+)")
SIDE_FIELD = re.compile(
    r"side_data_list\.side_data\.\d+\.(skip_samples|discard_padding)"
)
TOC_START = re.compile(r'"\\n00000000: +([0-9a-fA-F]{2})([0-9a-fA-F]{2})?')


def packet_info(toc: int, second: int | None) -> tuple[int, str, bool]:
    """Return coded duration in 48 kHz samples, mode, and stereo TOC bit."""
    config = toc >> 3
    if config < 12:
        samples, mode = (480, 960, 1920, 2880)[config & 3], "silk"
    elif config < 16:
        samples, mode = (480, 960)[config & 1], "hybrid"
    else:
        samples, mode = (120, 240, 480, 960)[config & 3], "celt"
    code = toc & 3
    count = 1 if code == 0 else 2 if code in (1, 2) else (second or 0) & 63
    if not count or count * samples > 5760:
        raise ValueError("Invalid Opus TOC frame count")
    return count * samples, mode, bool(toc & 4)


@dataclass(frozen=True)
class Packet:
    pts: int
    duration: int
    size: int
    pre_skip: int | None
    discard: int
    mode: str
    stereo: bool


def parse_packet(fields: dict[str, str]) -> Packet:
    try:
        match = TOC_START.match(fields["data"])
        if match is None:
            raise ValueError("Missing Opus TOC in ffprobe packet data")
        toc, second = match.groups()
        coded, mode, stereo = packet_info(
            int(toc, 16), int(second, 16) if second else None
        )
        if coded != FRAME:
            raise ValueError(f"Expected 960 coded Opus samples, got {coded}")
        if int(fields["stream_index"]) != 0:
            raise ValueError("Unexpected Opus packet stream index")
        return Packet(
            *(int(fields[key].strip('"')) for key in ("pts", "duration", "size")),
            int(fields["skip_samples"]) if "skip_samples" in fields else None,
            int(fields.get("discard_padding", "0")),
            mode,
            stereo,
        )
    except KeyError as err:
        raise ValueError(f"Missing ffprobe packet field {err}") from err


@dataclass(frozen=True)
class Stats:
    packets: int
    payload_bytes: int
    min_bytes: int
    p50_bytes: int
    p95_bytes: int
    max_bytes: int
    silk: int
    hybrid: int
    celt: int
    stereo: int
    pre_skip: int
    discard: int
    samples: int

    @property
    def encoded_bps(self) -> Fraction:
        return Fraction(self.payload_bytes * 8 * CLOCK, FRAME * self.packets)

    @property
    def clip_payload_bps(self) -> Fraction:
        return Fraction(self.payload_bytes * 8 * CLOCK, self.samples)


def packet_rows(lines: Iterable[str], stream: dict[str, str]) -> Iterator[Packet]:
    current = -1
    fields: dict[str, str] = {}
    for line in lines:
        key, sep, value = line.rstrip("\r\n").partition("=")
        if not sep:
            raise ValueError("Invalid flat ffprobe output")
        if match := PACKET_LINE.fullmatch(key):
            index, field = match.groups()
            i = int(index)
            if i != current:
                if i != current + 1:
                    raise ValueError("Unexpected ffprobe packet order")
                if fields:
                    yield parse_packet(fields)
                current, fields = i, {}
            if side := SIDE_FIELD.fullmatch(field):
                field = side[1]
            if field in {
                "pts",
                "size",
                "duration",
                "stream_index",
                "data",
                "skip_samples",
                "discard_padding",
            }:
                if field in fields:
                    raise ValueError(f"Duplicate ffprobe packet field {field}")
                fields[field] = value
        elif header := STREAM_LINE.fullmatch(key):
            field = header[1]
            # Older flat writers may include these nested annotations even when suppressed.
            if field.startswith(("disposition.", "tags.")):
                continue
            if field in stream:
                raise ValueError(f"Duplicate ffprobe stream field {field}")
            stream[field] = value.strip('"')
        else:
            raise ValueError("Unexpected ffprobe stream or section")
    if fields:
        yield parse_packet(fields)


def summarize(lines: Iterable[str], samples: int) -> Stats:
    stream: dict[str, str] = {}
    sizes: Counter[int] = Counter()
    modes: Counter[str] = Counter()
    count = payload = stereo = pre_skip = discard = 0
    for p in packet_rows(lines, stream):
        if not count:
            if p.pre_skip is None:
                raise ValueError("Missing Opus first packet pre-skip metadata")
            pre_skip = p.pre_skip
        if not 0 <= pre_skip < FRAME or (count and p.pre_skip):
            raise ValueError("Invalid Opus pre-skip")
        if (
            discard
            or not 0 <= p.discard < FRAME
            or p.duration != FRAME - p.discard
            or p.pts != count * FRAME - pre_skip
        ):
            raise ValueError("Invalid Opus packet timeline or end trim")
        if not 0 < p.size <= MAX_PACKET_BYTES:
            raise ValueError("Invalid Opus packet byte count")
        discard = p.discard
        count += 1
        if FRAME * (count - 1) >= samples + pre_skip:
            raise ValueError("Too many Opus packets for this input extent")
        payload += p.size
        stereo += p.stereo
        sizes[p.size] += 1
        modes[p.mode] += 1
    if stream != {
        "index": "0",
        "codec_name": "opus",
        "sample_rate": str(CLOCK),
        "channels": "2",
        "time_base": "1/48000",
    }:
        raise ValueError("Expected one 48 kHz stereo Opus stream")
    if not count or count * FRAME - pre_skip - discard != samples:
        raise ValueError("Opus coded duration and trims do not match source extent")

    def rank(percent: int) -> int:
        remaining = (percent * count + 99) // 100
        for size, n in sorted(sizes.items()):
            remaining -= n
            if remaining <= 0:
                return size
        raise AssertionError("Invalid packet size histogram")

    return Stats(
        count,
        payload,
        min(sizes),
        rank(50),
        rank(95),
        max(sizes),
        modes["silk"],
        modes["hybrid"],
        modes["celt"],
        stereo,
        pre_skip,
        discard,
        samples,
    )


def bounded_lines(pipe: IO[bytes]) -> Iterator[str]:
    while data := pipe.readline(MAX_PROBE_LINE + 1):
        if len(data) > MAX_PROBE_LINE:
            raise ValueError("ffprobe Opus packet metadata exceeded one 64 KiB line")
        yield data.decode("ascii")


def probe(stream: Path, samples: int) -> Stats:
    command = [
        "ffprobe",
        "-v",
        "error",
        "-show_packets",
        "-show_streams",
        "-show_data",
        "-show_entries",
        (
            "packet=stream_index,pts,duration,size,data:"
            "packet_side_data=skip_samples,discard_padding:"
            "stream=index,codec_name,sample_rate,channels,time_base:stream_tags=:stream_disposition="
        ),
        "-of",
        "flat",
        str(stream),
    ]
    with subprocess.Popen(command, stdout=subprocess.PIPE) as process:
        assert process.stdout is not None
        expired = Event()

        def expire() -> None:
            expired.set()
            process.kill()

        timer = Timer(60, expire)
        timer.daemon = True
        timer.start()
        try:
            stats = summarize(bounded_lines(process.stdout), samples)
            status = process.wait()
        except BaseException:
            process.kill()
            if expired.is_set():
                raise subprocess.TimeoutExpired(command, 60) from None
            raise
        finally:
            timer.cancel()
        if expired.is_set():
            raise subprocess.TimeoutExpired(command, 60)
        if status:
            raise subprocess.CalledProcessError(status, command)
        return stats


FFMPEG = ("ffmpeg", "-nostdin", "-loglevel", "error", "-y")


def encode(source: Path, stream: Path, bps: int, samples: int) -> Stats:
    subprocess.run(
        [
            *FFMPEG,
            "-f",
            "s24le",
            "-ar",
            str(CLOCK),
            "-ac",
            "2",
            "-i",
            str(source),
            "-af",
            f"atrim=end_sample={samples}",
            "-c:a",
            "libopus",
            "-b:a",
            str(bps),
            "-sample_fmt",
            "flt",
            "-application",
            "audio",
            "-compression_level",
            "10",
            "-frame_duration",
            "20",
            "-vbr",
            "on",
            "-mapping_family",
            "0",
            "-packet_loss",
            "0",
            "-fec",
            "0",
            str(stream),
        ],
        check=True,
        timeout=120,
    )
    return probe(stream, samples)


def validate_decoded_size(size: int, samples: int) -> None:
    if size != samples * 6:
        raise ValueError("Decoded Opus VBR length differs after pre-skip/end trim")


def decode_selected(path: Path, decoded: Path, samples: int) -> Path:
    subprocess.run(
        [*FFMPEG, "-i", str(path), "-c:a", "pcm_s24le", "-f", "s24le", str(decoded)],
        check=True,
        timeout=120,
    )
    validate_decoded_size(decoded.stat().st_size, samples)
    return decoded


@dataclass(frozen=True)
class Comparison:
    status: str
    attempts: int = 0
    first_bps: Fraction | None = None
    requested_bps: int | None = None
    stats: Stats | None = None
    gap_bps: Fraction | None = None
    decoded: Path | None = None

    def csv_fields(self) -> list[str]:
        if self.stats is None:
            return [self.status, str(self.attempts), *([""] * (len(FIELDS) - 2))]
        assert self.first_bps is not None and self.gap_bps is not None
        stats = self.stats
        return [
            self.status,
            str(self.attempts),
            f"{float(self.first_bps):.3f}",
            str(self.requested_bps),
            f"{float(stats.encoded_bps):.3f}",
            f"{float(self.gap_bps):.3f}",
            *map(
                str,
                (
                    stats.packets,
                    stats.payload_bytes,
                    stats.min_bytes,
                    stats.p50_bytes,
                    stats.p95_bytes,
                    stats.max_bytes,
                    stats.silk,
                    stats.hybrid,
                    stats.celt,
                    stats.stereo,
                    stats.pre_skip,
                    stats.discard,
                    stats.samples,
                ),
            ),
            f"{float(stats.clip_payload_bps):.3f}",
        ]


def compare(
    source: Path, folder: Path, target: int, samples: int, limit: int
) -> Comparison:
    if target > limit:
        return Comparison("above_opus_target_cap")
    if target < 500 or samples <= 0:
        raise ValueError("Invalid practical Opus VBR target or source extent")
    tolerance = max(1600, Fraction(3 * target, 100))
    path = folder / "reference-vbr20-0.opus"
    stats = encode(source, path, target, samples)
    first = stats.encoded_bps
    wanted, attempts = target, 1
    if abs(first - target) > tolerance:
        # Measure one bounded correction; do not assume monotonically increasing rates.
        corrected = Fraction(target * target, first) + Fraction(1, 2)
        lower, upper = max(500, (4 * target + 4) // 5), min(limit, 6 * target // 5)
        request = max(lower, min(upper, int(corrected)))
        if request != target:
            extension = folder / "reference-vbr20-1.opus"
            alternate = encode(source, extension, request, samples)
            attempts += 1
            if abs(alternate.encoded_bps - target) < abs(first - target):
                wanted, path, stats = request, extension, alternate
    gap = stats.encoded_bps - target
    if abs(gap) > tolerance:
        return Comparison("unmatched", attempts, first, wanted, stats, gap)
    decoded = decode_selected(path, folder / "opus-vbr20.s24le", samples)
    return Comparison("within_tolerance", attempts, first, wanted, stats, gap, decoded)
