"""A small, dependency-free reader for the MCAP files `ros2 bag record -s mcap` writes.

Why not the `mcap` package: the bridge's venv on the Jetson does not have it
(checked 2026-11-16: numpy 2.2.6, pydantic, paho -- no mcap, no zstandard),
and nothing is pip-installed on the device by hand. What a survey needs from a
bag is small: the raw bytes of every message on two topics, in the order they
were recorded. MCAP (https://mcap.dev/spec) is a flat sequence of
`opcode u8, length u64, content` records, with messages either at the top
level or inside Chunk records. This reads them front to back.

`make_reader(handle).iter_messages(topics=[...])` matches the subset of
`mcap.reader.make_reader` that `map_prep/survey_bag.py` uses, so the vendored
reader runs unchanged on top of it (see map_prep/__init__.py).

What it handles:
  - chunks with no compression (what rosbag2 Humble wrote on rover-jetson:
    the 2026-11-09 bags' metadata says compression_format "" and no chunk
    names a compressor), and lz4 / zstd chunks when the `lz4` / `zstandard`
    module happens to be importable -- otherwise a clear error naming it;
  - a file cut short (a recorder killed without SIGINT never writes the
    summary or footer): reading stops at the last whole record, and
    `truncated` says so. A record cut in half is never parsed.

What it does not do: CRC checks, the summary index, or time-ordering across
chunks. rosbag2 writes messages in arrival order, which is the order a survey
needs (survey_bag.Trajectory sorts its poses by stamp anyway).
"""
from __future__ import annotations

import os
import re
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import BinaryIO, Dict, Iterable, Iterator, List, Optional, Tuple

MAGIC = b"\x89MCAP0\r\n"

OP_HEADER = 0x01
OP_FOOTER = 0x02
OP_SCHEMA = 0x03
OP_CHANNEL = 0x04
OP_MESSAGE = 0x05
OP_CHUNK = 0x06
OP_STATISTICS = 0x0B
OP_DATA_END = 0x0F

# A record longer than this is a corrupt length field, not a record: rosbag2
# chunks are ~1 MB, and the largest single message in a survey (a 1080p JPEG
# from the optional camera bag) is well under 1 MB.
MAX_RECORD_BYTES = 1 << 30


class McapError(ValueError):
    """The file is not an MCAP this reader can read."""


@dataclass(frozen=True)
class Schema:
    id: int
    name: str
    encoding: str
    data: bytes


@dataclass(frozen=True)
class Channel:
    id: int
    schema_id: int
    topic: str
    message_encoding: str


@dataclass(frozen=True)
class Message:
    channel_id: int
    sequence: int
    log_time: int
    publish_time: int
    data: bytes


def _string(buf: memoryview, off: int) -> Tuple[str, int]:
    (n,) = struct.unpack_from("<I", buf, off)
    off += 4
    return bytes(buf[off:off + n]).decode("utf-8"), off + n


def _decompress(compression: str, data: bytes, size: int) -> bytes:
    if compression == "":
        return data
    if compression == "lz4":
        try:
            import lz4.frame  # type: ignore[import-not-found]
        except ImportError:
            raise McapError("this bag's chunks are lz4-compressed and the lz4 module is not "
                            "installed; record without compression (the rosbag2 default) or "
                            "install lz4") from None
        return lz4.frame.decompress(data)
    if compression == "zstd":
        try:
            import zstandard  # type: ignore[import-not-found]
        except ImportError:
            raise McapError("this bag's chunks are zstd-compressed and the zstandard module is "
                            "not installed; record without compression (the rosbag2 default) "
                            "or install zstandard") from None
        return zstandard.ZstdDecompressor().decompress(data, max_output_size=size)
    raise McapError("unknown chunk compression {!r}".format(compression))


class Reader:
    """Front-to-back reader over an open binary file."""

    def __init__(self, handle: BinaryIO):
        self.handle = handle
        self.schemas: Dict[int, Schema] = {}
        self.channels: Dict[int, Channel] = {}
        self.truncated = False
        self.bytes_read = 0

    def _records(self) -> Iterator[Tuple[int, memoryview]]:
        """(opcode, content) of each top-level record."""
        handle = self.handle
        magic = handle.read(len(MAGIC))
        if magic != MAGIC:
            raise McapError("not an MCAP file (starts {!r})".format(magic[:8]))
        self.bytes_read = len(MAGIC)
        while True:
            head = handle.read(9)
            if len(head) == 0:
                self.truncated = True          # no footer: the recorder was killed
                return
            if len(head) < 9:
                if head[:len(MAGIC)] != MAGIC[:len(head)]:
                    self.truncated = True
                return                          # the trailing magic, or a cut record
            opcode, length = struct.unpack("<BQ", head)
            if opcode == MAGIC[0] and head[:8] == MAGIC[:8]:
                return                          # trailing magic
            if length > MAX_RECORD_BYTES:
                raise McapError("record of {} bytes at offset {}: corrupt file".format(
                    length, self.bytes_read))
            content = handle.read(length)
            if len(content) < length:
                self.truncated = True           # cut mid-record: never parse half of one
                return
            self.bytes_read += 9 + length
            yield opcode, memoryview(content)
            if opcode == OP_FOOTER:
                return

    def _inner(self, chunk: memoryview) -> Iterator[Tuple[int, memoryview]]:
        off = 8 + 8                                         # message start / end time
        (size,) = struct.unpack_from("<Q", chunk, off)
        off += 8 + 4                                        # uncompressed size, crc
        compression, off = _string(chunk, off)
        (n,) = struct.unpack_from("<Q", chunk, off)
        off += 8
        records = _decompress(compression, bytes(chunk[off:off + n]), size)
        view = memoryview(records)
        pos = 0
        while pos + 9 <= len(view):
            opcode, length = struct.unpack_from("<BQ", view, pos)
            pos += 9
            if pos + length > len(view):
                raise McapError("a record overruns its chunk: corrupt file")
            yield opcode, view[pos:pos + length]
            pos += length

    def _note(self, opcode: int, content: memoryview) -> None:
        if opcode == OP_SCHEMA:
            (sid,) = struct.unpack_from("<H", content, 0)
            name, off = _string(content, 2)
            encoding, off = _string(content, off)
            (n,) = struct.unpack_from("<I", content, off)
            self.schemas[sid] = Schema(sid, name, encoding, bytes(content[off + 4:off + 4 + n]))
        elif opcode == OP_CHANNEL:
            cid, sid = struct.unpack_from("<HH", content, 0)
            topic, off = _string(content, 4)
            encoding, off = _string(content, off)
            self.channels[cid] = Channel(cid, sid, topic, encoding)

    def iter_messages(self, topics: Optional[Iterable[str]] = None
                      ) -> Iterator[Tuple[Optional[Schema], Channel, Message]]:
        """(schema, channel, message) for every message on `topics` (all when
        None), in file order."""
        wanted = None if topics is None else set(topics)

        def flat() -> Iterator[Tuple[int, memoryview]]:
            for opcode, content in self._records():
                if opcode == OP_CHUNK:
                    yield from self._inner(content)
                elif opcode == OP_DATA_END:
                    return
                else:
                    yield opcode, content

        for opcode, content in flat():
            if opcode in (OP_SCHEMA, OP_CHANNEL):
                self._note(opcode, content)
            elif opcode == OP_MESSAGE:
                cid, seq, log_time, publish_time = struct.unpack_from("<HIQQ", content, 0)
                channel = self.channels.get(cid)
                if channel is None:
                    raise McapError("a message on channel {} before that channel was "
                                    "declared".format(cid))
                if wanted is not None and channel.topic not in wanted:
                    continue
                yield (self.schemas.get(channel.schema_id), channel,
                       Message(cid, seq, log_time, publish_time, bytes(content[22:])))


def make_reader(handle: BinaryIO) -> Reader:
    """The `mcap.reader.make_reader` entry point survey_bag.py calls."""
    return Reader(handle)


# --------------------------------------------------------------------------
# finding a bag, and how many messages it holds
# --------------------------------------------------------------------------

def bag_files(bag: Path) -> List[Path]:
    """The .mcap file(s) of a rosbag2 bag: the file itself, or the *.mcap files
    in a bag directory in split order (name_0.mcap, name_1.mcap, ...)."""
    bag = Path(bag)
    if bag.is_file():
        return [bag]
    if not bag.is_dir():
        raise McapError("{} is neither a bag directory nor an .mcap file".format(bag))

    def order(path: Path):
        found = re.search(r"_(\d+)\.mcap$", path.name)
        return (int(found.group(1)) if found else 0, path.name)

    files = sorted(bag.glob("*.mcap"), key=order)
    if not files:
        raise McapError("{} holds no .mcap file".format(bag))
    return files


def metadata_counts(bag: Path) -> Dict[str, int]:
    """{topic: message_count} from a bag directory's metadata.yaml, which
    rosbag2 writes when it stops cleanly; {} when there is none.

    Hand-parsed (PyYAML is not in the bridge venv's requirements for the
    bridge itself): every `name:` line under topics_with_message_count is
    followed, a few lines later, by its own `message_count:`."""
    meta = Path(bag) / "metadata.yaml" if Path(bag).is_dir() else Path(bag).parent / "metadata.yaml"
    if not meta.is_file():
        return {}
    counts: Dict[str, int] = {}
    topic = None
    for line in meta.read_text(encoding="utf-8", errors="replace").splitlines():
        stripped = line.strip()
        if stripped.startswith("name:"):
            topic = stripped[5:].strip().strip("\"'")
        elif stripped.startswith("message_count:") and topic is not None:
            try:
                counts[topic] = int(stripped.split(":", 1)[1])
            except ValueError:
                pass
            topic = None
    return counts


def metadata_duration_s(bag: Path) -> Optional[float]:
    """The bag's length in seconds from metadata.yaml (`duration: nanoseconds:`),
    or None when there is no metadata.yaml or it has no duration."""
    meta = Path(bag) / "metadata.yaml" if Path(bag).is_dir() else Path(bag).parent / "metadata.yaml"
    if not meta.is_file():
        return None
    in_duration = False
    for line in meta.read_text(encoding="utf-8", errors="replace").splitlines():
        stripped = line.strip()
        if stripped == "duration:":
            in_duration = True
        elif in_duration and stripped.startswith("nanoseconds:"):
            try:
                return int(stripped.split(":", 1)[1]) / 1e9
            except ValueError:
                return None
        elif in_duration and stripped:
            in_duration = False
    return None


def count_messages(path: Path, topic: str) -> Tuple[int, Optional[int], Optional[int]]:
    """(messages on `topic`, first and last log_time ns), by reading the file:
    for a bag whose recorder never wrote metadata.yaml."""
    n, first, last = 0, None, None
    with open(path, "rb") as handle:
        for _schema, _channel, message in Reader(handle).iter_messages(topics=[topic]):
            n += 1
            first = message.log_time if first is None else first
            last = message.log_time
    return n, first, last


def total_bytes(bag: Path) -> int:
    return sum(os.path.getsize(p) for p in bag_files(bag))


# --------------------------------------------------------------------------
# writing (loop_closure.py's corrected /Odometry)
# --------------------------------------------------------------------------

def _w_string(text: str) -> bytes:
    raw = text.encode("utf-8")
    return struct.pack("<I", len(raw)) + raw


def _w_record(opcode: int, content: bytes) -> bytes:
    return struct.pack("<BQ", opcode, len(content)) + content


def write_messages(path: Path, topic: str, schema_name: str,
                   messages: Iterable[Tuple[int, bytes]]) -> int:
    """An unchunked MCAP of one topic: (log_time ns, CDR bytes) in order, as
    `ros2 bag record -s mcap` would name it (profile ros2, ros2msg schema
    with no text, cdr), with no summary section. This reader and the `mcap`
    package (1.x, checked 2026-12-15) read it; `ros2 bag play` has not been
    tried on one. Writes
    to a temporary name and renames, so a reader never sees half a file.
    Returns the number of messages."""
    path = Path(path)
    tmp = path.with_name(path.name + ".tmp")
    count = 0
    with open(tmp, "wb") as out:
        out.write(MAGIC)
        out.write(_w_record(OP_HEADER, _w_string("ros2") + _w_string("survey_pipeline")))
        out.write(_w_record(OP_SCHEMA, struct.pack("<H", 1) + _w_string(schema_name)
                            + _w_string("ros2msg") + struct.pack("<I", 0)))
        out.write(_w_record(OP_CHANNEL, struct.pack("<HH", 1, 1) + _w_string(topic)
                            + _w_string("cdr") + struct.pack("<I", 0)))
        for log_time, data in messages:
            count += 1
            out.write(_w_record(OP_MESSAGE, struct.pack("<HIQQ", 1, count, log_time, log_time)
                                + bytes(data)))
        out.write(_w_record(OP_DATA_END, struct.pack("<I", 0)))
        out.write(_w_record(OP_FOOTER, struct.pack("<QQI", 0, 0, 0)))
        out.write(MAGIC)
    os.replace(tmp, path)
    return count


def write_metadata(bag_dir: Path, file_name: str, topic: str, type_name: str, count: int,
                   start_ns: int, duration_ns: int) -> None:
    """The rosbag2 metadata.yaml beside a bag written by write_messages(), with
    what metadata_counts() / metadata_duration_s() read."""
    text = "\n".join([
        "rosbag2_bagfile_information:", "  version: 5", "  storage_identifier: mcap",
        "  duration:", "    nanoseconds: {}".format(int(duration_ns)),
        "  starting_time:", "    nanoseconds_since_epoch: {}".format(int(start_ns)),
        "  message_count: {}".format(count), "  topics_with_message_count:",
        "    - topic_metadata:", "        name: {}".format(topic),
        "        type: {}".format(type_name), "        serialization_format: cdr",
        "        offered_qos_profiles: \"\"", "      message_count: {}".format(count),
        "  compression_format: \"\"", "  compression_mode: \"\"",
        "  relative_file_paths:", "    - {}".format(file_name), ""])
    (Path(bag_dir) / "metadata.yaml").write_text(text, encoding="utf-8")


# --------------------------------------------------------------------------
# the bag's start: ONE definition (tail recovery, 2026-12-15)
# --------------------------------------------------------------------------
#
# A window's seconds count from the bag's start, and the console turns a time
# on the survey's axis into bag seconds with the ORIGINAL take's
# path_t0_bag_s -- so the rebuild that cuts the window (rebuild.scan_window)
# and the take that publishes the offset (replay.bag_clock) must agree on it
# to the nanosecond. It is the earliest log_time of any message on any topic,
# which is what the MCAP summary's Statistics record holds as
# message_start_time. Never metadata.yaml's starting_time: rosbag2 can write
# it differently, and it is not what the file holds.

_FOOTER_BYTES = 9 + 20          # opcode + length + (summary_start, summary_offset_start, crc)
START_SCAN_MESSAGES = 2000


def statistics_start_time(path: Path) -> Optional[int]:
    """message_start_time from the summary's Statistics record (ns), read from
    the end of the file; None when the file has no summary, no Statistics,
    or no messages (a recorder killed mid-survey writes no summary)."""
    try:
        with open(path, "rb") as handle:
            handle.seek(0, os.SEEK_END)
            size = handle.tell()
            if size < len(MAGIC) * 2 + _FOOTER_BYTES:
                return None
            handle.seek(size - len(MAGIC) - _FOOTER_BYTES)
            tail = handle.read(_FOOTER_BYTES + len(MAGIC))
            if tail[-len(MAGIC):] != MAGIC:
                return None
            opcode, length = struct.unpack_from("<BQ", tail, 0)
            if opcode != OP_FOOTER or length != 20:
                return None
            (summary_start,) = struct.unpack_from("<Q", tail, 9)
            footer_at = size - len(MAGIC) - _FOOTER_BYTES
            if not len(MAGIC) < summary_start < footer_at:
                return None
            handle.seek(summary_start)
            summary = handle.read(footer_at - summary_start)
    except OSError:
        return None
    pos = 0
    while pos + 9 <= len(summary):
        opcode, length = struct.unpack_from("<BQ", summary, pos)
        pos += 9
        if pos + length > len(summary):
            return None
        if opcode == OP_STATISTICS and length >= 42:
            # message_count u64, schema_count u16, channel_count u32,
            # attachment_count u32, metadata_count u32, chunk_count u32,
            # message_start_time u64, message_end_time u64, ...
            (count,) = struct.unpack_from("<Q", summary, pos)
            (start,) = struct.unpack_from("<Q", summary, pos + 26)
            return int(start) if count > 0 else None
        pos += length
    return None


def bag_start_ns(path: Path) -> Optional[int]:
    """The bag's start (ns): the earliest log_time on any topic. The summary's
    Statistics when the file has one, else the earliest among its first
    START_SCAN_MESSAGES messages (rosbag2 writes in arrival order, so the
    earliest is at the front). None for a file with no messages."""
    start = statistics_start_time(path)
    if start is not None:
        return start
    first: Optional[int] = None
    with open(path, "rb") as handle:
        for n, (_s, _c, message) in enumerate(Reader(handle).iter_messages()):
            first = message.log_time if first is None else min(first, message.log_time)
            if n + 1 >= START_SCAN_MESSAGES:
                break
    return first
