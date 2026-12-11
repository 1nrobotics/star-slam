"""Minimal ROS1 bag v2.0 index reader/writer.

Used to build a "slim" bag from a remote bag by downloading only the chunks
that contain selected topics (HTTP Range), copying them verbatim, and writing
a fresh index. Chunk payloads are never re-encoded, so message bytes and
connection md5sums are preserved exactly.

Format reference: http://wiki.ros.org/Bags/Format/2.0
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field

MAGIC = b"#ROSBAG V2.0\n"
BAG_HEADER_PAD = 4096  # bag header record: header + data padded to this size
BAG_HEADER_RECORD_LEN = BAG_HEADER_PAD + 8  # plus the two uint32 length fields

OP_MSG_DATA = 0x02
OP_BAG_HEADER = 0x03
OP_INDEX_DATA = 0x04
OP_CHUNK = 0x05
OP_CHUNK_INFO = 0x06
OP_CONNECTION = 0x07


def parse_fields(buf: bytes, off: int = 0, end: int | None = None) -> dict[str, bytes]:
    end = len(buf) if end is None else end
    fields = {}
    while off < end:
        (flen,) = struct.unpack_from("<I", buf, off)
        off += 4
        key, val = buf[off:off + flen].split(b"=", 1)
        fields[key.decode()] = val
        off += flen
    return fields


def encode_fields(fields: dict[str, bytes]) -> bytes:
    out = b""
    for key, val in fields.items():
        item = key.encode() + b"=" + val
        out += struct.pack("<I", len(item)) + item
    return out


def iter_records(buf: bytes, off: int = 0, end: int | None = None):
    """Yield (header_fields, data_offset, data_len, record_end) for complete records."""
    end = len(buf) if end is None else end
    while off + 4 <= end:
        (hlen,) = struct.unpack_from("<I", buf, off)
        hstart = off + 4
        if hstart + hlen + 4 > end:
            return
        header = parse_fields(buf, hstart, hstart + hlen)
        (dlen,) = struct.unpack_from("<I", buf, hstart + hlen)
        dstart = hstart + hlen + 4
        if dstart + dlen > end:
            return
        yield header, dstart, dlen, dstart + dlen
        off = dstart + dlen


def encode_record(header: dict[str, bytes], data: bytes) -> bytes:
    h = encode_fields(header)
    return struct.pack("<I", len(h)) + h + struct.pack("<I", len(data)) + data


def _time(v: bytes) -> float:
    sec, nsec = struct.unpack("<II", v)
    return sec + nsec * 1e-9


@dataclass
class BagHeader:
    index_pos: int
    conn_count: int
    chunk_count: int


@dataclass
class Connection:
    conn: int
    topic: str
    raw_header: dict[str, bytes]  # record header (op, conn, topic)
    raw_data: bytes               # connection header (type, md5sum, definition...)

    @property
    def msgtype(self) -> str:
        return parse_fields(self.raw_data).get("type", b"").decode()


@dataclass
class ChunkInfo:
    chunk_pos: int
    start_time: float
    end_time: float
    counts: dict[int, int] = field(default_factory=dict)  # conn id -> message count
    raw_header: dict[str, bytes] = field(default_factory=dict, repr=False)


def parse_bag_header(head: bytes) -> BagHeader:
    if not head.startswith(MAGIC):
        raise ValueError("not a ROS bag v2.0 file")
    for header, _, _, _ in iter_records(head, len(MAGIC)):
        if header["op"][0] != OP_BAG_HEADER:
            raise ValueError("first record is not a bag header")
        return BagHeader(
            index_pos=struct.unpack("<Q", header["index_pos"])[0],
            conn_count=struct.unpack("<I", header["conn_count"])[0],
            chunk_count=struct.unpack("<I", header["chunk_count"])[0],
        )
    raise ValueError("truncated bag header")


def parse_index(tail: bytes) -> tuple[list[Connection], list[ChunkInfo]]:
    """Parse the index section (bytes from index_pos to EOF)."""
    conns, chunks = [], []
    for header, doff, dlen, _ in iter_records(tail):
        op = header["op"][0]
        if op == OP_CONNECTION:
            conns.append(Connection(
                conn=struct.unpack("<I", header["conn"])[0],
                topic=header["topic"].decode(),
                raw_header=header,
                raw_data=tail[doff:doff + dlen],
            ))
        elif op == OP_CHUNK_INFO:
            counts = {}
            for i in range(struct.unpack("<I", header["count"])[0]):
                cid, cnt = struct.unpack_from("<II", tail, doff + 8 * i)
                counts[cid] = cnt
            chunks.append(ChunkInfo(
                chunk_pos=struct.unpack("<Q", header["chunk_pos"])[0],
                start_time=_time(header["start_time"]),
                end_time=_time(header["end_time"]),
                counts=counts,
                raw_header=header,
            ))
    chunks.sort(key=lambda c: c.chunk_pos)
    return conns, chunks


def chunk_spans(chunks: list[ChunkInfo], index_pos: int) -> list[tuple[int, int]]:
    """Byte span [start, end) of each chunk including its trailing index-data records."""
    starts = [c.chunk_pos for c in chunks]
    return list(zip(starts, starts[1:] + [index_pos]))


def select_chunks(chunks, conns, topics=None, t_start=None, t_end=None) -> list[int]:
    """Indices of chunks holding any of `topics` and overlapping [t_start, t_end]."""
    wanted = None if topics is None else {c.conn for c in conns if c.topic in set(topics)}
    sel = []
    for i, ch in enumerate(chunks):
        if wanted is not None and not wanted.intersection(ch.counts):
            continue
        if t_start is not None and ch.end_time < t_start:
            continue
        if t_end is not None and ch.start_time > t_end:
            continue
        sel.append(i)
    return sel


def build_header_record(index_pos: int, conn_count: int, chunk_count: int) -> bytes:
    header = {
        "op": bytes([OP_BAG_HEADER]),
        "index_pos": struct.pack("<Q", index_pos),
        "conn_count": struct.pack("<I", conn_count),
        "chunk_count": struct.pack("<I", chunk_count),
    }
    h = encode_fields(header)
    pad = BAG_HEADER_PAD - len(h)
    return struct.pack("<I", len(h)) + h + struct.pack("<I", pad) + b" " * pad


def build_index(conns: list[Connection], chunks: list[ChunkInfo], new_positions: list[int]) -> bytes:
    out = b""
    for c in conns:
        out += encode_record(c.raw_header, c.raw_data)
    for ch, pos in zip(chunks, new_positions):
        header = dict(ch.raw_header)
        header["chunk_pos"] = struct.pack("<Q", pos)
        data = b"".join(struct.pack("<II", cid, cnt) for cid, cnt in ch.counts.items())
        out += encode_record(header, data)
    return out
