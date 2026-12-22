"""Resumable parallel HTTP Range downloads, full or slim (selected chunks only)."""
from __future__ import annotations

import hashlib
import json
import os
import time
import urllib.request
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

from . import rosbag1

SEGMENT = 64 << 20  # bytes per range request


def http_range(url: str, start: int, end: int, retries: int = 5, headers: dict | None = None) -> bytes:
    """Fetch bytes [start, end) of `url` (http(s) or file://)."""
    if url.startswith("file://"):
        with open(url[len("file://"):], "rb") as f:
            f.seek(start)
            return f.read(end - start)
    for attempt in range(retries):
        try:
            req = urllib.request.Request(url, headers={**(headers or {}), "Range": f"bytes={start}-{end - 1}"})
            with urllib.request.urlopen(req, timeout=120) as r:
                if r.status != 206:
                    raise IOError(f"server ignored Range request (HTTP {r.status})")
                data = r.read()
            if len(data) != end - start:
                raise IOError(f"short read {len(data)} != {end - start}")
            return data
        except Exception:
            if attempt == retries - 1:
                raise
            time.sleep(2 ** attempt)
    raise AssertionError


def copy_ranges(url: str, out: Path, size: int, plan: list[tuple[int, int, int]],
                prefix: bytes = b"", suffix: bytes = b"", workers: int = 8,
                headers: dict | None = None) -> None:
    """Assemble `out` (total `size` bytes) from remote ranges.

    `plan` items are (src_start, src_end, dst_offset). `prefix` is written at 0 and
    `suffix` at the end. Progress is kept in `<out>.part.json` so an interrupted
    download resumes; the file is renamed into place only when complete.
    """
    part = out.with_name(out.name + ".part")
    state_file = out.with_name(out.name + ".part.json")
    tasks = []
    for s, e, d in plan:
        for off in range(s, e, SEGMENT):
            tasks.append((off, min(off + SEGMENT, e), d + off - s))
    done = set()
    if part.exists() and state_file.exists():
        done = {tuple(x) for x in json.loads(state_file.read_text())}
    else:
        with open(part, "wb") as f:
            f.truncate(size)
    todo = [t for t in tasks if t not in done]
    total = sum(e - s for s, e, _ in tasks)
    have = total - sum(e - s for s, e, _ in todo)
    session, t0 = 0, time.time()

    with open(part, "r+b") as f, ThreadPoolExecutor(workers) as pool:
        futs = {pool.submit(http_range, url, s, e, headers=headers): (s, e, d) for s, e, d in todo}
        for fut in as_completed(futs):
            s, e, d = futs[fut]
            data = fut.result()
            f.seek(d)
            f.write(data)
            done.add((s, e, d))
            have += e - s
            session += e - s
            state_file.write_text(json.dumps(sorted(done)))
            rate = session / max(time.time() - t0, 1e-3)
            print(f"\r  {have / 1e9:6.2f}/{total / 1e9:.2f} GB  {rate / 1e6:6.1f} MB/s", end="", flush=True)
        f.seek(0)
        f.write(prefix)
        f.seek(size - len(suffix))
        f.write(suffix)
    print()
    part.rename(out)
    state_file.unlink()


def sha256sum(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while chunk := f.read(16 << 20):
            h.update(chunk)
    return h.hexdigest()


def fetch_full(url: str, out: Path, size: int, sha256: str | None = None, headers: dict | None = None) -> None:
    copy_ranges(url, out, size, [(0, size, 0)], headers=headers)
    if sha256:
        got = sha256sum(out)
        if got != sha256:
            raise IOError(f"sha256 mismatch for {out}: {got} != {sha256}")


def fetch_slim(url: str, out: Path, size: int, topics, t_start=None, t_end=None,
               relative: bool = False) -> dict:
    """Write a valid ROS1 bag holding only chunks with `topics` (and in the time window).

    With `relative`, t_start/t_end are seconds after the first chunk's start time.

    Returns a summary dict (also written next to the bag as <name>.slim.json).
    """
    head = http_range(url, 0, len(rosbag1.MAGIC) + rosbag1.BAG_HEADER_RECORD_LEN)
    bh = rosbag1.parse_bag_header(head)
    conns, chunks = rosbag1.parse_index(http_range(url, bh.index_pos, size))
    spans = rosbag1.chunk_spans(chunks, bh.index_pos)
    if relative:
        t0 = min(c.start_time for c in chunks)
        t_start = None if t_start is None else t0 + t_start
        t_end = None if t_end is None else t0 + t_end
    sel = rosbag1.select_chunks(chunks, conns, topics, t_start, t_end)
    if not sel:
        raise ValueError("no chunks match the requested topics/time window")

    # Lay out selected chunk spans back to back, merging source-contiguous runs.
    plan, positions = [], []
    dst = len(rosbag1.MAGIC) + rosbag1.BAG_HEADER_RECORD_LEN
    for i in sel:
        s, e = spans[i]
        positions.append(dst)
        if plan and plan[-1][1] == s and plan[-1][2] + (plan[-1][1] - plan[-1][0]) == dst:
            plan[-1] = (plan[-1][0], e, plan[-1][2])
        else:
            plan.append((s, e, dst))
        dst += e - s
    sel_chunks = [chunks[i] for i in sel]
    used = set().union(*(c.counts for c in sel_chunks))
    sel_conns = [c for c in conns if c.conn in used]
    index = rosbag1.build_index(sel_conns, sel_chunks, positions)
    prefix = rosbag1.MAGIC + rosbag1.build_header_record(dst, len(sel_conns), len(sel_chunks))
    copy_ranges(url, out, dst + len(index), plan, prefix=prefix, suffix=index)

    summary = {
        "source": url, "source_size": size, "topics": list(topics),
        "t_start": t_start, "t_end": t_end, "chunks": len(sel), "size": dst + len(index),
        "connections": {c.topic: c.msgtype for c in sel_conns},
        "time_range": [min(c.start_time for c in sel_chunks), max(c.end_time for c in sel_chunks)],
    }
    out.with_name(out.name + ".json").write_text(json.dumps(summary, indent=2))
    return summary
