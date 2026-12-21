"""Bag rewriting: ROS1 <-> ROS2, topic/time filtering and per-message conversions.

Destination format follows the path: `*.bag` is ROS1, anything else a ROS2
bag directory (sqlite3, version 8). Message bytes are converted with
rosbags' wire-format converters, so untouched messages are copied exactly.
"""
from __future__ import annotations

import dataclasses
import shutil
from collections.abc import Sequence
from pathlib import Path

from rosbags.convert.converter import generate_message_converter
from rosbags.highlevel import AnyReader
from rosbags.rosbag1 import Writer as Writer1
from rosbags.rosbag2 import Writer as Writer2

from . import livox

IMU = "sensor_msgs/msg/Imu"
PC2 = "sensor_msgs/msg/PointCloud2"
STANDARD_GRAVITY = 9.80665


def is_ros1_path(path: Path) -> bool:
    return Path(path).suffix == ".bag"


@dataclasses.dataclass
class Options:
    include_topics: Sequence[str] | None = None
    exclude_topics: Sequence[str] = ()
    t_start: float | None = None      # bag time, seconds
    t_end: float | None = None
    relative_time: bool = False       # t_start/t_end relative to the first message
    livox: str | None = None          # "v1" | "v2": rewrite all CustomMsg to this driver version
    livox_merge: int = 1              # every N consecutive CustomMsg become one scan (30 Hz -> 10 Hz: 3)
    rename: dict[str, str] = dataclasses.field(default_factory=dict)  # topic -> new name
    pc2_to_custom: dict[str, str] = dataclasses.field(default_factory=dict)  # pc2 topic -> new topic
    pc2_time_field: str = "offset_time"
    pc2_time_unit: str = "ns"
    pc2_drop_invalid: bool = False
    imu_g_to_ms2: Sequence[str] = ()  # IMU topics whose acceleration is in g
    gravity: float = STANDARD_GRAVITY


def _imu_scale(msg, g: float):
    a = msg.linear_acceleration
    acc = dataclasses.replace(a, x=a.x * g, y=a.y * g, z=a.z * g)
    return dataclasses.replace(msg, linear_acceleration=acc)


def rewrite(src: Path, dst: Path, opts: Options = Options(), overwrite: bool = False) -> dict[str, int]:
    """Copy `src` to `dst` applying `opts`. Returns message counts per output topic."""
    src, dst = Path(src), Path(dst)
    if dst.exists():
        if not overwrite:
            raise FileExistsError(dst)
        shutil.rmtree(dst) if dst.is_dir() else dst.unlink()
    src_is2 = not is_ros1_path(src)
    dst_is2 = not is_ros1_path(dst)
    dst_ts = livox.typestore(ros2=dst_is2)
    ros1_ts = livox.typestore(ros2=False)
    target_livox = {"v1": livox.V1, "v2": livox.V2, None: None}[opts.livox]
    cache: dict = {}
    merge_cache: dict = {}
    pending: dict[int, list] = {}     # livox_merge: scans waiting for the rest of their group

    with AnyReader([src], default_typestore=livox.typestore(ros2=src_is2)) as reader:
        src_ts = reader.typestore
        for t in (livox.V1, livox.V2):  # bags may lack one of them
            if t not in src_ts.fielddefs:
                src_ts.register(livox.livox_types(t.split("/")[0]))
        writer = Writer2(dst, version=8) if dst_is2 else Writer1(dst)
        writer.open()
        try:
            conns = [c for c in reader.connections
                     if (opts.include_topics is None or c.topic in opts.include_topics
                         or c.topic in opts.pc2_to_custom)
                     and c.topic not in opts.exclude_topics]
            # Per source connection: list of (out_conn, kind, converter).
            routes: dict[int, list] = {}
            out_conns: dict[tuple[str, str], object] = {}

            def out_conn(topic, msgtype):
                key = (topic, msgtype)
                if key not in out_conns:
                    out_conns[key] = writer.add_connection(topic, msgtype, typestore=dst_ts)
                return out_conns[key]

            for c in conns:
                routes[c.id] = []
                keep = opts.include_topics is None or c.topic in opts.include_topics
                if keep:
                    dtype = c.msgtype
                    if target_livox and c.msgtype in (livox.V1, livox.V2):
                        dtype = target_livox
                    # v1/v2 share the wire format: convert bytes as the source type and
                    # only relabel the connection (avoids a per-point migration).
                    conv = generate_message_converter(src_ts, dst_ts, c.msgtype, c.msgtype, cache,
                                                      src_is2=src_is2, dst_is2=dst_is2)
                    kind = "imu" if (c.topic in opts.imu_g_to_ms2 and c.msgtype == IMU) else "copy"
                    if opts.livox_merge > 1 and c.msgtype in (livox.V1, livox.V2):
                        kind = "merge"   # through ROS1 bytes, where the points are a packed array
                        conv = (generate_message_converter(src_ts, ros1_ts, c.msgtype, c.msgtype, merge_cache,
                                                           src_is2=src_is2, dst_is2=False),
                                generate_message_converter(ros1_ts, dst_ts, dtype, dtype, merge_cache,
                                                           src_is2=False, dst_is2=dst_is2))
                    routes[c.id].append((out_conn(opts.rename.get(c.topic, c.topic), dtype), kind, conv))
                if c.topic in opts.pc2_to_custom:
                    if c.msgtype != PC2:
                        raise ValueError(f"{c.topic} is {c.msgtype}, not PointCloud2")
                    dtype = target_livox or livox.V1
                    conv = generate_message_converter(ros1_ts, dst_ts, dtype, dtype, cache,
                                                      src_is2=False, dst_is2=dst_is2)
                    routes[c.id].append((out_conn(opts.pc2_to_custom[c.topic], dtype), "pc2", conv))
            missing = [t for t in opts.imu_g_to_ms2 if t not in {c.topic for c in conns}]
            if missing:
                raise ValueError(f"IMU topics not found: {missing}")

            t0 = reader.start_time * 1e-9 if opts.relative_time else 0.0
            start = None if opts.t_start is None else int((opts.t_start + t0) * 1e9)
            stop = None if opts.t_end is None else int((opts.t_end + t0) * 1e9)
            counts: dict[str, int] = {}
            for c, ts, raw in reader.messages(connections=conns, start=start, stop=stop):
                for oc, kind, conv in routes[c.id]:
                    if kind == "copy":
                        data = conv(raw)
                    elif kind == "merge":   # a group left unfinished at the end is dropped
                        group = pending.setdefault(c.id, [])
                        group.append(conv[0](raw))
                        if len(group) < opts.livox_merge:
                            continue
                        data = conv[1](livox.merge_custom_ros1(group))
                        group.clear()
                    elif kind == "imu":
                        msg = _imu_scale(reader.deserialize(raw, c.msgtype), opts.gravity)
                        data = (src_ts.serialize_cdr(msg, c.msgtype) if src_is2
                                else src_ts.serialize_ros1(msg, c.msgtype))
                        data = conv(data)
                    else:  # pc2
                        msg = reader.deserialize(raw, c.msgtype)
                        data = conv(livox.pc2_to_custom_ros1(
                            msg, opts.pc2_time_field, opts.pc2_time_unit, opts.pc2_drop_invalid))
                    writer.write(oc, ts, data)
                    counts[oc.topic] = counts.get(oc.topic, 0) + 1
        finally:
            writer.close()
    return counts
