"""Livox CustomMsg definitions (driver v1 and v2) and PointCloud2 -> CustomMsg conversion.

The v1 (livox_ros_driver) and v2 (livox_ros_driver2) messages have identical
fields, so converting between them is a pure type rename: the serialized
bytes are unchanged (and the ROS1 md5sum is identical too).
"""
from __future__ import annotations

import struct

import numpy as np
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

V1 = "livox_ros_driver/msg/CustomMsg"
V2 = "livox_ros_driver2/msg/CustomMsg"

# Verbatim from livox_ros_driver/msg (comments stripped); v2 has the same fields.
CUSTOM_POINT = """
uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
"""
CUSTOM_MSG = """
std_msgs/Header header
uint64 timebase
uint32 point_num
uint8 lidar_id
uint8[3] rsvd
{pkg}/CustomPoint[] points
"""

# ROS1 wire layout of one CustomPoint (packed, little endian).
POINT_DTYPE = np.dtype([("offset_time", "<u4"), ("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                        ("reflectivity", "u1"), ("tag", "u1"), ("line", "u1")])
assert POINT_DTYPE.itemsize == 19


def livox_types(pkg: str) -> dict:
    types = {}
    types.update(get_types_from_msg(CUSTOM_POINT, f"{pkg}/msg/CustomPoint"))
    types.update(get_types_from_msg(CUSTOM_MSG.format(pkg=pkg), f"{pkg}/msg/CustomMsg"))
    return types


def typestore(ros2: bool):
    """Default typestore (Noetic or Humble) plus both Livox driver message sets."""
    ts = get_typestore(Stores.ROS2_HUMBLE if ros2 else Stores.ROS1_NOETIC)
    ts.register(livox_types("livox_ros_driver"))
    ts.register(livox_types("livox_ros_driver2"))
    return ts


def other_version(msgtype: str) -> str:
    return {V1: V2, V2: V1}[msgtype]


# --- PointCloud2 -> CustomMsg -------------------------------------------------

_PC2_NP = {1: "i1", 2: "u1", 3: "<i2", 4: "<u2", 5: "<i4", 6: "<u4", 7: "<f4", 8: "<f8"}
TIME_UNITS = {"s": 1e9, "ms": 1e6, "us": 1e3, "ns": 1.0}


def pc2_fields(msg) -> np.ndarray:
    """Decode a sensor_msgs/PointCloud2 into a structured numpy array."""
    if msg.is_bigendian:
        raise ValueError("big-endian PointCloud2 is not supported")
    names, formats, offsets = [], [], []
    for f in msg.fields:
        if f.count != 1:
            raise ValueError(f"field {f.name} has count {f.count}")
        names.append(f.name)
        formats.append(_PC2_NP[f.datatype])
        offsets.append(f.offset)
    dt = np.dtype({"names": names, "formats": formats, "offsets": offsets, "itemsize": msg.point_step})
    n = msg.width * msg.height
    return np.frombuffer(np.asarray(msg.data, dtype=np.uint8).tobytes(), dtype=dt, count=n)


def pc2_to_custom_ros1(msg, time_field: str = "offset_time", time_unit: str = "ns",
                       drop_invalid: bool = False, lidar_id: int = 0) -> bytes:
    """Serialize a PointCloud2 (with per-point time) as a ROS1 Livox CustomMsg.

    Per-point time is relative to header.stamp, scaled to ns by `time_unit`.
    `timebase` is header.stamp in ns. Missing `tag`/`line` fields become 0,
    intensity is clipped to [0, 255] as reflectivity. Points are sorted by time
    (FAST_LIO takes the last point as the scan end).
    """
    pts = pc2_fields(msg)
    names = pts.dtype.names
    if time_field not in names:
        raise ValueError(f"PointCloud2 has no per-point time field {time_field!r}; fields: {names}")
    t_ns = np.round(pts[time_field].astype(np.float64) * TIME_UNITS[time_unit])
    if np.any(t_ns < 0) or np.any(t_ns > np.iinfo(np.uint32).max):
        raise ValueError("per-point time out of uint32 ns range (wrong time_unit?)")
    out = np.zeros(len(pts), dtype=POINT_DTYPE)
    out["offset_time"] = t_ns.astype(np.uint32)
    for k in ("x", "y", "z"):
        out[k] = pts[k]
    if "intensity" in names:
        out["reflectivity"] = np.clip(np.round(pts["intensity"]), 0, 255).astype(np.uint8)
    if "reflectivity" in names:
        out["reflectivity"] = pts["reflectivity"]
    for k in ("tag", "line"):
        if k in names:
            out[k] = pts[k].astype(np.uint8)
    if drop_invalid:
        ok = np.isfinite(out["x"]) & np.isfinite(out["y"]) & np.isfinite(out["z"])
        ok &= (out["x"] != 0) | (out["y"] != 0) | (out["z"] != 0)
        out = out[ok]
    out = out[np.argsort(out["offset_time"], kind="stable")]

    h = msg.header
    frame = h.frame_id.encode()
    stamp_ns = h.stamp.sec * 1_000_000_000 + h.stamp.nanosec
    seq = getattr(h, "seq", 0)
    buf = struct.pack("<III", seq, h.stamp.sec, h.stamp.nanosec)
    buf += struct.pack("<I", len(frame)) + frame
    buf += struct.pack("<QIB3sI", stamp_ns, len(out), lidar_id, b"\0\0\0", len(out))
    return buf + out.tobytes()


def merge_custom_ros1(raws: list[bytes]) -> bytes:
    """Consecutive ROS1 CustomMsg as one scan: header and timebase of the first, every point's
    time relative to the first header stamp. What the driver sends with a lower `publish_freq`."""
    parsed = [custom_points_ros1(r) for r in raws]
    h0 = parsed[0][0]
    t0 = h0["sec"] * 1_000_000_000 + h0["nanosec"]
    out = []
    for h, pts in parsed:
        pts = pts.copy()
        dt = h["sec"] * 1_000_000_000 + h["nanosec"] - t0 + pts["offset_time"].astype(np.int64)
        if len(dt) and (dt.min() < 0 or dt.max() > np.iinfo(np.uint32).max):
            raise ValueError("scans to merge are not in time order or too far apart")
        pts["offset_time"] = dt.astype(np.uint32)
        out.append(pts)
    out = np.concatenate(out)
    frame = h0["frame_id"].encode()
    buf = struct.pack("<III", h0["seq"], h0["sec"], h0["nanosec"])
    buf += struct.pack("<I", len(frame)) + frame
    buf += struct.pack("<QIB3sI", h0["timebase"], len(out), h0["lidar_id"], b"\0\0\0", len(out))
    return buf + out.tobytes()


def custom_points_ros1(raw: bytes) -> tuple[dict, np.ndarray]:
    """Parse ROS1 CustomMsg bytes into (header info, points array). Used by tests/tools."""
    seq, sec, nsec, flen = struct.unpack_from("<IIII", raw, 0)
    p = 16
    frame = bytes(raw[p:p + flen]).decode()
    p += flen
    timebase, point_num, lidar_id, _rsvd, n = struct.unpack_from("<QIB3sI", raw, p)
    p += 8 + 4 + 1 + 3 + 4
    pts = np.frombuffer(raw, dtype=POINT_DTYPE, count=n, offset=p)
    return dict(seq=seq, sec=sec, nanosec=nsec, frame_id=frame, timebase=timebase,
                point_num=point_num, lidar_id=lidar_id), pts
