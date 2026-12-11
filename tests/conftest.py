"""Synthetic bags for converter tests (no network, no ROS)."""
import struct

import numpy as np
import pytest
from rosbags.rosbag1 import Writer as Writer1

from star.convert import livox

T0 = 1_700_000_000_000_000_000  # ns


def header(ts, stamp_ns, frame="livox_frame", ros1=True):
    H = ts.types["std_msgs/msg/Header"]
    T = ts.types["builtin_interfaces/msg/Time"]
    stamp = T(sec=stamp_ns // 10**9, nanosec=stamp_ns % 10**9)
    return H(seq=0, stamp=stamp, frame_id=frame) if ros1 else H(stamp=stamp, frame_id=frame)


def imu_msg(ts, stamp_ns, acc=(0.0, 0.0, 1.0), gyr=(0.01, 0.02, 0.03)):
    V = ts.types["geometry_msgs/msg/Vector3"]
    Q = ts.types["geometry_msgs/msg/Quaternion"]
    return ts.types["sensor_msgs/msg/Imu"](
        header=header(ts, stamp_ns, "livox_imu"),
        orientation=Q(x=0.0, y=0.0, z=0.0, w=0.0), orientation_covariance=np.zeros(9),
        angular_velocity=V(*gyr), angular_velocity_covariance=np.zeros(9),
        linear_acceleration=V(*acc), linear_acceleration_covariance=np.zeros(9))


def custom_ros1(stamp_ns, n=50, seed=0):
    """ROS1 bytes of a CustomMsg with `n` time-sorted random points."""
    rng = np.random.default_rng(seed)
    pts = np.zeros(n, dtype=livox.POINT_DTYPE)
    pts["offset_time"] = np.sort(rng.integers(0, 100_000_000, n))
    for k in "xyz":
        pts[k] = rng.normal(0, 10, n)
    pts["reflectivity"] = rng.integers(0, 256, n)
    pts["tag"] = rng.choice([0, 0x10, 0x20], n)
    pts["line"] = rng.integers(0, 4, n)
    frame = b"livox_frame"
    buf = struct.pack("<III", 0, stamp_ns // 10**9, stamp_ns % 10**9) + struct.pack("<I", len(frame)) + frame
    buf += struct.pack("<QIB3sI", stamp_ns, n, 0, b"\0\0\0", n)
    return buf + pts.tobytes(), pts


def pc2_msg(ts, stamp_ns, pts, time_field="offset_time", time_dtype=6, time_scale=1.0, with_tag=True):
    """PointCloud2 with x,y,z,intensity[,tag,line],<time_field>; time = offset_time ns * time_scale."""
    F = ts.types["sensor_msgs/msg/PointField"]
    fields = [("x", 7), ("y", 7), ("z", 7), ("intensity", 7)]
    if with_tag:
        fields += [("tag", 2), ("line", 2)]
    fields += [(time_field, time_dtype)]
    np_types = {2: "u1", 6: "<u4", 7: "<f4", 8: "<f8"}
    dt = np.dtype([(n, np_types[d]) for n, d in fields])
    arr = np.zeros(len(pts), dtype=dt)
    for k in "xyz":
        arr[k] = pts[k]
    arr["intensity"] = pts["reflectivity"]
    if with_tag:
        arr["tag"], arr["line"] = pts["tag"], pts["line"]
    arr[time_field] = pts["offset_time"] * time_scale
    pf = [F(name=n, offset=dt.fields[n][1], datatype=d, count=1) for n, d in fields]
    return ts.types["sensor_msgs/msg/PointCloud2"](
        header=header(ts, stamp_ns), height=1, width=len(arr), fields=pf, is_bigendian=False,
        point_step=dt.itemsize, row_step=dt.itemsize * len(arr),
        data=np.frombuffer(arr.tobytes(), dtype=np.uint8), is_dense=True)


@pytest.fixture
def ros1_bag(tmp_path):
    """1 s of /livox/lidar (10 Hz CustomMsg v1), /livox/points (PointCloud2) and /livox/imu (200 Hz, g)."""
    ts = livox.typestore(ros2=False)
    path = tmp_path / "in.bag"
    with Writer1(path) as w:
        w.chunk_threshold = 4096  # many small chunks, exercises the slim fetcher
        cl = w.add_connection("/livox/lidar", livox.V1, typestore=ts)
        cp = w.add_connection("/livox/points", "sensor_msgs/msg/PointCloud2", typestore=ts)
        ci = w.add_connection("/livox/imu", "sensor_msgs/msg/Imu", typestore=ts)
        for i in range(200):
            t = T0 + i * 5_000_000
            w.write(ci, t, ts.serialize_ros1(imu_msg(ts, t, acc=(0.01 * i, 0.0, 1.0)), "sensor_msgs/msg/Imu"))
            if i % 20 == 0:
                raw, pts = custom_ros1(t, seed=i)
                w.write(cl, t, raw)
                w.write(cp, t, ts.serialize_ros1(pc2_msg(ts, t, pts), "sensor_msgs/msg/PointCloud2"))
    return path
