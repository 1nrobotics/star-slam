import numpy as np
import pytest
from rosbags.highlevel import AnyReader
from rosbags.rosbag1 import Reader as Reader1

from conftest import T0, custom_ros1, pc2_msg
from star.convert import livox
from star.convert.bag import Options, rewrite


def read_raw(path):
    out = {}
    with AnyReader([path]) as r:
        for c, t, raw in r.messages():
            out.setdefault(c.topic, []).append((t, bytes(raw), c.msgtype))
    return out


# --- PointCloud2 -> CustomMsg ------------------------------------------------

@pytest.fixture
def ts1():
    return livox.typestore(ros2=False)


def test_pc2_to_custom_matches_native(ts1):
    raw, pts = custom_ros1(T0, n=200)
    out = livox.pc2_to_custom_ros1(pc2_msg(ts1, T0, pts))
    assert out == raw  # bit-exact, including header and timebase
    hdr, got = livox.custom_points_ros1(out)
    assert hdr["timebase"] == T0 and hdr["point_num"] == 200
    np.testing.assert_array_equal(got, pts)


@pytest.mark.parametrize("unit,scale,dtype", [("us", 1e-3, 8), ("s", 1e-9, 8), ("ns", 1.0, 6)])
def test_pc2_time_units(ts1, unit, scale, dtype):
    _, pts = custom_ros1(T0, n=100)
    pts["offset_time"] = (pts["offset_time"] // 1000) * 1000  # representable in us
    msg = pc2_msg(ts1, T0, pts, time_field="t", time_dtype=dtype, time_scale=scale)
    _, got = livox.custom_points_ros1(livox.pc2_to_custom_ros1(msg, time_field="t", time_unit=unit))
    np.testing.assert_array_equal(got["offset_time"], pts["offset_time"])


def test_pc2_sorts_by_time_and_defaults_tag_line(ts1):
    _, pts = custom_ros1(T0, n=64)
    shuffled = pts[np.random.default_rng(1).permutation(len(pts))]
    _, got = livox.custom_points_ros1(livox.pc2_to_custom_ros1(pc2_msg(ts1, T0, shuffled, with_tag=False)))
    assert np.all(np.diff(got["offset_time"].astype(np.int64)) >= 0)
    assert not got["tag"].any() and not got["line"].any()
    np.testing.assert_array_equal(np.sort(got["x"]), np.sort(pts["x"]))


def test_pc2_reflectivity_clipped_and_invalid_dropped(ts1):
    _, pts = custom_ros1(T0, n=10)
    msg = pc2_msg(ts1, T0, pts)
    arr = livox.pc2_fields(msg).copy()
    arr["intensity"][0] = 300.0
    arr["x"][1] = arr["y"][1] = arr["z"][1] = 0.0
    arr["x"][2] = np.nan
    msg.data = np.frombuffer(arr.tobytes(), dtype=np.uint8)
    _, got = livox.custom_points_ros1(livox.pc2_to_custom_ros1(msg, drop_invalid=True))
    assert len(got) == 8 and got["reflectivity"].max() <= 255
    assert 255 in livox.custom_points_ros1(livox.pc2_to_custom_ros1(msg))[1]["reflectivity"]


def test_pc2_missing_time_field_raises(ts1):
    _, pts = custom_ros1(T0, n=5)
    with pytest.raises(ValueError, match="per-point time"):
        livox.pc2_to_custom_ros1(pc2_msg(ts1, T0, pts, time_field="t"))


def test_pc2_bad_unit_overflow_raises(ts1):
    _, pts = custom_ros1(T0, n=5)
    with pytest.raises(ValueError, match="uint32"):  # ns values interpreted as us overflow
        livox.pc2_to_custom_ros1(pc2_msg(ts1, T0, pts), time_unit="us")


def test_livox_v1_v2_same_md5():
    ts = livox.typestore(ros2=False)
    assert ts.generate_msgdef(livox.V1)[1] == ts.generate_msgdef(livox.V2)[1] \
        == "e4d6829bdfe657cb6c21a746c86b21a6"  # md5 recorded in the RTK-SLAM bags


# --- bag rewriting -------------------------------------------------------------

def test_ros1_ros2_roundtrip_bit_exact(ros1_bag, tmp_path):
    r2 = tmp_path / "r2"
    rewrite(ros1_bag, r2, Options(livox="v2"))
    mid = read_raw(r2)
    assert mid["/livox/lidar"][0][2] == livox.V2
    back = tmp_path / "back.bag"
    rewrite(r2, back, Options(livox="v1"))
    a, b = read_raw(ros1_bag), read_raw(back)
    assert a.keys() == b.keys()
    for topic in a:
        assert a[topic] == b[topic], topic


def test_v1_to_v2_ros1_only_relabels(ros1_bag, tmp_path):
    out = tmp_path / "v2.bag"
    rewrite(ros1_bag, out, Options(livox="v2"))
    a, b = read_raw(ros1_bag), read_raw(out)
    assert [x[:2] for x in a["/livox/lidar"]] == [x[:2] for x in b["/livox/lidar"]]
    assert b["/livox/lidar"][0][2] == livox.V2
    with Reader1(out) as r:
        assert {c.msgtype: c.digest for c in r.connections}[livox.V2] == "e4d6829bdfe657cb6c21a746c86b21a6"


@pytest.mark.parametrize("dst", ["out.bag", "out_ros2"])
def test_pc2_topic_to_custom(ros1_bag, tmp_path, dst):
    out = tmp_path / dst
    rewrite(ros1_bag, out, Options(include_topics=["/livox/imu"], pc2_to_custom={"/livox/points": "/livox/lidar"}))
    a, b = read_raw(ros1_bag), read_raw(out)
    assert set(b) == {"/livox/imu", "/livox/lidar"}
    if dst.endswith(".bag"):
        assert [x[:2] for x in b["/livox/lidar"]] == [x[:2] for x in a["/livox/lidar"]]
    else:
        assert len(b["/livox/lidar"]) == len(a["/livox/lidar"])


def test_imu_g_to_ms2(ros1_bag, tmp_path):
    out = tmp_path / "imu.bag"
    rewrite(ros1_bag, out, Options(include_topics=["/livox/imu"], imu_g_to_ms2=["/livox/imu"]))
    with AnyReader([ros1_bag]) as ra, AnyReader([out]) as rb:
        imu = [c for c in ra.connections if c.topic == "/livox/imu"]
        ma = [ra.deserialize(raw, c.msgtype) for c, _, raw in ra.messages(connections=imu)]
        mb = [rb.deserialize(raw, c.msgtype) for c, _, raw in rb.messages()]
    assert len(ma) == len(mb) == 200
    for x, y in zip(ma, mb):
        assert y.linear_acceleration.z == pytest.approx(x.linear_acceleration.z * 9.80665)
        assert y.linear_acceleration.x == pytest.approx(x.linear_acceleration.x * 9.80665)
        gx, gy = x.angular_velocity, y.angular_velocity
        assert (gx.x, gx.y, gx.z) == (gy.x, gy.y, gy.z)
        assert (x.header.stamp.sec, x.header.stamp.nanosec) == (y.header.stamp.sec, y.header.stamp.nanosec)


def test_imu_topic_missing_raises(ros1_bag, tmp_path):
    with pytest.raises(ValueError, match="IMU topics not found"):
        rewrite(ros1_bag, tmp_path / "x.bag", Options(imu_g_to_ms2=["/imu"]))


def test_time_window_and_topic_filter(ros1_bag, tmp_path):
    out = tmp_path / "w.bag"
    counts = rewrite(ros1_bag, out, Options(include_topics=["/livox/imu"], t_start=0.1,
                                            t_end=0.2, relative_time=True))
    assert counts == {"/livox/imu": 20}
    ts = [t for t, _, _ in read_raw(out)["/livox/imu"]]
    assert ts[0] == T0 + 100_000_000 and ts[-1] == T0 + 195_000_000


@pytest.mark.parametrize("via_ros2", [False, True])
def test_merge_scans_and_rename(ros1_bag, tmp_path, via_ros2):
    src = ros1_bag
    if via_ros2:  # as a recording made under ROS 2 with a namespace
        src = tmp_path / "r2"
        rewrite(ros1_bag, src, Options(livox="v2", include_topics=["/livox/lidar", "/livox/imu"],
                                       rename={"/livox/lidar": "/robot1/livox/lidar"}))
    name = "/robot1/livox/lidar" if via_ros2 else "/livox/lidar"
    out = tmp_path / "m.bag"
    counts = rewrite(src, out, Options(include_topics=[name, "/livox/imu"], livox_merge=3, rename={name: "/scan"}))
    assert counts == {"/scan": 3, "/livox/imu": 200}  # 10 scans: three groups, the tenth is dropped
    a, b = read_raw(ros1_bag), read_raw(out)
    assert b["/livox/imu"] == a["/livox/imu"]
    for k, (t, raw, _type) in enumerate(b["/scan"]):
        group = a["/livox/lidar"][3 * k:3 * k + 3]
        assert t == group[-1][0]  # written when the last part arrived
        hdr, pts = livox.custom_points_ros1(raw)
        first = livox.custom_points_ros1(group[0][1])[0]
        assert (hdr["sec"], hdr["nanosec"], hdr["timebase"]) == (first["sec"], first["nanosec"], first["timebase"])
        want = [livox.custom_points_ros1(r)[1] for _t, r, _ in group]
        assert hdr["point_num"] == len(pts) == sum(len(w) for w in want)
        shift = np.repeat([0, 100_000_000, 200_000_000], [len(w) for w in want])  # the fixture is 10 Hz
        np.testing.assert_array_equal(pts["offset_time"], np.concatenate(want)["offset_time"] + shift)
        for f in ("x", "y", "z", "reflectivity", "tag", "line"):
            np.testing.assert_array_equal(pts[f], np.concatenate(want)[f])


def test_refuses_overwrite(ros1_bag, tmp_path):
    out = tmp_path / "o.bag"
    rewrite(ros1_bag, out)
    with pytest.raises(FileExistsError):
        rewrite(ros1_bag, out)
    rewrite(ros1_bag, out, overwrite=True)
