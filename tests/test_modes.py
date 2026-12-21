"""Export of runs made through the interface topics (star/methods/modes.py), on synthetic bags."""
import numpy as np
import pytest
from rosbags.rosbag1 import Writer as Writer1
from rosbags.typesys import Stores, get_typestore

from star import export
from star.methods import modes

from conftest import header

ODOM, CLOUD = "/star_slam/odometry", "/star_slam/cloud_registered"


def odom_msg(ts, stamp_ns, p):
    t = ts.types
    pose = t["geometry_msgs/msg/Pose"](position=t["geometry_msgs/msg/Point"](*map(float, p)),
                                       orientation=t["geometry_msgs/msg/Quaternion"](x=0.0, y=0.0, z=0.0, w=1.0))
    zero = t["geometry_msgs/msg/Vector3"](0.0, 0.0, 0.0)
    return t["nav_msgs/msg/Odometry"](
        header=header(ts, stamp_ns, "world"), child_frame_id="imu",
        pose=t["geometry_msgs/msg/PoseWithCovariance"](pose=pose, covariance=np.zeros(36)),
        twist=t["geometry_msgs/msg/TwistWithCovariance"](
            twist=t["geometry_msgs/msg/Twist"](linear=zero, angular=zero), covariance=np.zeros(36)))


def cloud_msg(ts, stamp_ns, xyzi):
    F = ts.types["sensor_msgs/msg/PointField"]
    a = np.ascontiguousarray(xyzi, dtype="<f4")
    return ts.types["sensor_msgs/msg/PointCloud2"](
        header=header(ts, stamp_ns, "world"), height=1, width=len(a),
        fields=[F(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate(("x", "y", "z", "intensity"))],
        is_bigendian=False, point_step=16, row_step=16 * len(a),
        data=np.frombuffer(a.tobytes(), dtype=np.uint8), is_dense=True)


def write_record(path, stamps, positions, clouds=()):
    ts = get_typestore(Stores.ROS1_NOETIC)
    with Writer1(path) as w:
        co = w.add_connection(ODOM, "nav_msgs/msg/Odometry", typestore=ts)
        if clouds:  # a run that did not record the scans has no such topic in the bag
            cc = w.add_connection(CLOUD, "sensor_msgs/msg/PointCloud2", typestore=ts)
        for s, p in zip(stamps, positions):
            ns = int(round(s * 1e9))
            w.write(co, ns, ts.serialize_ros1(odom_msg(ts, ns, p), "nav_msgs/msg/Odometry"))
        for s, c in clouds:
            ns = int(round(s * 1e9))
            w.write(cc, ns, ts.serialize_ros1(cloud_msg(ts, ns, c), "sensor_msgs/msg/PointCloud2"))


def test_export_lio_trajectory_and_map(tmp_path):
    stamps = 100.0 + 0.1 * np.arange(5)
    pos = np.c_[np.arange(5.0), np.zeros(5), np.zeros(5)]
    clouds = [(stamps[0], [[0.01, 0, 0, 1], [0.02, 0, 0, 2], [5, 5, 5, 3]]),   # two points in one 0.1 m voxel
              (stamps[1], [[5.01, 5.01, 5.01, 4], [9, 9, 9, 5]])]
    write_record(tmp_path / "record.bag", stamps, pos, clouds)
    s = modes._export("lio", tmp_path, snap=True)
    assert s["poses"] == 5 and s["clouds"] == 2 and s["map_points"] == 3
    t, p, q = export.read_tum(tmp_path / "traj_imu.tum")
    np.testing.assert_allclose(t, stamps, atol=1e-9)
    np.testing.assert_allclose(p, pos)
    assert set(export.read_pcd_xyzi(tmp_path / "map.pcd")[:, 3]) == {1, 3, 5}


def test_export_lio_without_clouds_writes_no_map(tmp_path):
    write_record(tmp_path / "record.bag", [1.0, 1.1], [[0, 0, 0], [1, 0, 0]])
    assert modes._export("lio", tmp_path, snap=True) == {"poses": 2, "clouds": 0}
    assert not (tmp_path / "map.pcd").exists()


def slam_run(tmp_path, pub_stamps, pub_pos):
    """Final poses at scans 10.0, 10.1, 10.2 (x = 1, 2, 3) and the given real-time poses."""
    sdir = tmp_path / "voxel_slam" / "session"
    sdir.mkdir(parents=True)
    ft = np.array([10.0, 10.1, 10.2])
    st = np.zeros((3, 8))
    st[:, 0], st[:, 1], st[:, 7] = ft, [1, 2, 3], 1
    np.savetxt(sdir / "alidarState.txt", st, fmt="%.9f")
    write_record(tmp_path / "record.bag", pub_stamps, pub_pos)
    return ft


def test_export_slam_moves_publication_stamps_to_scan_ends(tmp_path):
    # 9.5: from an initialisation attempt (dropped); 10.01 .. 10.21: 10 ms after each scan end;
    # 10.31: a scan still in the window when the run ended (kept with its own stamp).
    ft = slam_run(tmp_path, [9.5, 10.01, 10.11, 10.21, 10.31], [[9, 9, 9], [1.1, 0, 0], [2.1, 0, 0], [3.1, 0, 0], [4, 0, 0]])
    s = modes._export("slam", tmp_path, snap=True)
    assert s["poses_final"] == 3 and s["poses_realtime"] == 4 and s["tf_dropped_before_init"] == 1
    assert s["realtime_stamps"] == "scan end"
    t, p, _ = export.read_tum(tmp_path / "traj_imu.tum")
    np.testing.assert_allclose(t, [*ft, 10.31], atol=1e-9)
    np.testing.assert_allclose(p[:, 0], [1.1, 2.1, 3.1, 4])
    np.testing.assert_allclose(export.read_tum(tmp_path / "traj_final.tum")[1][:, 0], [1, 2, 3])


def test_export_slam_live_keeps_publication_stamps(tmp_path):
    pub = [5000.0, 5000.1, 5000.2]  # another clock: nothing can be matched to the scans
    slam_run(tmp_path, pub, [[9, 9, 9], [1.1, 0, 0], [2.1, 0, 0]])
    s = modes._export("slam", tmp_path, snap=False)
    assert s["poses_realtime"] == 3 and s["realtime_stamps"] == "publication" and s["tf_matched_to_scan"] == 0
    np.testing.assert_allclose(export.read_tum(tmp_path / "traj_imu.tum")[0], pub)


def test_export_slam_without_final_poses(tmp_path):
    write_record(tmp_path / "record.bag", [1.0, 1.1], [[0, 0, 0], [1, 0, 0]])
    s = modes._export("slam", tmp_path, snap=True)
    assert s == {"poses_final": 0, "poses_realtime": 2, "realtime_stamps": "publication"}
    assert not (tmp_path / "traj_final.tum").exists()


def test_traj_stats(tmp_path):
    p = np.array([[0, 0, 0], [3, 0, 0], [3, 4, 0], [0, 0, 0.5]], float)
    export.write_tum(tmp_path / "t.tum", np.array([0, 1, 2, 3.0]), p, np.tile([0, 0, 0, 1.0], (4, 1)))
    s = export.traj_stats(tmp_path / "t.tum")
    assert s["poses"] == 4 and s["duration_s"] == 3
    assert s["path_length_m"] == pytest.approx(3 + 4 + np.sqrt(25.25))
    assert s["end_to_start_m"] == pytest.approx(0.5) and s["end_to_start_z_m"] == pytest.approx(0.5)
    assert s["max_step_m"] == pytest.approx(np.sqrt(25.25))


def test_both_modes_have_a_config_and_an_upstream():
    for m in modes.MODES.values():
        assert m["config"].exists()
        assert (modes.REPO_ROOT / "third_party" / m["upstream"]).is_dir()
