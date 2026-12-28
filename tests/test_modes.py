"""Export of runs made through the interface topics (star/methods/modes.py), on synthetic bags."""
import json
import shutil

import numpy as np
import pytest
import yaml
from rosbags.rosbag1 import Writer as Writer1
from rosbags.typesys import Stores, get_typestore

from star import export
from star.methods import modes, prior_map
from star.paths import REPO_ROOT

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


def slam_dir(run, meta=None):
    """What `star run slam` puts into a run directory before the container starts."""
    run.mkdir(exist_ok=True)
    shutil.copy(modes.MODES["slam"]["config"], run / modes.MODES["slam"]["config_name"])
    (run / "meta.json").write_text(json.dumps(meta or {}))


def write_session(run, name, x=(1, 2, 3)):
    """Final poses of one session at scans 10.0, 10.1, ... with the given x."""
    sdir = run / "voxel_slam" / name
    sdir.mkdir(parents=True)
    st = np.zeros((len(x), 8))
    st[:, 0], st[:, 1], st[:, 7] = 10.0 + 0.1 * np.arange(len(x)), x, 1
    np.savetxt(sdir / "alidarState.txt", st, fmt="%.9f")
    return st[:, 0]


def slam_run(tmp_path, pub_stamps, pub_pos):
    """Final poses at scans 10.0, 10.1, 10.2 (x = 1, 2, 3) and the given real-time poses."""
    slam_dir(tmp_path)
    write_record(tmp_path / "record.bag", pub_stamps, pub_pos)
    return write_session(tmp_path, "session")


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
    slam_dir(tmp_path)
    write_record(tmp_path / "record.bag", [1.0, 1.1], [[0, 0, 0], [1, 0, 0]])
    s = modes._export("slam", tmp_path, snap=True)
    assert s == {"poses_final": 0, "poses_realtime": 2, "realtime_stamps": "publication"}
    assert not (tmp_path / "traj_final.tum").exists()


def test_export_slam_after_a_reset_uses_the_last_session(tmp_path):
    # Voxel-SLAM reset after initialising: `session` keeps its clouds but gets no poses,
    # `session1` is where it continued.
    slam_dir(tmp_path)
    (tmp_path / "voxel_slam" / "session").mkdir(parents=True)
    write_session(tmp_path, "session1", x=(5, 6))
    write_record(tmp_path / "record.bag", [10.01, 10.11], [[5.1, 0, 0], [6.1, 0, 0]])
    s = modes._export("slam", tmp_path, snap=True)
    assert s["session"] == "session1" and s["sessions"] == ["session", "session1"] and s["poses_final"] == 2


def test_prior_map_prepare_copies_sessions_and_rewrites_the_config(tmp_path):
    prior, out = tmp_path / "prior", tmp_path / "new"
    write_session(prior, "session")
    (prior / "voxel_slam" / "unfinished").mkdir()  # no poses: not a usable session
    (prior / "voxel_slam" / "edge.txt").write_text("session session 0 2 0 0 0 0 0 0 1\n")
    slam_dir(out)
    cfg = out / modes.MODES["slam"]["config_name"]
    info = prior_map.prepare(prior, out, cfg)
    general = yaml.safe_load(cfg.read_text())["General"]
    assert general["previous_map"] == "session: 0.45" and general["bagname"] == "session_2"
    assert info["prior_sessions"] == ["session"] and info["prior_jud"] == 0.45 and info["session"] == "session_2"
    assert (out / "voxel_slam" / "session" / "alidarState.txt").exists()
    assert (out / "voxel_slam" / "edge.txt").exists() and not (out / "voxel_slam" / "unfinished").exists()
    # every other line of the config is unchanged
    old, new = modes.MODES["slam"]["config"].read_text().splitlines(), cfg.read_text().splitlines()
    assert sum(a != b for a, b in zip(old, new)) == 2 and len(old) == len(new)
    # a map built on a map: both earlier sessions are loaded
    write_session(out, "session_2")
    third = tmp_path / "third"
    slam_dir(third)
    info = prior_map.prepare(out, third, third / modes.MODES["slam"]["config_name"], jud=0.3)
    general = yaml.safe_load((third / modes.MODES["slam"]["config_name"]).read_text())["General"]
    assert general["previous_map"] == "session: 0.3, session_2: 0.3" and general["bagname"] == "session_3"


LOOP_LOG = """Reading /out/voxel_slam/session: 3 scans.
Find Loop in session0: 220 2
score: 0.227027
Find Loop in session0: 686 9
score: 0.612000
iter0: (9.3 9.2) u: 0.01
drift: 12.500000 0.000000
Find Loop in session1: 700 3
score: 0.700000
drift: 0.010000 40.000000
addedge: (1 1) (30 699)
Find Loop in session0: 800 15
score: 0.500000
drift: 0.300000 20.000000
addedge: (0 1) (150 799)
Find Loop in session0: 900 20
score: 0.550000
"""


def test_prior_map_loop_events_and_summary(tmp_path):
    ev = prior_map.loop_events(LOOP_LOG)
    assert [(e["session"], e["scan"], e["drift"] is not None, e["addedge"]) for e in ev] == \
        [(0, 220, False, False), (0, 686, True, False), (1, 700, True, True), (0, 800, True, True),
         (0, 900, False, False)]
    prior, out = tmp_path / "prior", tmp_path / "new"
    write_session(prior, "session")
    write_session(out, "session", x=(1, 2, 3.5))  # rewritten by the new run
    info = {"prior_sessions": ["session"], "prior_jud": 0.45}
    s = prior_map.summarise(out, prior, info, LOOP_LOG, stamps=100.0 + 0.1 * np.arange(1000))
    assert (s["candidates"], s["above_threshold"], s["icp_passed"], s["edges_added_later"]) == (4, 3, 2, 1)
    assert s["relocalised"] and s["first_edge_scan"] == 686 and abs(s["first_edge_after_s"] - 68.5) < 1e-9
    assert abs(s["prior_poses_moved"]["session"]["max_m"] - 0.5) < 1e-9
    assert not prior_map.summarise(out, prior, info, "", stamps=np.arange(3.0))["relocalised"]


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


def star_files(sdir, stamps, positions):
    """The back end's files as the node writes them (one keyframe, no loops)."""
    sdir.mkdir()
    rows = "".join(f"{s} {p[0]} {p[1]} {p[2]} 0 0 0 1\n" for s, p in zip(stamps, positions))
    (sdir / "realtime_poses.txt").write_text("# t x y z qx qy qz qw\n" + rows)
    kf = "".join(f"{s} {p[0]} {p[1]} {p[2]} 0 0 0 1 0\n" for s, p in zip(stamps, positions))
    (sdir / "scan_poses.txt").write_text("# header\n" + kf)
    (sdir / "scan_poses_local.txt").write_text("# header\n" + kf)
    (sdir / "timing.csv").write_text("keyframe,stamp,window,fixed,queue_ms,ba_ms,loop_ms,total_ms,ba_optimized,planes,"
                                     "min_planes_per_frame,iterations,accepted_steps,residual_before,residual_after,"
                                     "mean_gain_ratio,point_sigma,prior_after\n0,1,1,0,0.1,0,0,1,0,0,0,0,0,0,0,0,0,0\n")
    (sdir / "loops.txt").write_text("# header\n")


def write_fast_lio_record(path, stamps, positions, clouds=True):
    """FAST-LIO2's /Odometry and, optionally, /cloud_registered_body, as the star mode records them."""
    ts = get_typestore(Stores.ROS1_NOETIC)
    with Writer1(path) as w:
        co = w.add_connection("/Odometry", "nav_msgs/msg/Odometry", typestore=ts)
        cc = w.add_connection("/cloud_registered_body", "sensor_msgs/msg/PointCloud2", typestore=ts) if clouds else None
        for s, p in zip(stamps, positions):
            ns = int(round(s * 1e9))
            w.write(co, ns, ts.serialize_ros1(odom_msg(ts, ns, p), "nav_msgs/msg/Odometry"))
            if cc:
                w.write(cc, ns, ts.serialize_ros1(cloud_msg(ts, ns, [[1, 0, 0, 7]]), "sensor_msgs/msg/PointCloud2"))


@pytest.mark.parametrize("clouds", [True, False])
def test_export_star(tmp_path, clouds):
    stamps = 100.0 + 0.1 * np.arange(4)
    lio = np.c_[np.arange(4.0), np.zeros(4), np.zeros(4)]
    corrected = lio + [0, 0.5, 0]
    write_fast_lio_record(tmp_path / "record.bag", stamps, lio, clouds)
    star_files(tmp_path / "star_slam", stamps, corrected)
    s = modes._export("star", tmp_path, snap=False)
    assert s["poses_fast_lio"] == 4 and s["poses_realtime"] == 4 and s["poses_final"] == 4
    np.testing.assert_allclose(export.read_tum(tmp_path / "traj_fast_lio.tum")[1], lio)
    np.testing.assert_allclose(export.read_tum(tmp_path / "traj_imu.tum")[1], corrected)  # not FAST-LIO2's
    np.testing.assert_allclose(export.read_tum(tmp_path / "traj_final.tum")[1], corrected)
    assert (tmp_path / "map.pcd").exists() == clouds and s.get("frames", 0) == (4 if clouds else 0)


def test_star_copies_both_configs(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(modes.subprocess, "run", lambda *a, **k: calls.append(a) or
                        type("R", (), {"stdout": "sha256:x\n"})())
    cmd = modes._prepare("star", tmp_path, "img", None, {})
    assert (tmp_path / "fast_lio_config.yaml").exists() and (tmp_path / "star_slam_config.yaml").exists()
    assert any(c.endswith(":/backend_config.yaml:ro") for c in cmd)
    assert modes._container_args("star", tmp_path) == ["--backend-config", "/backend_config.yaml"]
    with pytest.raises(SystemExit):
        modes._prepare("lio", tmp_path / "l", "img", None, {}, backend_config=tmp_path / "star_slam_config.yaml")


def test_star_local_output(tmp_path, monkeypatch):
    calls = []

    def run(cmd, **_):
        calls.append(cmd)
        return type("R", (), {"stdout": "sha256:x\n", "returncode": 0})()
    monkeypatch.setattr(modes.subprocess, "run", run)
    monkeypatch.setattr(modes, "_finish", lambda *a, **k: {})
    monkeypatch.setenv("ROS_MASTER_URI", "http://robot:11311")
    local = REPO_ROOT / "configs" / "tudorun" / "local_output.yaml"
    out = tmp_path / "a"
    modes.run("star", tmp_path / "x.bag", out, "img", local_config=local, host_ros=True)
    cmd = calls[-1]
    assert f"{out / 'local_output.yaml'}:/local_config.yaml:ro" in cmd and (out / "local_output.yaml").exists()
    assert cmd[-3:] == ["--local-config", "/local_config.yaml", "--bag-clock"]
    assert cmd[cmd.index("--network") + 1] == "host" and "ROS_MASTER_URI=http://robot:11311" in cmd
    modes.run("star", tmp_path / "x.bag", tmp_path / "b", "img")
    assert not {"--network", "--local-config", "--bag-clock"} & set(calls[-1])
    for kw in ({"mode": "lio"}, {"mode": "star", "prior": tmp_path}):  # only where a failed odometry is noticed
        with pytest.raises(SystemExit):
            modes._prepare(kw.pop("mode"), tmp_path / "c", "img", None, {}, local_config=local, **kw)


def test_star_localization_mounts_the_map(tmp_path, monkeypatch):
    monkeypatch.setattr(modes.subprocess, "run", lambda *a, **k: type("R", (), {"stdout": "sha256:x\n"})())
    prior = tmp_path / "map_run"
    with pytest.raises(SystemExit):  # no saved map yet
        modes._prepare("star", tmp_path / "a", "img", None, {}, prior=prior)
    (prior / "star_slam" / "map").mkdir(parents=True)
    (prior / "star_slam" / "map" / "map.json").write_text("{}")
    out = tmp_path / "b"
    cmd = modes._prepare("star", out, "img", None, {}, prior=prior)
    assert f"{prior / 'star_slam' / 'map'}:/map:ro" in cmd
    meta = json.loads((out / "meta.json").read_text())
    assert meta["localization"] and meta["prior_map_dir"] == str(prior)
    assert modes._container_args("star", out)[-2:] == ["--map-dir", "/map"]
    with pytest.raises(SystemExit):
        modes._prepare("lio", tmp_path / "c", "img", None, {}, prior=prior)


def test_export_localization(tmp_path):
    stamps = 100.0 + 0.1 * np.arange(6)
    lio = np.c_[np.arange(6.0), np.zeros(6), np.zeros(6)]
    write_fast_lio_record(tmp_path / "record.bag", stamps, lio, False)
    (tmp_path / "meta.json").write_text(json.dumps({"localization": True}))
    s = tmp_path / "star_slam"
    s.mkdir()
    q = "0 0 0 1"
    # published only from the third scan on (localized then); final: all scans
    (s / "realtime_poses.txt").write_text("# h\n" + "".join(f"{t} {x + 1} 0 0 {q}\n" for t, x in zip(stamps[2:], lio[2:, 0])))
    (s / "scan_poses.txt").write_text("# h\n" + "".join(f"{t} {x + 1} 0 0 {q} 0\n" for t, x in zip(stamps, lio[:, 0])))
    (s / "keyframes.txt").write_text("# h\n0 100.0 1 0 0 0 0 0 0 1 1 0 0 0 0 0 1\n1 100.3 1 3 0 0 0 0 0 1 4 0 0 0 0 0 1\n")
    # keyframe 0: a search that found a candidate; keyframe 1: its confirmation
    (s / "matches.txt").write_text("# h\n0 1 4 10 1 1 0.7 0.1 0.5 3 2400 " + "0 " * 14 + "\n"
                                   "1 2 5 3 1 1 0.8 0.1 0.2 1 120 " + "0 " * 14 + "\n")
    r = modes._export("star", tmp_path, snap=False)
    assert r["poses_realtime"] == 4 and r["poses_final"] == 6
    assert r["localization"]["tried"] == 1 and r["localization"]["accepted"] == 1
    assert r["localization"]["searches"] == 1 and r["localization"]["searches_found"] == 1
    assert r["prior_map"] == {"relocalised": True, "first_edge_time": 100.3, "realtime_from": 100.2}
    np.testing.assert_allclose(export.read_tum(tmp_path / "traj_imu.tum")[1][:, 0], lio[2:, 0] + 1)


def test_node_ended_by_itself_is_exported_and_reported(tmp_path, monkeypatch):
    """docker/ros/run_mode.py returns 3 when a node crashed: what there is gets exported."""
    out = tmp_path / "run"
    out.mkdir()
    ended = "node ended by itself: laserMapping-2, exit code -9"
    write_record(out / "record.bag", [1.0, 1.1], [[0, 0, 0], [1, 0, 0]])
    (out / "run_info.json").write_text(json.dumps({"node_ended": ended}))
    modes._check(modes.NODE_ENDED, [])

    def export_fails(*_):  # the files a crashed node writes at the end are missing
        (out / "traj_fast_lio.tum").write_text("1.0 0 0 0 0 0 0 1\n1.1 1 0 0 0 0 0 1\n")
        raise FileNotFoundError("poses.txt")
    monkeypatch.setattr(modes, "_export", export_fails)
    info = modes._finish("star", out, keep_record=False, snap=True)
    assert info["node_ended"] == ended
    assert "poses.txt" in info["export"]["error"]
    assert info["trajectory"]["traj_fast_lio"]["poses"] == 2
    assert (out / "record.bag").exists()  # kept: nothing else has the run's data

    (out / "run_info.json").write_text("{}")  # without a crash an export error is an error
    with pytest.raises(FileNotFoundError):
        modes._finish("star", out, keep_record=False, snap=True)
    with pytest.raises(modes.subprocess.CalledProcessError):
        modes._check(1, [])


def test_failed_mapping_is_exported_and_reported(tmp_path, monkeypatch):
    """docker/ros/run_mode.py returns 4 when the odometry failed: the map up to there is exported."""
    (tmp_path / "record.bag").write_bytes(b"")
    (tmp_path / "run_info.json").write_text(json.dumps({"mapping_failed": "jump"}))
    modes._check(modes.MAPPING_FAILED, [])
    monkeypatch.setattr(modes, "_export", lambda *_: {"poses_final": 5})
    info = modes._finish("star", tmp_path, keep_record=False, snap=True)
    assert info["export"] == {"poses_final": 5}
    assert "(jump)" in modes.problem(info)
    assert modes.problem({}) is None
