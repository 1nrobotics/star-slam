"""The M3DGR corridors: download and conversion against a local copy, and the first-to-last error."""
import sys

import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation

from test_convert import read_raw
from star.convert.bag import Options, rewrite
from star.data.fetch import sha256sum
from star.datasets import m3dgr
from star.eval import ends


@pytest.fixture
def fake_remote(ros1_bag, tmp_path, monkeypatch):
    remote = tmp_path / "remote"
    topics = {"/livox/mid360/lidar": "/livox/lidar", "/livox/mid360/imu": "/livox/imu"}
    remote.mkdir()
    rewrite(ros1_bag, remote / "C.bag", Options(include_topics=list(topics.values()), rename={v: k for k, v in topics.items()}))
    (remote / "GT.txt").write_text("\n1 0 0\n0 1 0\n0 0 1\n\n0\n0\n0\n\nbag_time: 1s\n")
    entry = lambda f: {"share": f"file://{remote}/{f}", "size": (remote / f).stat().st_size, "sha256": sha256sum(remote / f)}
    m = {"topics": topics, "sequences": {"C": {"bag": entry("C.bag"), "gt": entry("GT.txt")}}}
    (tmp_path / "manifest.yaml").write_text(yaml.safe_dump(m))
    monkeypatch.setattr(m3dgr, "MANIFEST", tmp_path / "manifest.yaml")
    monkeypatch.setenv("STAR_DATA_ROOT", str(tmp_path / "data"))
    return m


def test_fetch_and_convert(fake_remote, ros1_bag):
    m3dgr.fetch_sequence("C")
    assert m3dgr.gt_path("C").exists()
    m3dgr.convert_sequence("C")
    a, b = read_raw(ros1_bag), read_raw(m3dgr.find_bag("C"))
    assert set(b) == {"/livox/lidar", "/livox/imu"}
    assert b["/livox/imu"] == a["/livox/imu"] and len(b["/livox/lidar"]) == len(a["/livox/lidar"])


def test_fetch_refuses_a_file_that_differs_from_the_manifest(fake_remote, tmp_path):
    fake_remote["sequences"]["C"]["gt"]["sha256"] = "0" * 64
    (tmp_path / "manifest.yaml").write_text(yaml.safe_dump(fake_remote))
    with pytest.raises(IOError, match="sha256"):
        m3dgr.fetch_sequence("C")


def test_manifest():
    assert m3dgr.sequences() == ["Corridor01", "Corridor02"]
    for s in m3dgr.manifest()["sequences"].values():
        assert all(len(s[k]["sha256"]) == 64 and s[k]["size"] > 0 for k in ("bag", "gt"))
        assert 0 < s["still_until"] < s["still_from"]
    R = m3dgr.imu_T_camera()[:3, :3]
    assert R @ R.T == pytest.approx(np.eye(3), abs=1e-5) and np.linalg.det(R) == pytest.approx(1, abs=1e-5)


GT_TEXT = """

0.98990358  0.00487201  0.1416586
-0.00561383  0.99997254  0.00483748
-0.14163115 -0.00558389  0.98990375

0.00714665
-0.00422712
0.00114489

bag_time: 383s
"""


def trajectory(first_T_last, n=11):
    """Identity to `first_T_last` in the frame of an arbitrary first pose."""
    world_T_first = ends.pose([4, -2, 1], Rotation.from_rotvec([0.3, -0.5, 1.2]).as_quat())
    rv = Rotation.from_matrix(first_T_last[:3, :3]).as_rotvec()
    T = [world_T_first @ ends.pose(first_T_last[:3, 3] * s, Rotation.from_rotvec(rv * s).as_quat()) for s in np.linspace(0, 1, n)]
    return np.arange(n) * 0.1, np.array([x[:3, 3] for x in T]), Rotation.from_matrix([x[:3, :3] for x in T]).as_quat()


def test_drift(tmp_path):
    f = tmp_path / "gt.txt"
    f.write_text(GT_TEXT)
    gt, seconds = ends.load_gt(f)
    assert seconds == 383 and gt[:3, 3] == pytest.approx([0.00714665, -0.00422712, 0.00114489])
    X = m3dgr.imu_T_camera()
    true = ends.first_T_last(gt, X)
    d = ends.drift(trajectory(true), gt, X, up=[0, 0, 1])
    assert d["trans"] == pytest.approx(0, abs=1e-6) and d["rot_deg"] == pytest.approx(0, abs=1e-3)
    # ... which the official definition does not call perfect: other frame, other direction
    assert d["official"] == pytest.approx(ends.official_numbers(true, gt)) and d["official"][1] > 0.1
    off = true.copy()
    off[:3, 3] += [0.3, 0.4, -1.2]
    d = ends.drift(trajectory(off), gt, X, up=[0, 0, 2])
    assert (d["trans"], d["horizontal"], d["vertical"]) == pytest.approx((1.3, 0.5, -1.2), abs=1e-6)


def test_official_script_is_parsed(tmp_path):
    script = tmp_path / "official.py"
    script.write_text("import sys\nassert all(len(l.split()) == 8 for l in open(sys.argv[2]))\n"
                      "print('| 1 | ' + sys.argv[2] + ' | 0.25 | 0.31 | 0.28 | 100.00% |')\n")
    assert ends.run_official(sys.executable, script, tmp_path / "gt.txt", trajectory(np.eye(4))) == (0.25, 0.31)
    assert ends.as_printed(0.2549) == 0.25 and ends.as_printed(10071.809) == 10071.8


def test_pose_in_the_map_of_the_other_sequence():
    X, boards = m3dgr.imu_T_camera(), ends.board_poses()
    map_traj = trajectory(np.eye(4))
    map_T_board = ends.pose(map_traj[1][0], map_traj[2][0]) @ X @ boards["Corridor01"]["first"]
    T = [map_T_board @ np.linalg.inv(boards["Corridor02"][k]) @ np.linalg.inv(X) for k in ("first", "last")]
    traj = (np.array([0.0, 1.0]), np.array([x[:3, 3] for x in T]), Rotation.from_matrix([x[:3, :3] for x in T]).as_quat())
    for end in (False, True):
        e = ends.in_map(traj, "Corridor02", map_traj, "Corridor01", boards, X, end)
        assert e["trans"] == pytest.approx(0, abs=1e-6) and e["rot_deg"] == pytest.approx(0, abs=1e-3)


def test_board_poses_agree_with_the_published_truth():
    """Corridor02's published pose is what the board says; Corridor01's differs (README.md, section 5)."""
    b = ends.board_poses()["Corridor02"]
    gt = ends.pose([0.18465674, -0.00167589, -0.08814141], Rotation.from_matrix(
        [[0.888857509, -0.0169724495, -0.457869267], [0.0193080447, 0.999813494, 0.000421116827],
         [0.457776724, -0.0092148731, 0.889019436]]).as_quat())
    e = ends.difference(gt, b["last"] @ np.linalg.inv(b["first"]))
    assert e["trans"] < 0.004 and e["rot_deg"] < 0.25


def test_against_wheels():
    t = np.arange(0, 60, 0.1)
    true = np.c_[t, 0 * t, 0 * t]
    q = np.tile(Rotation.from_euler("z", 90, degrees=True).as_quat(), (len(t), 1))   # drives along its own -y
    wheel = (np.arange(0, 61, 0.05), np.full(1220, 1.0))
    assert ends.against_wheels((t, true, q), wheel)["first_over"] is None
    p = true.copy()
    p[t > 40, 0] = 80 - t[t > 40]                      # turns back at the same speed: the path is as long
    w = ends.against_wheels((t, p, q), wheel)
    assert w["worst"] == pytest.approx(20, abs=0.1) and 30 <= w["first_over"] <= 31
    ts, e = ends.since((t, p, q), wheel, 30)
    assert ts[0] == pytest.approx(30) and np.interp(45, ts, e) == pytest.approx(10, abs=0.1)
