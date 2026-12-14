import numpy as np
from scipy.spatial.transform import Rotation

from star import export


def test_pcd_roundtrip(tmp_path):
    pts = np.random.default_rng(0).normal(size=(100, 4)).astype(np.float32)
    export.write_pcd(tmp_path / "a.pcd", pts)
    head = (tmp_path / "a.pcd").read_bytes()[:300].decode(errors="ignore")
    assert "FIELDS x y z intensity" in head and "POINTS 100" in head
    np.testing.assert_array_equal(export.read_pcd_xyzi(tmp_path / "a.pcd"), pts)


def test_balm_pose_format(tmp_path):
    t = np.array([1762269336.093492, 1762269336.193492])
    p = np.array([[0.1, 0.2, 0.3], [1.0, 2.0, 3.0]])
    R = Rotation.random(2, random_state=0).as_matrix()
    export.write_balm_poses(tmp_path / "alidarPose.csv", t, p, R)
    lines = (tmp_path / "alidarPose.csv").read_text().splitlines()
    assert len(lines) == 8 and all(l.endswith(",") and l.count(",") == 4 for l in lines)
    assert lines[3] == "0.000000,0.000000,0.000000,1762269336.093492,"  # timestamp at (3,3)
    t2, p2, R2 = export.read_balm_poses(tmp_path / "alidarPose.csv")
    np.testing.assert_allclose(t2, t, atol=1e-6)
    np.testing.assert_allclose(p2, p, atol=1e-6)
    np.testing.assert_allclose(R2, R, atol=1e-6)


def test_tum_roundtrip(tmp_path):
    t = np.array([1.5, 2.5])
    p = np.array([[1, 2, 3], [4, 5, 6.0]])
    q = Rotation.random(2, random_state=1).as_quat()
    export.write_tum(tmp_path / "x.tum", t, p, q)
    t2, p2, q2 = export.read_tum(tmp_path / "x.tum")
    np.testing.assert_allclose(t2, t)
    np.testing.assert_allclose(p2, p, atol=1e-6)
    np.testing.assert_allclose(q2, q, atol=1e-9)


def test_voxel_map_keeps_one_point_per_voxel():
    vm = export.VoxelMap(1.0)
    vm.add(np.array([[0.1, 0.1, 0.1, 1], [0.9, 0.9, 0.9, 2], [-0.5, 0, 0, 3]], np.float32))
    vm.add(np.array([[0.5, 0.5, 0.5, 4], [5, 5, 5, 5]], np.float32))
    out = vm.points()
    assert len(out) == 3 and set(out[:, 3]) == {1, 3, 5}


def test_snap_times_nearest_within_tolerance():
    ref = np.array([10.0, 10.1, 10.2])
    j, ok = export.snap_times(np.array([9.0, 10.004, 10.095, 10.26, 10.21]), ref)
    assert list(ok) == [False, True, True, False, True]
    assert list(j[ok]) == [0, 1, 2]
