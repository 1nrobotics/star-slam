import numpy as np
from scipy.spatial.transform import Rotation

from star import export
from star.methods import hba, star_slam


def test_poses_to_tum(tmp_path):
    (tmp_path / "p.txt").write_text("# t x y z qx qy qz qw keyframe\n"
                                    "100.5 1 2 3 0 0 0 1 0\n100.6 1.5 2 3 0 0 0.1 0.995 0\n")
    assert star_slam.poses_to_tum(tmp_path / "p.txt", tmp_path / "t.tum") == 2
    t, p, q = export.read_tum(tmp_path / "t.tum")
    np.testing.assert_allclose(t, [100.5, 100.6])
    np.testing.assert_allclose(p[1], [1.5, 2, 3])
    np.testing.assert_allclose(q[1], [0, 0, 0.1, 0.995])


def test_backend_stats(tmp_path):
    cols = ("keyframe,stamp,window,fixed,queue_ms,ba_ms,loop_ms,total_ms,ba_optimized,planes,"
            "min_planes_per_frame,iterations,accepted_steps,residual_before,residual_after,"
            "mean_gain_ratio,point_sigma,prior_after")
    rows = ["0,1,1,0,0.1,0,0,1,0,0,0,0,0,0,0,0,0,0",
            "1,2,3,1,0.1,50,0,52,1,600,30,3,3,4.0,3.0,1.0,0.02,5",
            "2,3,4,1,0.2,70,300,372,0,10,2,0,0,0,0,0,0,0"]
    (tmp_path / "timing.csv").write_text(cols + "\n" + "\n".join(rows) + "\n")
    (tmp_path / "loops.txt").write_text("# header\n0 2 1 1 0.8 0.1 0.05 0.2 300 0 0 0 0 0 0 1\n"
                                        "0 3 0 1 0.3 0.1 0.05 0.2 280 0 0 0 0 0 0 1\n")
    s = star_slam.backend_stats(tmp_path)
    assert s["keyframes"] == 3 and s["ba_windows"] == 2 and s["ba_optimized"] == 1
    assert s["loops_tried"] == 2 and s["loops_accepted"] == 1
    assert s["ba_residual_drop_p50"] == 0.25
    (tmp_path / "loops.txt").write_text("# header\n")
    assert star_slam.backend_stats(tmp_path)["loops_tried"] == 0


def test_hba_pose_roundtrip_and_reanchor(tmp_path):
    rng = np.random.default_rng(0)
    p = rng.normal(0, 5, (4, 3))
    q = Rotation.random(4, random_state=1).as_quat()
    hba.write_hba_poses(tmp_path / "pose.json", p, q)
    assert not (tmp_path / "pose.json").read_text().endswith("\n")
    p2, q2 = hba.read_hba_poses(tmp_path / "pose.json")
    np.testing.assert_allclose(p2, p, atol=1e-8)
    np.testing.assert_allclose(q2, q, atol=1e-8)
    # poses relative to the first one, as HBA writes them, go back to the world frame
    R0 = Rotation.from_quat(q[0])
    rel_p = R0.inv().apply(p - p[0])
    rel_q = (R0.inv() * Rotation.from_quat(q)).as_quat()
    p3, q3 = hba.reanchor(p[0], q[0], rel_p, rel_q)
    np.testing.assert_allclose(p3, p, atol=1e-9)
    np.testing.assert_allclose(np.abs(np.sum(q3 * q, axis=1)), 1, atol=1e-9)
