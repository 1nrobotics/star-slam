import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from star.eval import align, checkpoints as C, geo
from star.eval.run_eval import rtk_baseline

RNG = np.random.default_rng(0)


def random_se3():
    return Rotation.random(random_state=1).as_matrix(), np.array([10.0, -5.0, 2.0])


def test_umeyama_recovers_transform():
    R, t = random_se3()
    src = RNG.normal(0, 20, (30, 3))
    R2, t2 = align.umeyama_se3(src, src @ R.T + t)
    np.testing.assert_allclose(R2, R, atol=1e-10)
    np.testing.assert_allclose(t2, t, atol=1e-9)


def test_umeyama_no_reflection_for_planar_points():
    src = np.c_[RNG.normal(0, 5, (10, 2)), np.zeros(10)]
    dst = src * [1, -1, 1]  # mirror image: best proper rotation, not a reflection
    R, _ = align.umeyama_se3(src, dst)
    assert np.linalg.det(R) == pytest.approx(1.0)


def test_umeyama_needs_three_points():
    with pytest.raises(ValueError):
        align.umeyama_se3(np.zeros((2, 3)), np.zeros((2, 3)))


def test_lever_arm():
    q = Rotation.from_euler("z", 90, degrees=True).as_quat()[None]
    out = align.lever(np.array([[1.0, 2.0, 3.0]]), q, [-0.073, -0.023, -0.172])
    np.testing.assert_allclose(out[0], [1.0 + 0.023, 2.0 - 0.073, 3.0 - 0.172], atol=1e-12)


def walk_with_stops(stops, dwell=10.0, speed=1.2, rate=10.0, jitter=0.01):
    """Piecewise-linear walk between `stops`, standing `dwell` s at each (hand jitter)."""
    t, p, now = [], [], 0.0
    for i, s in enumerate(stops):
        for k in range(int(dwell * rate)):
            t.append(now); p.append(s + RNG.normal(0, jitter, 3)); now += 1 / rate
        if i + 1 < len(stops):
            d = np.linalg.norm(stops[i + 1] - s)
            n = int(d / speed * rate)
            for k in range(n):
                t.append(now); p.append(s + (stops[i + 1] - s) * k / n); now += 1 / rate
    return np.array(t), np.array(p)


def test_stationary_segments_and_association():
    stops = np.array([[0, 0, 0], [20, 0, 0], [20, 15, 1]], float)
    t, p = walk_with_stops(stops)
    segs = C.stationary_segments(t, p)
    assert len(segs) == 3
    starts = [0.0, 10 + 20 / 1.2, 20 + 20 / 1.2 + np.hypot(15, 1) / 1.2]
    for (a, b), s in zip(segs, starts):
        assert a == pytest.approx(s, abs=1.0) and b - a == pytest.approx(10, abs=1.5)
    gt_t = np.array([s + 5 for s in starts] + [1e6])
    assoc = C.associate(t, p, gt_t)
    assert [a.mode for a in assoc] == ["stationary"] * 3 + ["none"]
    for a, s in zip(assoc, stops):
        assert a.gt_in_segment
        np.testing.assert_allclose(a.est, s, atol=0.01)  # jitter averages out


def test_nearest_mode_matches_official_rule():
    t = np.arange(0, 10, 0.1)
    p = np.c_[t, np.zeros_like(t), np.zeros_like(t)]
    assoc = C.associate(t, p, np.array([3.04, 11.5, 12.5]), mode="nearest")
    assert [a.mode for a in assoc] == ["nearest", "nearest", "none"]
    assert assoc[0].est[0] == pytest.approx(3.0)


def test_evaluate_recovers_both_alignments():
    """Synthetic trajectory in an arbitrary SLAM frame; GT and RTK in ENU."""
    calib = C.Calib(np.array([-0.073, -0.023, -0.172]), np.array([0.023, -0.023, 0.090]))
    stops = np.array([[0, 0, 0], [25, 3, 0], [30, 30, 1], [0, 20, 0.5]], float)
    t, base_enu = walk_with_stops(stops, jitter=0.0)
    q = np.tile(Rotation.from_euler("z", 30, degrees=True).as_quat(), (len(t), 1))
    imu_enu = base_enu - Rotation.from_quat(q).apply(calib.base_center)
    R, tt = random_se3()  # SLAM frame = R^T (ENU - t)
    p = (imu_enu - tt) @ R
    q_slam = (Rotation.from_matrix(R.T) * Rotation.from_quat(q)).as_quat()
    segs = C.stationary_segments(t, base_enu)
    gt_t = np.array([(a + b) / 2 for a, b in segs])
    gt = C.GroundTruth([f"p{i}" for i in range(4)], ["outdoor", "outdoor", "indoor", "indoor"],
                       gt_t, stops.copy())
    rtk = {"t": t[::2], "enu": imu_enu[::2] + Rotation.from_quat(q[::2]).apply(calib.antenna),
           "status": np.full(len(t[::2]), 4), "std": np.full(len(t[::2]), 0.02)}
    res = C.evaluate((t, p, q_slam), gt, rtk, calib)
    assert res["checkpoints_matched"] == 4
    for name in ("rtk", "checkpoints"):
        st = res["alignments"][name]["stats"]
        assert st["all"]["rmse_3d"] < 1e-6, name
        assert st["indoor"]["n"] == 2
    np.testing.assert_allclose(np.array(res["alignments"]["rtk"]["R"]), R, atol=1e-8)
    # RTK moved to the base centre with the aligned SLAM attitude must hit the same points.
    rb = rtk_baseline(res, (t, p, q_slam), gt, rtk, calib)
    assert rb["n"] == 4 and rb["usable_fraction"] == 1.0
    assert rb["stats_rtk_only"]["rmse_3d"] < 1e-6


def test_enu_roundtrip_and_scale():
    f = geo.EnuFrame(48.78, 9.17, 300.0)
    enu = np.array([[0, 0, 0], [500.0, -300.0, 20.0]])
    lat, lon, h = f.to_geodetic(enu)
    np.testing.assert_allclose(f.from_geodetic(lat, lon, h), enu, atol=1e-6)


def test_utm_to_enu_is_ground_distance():
    """UTM grid distances are scaled by ~0.9996; the ENU frame must undo that."""
    e0, n0 = 512672.0, 5403255.0
    lat, lon, h = geo.utm_to_geodetic([e0, e0 + 1000.0], [n0, n0], [250.0, 250.0], geoid=48.22)
    f = geo.EnuFrame(lat[0], lon[0], h[0])
    d = np.linalg.norm(np.diff(f.from_geodetic(lat, lon, h), axis=0))
    assert 1000.3 < d < 1000.5  # 1 km of grid distance is ~1000.4 m on the ground here


def test_constant_geoid():
    lat, lon, h = geo.utm_to_geodetic([512672.0], [5403255.0], [250.0], geoid=48.22)
    assert h[0] == pytest.approx(298.22)
