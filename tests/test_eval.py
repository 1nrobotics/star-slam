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


def test_map_frame_errors_use_the_map_transform_unchanged():
    """A second session expressed in the map frame, but shifted by 0.3 m: alignment M shows
    the shift, a fit to the session's own checkpoints (alignment B) hides it."""
    from star.eval import map_frame

    calib = C.Calib(np.zeros(3), np.zeros(3))
    R, tt = random_se3()  # map frame = R^T (ENU - t)
    ident = lambda n: np.tile([0, 0, 0, 1.0], (n, 1))

    def session(stops, shift=np.zeros(3)):
        t, enu = walk_with_stops(stops, jitter=0.0)
        gt_t = np.array([(a + b) / 2 for a, b in C.stationary_segments(t, enu)])
        gt = C.GroundTruth([f"p{i}" for i in range(len(stops))], ["outdoor"] * len(stops), gt_t, stops.copy())
        return (t, (enu + shift - tt) @ R, ident(len(t))), gt

    map_traj, map_gt = session(np.array([[0, 0, 0], [25, 3, 0], [30, 30, 1], [0, 20, 0.5]], float))
    Rm, tm, st = map_frame.fit(map_traj, map_gt, calib)
    np.testing.assert_allclose(Rm, R, atol=1e-8)
    assert st["n"] == 4 and st["rmse_3d"] < 1e-6
    assert map_frame.fit(map_traj, map_gt, calib, exclude=("p3",))[2]["n"] == 3

    shift = np.array([0.3, 0.0, 0.0])
    traj, gt = session(np.array([[5, 5, 0], [20, 10, 0], [10, 25, 1], [28, 28, 0]], float), shift)
    res = map_frame.errors(traj, gt, calib, Rm, tm)
    assert res["checkpoints"] == 4
    assert res["stats"]["all"]["rmse_3d"] == pytest.approx(0.3, abs=1e-6)
    assert res["own_fit"]["all"]["rmse_3d"] < 1e-6
    assert res["map_vs_own_fit"]["offset_at_centroid_m"] == pytest.approx(0.3, abs=1e-6)
    assert res["map_vs_own_fit"]["rotation_deg"] < 1e-4
    # Real-time trajectory: checkpoints before the relocalisation are left out.
    late = map_frame.errors(traj, gt, calib, Rm, tm, after=gt.t[1] - 8.0)  # the stop at p1 begins 5 s before gt.t[1]
    assert late["skipped_before_relocalisation"] == ["p0"] and late["checkpoints"] == 3
    assert "p0" not in [r["id"] for r in late["points"]]


def test_realtime_trajectory_enters_the_map_frame_after_the_loop_is_applied():
    """The real-time poses are in the session's own frame until the correction of the first loop
    reaches the odometry, some scans after the scan at which the loop was found."""
    from scipy.spatial.transform import Rotation

    from star.eval import map_frame

    n = 200
    t = 100.0 + 0.1 * np.arange(n)
    rf = Rotation.from_rotvec(np.c_[np.zeros((n, 2)), np.linspace(0, 1.0, n)])
    pf = np.c_[np.linspace(0, 20, n), np.sin(np.linspace(0, 3, n)), np.zeros(n)]
    r0, t0 = Rotation.from_euler("z", 48, degrees=True), np.array([2.0, -1.0, 0.1])  # own frame -> map frame
    own = slice(0, 57)  # until t = 105.6 the published pose is in the session's own frame
    p, r = pf.copy(), rf.as_quat().copy()
    p[own] = r0.inv().apply(pf[own] - t0)
    r[own] = (r0.inv() * rf[own]).as_quat()
    res = map_frame.in_map_frame_from((t, p, r), (t, pf, rf.as_quat()), t_edge=101.0)
    assert res["time"] == pytest.approx(t[57])
    assert res["after_first_edge_s"] == pytest.approx(4.7)
    assert res["correction"]["rotation_deg"] == pytest.approx(48.0, abs=1e-6)
    # Never corrected: no time.
    never = (t, r0.inv().apply(pf - t0), (r0.inv() * rf).as_quat())
    assert map_frame.in_map_frame_from(never, (t, pf, rf.as_quat()), t_edge=101.0) is None



def test_sensitivity_to_one_checkpoint_with_an_early_time_stamp():
    """A checkpoint stamped while the device is still walking towards it (more than max_gap
    before it rests) gets the nearest pose under the protocol; the diagnostic shows what the
    result is without it and with the rest that follows."""
    from star.eval import sensitivity

    stops = np.array([[0, 0, 0], [25, 3, 0], [30, 30, 1], [0, 20, 0.5], [10, 10, 0]], float)
    t, p = walk_with_stops(stops, jitter=0.0)
    segs = C.stationary_segments(t, p)
    gt_t = np.array([(a + b) / 2 for a, b in segs])
    gt_t[2] = segs[2][0] - 3.0  # 3 s before the device comes to rest at p2: 3.6 m away
    gt = C.GroundTruth([f"p{i}" for i in range(5)], ["outdoor"] * 5, gt_t, stops.copy())
    traj = (t, p, np.tile([0, 0, 0, 1.0], (len(t), 1)))
    s = sensitivity.treatments(traj, gt, C.Calib(np.zeros(3), np.zeros(3)), "p2")
    assert s["n"] == 5 and s["protocol"]["point"] > 1.0 and s["protocol"]["rmse_3d"] > 0.5
    assert s["without"]["rmse_3d"] < 1e-6
    assert s["next_rest"]["rmse_3d"] < 1e-6 and s["next_rest"]["starts_after_s"] == pytest.approx(3.0, abs=0.01)
    assert sensitivity.treatments(traj, gt, C.Calib(np.zeros(3), np.zeros(3)), "nope") is None

    summary = {"points": [{"id": "a", "err_map": [0.3, 0.0, 0.0]}, {"id": "b", "err_map": [0.0, 0.0, 1.2]},
                          {"id": "c", "err_map": [0.0, 0.4, 0.0]}]}
    m = sensitivity.map_frame_without(summary, "b")
    assert m["all"]["n"] == 3 and m["without"]["n"] == 2
    assert m["without"]["rmse_3d"] == pytest.approx(np.sqrt((0.09 + 0.16) / 2))
    assert m["without"]["max_3d"] == pytest.approx(0.4) and m["all"]["max_3d"] == pytest.approx(1.2)


def test_init_diag_reads_the_attempts_upstream_prints():
    """`motion_init` prints one line per iteration and one `mn:` line per attempt; the verdict
    follows voxelslam.cpp:649-674."""
    from star.eval import init_diag

    def attempt(rel, g, eig):
        return [f"{i}: 0.1 0.2 {g}: {g} {r}" for i, r in enumerate(rel)] + [f"mn: {eig[0]} {eig[1]} {eig[2]}", "init time: 0.5"]

    log = "\n".join(
        attempt([0.99, 0.30, 0.04, 0.008], 9.80, (8.4, 43.1, 65.5))          # converged, too few planes one way
        + ["\x1b[33m[ WARN] Reset\x1b[0m"]
        + attempt([0.99, 0.5] + [5.205] * 8, 9.55, (0.0, 0.0, 0.0))        # every trial step rejected
        + attempt([0.9, 0.4, 0.3, 0.2, 0.15, 0.2, 0.1, 0.12, 0.2, 0.7], 10.07, (0.0, 0.0, 0.0))
        + attempt([0.99, 0.30, 0.04, 0.008], 10.20, (40.0, 50.0, 60.0))     # gravity norm outside 9.6-10.0
        + attempt([0.95, 0.27, 0.03, 0.005], 9.82, (48.0, 93.0, 263.0))[:-2]  # `mn:` line lost
        + attempt([0.95, 0.27, 0.03, 0.005], 9.82, (48.0, 93.0, 263.0))
        + attempt([0.99, 0.01, 0.2, 0.3], 9.8, (0.0, 0.0, 0.0))             # below 0.05 before iteration 2 does not count
        + ["0: 0.1 0.2 9.8: 9.8 0.99", "1: 0.1 0.2 9.8: 9.8 0.3", "2: 0.1 0.2 9.8: 9.8 0.001",
           "mn: 2.349753 14.1\x1b[33m[WARN] [1797317146.380, 1762269342.963]: Reset\x1b[0m"])  # cut short
    a = init_diag.attempts(log)
    assert [x["verdict"] for x in a] == ["degenerate", "no convergence: stuck", "no convergence: slow",
                                         "gravity norm", "unknown (output lost)", "ok", "no convergence: slow",
                                         "degenerate"]
    assert a[7]["eig"] == [pytest.approx(2.349753)] and a[7]["planes"] is None
    assert a[0]["planes"] == pytest.approx(117.0) and a[0]["iterations"] == 4 and a[1]["iterations"] == 10
    assert a[5]["g_norm"] == pytest.approx(9.82) and a[5]["rel_change"][-1] == pytest.approx(0.005)


def test_init_diag_counts_planes_per_direction():
    """A floor and one wall: planes in two directions, none in the third, so the smallest
    eigenvalue of the normal scatter is 0 however many planes there are."""
    from star.eval import init_diag

    rng = np.random.default_rng(0)
    g = np.stack(np.meshgrid(np.arange(0.05, 4, 0.1), np.arange(0.05, 4, 0.1)), -1).reshape(-1, 2)
    floor = np.column_stack([g, 0.3 + rng.normal(0, 0.005, len(g))])
    wall = np.column_stack([g[:, 0], 3.7 + rng.normal(0, 0.005, len(g)), 1 + g[:, 1]])
    up = np.array([0.0, 0.0, 1.0])
    s = init_diag.scene_stats(np.vstack([floor, wall]), up, 0.0025)
    assert s["ground_like"] == 16 and s["wall_like"] == 16 and s["planes"] == 32
    assert s["eig"][0] < 0.01 and s["eig"][1] == pytest.approx(16, abs=0.01) and s["weakest_vertical"] < 0.01
    assert sum(s["eig"]) == pytest.approx(s["planes"])
    # a second wall across the first fills the third direction
    wall2 = np.column_stack([3.7 + rng.normal(0, 0.005, len(g)), g[:, 0], 1 + g[:, 1]])
    s2 = init_diag.scene_stats(np.vstack([floor, wall, wall2]), up, 0.0025)
    assert s2["eig"][0] >= 8
    # preprocessing: every 3rd point, nothing inside the blind zone, one point per 0.1 m cell
    scan = np.array([[0.1, 0, 0], [9, 9, 9], [9, 9, 9], [1.0, 0, 0], [9, 9, 9], [9, 9, 9], [1.01, 0.01, 0]])
    assert len(init_diag.preprocess([scan])) == 1


# --- error against a ground-truth trajectory (star.eval.ate) -------------------------------------

def _wandering_traj(n=600, seed=3):
    """10 Hz poses turning about all three axes, so that a lever is observable."""
    t = 100.0 + 0.1 * np.arange(n)
    s = 0.1 * np.arange(n)
    p = np.stack([3 * np.sin(0.2 * s), 2 * np.cos(0.13 * s), 0.3 * np.sin(0.5 * s)], axis=1)
    q = Rotation.from_euler("zyx", np.stack([0.4 * s, 0.5 * np.sin(0.3 * s), 0.4 * np.cos(0.2 * s)], axis=1)).as_quat()
    return t, p, q


def _gt_of(traj, lever, rate=100.0, shift=0.0):
    """Ground truth at `rate`: the lever point of the trajectory in another world frame."""
    from scipy.interpolate import CubicSpline
    from scipy.spatial.transform import Slerp
    t, p, q = traj
    tg = np.arange(t[0], t[-1], 1.0 / rate)
    pg = CubicSpline(t, p)(tg + shift) + Slerp(t, Rotation.from_quat(q))(np.clip(tg + shift, t[0], t[-1])).apply(lever)
    W = Rotation.from_euler("zyx", [1.0, 0.2, -0.1])
    return tg, W.apply(pg) + [5.0, -2.0, 1.0]


def test_ate_is_zero_for_the_same_motion_and_sees_a_wrong_lever():
    from star.eval import ate
    traj, lever = _wandering_traj(), np.array([-0.078, -0.066, -0.001])
    gt_t, gt_p = _gt_of(traj, lever)
    s = ate.ate(traj, gt_t, gt_p, lever)
    assert s["n"] >= len(traj[0]) - 2 and s["rmse"] < 1e-3   # the ends have no ground truth on one side
    assert ate.ate(traj, gt_t, gt_p, -lever)["rmse"] > 0.1
    np.testing.assert_allclose(ate.fit_lever(traj, gt_t, gt_p), lever, atol=1e-3)


def test_ate_leaves_out_poses_in_gaps_of_the_ground_truth():
    from star.eval import ate
    traj = _wandering_traj()
    gt_t, gt_p = _gt_of(traj, np.zeros(3))
    hole = (gt_t > 120.0) & (gt_t < 130.0)                   # the markers were not seen for 10 s
    s = ate.ate(traj, gt_t[~hole], gt_p[~hole])
    assert len(traj[0]) - 104 <= s["n"] <= len(traj[0]) - 99 and s["rmse"] < 1e-3
    assert not ((s["t"] > 120.05) & (s["t"] < 129.95)).any()
    assert ate.ate(traj, gt_t[:2], gt_p[:2]) is None


def test_ate_clock_offset():
    from star.eval import ate
    traj = _wandering_traj()
    gt_t, gt_p = _gt_of(traj, np.zeros(3), shift=-0.05)      # the ground truth's clock is 50 ms ahead
    assert ate.ate(traj, gt_t, gt_p)["rmse"] > 0.02
    assert ate.ate(traj, gt_t, gt_p, time_offset=0.05)["rmse"] < 2e-3


def test_ate_across_a_gap_reports_what_accumulated_outside():
    from star.eval import ate
    traj = _wandering_traj()
    gt_t, gt_p = _gt_of(traj, np.zeros(3))
    hole = (gt_t > 120.0) & (gt_t < 140.0)                   # out of the tracked volume for 20 s
    gt_t, gt_p = gt_t[~hole], gt_p[~hole]
    assert ate.across_gap(traj, gt_t, gt_p)["rmse_after"] < 1e-3
    assert ate.across_gap(traj, gt_t, gt_p, min_gap=30.0) is None
    t, p, q = traj
    p = p + np.where(t[:, None] > 130.0, [0.3, 0.0, 0.0], 0.0)   # the estimate slips by 0.3 m while outside
    g = ate.across_gap((t, p, q), gt_t, gt_p)
    assert g["gap_s"] == pytest.approx(20.0, abs=0.02) and g["rmse_before"] < 1e-3
    assert g["rmse_after"] == pytest.approx(0.3, abs=2e-3) and g["first_after"] == pytest.approx(0.3, abs=2e-3)
    assert 0.05 < ate.ate((t, p, q), gt_t, gt_p)["rmse"] < 0.3   # one fit to everything spreads it
