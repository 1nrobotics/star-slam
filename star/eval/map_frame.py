"""`star eval --map-frame`: errors of a run that loaded a prior map, in the frame of that map.

Alignment M: the SE(3) from the map frame to ENU is fitted to the checkpoints of the *map* run
(its alignment B) and applied unchanged to the poses of the new run. Nothing is fitted to the
new run's checkpoints, so the error contains everything a user of the map would see: the map's
own error, the error of the map's alignment, and how well the new session is tied to the map.

Both sequences are expressed in the ENU frame of the map run (anchored at its first checkpoint).
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..datasets import rtk_slam
from ..export import read_tum
from . import align, checkpoints


def _estimates(traj, gt, calib):
    """Checkpoint estimates of a trajectory, by the same rule as `checkpoints.evaluate`."""
    t, p, q = traj
    prm = checkpoints.StationaryParams()
    base = align.lever(p, q, calib.base_center)
    idx = np.flatnonzero((gt.t >= t[0] - prm.max_gap) & (gt.t <= t[-1] + prm.max_gap))
    assoc = checkpoints.associate(t, base, gt.t[idx], "stationary", prm)
    return [(int(i), a) for i, a in zip(idx, assoc) if a.mode != "none"]


def fit(traj, gt, calib, exclude: tuple = ()):
    """R, t (frame of `traj` -> ENU) fitted to the trajectory's own checkpoints, and the fit's
    statistics. With `exclude` empty this is alignment B of `star eval`."""
    rows = [(i, a) for i, a in _estimates(traj, gt, calib) if gt.ids[i] not in exclude]
    est, ref = np.array([a.est for _, a in rows]), gt.enu[[i for i, _ in rows]]
    R, t = align.umeyama_se3(est, ref)
    return R, t, checkpoints.error_stats(align.apply(R, t, est) - ref)


def errors(traj, gt, calib, R, tt, after: float | None = None) -> dict:
    """Checkpoint errors of `traj` under the given transform (alignment M). `gt` must be in the
    ENU frame the transform maps to.

    after: only checkpoints whose stationary period starts at or after this time [s, clock of
    the trajectory] are used. For a real-time trajectory this is the moment the first loop to
    the map took effect (`in_map_frame_from`): before it the poses are in the new session's
    own frame.
    """
    rows = _estimates(traj, gt, calib)
    skipped = [gt.ids[i] for i, a in rows if after is not None and _start(a) < after]
    rows = [(i, a) for i, a in rows if after is None or _start(a) >= after]
    res = {"after": after, "skipped_before_relocalisation": skipped, "checkpoints": len(rows), "points": []}
    if not rows:
        return res
    est, ref = np.array([a.est for _, a in rows]), gt.enu[[i for i, _ in rows]]
    env = [gt.env[i] for i, _ in rows]
    err = align.apply(R, tt, est) - ref
    res["stats"] = checkpoints.grouped_stats(err, env)
    if len(rows) >= 3:
        # The same points with the transform fitted to them (alignment B of this subset), and
        # how far that best fit is from the map's transform.
        Rb, tb = align.umeyama_se3(est, ref)
        res["own_fit"] = checkpoints.grouped_stats(align.apply(Rb, tb, est) - ref, env)
        c = est.mean(0)
        res["map_vs_own_fit"] = {
            "rotation_deg": float(np.degrees(Rotation.from_matrix(Rb.T @ R).magnitude())),
            "offset_at_centroid_m": float(np.linalg.norm(align.apply(R, tt, c) - align.apply(Rb, tb, c)))}
    for (i, a), e in zip(rows, err):
        res["points"].append({"id": gt.ids[i], "env": gt.env[i], "t_gt": float(gt.t[i]), "assoc": a.mode,
                              "seg_start": float(a.seg[0]), "seg_end": float(a.seg[1]), "err_map": e.tolist()})
    return res


def in_map_frame_from(rt, final, t_edge: float) -> dict | None:
    """When the real-time trajectory moved into the frame of the map.

    The loop thread finds the first loop to the map at the scan of time `t_edge`, but it works
    behind the odometry (and reads the map first), so the correction reaches the published pose
    later. The final trajectory is in the map frame throughout. D_i = final_i * rt_i^-1 is what
    the real-time pose i still lacks: it stays near its value D_0 at `t_edge` until the
    correction is applied and is near the identity afterwards. Returns the time of the first
    pose from `t_edge` on that is nearer to the identity than to D_0 (distance between poses:
    translation [m] + rotation [rad] x 1 m), and the size of D_0. None: no such pose.
    """
    t, p, q = rt
    tf, pf, qf = final
    j = np.searchsorted(tf, t).clip(1, len(tf) - 1)
    j = np.where(np.abs(tf[j - 1] - t) < np.abs(tf[j] - t), j - 1, j)
    ok = (np.abs(tf[j] - t) < 0.05) & (t >= t_edge - 0.05)
    if not ok.any():
        return None
    t, p, pf = t[ok], p[ok], pf[j[ok]]
    r, rf = Rotation.from_quat(q[ok]), Rotation.from_quat(qf[j[ok]])
    dist = lambda pa, ra, pb, rb: np.linalg.norm(pa - pb, axis=-1) + (ra.inv() * rb).magnitude()
    r0 = rf[0] * r[0].inv()  # D_0
    t0 = pf[0] - r0.apply(p[0])
    size = {"rotation_deg": float(np.degrees(r0.magnitude())), "translation_m": float(np.linalg.norm(pf[0] - p[0]))}
    near_identity = dist(p, r, pf, rf) < dist(r0.apply(p) + t0, r0 * r, pf, rf)
    if not near_identity.any():
        return None
    k = int(np.argmax(near_identity))
    return {"time": float(t[k]), "after_first_edge_s": float(t[k] - t_edge), "correction": size}


def evaluate_run(run_dir: Path, traj: str = "traj_final.tum", out_name: str = "eval_map_final",
                 after: float | None = None, map_exclude: tuple = (), realtime: dict | None = None) -> dict:
    """Alignment M for one trajectory of a run started with `--map`. The map's transform comes
    from the final trajectory of the map run; `map_exclude`: checkpoint ids left out of that fit.
    `realtime`: result of `in_map_frame_from`, stored with the summary."""
    meta = json.loads((run_dir / "meta.json").read_text())
    if not meta.get("prior_map_dir"):
        raise SystemExit(f"{run_dir.name} was not started with --map")
    map_run = Path(meta["prior_map_dir"])
    map_meta = json.loads((map_run / "meta.json").read_text())
    calib = checkpoints.Calib.load(rtk_slam.calib_yaml())
    map_gt, frame = checkpoints.load_gt(rtk_slam.ground_truth_csv(map_meta["sequence"]), None)
    R, tt, fit_stats = fit(read_tum(map_run / "traj_final.tum"), map_gt, calib, tuple(map_exclude))
    gt, _ = checkpoints.load_gt(rtk_slam.ground_truth_csv(meta["sequence"]), frame)
    res = errors(read_tum(run_dir / traj), gt, calib, R, tt, after)
    res = {"sequence": meta["sequence"], "method": meta.get("method"), "trajectory": traj,
           "map": {"run": map_run.name, "sequence": map_meta["sequence"], "trajectory": "traj_final.tum",
                   "excluded": list(map_exclude), "R": R.tolist(), "t": tt.tolist(), "fit": fit_stats},
           "enu_origin": frame.origin, **({"realtime_in_map_frame": realtime} if realtime else {}), **res}
    out = run_dir / out_name
    out.mkdir(exist_ok=True)
    (out / "summary.json").write_text(json.dumps(res, indent=2))
    with open(out / "checkpoints.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["id", "env", "t_gt", "assoc", "map_de", "map_dn", "map_du", "map_d3"])
        for r in res["points"]:
            w.writerow([r["id"], r["env"], r["t_gt"], r["assoc"]] + ["%.4f" % v for v in r["err_map"]]
                       + ["%.4f" % float(np.linalg.norm(r["err_map"]))])
    return res


def _start(a) -> float:
    return a.seg[0] if a.mode == "stationary" else a.t_used


def format_summary(s: dict) -> str:
    m = s["map"]
    lines = [f"## {s['sequence']} {s['trajectory']} in the frame of the map {m['run']} ({m['sequence']})",
             f"map frame -> ENU from the map run's {m['fit']['n']} checkpoints (fit RMSE {m['fit']['rmse_3d']:.3f} m"
             + (f", without {', '.join(m['excluded'])}" if m["excluded"] else "") + "); not fitted to this run",
             "| alignment | group | n | RMSE 3D [m] | RMSE horiz | RMSE vert | max 3D |", "|---|---|---|---|---|---|---|"]
    for name, key in (("M: map frame", "stats"), ("B: fitted to these points", "own_fit")):
        for g, st in s.get(key, {}).items():
            if st["n"]:
                lines.append(f"| {name} | {g} | {st['n']} | {st['rmse_3d']:.3f} | {st['rmse_h']:.3f} "
                             f"| {st['rmse_v']:.3f} | {st['max_3d']:.3f} |")
    if "map_vs_own_fit" in s:
        d = s["map_vs_own_fit"]
        lines.append(f"\nmap transform vs this run's best fit: {d['rotation_deg']:.3f} deg, "
                     f"{d['offset_at_centroid_m']:.3f} m at the centroid of the checkpoints")
    if s["after"] is not None:
        if "realtime_in_map_frame" in s:
            r = s["realtime_in_map_frame"]
            if "correction" in r:
                lines.append(f"real-time pose in the map frame {r['after_first_edge_s']:.1f} s after the scan of the first "
                             f"loop (correction {r['correction']['rotation_deg']:.1f} deg, "
                             f"{r['correction']['translation_m']:.2f} m)")
            else:  # star localization: published only once localized
                lines.append(f"real-time poses published from {r['after_first_edge_s']:.1f} s after the keyframe of "
                             "the first match with the map")
        lines.append(f"only checkpoints after t = {s['after']:.3f}; skipped: {s['skipped_before_relocalisation'] or 'none'}")
    return "\n".join(lines)
