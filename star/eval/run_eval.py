"""`star eval`: checkpoint errors for one run directory, plus official cross-check."""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

from ..datasets import rtk_slam
from ..export import read_tum, write_tum
from . import align, checkpoints, official, perf

OFFICIAL_GEOID = 48.22  # constant used by rtk-slam-eval coords.py
CROSS_TOL = 1e-3        # m


def _load(seq, geoid):
    gt, frame = checkpoints.load_gt(rtk_slam.ground_truth_csv(seq), None, geoid)
    rtk = checkpoints.load_rtk(rtk_slam.rtk_txt(seq), frame)
    return gt, frame, rtk


def evaluate_run(run_dir: Path, cross_check: bool = True, traj: str = "traj_imu.tum",
                 out_name: str = "eval") -> dict:
    """Evaluate one trajectory of a run. `traj_imu.tum` is the real-time trajectory; methods
    with a back end also write `traj_final.tum` (poses after all optimisation)."""
    meta = json.loads((run_dir / "meta.json").read_text())
    seq = meta["sequence"]
    calib = checkpoints.Calib.load(rtk_slam.calib_yaml())
    traj_name = traj
    traj = read_tum(run_dir / traj_name)
    out = run_dir / out_name
    out.mkdir(exist_ok=True)

    gt, frame, rtk = _load(seq, "gcg2016")
    main = checkpoints.evaluate(traj, gt, rtk, calib, mode="stationary")
    summary = {"sequence": seq, "input": meta.get("input", seq), "method": meta.get("method"),
               "trajectory": traj_name, "enu_origin": frame.origin,
               "geoid": "GCG2016", "main": main}

    # Base-center trajectory after alignment A, in the ENU frame (for plots / official script).
    t, p, q = traj
    R, tt = np.array(main["alignments"]["rtk"]["R"]), np.array(main["alignments"]["rtk"]["t"])
    base_enu = align.apply(R, tt, align.lever(p, q, calib.base_center))
    write_tum(out / "traj_base_enu_rtk.tum", t, base_enu, np.tile([0, 0, 0, 1.0], (len(t), 1)))

    summary["rtk_baseline"] = rtk_baseline(main, traj, gt, rtk, calib)

    if cross_check:
        gt_c, frame_c, rtk_c = _load(seq, OFFICIAL_GEOID)
        compat = checkpoints.evaluate(traj, gt_c, rtk_c, calib, mode="nearest")
        Rc, tc = np.array(compat["alignments"]["rtk"]["R"]), np.array(compat["alignments"]["rtk"]["t"])
        base_c = align.apply(Rc, tc, align.lever(p, q, calib.base_center))
        off = official.run(rtk_slam.eval_repo(), seq, t, base_c, frame_c.origin, out)
        ours_abs = compat["alignments"]["rtk"]["stats"]["all"]["rmse_3d"]
        ours_se3 = compat["alignments"]["checkpoints"]["stats"]["all"]["rmse_3d"] \
            if "checkpoints" in compat["alignments"] else None
        cc = {"official": off, "ours_nearest_const_geoid": {"n": compat["checkpoints_matched"],
                                                             "rtk_aligned_rmse_3d": ours_abs,
                                                             "se3_rmse_3d": ours_se3},
              "diff_abs": abs(off["rmse_3d"] - ours_abs),
              "diff_se3": None if ours_se3 is None or "rmse_3d_rel" not in off
              else abs(off["rmse_3d_rel"] - ours_se3)}
        cc["n_match"] = off["n_pts"] == compat["checkpoints_matched"]
        cc["se3_agrees"] = cc["diff_se3"] is not None and cc["diff_se3"] <= CROSS_TOL
        summary["cross_check"] = cc
        summary["compat"] = compat

    summary["performance"] = perf.summarize(run_dir)
    (out / "summary.json").write_text(json.dumps(summary, indent=2))
    _write_points(out / "checkpoints.csv", main)
    return summary


def rtk_baseline(main: dict, traj, gt, rtk: dict, calib, min_epochs: int = 5,
                 trim: float = 0.5) -> dict:
    """Error of RTK itself at the checkpoints, for comparison with the SLAM errors.

    For every checkpoint whose stationary period has at least `min_epochs` usable RTK epochs
    (same status/std filter as alignment A), the mean antenna position is moved to the base
    centre and compared with the total-station ground truth. RTK gives no orientation, so the
    lever arm (antenna -> base centre, about 0.27 m) is rotated with the SLAM attitude after
    alignment A; that is the only way the SLAM trajectory enters this number.
    """
    t, _, q = traj
    prm = checkpoints.RtkFitParams()
    good = (rtk["status"] == prm.status) & (rtk["std"] <= prm.max_std)
    R_align = np.array(main["alignments"]["rtk"]["R"])
    arm = align.lever(np.zeros((len(t), 3)), q, calib.base_center - calib.antenna) @ R_align.T
    gt_enu = dict(zip(gt.ids, gt.enu))
    rows = []
    for r in main["points"]:
        a, b = r["seg_start"] + trim, r["seg_end"] - trim
        m = good & (rtk["t"] >= a) & (rtk["t"] <= b)
        k = (t >= a) & (t <= b)
        if r["assoc"] != "stationary" or m.sum() < min_epochs or not k.any():
            continue
        e = rtk["enu"][m].mean(axis=0) + arm[k].mean(axis=0) - gt_enu[r["id"]]
        rows.append({"id": r["id"], "env": r["env"], "epochs": int(m.sum()), "err_rtk_only": e.tolist(),
                     "err_slam_A": r["err_rtk"], "err_slam_B": r.get("err_checkpoints")})
    span = (rtk["t"] >= t[0]) & (rtk["t"] <= t[-1])
    out = {"n": len(rows), "points": rows, "epochs_in_span": int(span.sum()),
           "epochs_usable": int((span & good).sum()),
           "usable_fraction": float((span & good).sum() / max(span.sum(), 1))}
    if rows:
        for key in ("err_rtk_only", "err_slam_A", "err_slam_B"):
            if rows[0][key] is not None:
                out[key.replace("err_", "stats_")] = checkpoints.error_stats(np.array([x[key] for x in rows]))
    return out


def _write_points(path: Path, res: dict) -> None:
    cols = ["id", "env", "t_gt", "assoc", "gt_in_segment", "seg_start", "seg_end"]
    names = list(res["alignments"])
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols + [f"{n}_{k}" for n in names for k in ("de", "dn", "du", "d3")])
        for r in res["points"]:
            row = [r[c] for c in cols]
            for n in names:
                e = r[f"err_{n}"]
                row += ["%.4f" % v for v in e] + ["%.4f" % float(np.linalg.norm(e))]
            w.writerow(row)


def format_summary(s: dict) -> str:
    m = s["main"]
    lines = [f"## {s['input']} ({s['sequence']}) {s.get('method') or ''} {s.get('trajectory', '')}: {m['checkpoints_matched']}/{m['checkpoints_in_span']} "
             f"checkpoints, association={m['association']}"]
    lines.append("| alignment | group | n | RMSE 3D [m] | RMSE horiz | RMSE vert | max 3D |")
    lines.append("|---|---|---|---|---|---|---|")
    label = {"rtk": "A: RTK trajectory", "checkpoints": "B: all checkpoints SE(3)"}
    for name in ("rtk", "checkpoints"):
        if name not in m["alignments"]:
            continue
        for g, st in m["alignments"][name]["stats"].items():
            if st["n"]:
                lines.append(f"| {label[name]} | {g} | {st['n']} | {st['rmse_3d']:.3f} | {st['rmse_h']:.3f} "
                             f"| {st['rmse_v']:.3f} | {st['max_3d']:.3f} |")
    fit = m["alignments"]["rtk"]["fit"]
    lines.append(f"\nRTK fit: {fit['epochs_used']} fixed epochs over {fit['span_s']:.0f} s, "
                 f"residual RMSE {fit['residual_rmse']:.3f} m, rejected {fit['epochs_rejected']}")
    rb = s.get("rtk_baseline", {})
    if rb.get("n"):
        lines.append(f"RTK itself at the {rb['n']} checkpoints with a fixed solution: RMSE 3D "
                     f"{rb['stats_rtk_only']['rmse_3d']:.3f} m (SLAM at the same points: "
                     f"A {rb['stats_slam_A']['rmse_3d']:.3f} m)")
    n_in = sum(p["gt_in_segment"] for p in m["points"])
    lines.append(f"stationary detection: {n_in}/{len(m['points'])} GT visit times inside a detected "
                 f"stationary period; unmatched: {m['unmatched'] or 'none'}")
    if "cross_check" in s:
        c = s["cross_check"]
        o = c["official"]
        se3 = "n/a" if c["diff_se3"] is None else f"{c['diff_se3'] * 1e3:.2f} mm"
        lines.append(f"official script (nearest pose, geoid 48.22): n={o['n_pts']}, "
                     f"abs={o['rmse_3d']:.4f}, SE3={o.get('rmse_3d_rel', float('nan')):.4f}; "
                     f"|diff| abs {c['diff_abs'] * 1e3:.2f} mm, SE3 {se3} -> "
                     f"{'OK' if c['se3_agrees'] and c['n_match'] else 'MISMATCH'}")
    pf = s.get("performance", {})
    if "frame_ms" in pf:
        f = pf["frame_ms"]
        lines.append(f"frame time p50 {f['p50']:.1f} ms, p99 {f['p99']:.1f} ms; "
                     f"CPU mean {pf['cpu_percent']['mean']:.0f}% (100% = 1 core); "
                     f"peak RSS {pf['rss_mb']['peak']:.0f} MB")
    return "\n".join(lines)
