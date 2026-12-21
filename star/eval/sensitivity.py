"""How much one checkpoint decides a result: `python -m star.eval.sensitivity <run> [--id MS0004]`.

A diagnostic, not part of the protocol of `star eval`: nothing is written to the run directory.
For each trajectory of the run it prints the RMSE 3D of alignment B (SE(3) fitted to the
checkpoints) under three treatments of the named checkpoint:

  protocol   as `star eval`
  without    the checkpoint left out (the fit is redone on the others)
  next rest  the checkpoint's estimate taken from the first stationary period that starts
             after its time stamp, instead of the one `star eval` associates with it

For a run started with `--map` it also prints alignment M (star/eval/map_frame.py) with and
without the checkpoint; the map's transform is not refitted.

Written for MS0004 of construction_seq1, whose ground-truth time stamp lies before the device
comes to rest (docs/results/comparison.md).
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from ..datasets import rtk_slam
from ..export import read_tum
from ..paths import runs_root
from . import align, checkpoints


def _rmse(est, ref):
    R, t = align.umeyama_se3(est, ref)
    d = np.linalg.norm(align.apply(R, t, est) - ref, axis=1)
    return float(np.sqrt((d ** 2).mean())), d


def treatments(traj, gt, calib, pid: str) -> dict | None:
    """RMSE 3D and largest error of alignment B under the three treatments of checkpoint `pid`.
    None: the checkpoint has no estimate in this trajectory."""
    t, p, q = traj
    prm = checkpoints.StationaryParams()
    base = align.lever(p, q, calib.base_center)
    idx = np.flatnonzero((gt.t >= t[0] - prm.max_gap) & (gt.t <= t[-1] + prm.max_gap))
    assoc = checkpoints.associate(t, base, gt.t[idx], "stationary", prm)
    keep = [k for k, a in enumerate(assoc) if a.mode != "none"]
    ids = [gt.ids[idx[k]] for k in keep]
    if pid not in ids:
        return None
    i = ids.index(pid)
    est, ref = np.array([assoc[k].est for k in keep]), gt.enu[idx[keep]]
    out = {"n": len(ids)}
    r, d = _rmse(est, ref)
    out["protocol"] = {"rmse_3d": r, "max_3d": float(d.max()), "point": float(d[i])}
    m = np.arange(len(ids)) != i
    r, d = _rmse(est[m], ref[m])
    out["without"] = {"rmse_3d": r, "max_3d": float(d.max())}
    later = [s for s in checkpoints.stationary_segments(t, base, prm) if s[0] > gt.t[idx[keep[i]]]]
    if later:
        s = later[0]
        m = (t >= s[0] + prm.trim) & (t <= s[1] - prm.trim)  # as checkpoints.associate
        est2 = est.copy()
        est2[i] = base[m if m.any() else (t >= s[0]) & (t <= s[1])].mean(axis=0)
        r, d = _rmse(est2, ref)
        out["next_rest"] = {"rmse_3d": r, "max_3d": float(d.max()), "point": float(d[i]),
                            "starts_after_s": float(s[0] - gt.t[idx[keep[i]]])}
    return out


def map_frame_without(summary: dict, pid: str) -> dict | None:
    """Alignment M of an `eval_map*/summary.json` with and without checkpoint `pid`."""
    e = {r["id"]: np.array(r["err_map"]) for r in summary["points"]}
    if pid not in e:
        return None
    stats = lambda err: {k: checkpoints.error_stats(err)[k] for k in ("n", "rmse_3d", "rmse_h", "rmse_v", "max_3d")}
    return {"all": stats(np.array(list(e.values()))),
            "without": stats(np.array([v for k, v in e.items() if k != pid]))}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("run", help="run id (under $STAR_DATA_ROOT/runs) or path")
    ap.add_argument("--id", default="MS0004", help="checkpoint id")
    args = ap.parse_args(argv)
    run = Path(args.run) if Path(args.run).is_dir() else runs_root() / args.run
    meta = json.loads((run / "meta.json").read_text())
    calib = checkpoints.Calib.load(rtk_slam.calib_yaml())
    gt, _ = checkpoints.load_gt(rtk_slam.ground_truth_csv(meta["sequence"]), None)
    print(f"## {run.name} ({meta['sequence']}), checkpoint {args.id}")
    for f in sorted(run.glob("traj_*.tum")):
        s = treatments(read_tum(f), gt, calib, args.id)
        if s is None:
            print(f"{f.name}: no estimate for {args.id}")
            continue
        line = (f"{f.name}: B protocol {s['protocol']['rmse_3d']:.3f} (max {s['protocol']['max_3d']:.3f}, "
                f"{args.id} {s['protocol']['point']:.3f}) | without {s['without']['rmse_3d']:.3f} "
                f"(max {s['without']['max_3d']:.3f}, n {s['n'] - 1})")
        if "next_rest" in s:
            n = s["next_rest"]
            line += (f" | at the rest starting {n['starts_after_s']:.1f} s after its stamp {n['rmse_3d']:.3f} "
                     f"(max {n['max_3d']:.3f}, {args.id} {n['point']:.3f})")
        print(line)
    for d in sorted(run.glob("eval_map*")):
        s = map_frame_without(json.loads((d / "summary.json").read_text()), args.id)
        if s is None:
            continue
        a, w = s["all"], s["without"]
        print(f"{d.name}: M all {a['rmse_3d']:.3f} (h {a['rmse_h']:.3f}, v {a['rmse_v']:.3f}, max {a['max_3d']:.3f}, "
              f"n {a['n']}) | without {w['rmse_3d']:.3f} (h {w['rmse_h']:.3f}, v {w['rmse_v']:.3f}, "
              f"max {w['max_3d']:.3f}, n {w['n']})")


if __name__ == "__main__":
    main()
