"""Position error against a ground-truth trajectory: `python -m star.eval.ate <run>... --gt FILE`.

A diagnostic for data with a motion-capture trajectory (TudoRun, datasets/tudorun/README.md), not part of the
protocol of `star eval` (which is for the checkpoints of RTK-SLAM): nothing is written to the run
directory.

For each `traj_*.tum` of a run:

  1. the measured point is `p + R(q) lever` (`--lever`: where the ground truth's point sits in the
     frame of the pose, metres);
  2. the ground truth is interpolated linearly at each pose's time stamp; poses are left out where
     the two ground-truth samples around them are more than `--max-gap` apart or where there is
     no ground truth;
  3. one SE(3) (no scale) is fitted to all pairs, and the distances that remain are reported.

Where the ground truth has a gap of 10 s or more (the device left the tracked volume and came
back), a second result is printed: the SE(3) fitted to the poses before the gap only, and the
error of the poses after it.

`--diagnose` also prints how the result depends on things the data set does not let us check
independently: the lever (zero, the given one, its negative, and one fitted to this run) and a
constant offset between the two clocks. These are printed to be read, not to be chosen from.
"""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..export import read_tum
from ..paths import runs_root
from . import align


def load_gt(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Time stamps and positions of a TUM file (`t x y z qx qy qz qw`), sorted by time."""
    g = np.loadtxt(path, ndmin=2)
    g = g[np.argsort(g[:, 0], kind="stable")]
    return g[:, 0], g[:, 1:4]


def associate(t: np.ndarray, gt_t: np.ndarray, gt_p: np.ndarray, max_gap: float = 0.05):
    """Ground truth interpolated at `t`. Returns (positions, mask of the usable entries of `t`)."""
    j = np.searchsorted(gt_t, t)                       # gt_t[j-1] < t <= gt_t[j]
    ok = (j > 0) & (j < len(gt_t))
    j = np.clip(j, 1, len(gt_t) - 1)
    ok &= gt_t[j] - gt_t[j - 1] <= max_gap
    w = ((t - gt_t[j - 1]) / np.maximum(gt_t[j] - gt_t[j - 1], 1e-12))[:, None]
    return (1 - w) * gt_p[j - 1] + w * gt_p[j], ok


def ate(traj, gt_t, gt_p, lever=(0.0, 0.0, 0.0), time_offset: float = 0.0, max_gap: float = 0.05) -> dict | None:
    """Errors of `traj` = (t, p, q_xyzw) after an SE(3) fit to the ground truth. `time_offset` is
    added to the pose stamps. None: fewer than 3 poses have ground truth."""
    t, p, q = traj
    ref, ok = associate(t + time_offset, gt_t, gt_p, max_gap)
    if ok.sum() < 3:
        return None
    est = align.lever(p, q, lever)[ok]
    ref = ref[ok]
    R, tr = align.umeyama_se3(est, ref)
    e = align.apply(R, tr, est) - ref
    d = np.linalg.norm(e, axis=1)
    return {"n": int(ok.sum()), "poses": len(t), "rmse": float(np.sqrt((d ** 2).mean())),
            "mean": float(d.mean()), "median": float(np.median(d)), "max": float(d.max()),
            "rmse_xyz": np.sqrt((e ** 2).mean(axis=0)).tolist(),      # in the ground truth's axes
            "gt_path_m": float(np.linalg.norm(np.diff(ref, axis=0), axis=1).sum()),
            "covered_s": float(ok.sum() / max(len(t), 1) * (t[-1] - t[0])),
            "errors": d, "t": t[ok], "R": R, "t_fit": tr}


def across_gap(traj, gt_t, gt_p, lever=(0.0, 0.0, 0.0), max_gap: float = 0.05, min_gap: float = 10.0) -> dict | None:
    """For a trajectory that leaves the tracked volume and comes back: the SE(3) is fitted to the
    poses before the longest gap of the ground truth only, and the error of the poses after it is
    what has accumulated on the way. None: no gap of `min_gap` seconds with 3 poses on both sides."""
    t, p, q = traj
    ref, ok = associate(t, gt_t, gt_p, max_gap)
    inside = (gt_t[:-1] >= t[0]) & (gt_t[1:] <= t[-1])
    d = np.where(inside, np.diff(gt_t), 0.0)
    if not len(d) or d.max() < min_gap:
        return None
    k = int(np.argmax(d))
    before, after = ok & (t <= gt_t[k]), ok & (t >= gt_t[k + 1])
    if before.sum() < 3 or after.sum() < 3:
        return None
    est = align.lever(p, q, lever)
    R, tr = align.umeyama_se3(est[before], ref[before])
    e = np.linalg.norm(align.apply(R, tr, est) - ref, axis=1)
    path = np.linalg.norm(np.diff(p, axis=0), axis=1)
    return {"gap_s": float(d[k]), "n_before": int(before.sum()), "n_after": int(after.sum()),
            "rmse_before": float(np.sqrt((e[before] ** 2).mean())),
            "rmse_after": float(np.sqrt((e[after] ** 2).mean())), "max_after": float(e[after].max()),
            "first_after": float(e[after][0]),
            "path_in_gap_m": float(path[(t[1:] > gt_t[k]) & (t[1:] <= gt_t[k + 1])].sum())}


def fit_lever(traj, gt_t, gt_p, max_gap: float = 0.05, iterations: int = 20):
    """The lever that minimises the error of this trajectory (alternating with the SE(3) fit).
    Only observable when the device turns about more than one axis."""
    t, p, q = traj
    ref, ok = associate(t, gt_t, gt_p, max_gap)
    if ok.sum() < 10:
        return None
    p, ref, Rb = p[ok], ref[ok], Rotation.from_quat(q[ok]).as_matrix()
    lev = np.zeros(3)
    for _ in range(iterations):
        R, tr = align.umeyama_se3(p + Rb @ lev, ref)
        # R (p_i + Rb_i l) + tr = ref_i  ->  Rb_i l = R^T (ref_i - tr) - p_i
        b = (ref - tr) @ R - p
        lev = np.linalg.lstsq(Rb.reshape(-1, 3), b.reshape(-1), rcond=None)[0]
    return lev


def _run_dir(name: str) -> Path:
    return Path(name) if Path(name).is_dir() else runs_root() / name


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("run", nargs="+", help="run id (under $STAR_DATA_ROOT/runs) or run directory")
    ap.add_argument("--gt", required=True, type=Path, help="ground truth, TUM format")
    ap.add_argument("--lever", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("X", "Y", "Z"),
                    help="the ground truth's point in the frame of the poses (m)")
    ap.add_argument("--max-gap", type=float, default=0.05, help="largest gap in the ground truth to interpolate over (s)")
    ap.add_argument("--diagnose", action="store_true", help="dependence on the lever and on a clock offset")
    args = ap.parse_args(argv)
    gt_t, gt_p = load_gt(args.gt)
    for name in args.run:
        run = _run_dir(name)
        print(f"## {run.name}  (ground truth {args.gt.name}, lever {args.lever})")
        for f in sorted(run.glob("traj_*.tum")):
            traj = read_tum(f)
            s = ate(traj, gt_t, gt_p, args.lever, 0.0, args.max_gap)
            if s is None:
                print(f"{f.name}: fewer than 3 poses with ground truth")
                continue
            x = s["rmse_xyz"]
            print(f"{f.name}: RMSE {s['rmse']:.3f} m (x {x[0]:.3f}, y {x[1]:.3f}, z {x[2]:.3f}), median {s['median']:.3f}, "
                  f"max {s['max']:.3f}; {s['n']} of {s['poses']} poses with ground truth, {s['gt_path_m']:.1f} m of it")
            g = across_gap(traj, gt_t, gt_p, args.lever, args.max_gap)
            if g:
                print(f"    fitted before the {g['gap_s']:.0f} s gap of the ground truth only ({g['n_before']} poses, RMSE {g['rmse_before']:.3f}): "
                      f"after it ({g['n_after']} poses, {g['path_in_gap_m']:.0f} m travelled in between) "
                      f"first {g['first_after']:.3f}, RMSE {g['rmse_after']:.3f}, max {g['max_after']:.3f}")
            if not args.diagnose:
                continue
            lev = fit_lever(traj, gt_t, gt_p, args.max_gap)
            for label, l in (("zero", [0, 0, 0]), ("negated", [-v for v in args.lever]), ("fitted to this run", lev)):
                if l is not None:
                    r = ate(traj, gt_t, gt_p, l, 0.0, args.max_gap)
                    print(f"    lever {label} [{l[0]:+.3f} {l[1]:+.3f} {l[2]:+.3f}]: RMSE {r['rmse']:.3f}")
            sweep = [(dt, ate(traj, gt_t, gt_p, args.lever, dt, args.max_gap)) for dt in np.arange(-0.10, 0.1001, 0.01)]
            print("    clock offset added to the pose stamps [s] -> RMSE: "
                  + " ".join(f"{dt:+.2f}:{r['rmse']:.3f}" for dt, r in sweep if r is not None))


if __name__ == "__main__":
    main()
