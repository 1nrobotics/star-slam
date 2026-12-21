"""Why Voxel-SLAM's initialisation fails or passes: `python -m star.eval.init_diag log|scene ...`.

A diagnostic, not part of the protocol of `star eval`: nothing is written to the run directory.

  log <run or log file>...       every initialisation attempt in `star_slam.log`, from the lines
                                 upstream prints itself (`motion_init`, voxelslam.cpp:563-712)
  scene --seq SEQ [--at S ...]   plane content of the raw scans in a window of the bag
        [--scans N ...]

`scene` is our own re-implementation of the upstream plane test (voxel 1 m, octree down to
0.25 m, more than 5 points, smallest eigenvalue below `min_eigen_value`, ratio to the largest
below 1/4). It is not the upstream code: no motion compensation (use it only where the device
is at rest), no point covariances, no IMU. It reports more planes than upstream does where
there are many (docs/voxel_slam_issues.md, section 8), so read it for the comparison between
places and window lengths, not for absolute numbers.
"""
from __future__ import annotations

import argparse
import re
from pathlib import Path

import numpy as np

from ..paths import runs_root

DEGRADE_EIG = 15.0          # voxelslam.cpp:658, hard-coded
G_NORM = (9.6, 10.0)        # voxelslam.cpp:673, hard-coded
ANSI = re.compile(r"\x1b\[[0-9;]*m")
NUM = r"(-?(?:\d+\.?\d*(?:[eE][+-]?\d+)?|nan|inf))"
ITER = re.compile(rf"^(\d): {NUM} {NUM} {NUM}: {NUM} {NUM}$")
MN = re.compile(rf"mn: {NUM}(?: {NUM} {NUM}(?!\d|\.))?")   # the line can be cut short by another thread's output


def attempts(text: str) -> list[dict]:
    """One dict per initialisation attempt: the relative residual change and gravity norm of
    each iteration, the eigenvalues upstream printed, and why it passed or failed."""
    out, it = [], []
    for line in text.splitlines():
        line = ANSI.sub("", line).strip()
        m = ITER.match(line)
        if m:
            if it and int(m[1]) <= it[-1][0]:      # the `mn:` line of the previous attempt was lost
                out.append(_attempt(it, None))
                it = []
            it.append((int(m[1]), float(m[5]), float(m[6])))
            continue
        m = MN.search(line)
        if m:
            out.append(_attempt(it, [float(x) for x in m.groups() if x is not None]))
            it = []
    return out


def _attempt(it: list, eig: list | None) -> dict:
    rel = [x[2] for x in it]
    g = it[-1][1] if it else float("nan")
    # voxelslam.cpp:649: the degeneracy test is only reached by an iteration >= 2 whose change is below 0.05
    converged = any(i >= 2 and r < 0.05 for i, _g, r in it)
    if eig is None:
        verdict = "unknown (output lost)"
    elif not converged:
        stuck = len(rel) >= 4 and max(rel[-3:]) - min(rel[-3:]) < 1e-9
        verdict = "no convergence: stuck" if stuck else "no convergence: slow"
    elif eig[0] < DEGRADE_EIG:
        verdict = "degenerate"
    elif not G_NORM[0] <= g <= G_NORM[1]:
        verdict = "gravity norm"
    else:
        verdict = "ok"
    return {"iterations": len(it), "rel_change": rel, "g_norm": g, "eig": eig,
            "planes": sum(eig) if eig and len(eig) == 3 else None, "verdict": verdict}


def _points(raw: bytes) -> np.ndarray:
    from ..convert.livox import custom_points_ros1
    p = custom_points_ros1(raw)[1]
    return np.stack([p["x"], p["y"], p["z"]], axis=1).astype(float)


def load_window(bag: Path, at: float, scans: int) -> tuple[list[np.ndarray], np.ndarray]:
    """`scans` consecutive LiDAR scans starting `at` seconds into the bag, and the accelerometer
    samples of the same time span."""
    from rosbags.rosbag1 import Reader

    from ..convert.livox import typestore
    ts = typestore(False)
    pts, acc = [], []
    with Reader(bag) as r:
        conns = [c for c in r.connections if c.topic in ("/livox/lidar", "/livox/imu")]
        for c, _t, raw in r.messages(connections=conns, start=r.start_time + int(at * 1e9)):
            if c.topic == "/livox/lidar":
                if len(pts) == scans:
                    break
                pts.append(_points(raw))
            else:
                a = ts.deserialize_ros1(raw, c.msgtype).linear_acceleration
                acc.append([a.x, a.y, a.z])
    return pts, np.array(acc)


def preprocess(scans: list[np.ndarray], filter_num: int = 3, blind: float = 0.5, down: float = 0.1) -> np.ndarray:
    """Every `filter_num`-th point, nothing closer than `blind`, one point per `down` cell and scan
    (`point_filter_num`, `blind`, `Odometry/down_size` of the configuration)."""
    kept = []
    for s in scans:
        s = s[::filter_num]
        s = s[np.linalg.norm(s, axis=1) > blind]
        _, i = np.unique(np.floor(s / down).astype(np.int64), axis=0, return_index=True)
        kept.append(s[np.sort(i)])
    return np.vstack(kept)


def planes(P: np.ndarray, min_eig: float, size: float = 1.0, max_layer: int = 2, ratio: float = 0.25,
           min_points: int = 5, _layer: int = 0, _out: list | None = None) -> list[tuple]:
    """(normal, number of points, centre) of every voxel that passes the plane test."""
    out = [] if _out is None else _out
    key = np.floor(P / size).astype(np.int64)
    order = np.lexsort(key.T)
    key, P = key[order], P[order]
    cut = np.flatnonzero(np.any(np.diff(key, axis=0) != 0, axis=1)) + 1
    for g in np.split(P, cut):
        if len(g) <= min_points:
            continue
        w, v = np.linalg.eigh(np.cov(g.T, bias=True))
        if w[0] < min_eig and w[0] / w[2] < ratio:
            out.append((v[:, 0], len(g), g.mean(axis=0)))
        elif _layer < max_layer:
            planes(g, min_eig, size / 2, max_layer, ratio, min_points, _layer + 1, out)
    return out


def scene_stats(P: np.ndarray, up: np.ndarray, min_eig: float) -> dict:
    """Plane statistics of the point set `P`; `up` is the vertical direction in the same frame."""
    pl = planes(P, min_eig)
    n = np.array([p[0] for p in pl]).reshape(-1, 3)
    w, v = np.linalg.eigh(n.T @ n)
    c = np.abs(n @ up)
    r = np.linalg.norm(P, axis=1)
    return {"points": len(P), "planes": len(pl), "eig": w.tolist(),
            "ground_like": int((c > 0.9).sum()), "wall_like": int((c < 0.3).sum()),
            "weakest_vertical": float(abs(v[:, 0] @ up)),
            "on_planes": sum(p[1] for p in pl) / len(P),
            "range": {"lt5": float((r < 5).mean()), "5to20": float(((r >= 5) & (r < 20)).mean()),
                      "gt20": float((r >= 20).mean())}}


def _log(args):
    for name in args.run:
        p = Path(name)
        if not p.exists():
            p = runs_root() / name
        if p.is_dir():
            p = p / "star_slam.log"
        print(f"## {p.parent.name if p.name == 'star_slam.log' else p.name}")
        print(" #  it  g-norm  planes  eig0   verdict                  relative residual change per iteration")
        for k, a in enumerate(attempts(p.read_text(errors="replace")), 1):
            e = "    -" if a["planes"] is None else f"{a['planes']:5.0f}"
            e += "      -" if a["eig"] is None else f"  {a['eig'][0]:5.1f}"
            print(f"{k:2d}  {a['iterations']:2d}  {a['g_norm']:6.2f}  {e}   {a['verdict']:<23}  "
                  + " ".join(f"{x:.3f}" for x in a["rel_change"]))


def _scene(args):
    from ..datasets import rtk_slam
    bag = rtk_slam.bag_path(args.seq)
    for at in args.at:
        for n in args.scans:
            scans, acc = load_window(bag, at, n)
            P = preprocess(scans)
            up = acc.mean(axis=0) / np.linalg.norm(acc.mean(axis=0))
            for me in args.min_eig:
                s = scene_stats(P, up, me)
                e, r = s["eig"], s["range"]
                print(f"{args.seq} @ {at:g} s, {len(scans)} scans, min_eig {me:g}: points {s['points']} "
                      f"(<5 m {r['lt5']:.0%}, 5-20 m {r['5to20']:.0%}, >20 m {r['gt20']:.0%}), planes {s['planes']} "
                      f"(ground-like {s['ground_like']}, wall-like {s['wall_like']}), eig {e[0]:.1f} {e[1]:.1f} {e[2]:.1f}, "
                      f"weakest direction {s['weakest_vertical']:.2f} along the vertical")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("log", help="initialisation attempts in star_slam.log")
    a.add_argument("run", nargs="+", help="run id (under $STAR_DATA_ROOT/runs), run directory or log file")
    a.set_defaults(func=_log)
    a = sub.add_parser("scene", help="plane content of a window of raw scans (device at rest)")
    a.add_argument("--seq", required=True)
    a.add_argument("--at", type=float, nargs="+", default=[0.0], help="seconds into the bag")
    a.add_argument("--scans", type=int, nargs="+", default=[10], help="window length in scans (10 Hz)")
    a.add_argument("--min-eig", type=float, nargs="+", default=[0.0025],
                   help="Odometry/min_eigen_value (0.0025); upstream uses 0.02 before the first convergence")
    a.set_defaults(func=_scene)
    args = ap.parse_args(argv)
    args.func(args)


if __name__ == "__main__":
    main()
