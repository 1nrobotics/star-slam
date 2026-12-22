"""Drift between the first and the last pose, for the M3DGR corridors:
`python -m star.eval.ends <run>... --seq Corridor01`.

The dataset has no trajectory as ground truth: only the relative pose between the robot standing
at the start and standing at the end, from a marker board that both images see (datasets/m3dgr/README.md,
section 5). For each `traj_*.tum` of a run this prints

  drift     inv(first pose) * last pose against the published pose, both as `first_T_last` in the
            frame of our poses (the Mid-360's IMU). Along the way out and back errors can cancel:
            it is a lower bound of what went wrong in between, not an ATE.
  official  what the dataset's own script (ArUco_evaluate.py) computes. It compares the same
            trajectory pose with the published numbers as they are, which are `last_T_first` in the
            colour camera's frame, so a perfect trajectory does not get 0; its value for a perfect
            trajectory is printed too. Only for comparison with numbers of others.

`--official-python PYTHON` runs the unmodified script as well (from the clone that `star fetch m3dgr`
makes; PYTHON needs evo, colorama and tabulate) and stops if it disagrees with ours.

`--map-run RUN --map-seq SEQ`: the runs were localized in the map of RUN (`star run star --map`).
Both sequences see the same board, so its place in the map (from the first pose of RUN) gives the
true pose of this run's first and last pose in the map frame. Nothing is fitted to the run.

`--wheel` compares the displacement in every 10 s with the wheels' speed (from the bag as downloaded)
along the trajectory's own heading. A diagnostic, not a truth: it tells when a trajectory left the
road in between. `--wheel-from S` starts the dead reckoning at S seconds and prints when the
trajectory is 0.5 m and 1 m away from it, and how far when the state of a localization run changes.

Nothing is written to the run directory.
"""
from __future__ import annotations

import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from ..datasets import m3dgr
from ..export import read_tum
from ..paths import runs_root


def pose(p, q_xyzw) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = Rotation.from_quat(q_xyzw).as_matrix(), p
    return T


def load_gt(path: Path) -> tuple[np.ndarray, float]:
    """The published pose as it is in the file, and its duration in seconds."""
    rows = [l.split() for l in path.read_text().splitlines() if l.strip()]
    T = np.eye(4)
    T[:3, :3] = [[float(v) for v in r] for r in rows[:3]]
    T[:3, 3] = [float(r[0]) for r in rows[3:6]]
    return T, float(rows[6][-1].rstrip("s"))


def first_T_last(gt: np.ndarray, imu_T_camera: np.ndarray) -> np.ndarray:
    """The published pose, `last_T_first` of the camera, as `first_T_last` of the IMU."""
    return imu_T_camera @ np.linalg.inv(gt) @ np.linalg.inv(imu_T_camera)


def difference(true: np.ndarray, est: np.ndarray, up=None) -> dict:
    """Position error in the frame of `true`'s parent, the angle between the two orientations, and,
    with `up` in that frame, the vertical part of the position error."""
    d = est[:3, 3] - true[:3, 3]
    out = {"trans": float(np.linalg.norm(d)),
           "rot_deg": float(np.degrees(Rotation.from_matrix(true[:3, :3].T @ est[:3, :3]).magnitude()))}
    if up is not None:
        up = np.asarray(up, float) / np.linalg.norm(up)
        out["vertical"] = float(d @ up)
        out["horizontal"] = float(np.linalg.norm(d - (d @ up) * up))
    return out


def official_numbers(first_T_last_est: np.ndarray, gt: np.ndarray) -> tuple[float, float]:
    """Translation and rotation error as ArUco_evaluate.py defines them."""
    return (float(np.linalg.norm(gt[:3, 3] - first_T_last_est[:3, 3])),
            float(np.linalg.norm(gt[:3, :3] - first_T_last_est[:3, :3])))


def drift(traj, gt: np.ndarray, imu_T_camera: np.ndarray, up=None) -> dict:
    t, p, q = traj
    est = np.linalg.inv(pose(p[0], q[0])) @ pose(p[-1], q[-1])
    out = difference(first_T_last(gt, imu_T_camera), est, up)
    out["path"] = float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())
    out["official"] = official_numbers(est, gt)
    return out


def as_printed(v: float) -> float:
    """What is left of a number in the script's table: two decimals, then six significant digits."""
    return float(f"{float(f'{v:.2f}'):g}")


def run_official(python: str, script: Path, gt_file: Path, traj) -> tuple[float, float]:
    """The unmodified script on one trajectory: its translation and rotation error, as printed."""
    t, p, q = traj
    with tempfile.TemporaryDirectory() as d:
        f = Path(d) / "traj.tum"      # without our header line, which the script refuses
        f.write_text("".join("%.9f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n" % (a, *b, *c) for a, b, c in zip(t, p, q)))
        out = subprocess.run([python, "-I", str(script), str(gt_file), str(f)], capture_output=True, text=True, check=True).stdout
    row = next((l for l in out.splitlines() if str(f) in l), None)
    if row is None:
        raise RuntimeError(f"no result from {script}:\n{out}")
    cells = [c.strip() for c in re.sub(r"\x1b\[[0-9;]*m", "", row).strip("| ").split("|")]
    return float(cells[2]), float(cells[3])


def still(t: float, info: dict, end: bool) -> bool:
    """Is the robot still standing (start), or standing again (end), at time `t`?"""
    s = t - info["first_scan"]
    return s >= info["still_from"] if end else s <= info["still_until"]


def board_poses() -> dict:
    """camera_T_board in the first and last image of each sequence."""
    b = yaml.safe_load(m3dgr.BOARD_POSES.read_text())["poses"]
    return {s: {k: pose(v["t"], v["q_xyzw"]) for k, v in e.items()} for s, e in b.items()}


def in_map(traj, seq: str, map_traj, map_seq: str, boards: dict, imu_T_camera: np.ndarray, end: bool) -> dict:
    """Error of the first (or last, `end`) pose of `traj`, given in the frame of `map_traj`. `up`:
    z of the first pose of the map run is not vertical, so no split into vertical and horizontal."""
    _, p, q = map_traj
    map_T_board = pose(p[0], q[0]) @ imu_T_camera @ boards[map_seq]["first"]
    k = "last" if end else "first"
    true = map_T_board @ np.linalg.inv(boards[seq][k]) @ np.linalg.inv(imu_T_camera)
    i = -1 if end else 0
    return difference(true, pose(traj[1][i], traj[2][i]))


def wheel_speed(bag: Path) -> tuple[np.ndarray, np.ndarray]:
    """Stamps and forward speed of the wheel odometry in the downloaded bag."""
    from rosbags.highlevel import AnyReader

    with AnyReader([bag]) as r:
        con = [c for c in r.connections if c.topic == "/odom"]
        rows = [(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.twist.twist.linear.x)
                for m in (r.deserialize(raw, c.msgtype) for c, _, raw in r.messages(con))]
    return tuple(np.array(sorted(rows)).T)


def dead_reckoning(traj, wheel) -> np.ndarray:
    """Positions from the wheels' speed along the trajectory's own heading, from its first pose. The
    forward direction in the frame of the poses is the median over the trajectory's own steps."""
    t, p, q = traj
    R = Rotation.from_quat(q).as_matrix()
    dt = np.diff(t)
    v = np.interp((t[1:] + t[:-1]) / 2, *wheel)
    step = np.einsum("nji,nj->ni", R[:-1], np.diff(p, axis=0)) / dt[:, None]   # in the frame of the pose
    forward = np.median(step[v > 0.5] / v[v > 0.5, None], axis=0)
    forward /= np.linalg.norm(forward)
    return p[0] + np.concatenate([np.zeros((1, 3)), np.cumsum((R[:-1] @ forward) * (v * dt)[:, None], axis=0)])


def against_wheels(traj, wheel, window: float = 10.0, limit: float = 1.0) -> dict:
    """How far the displacement in windows of `window` seconds is from that of `dead_reckoning`: the
    largest difference, and the start of the first window where it exceeds `limit` metres (or None)."""
    t, p, _ = traj
    d = p - dead_reckoning(traj, wheel)
    j = np.searchsorted(t, t + window)
    i = np.flatnonzero(j < len(t))
    e = np.linalg.norm(d[j[i]] - d[i], axis=1)
    over = np.flatnonzero(e > limit)
    return {"worst": float(e.max()), "worst_at": float(t[i[e.argmax()]]), "first_over": float(t[i[over[0]]]) if len(over) else None}


def since(traj, wheel, t0: float) -> tuple[np.ndarray, np.ndarray]:
    """Stamps and the distance between the trajectory and dead reckoning that starts from its pose at `t0`."""
    d = traj[1] - dead_reckoning(traj, wheel)
    k = min(int(np.searchsorted(traj[0], t0)), len(d) - 1)
    return traj[0][k:], np.linalg.norm(d[k:] - d[k], axis=1)


def load_states(run: Path) -> list[tuple[float, str]]:
    f = run / "star_slam" / "states.txt"
    rows = [l.split() for l in f.read_text().splitlines() if not l.startswith("#")] if f.exists() else []
    return [(float(r[0]), r[1]) for r in rows]


def _run_dir(name: str) -> Path:
    return Path(name) if Path(name).is_dir() else runs_root() / name


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("run", nargs="+", help="run id (under $STAR_DATA_ROOT/runs) or run directory")
    ap.add_argument("--seq", required=True, choices=m3dgr.sequences())
    ap.add_argument("--official-python", metavar="PYTHON", help="also run the dataset's script with this interpreter")
    ap.add_argument("--map-run", help="the star run whose map these runs were localized in")
    ap.add_argument("--map-seq", choices=m3dgr.sequences(), help="its sequence")
    ap.add_argument("--wheel", action="store_true", help="also compare with the wheel odometry")
    ap.add_argument("--wheel-from", type=float, metavar="S", help="dead reckoning from S seconds after the first scan")
    args = ap.parse_args(argv)
    if bool(args.map_run) != bool(args.map_seq):
        ap.error("--map-run and --map-seq go together")

    m = m3dgr.manifest()
    info, X = m["sequences"][args.seq], m3dgr.imu_T_camera()
    gt, _ = load_gt(m3dgr.gt_path(args.seq))
    perfect = official_numbers(first_T_last(gt, X), gt)
    print(f"{args.seq}: a perfect trajectory gets {perfect[0]:.2f} m, {perfect[1]:.2f} from the official script")
    map_traj = read_tum(_run_dir(args.map_run) / "traj_final.tum") if args.map_run else None
    wheel = wheel_speed(m3dgr.raw_bag(args.seq)) if args.wheel or args.wheel_from is not None else None
    for name in args.run:
        run = _run_dir(name)
        print(f"## {run.name}")
        for f in sorted(run.glob("traj_*.tum")):
            traj = read_tum(f)
            t = traj[0]
            ends = [still(t[0], info, False), still(t[-1], info, True)]
            span = f"{len(t)} poses, {t[0] - info['first_scan']:.1f}-{t[-1] - info['first_scan']:.1f} s"
            if all(ends):
                d = drift(traj, gt, X, m["up_in_imu"])
                print(f"{f.name}: drift {d['trans']:.3f} m ({100 * d['trans'] / d['path']:.2f} % of {d['path']:.1f} m; "
                      f"horizontal {d['horizontal']:.3f}, vertical {d['vertical']:+.3f}), {d['rot_deg']:.2f} deg; "
                      f"official {d['official'][0]:.2f} m, {d['official'][1]:.2f}; {span}")
                if args.official_python:
                    o = run_official(args.official_python, m3dgr.repo() / "ArUco_evaluate.py", m3dgr.gt_path(args.seq), traj)
                    ok = all(a == as_printed(b) for a, b in zip(o, d["official"]))
                    print(f"    official script: {o[0]:g} m, {o[1]:g}  {'OK' if ok else 'DISAGREES'}")
                    if not ok:
                        sys.exit(1)
            else:
                print(f"{f.name}: no drift: no pose while the robot stands at the {'start' if not ends[0] else 'end'}; {span}")
            if args.wheel:
                w = against_wheels(traj, wheel)
                first = "never" if w["first_over"] is None else f"first from {w['first_over'] - info['first_scan']:.0f} s"
                print(f"    wheels: largest difference in 10 s {w['worst']:.2f} m "
                      f"(from {w['worst_at'] - info['first_scan']:.0f} s); more than 1 m: {first}")
            if args.wheel_from is not None:
                ts, e = since(traj, wheel, info["first_scan"] + args.wheel_from)
                at = [f"{x} m at {ts[np.argmax(e > x)] - info['first_scan']:.1f} s" for x in (0.5, 1.0) if (e > x).any()]
                at += [f"{np.interp(a, ts, e):.1f} m when {b} at {a - info['first_scan']:.1f} s"
                       for a, b in load_states(run) if a > ts[0] and f.name == "traj_imu.tum"]
                print(f"    against dead reckoning from {args.wheel_from:g} s: {'; '.join(at) or f'at most {e.max():.2f} m'}")
            if map_traj is not None and f.name != "traj_fast_lio.tum":   # that one is in its own frame
                boards = board_poses()
                for end, ok in ((False, ends[0]), (True, ends[1])):
                    where = "end" if end else "start"
                    if not ok:
                        print(f"    in the map, {where}: no pose while the robot stands")
                        continue
                    e = in_map(traj, args.seq, map_traj, args.map_seq, boards, X, end)
                    print(f"    in the map, {where}: {e['trans']:.3f} m, {e['rot_deg']:.2f} deg")


if __name__ == "__main__":
    main()
