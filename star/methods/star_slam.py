"""The star_slam back end (route R2): its files, and replays of it.

Full runs, FAST_LIO (tracking) + the back end, are the `star` mode (star/methods/modes.py,
launch/star_slam.launch mode:=star), the system as deployed. `replay` feeds the back end with
the recorded FAST_LIO output of an earlier run (same result for the back end because it does
not feed back into FAST_LIO; faster, used for development and ablations).

Trajectories in the run directory (IMU pose, stamped at scan end):
  traj_fast_lio.tum  FAST_LIO's own output
  traj_imu.tum       real time: what /star_slam/odometry published for each scan
  traj_local.tum     after local mapping only (no loop closure)
  traj_final.tum     after the pose graph (local mapping + loop closure), at the end of the run
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import warnings
from pathlib import Path

import numpy as np

from .. import export
from ..paths import REPO_ROOT
from .fast_lio import git_rev

DEFAULT_CONFIG = REPO_ROOT / "configs" / "rtk_slam" / "star_slam_mid360.yaml"


def poses_to_tum(src: Path, dst: Path) -> int:
    a = np.loadtxt(src, comments="#", ndmin=2)
    export.write_tum(dst, a[:, 0], a[:, 1:4], a[:, 4:8])
    return len(a)


def backend_stats(sdir: Path) -> dict:
    """Summary of timing.csv and loops.txt written by the node."""
    out = {}
    t = np.genfromtxt(sdir / "timing.csv", delimiter=",", names=True, ndmin=1)
    if t.size:
        pct = lambda a: [float(x) for x in np.percentile(a, [50, 99, 100])]
        ba = t[t["window"] >= 3]
        out = {"keyframes": int(t.size), "ba_windows": int(ba.size),
               "ba_optimized": int(ba["ba_optimized"].sum()) if ba.size else 0,
               "total_ms_p50_p99_max": pct(t["total_ms"]), "queue_ms_p50_p99_max": pct(t["queue_ms"])}
        if ba.size:
            ok = ba[ba["ba_optimized"] > 0]
            out["ba_ms_p50_p99_max"] = pct(ba["ba_ms"])
            out["ba_planes_p50"] = float(np.median(ba["planes"]))
            if ok.size:
                out["ba_gain_ratio_p50"] = float(np.median(ok["mean_gain_ratio"]))
                out["ba_residual_drop_p50"] = float(np.median(1 - ok["residual_after"] / ok["residual_before"]))
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")  # a run without loop candidates has only the header
        lp = np.loadtxt(sdir / "loops.txt", comments="#", ndmin=2)
    out["loops_tried"] = int(len(lp))
    out["loops_accepted"] = int(lp[:, 2].sum()) if len(lp) else 0
    if len(lp):
        out["loop_ms_p50_max"] = [float(np.median(lp[:, 8])), float(lp[:, 8].max())]
    return out


def _docker(out: Path, config: Path, image: str, mounts: list[str], args: list[str]) -> None:
    cmd = ["docker", "run", "--rm", "--user", f"{os.getuid()}:{os.getgid()}",
           "-e", "STAR_OUT=/out", "-e", "HOME=/tmp", "-e", "ROS_HOME=/out/.ros",
           "-v", f"{out}:/out", "-v", f"{config}:/star_slam.yaml:ro",
           "-v", f"{REPO_ROOT / 'docker' / 'ros'}:/star_ros:ro"]
    dev = os.environ.get("STAR_SLAM_DEV_BUILD")  # development: node built outside the image
    if dev:
        cmd += ["-v", f"{dev}:/dev_build:ro", "-e", "STAR_SLAM_NODE=/dev_build/devel/lib/star_slam/star_slam_node"]
    for m in mounts:
        cmd += ["-v", m]
    cmd += [image, "python3", "/star_ros/run_star_slam.py", "--config", "/star_slam.yaml", "--out", "/out"] + args
    subprocess.run(cmd, check=True)


def _meta(out: Path, image: str, config: Path, rate: float, extra: dict) -> None:
    image_id = subprocess.run(["docker", "image", "inspect", "-f", "{{.Id}}", image],
                              capture_output=True, text=True, check=True).stdout.strip()
    meta = {"method": "star_slam", "config": str(config), "rate": rate, "image": image, "image_id": image_id,
            "fast_lio_commit": git_rev(REPO_ROOT / "third_party" / "FAST_LIO"),
            "balm_commit": git_rev(REPO_ROOT / "third_party" / "BALM"),
            "star_commit": git_rev(REPO_ROOT),
            "star_dirty": bool(subprocess.run(["git", "-C", str(REPO_ROOT), "status", "--porcelain", "--", "ros", "docker", "configs"],
                                              capture_output=True, text=True).stdout.strip()),
            "dev_build": bool(os.environ.get("STAR_SLAM_DEV_BUILD")), **extra}
    (out / "meta.json").write_text(json.dumps(meta, indent=2))


def export_backend(out: Path) -> dict:
    """The back end's files in out/star_slam -> traj_imu.tum, traj_local.tum, traj_final.tum."""
    s = out / "star_slam"
    n = {"poses_realtime": poses_to_tum(s / "realtime_poses.txt", out / "traj_imu.tum"),
         "poses_local": poses_to_tum(s / "scan_poses_local.txt", out / "traj_local.tum"),
         "poses_final": poses_to_tum(s / "scan_poses.txt", out / "traj_final.tum")}
    n["backend"] = backend_stats(s)
    return n


def export_localization(out: Path) -> dict:
    """A localization run's files in out/star_slam -> traj_imu.tum (what /star_slam/odometry
    published, in the map frame, only once localized) and traj_final.tum (every scan in the map
    frame from the final pose graph), and a summary of the matches against the map."""
    s = out / "star_slam"
    n = {"poses_realtime": poses_to_tum(s / "realtime_poses.txt", out / "traj_imu.tum")
         if np.loadtxt(s / "realtime_poses.txt", comments="#", ndmin=2).size else 0,
         "poses_final": poses_to_tum(s / "scan_poses.txt", out / "traj_final.tum")
         if np.loadtxt(s / "scan_poses.txt", comments="#", ndmin=2).size else 0}
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        m = np.loadtxt(s / "matches.txt", comments="#", ndmin=2)
        kf = np.genfromtxt(s / "keyframes.txt", comments="#", ndmin=2)
    # columns: keyframe kind(0 tracking, 1 search, 2 confirmation) anchor targets accepted ... wall_ms
    m = m.reshape(-1, max(m.shape[1], 11)) if m.size else np.zeros((0, 11))
    tried = m[(m[:, 1] != 1) & (m[:, 2] >= 0)]
    acc = tried[tried[:, 4] > 0]
    srch = m[m[:, 1] == 1]
    kf_t = {int(r[0]): float(r[1]) for r in kf} if len(kf) else {}
    first = kf_t[int(acc[0, 0])] if len(acc) else None
    n["localization"] = {"keyframes": len(kf), "tried": int(len(tried)), "accepted": int(len(acc)),
                         "searches": int(len(srch)), "searches_found": int((srch[:, 4] > 0).sum()),
                         "first_match_time": first,
                         "match_ms_p50_max": [float(np.median(tried[:, 10])), float(tried[:, 10].max())]
                         if len(tried) else None,
                         "search_ms_p50_max": [float(np.median(srch[:, 10])), float(srch[:, 10].max())]
                         if len(srch) else None}
    # For `star eval` (alignment M, as for slam --map): the real-time poses are in the map frame
    # from the first published one on.
    rt0 = float(np.loadtxt(s / "realtime_poses.txt", comments="#", ndmin=2)[0, 0]) if n["poses_realtime"] else None
    n["prior_map"] = {"relocalised": first is not None, "first_edge_time": first, "realtime_from": rt0}
    return n


def replay(src: Path, out: Path, image: str, config: Path = DEFAULT_CONFIG, rate: float = 1.0) -> dict:
    src, out, config = src.resolve(), out.resolve(), config.resolve()
    if not (src / "record.bag").exists():
        raise FileNotFoundError(f"{src} has no record.bag (run with --keep-record)")
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy(config, out / "star_slam_config.yaml")
    sm = json.loads((src / "meta.json").read_text())
    _meta(out, image, config, rate, {"mode": "replay", "source_run": src.name, "bag": sm.get("bag"),
                                     **{k: sm[k] for k in ("dataset", "sequence", "input") if k in sm}})
    _docker(out, out / "star_slam_config.yaml", image, [f"{src}:/src_run:ro"],
            ["--replay", "/src_run/record.bag", "--rate", str(rate)])
    info = json.loads((out / "run_info.json").read_text())
    shutil.copy(src / ("traj_fast_lio.tum" if (src / "traj_fast_lio.tum").exists() else "traj_imu.tum"),
                out / "traj_fast_lio.tum")
    info["export"] = export_backend(out)
    (out / "run_info.json").write_text(json.dumps(info, indent=2))
    return info
