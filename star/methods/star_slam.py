"""star_slam runner: FAST_LIO (tracking) + the star_slam back end in the container.

`run` plays a dataset bag through both (the system as deployed). `replay` feeds the back end
with the recorded FAST_LIO output of an earlier run (same result for the back end because it
does not feed back into FAST_LIO; faster, used for ablations).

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
from .fast_lio import DEFAULT_CONFIG as FAST_LIO_CONFIG, git_rev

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


def _export(out: Path) -> dict:
    s = out / "star_slam"
    n = {"poses_realtime": poses_to_tum(s / "realtime_poses.txt", out / "traj_imu.tum"),
         "poses_local": poses_to_tum(s / "scan_poses_local.txt", out / "traj_local.tum"),
         "poses_final": poses_to_tum(s / "scan_poses.txt", out / "traj_final.tum")}
    n["backend"] = backend_stats(s)
    return n


def run(bag: Path, out: Path, image: str, config: Path = DEFAULT_CONFIG, rate: float = 1.0,
        keep_record: bool = False, meta: dict | None = None, fast_lio_config: Path = FAST_LIO_CONFIG) -> dict:
    bag, out, config = bag.resolve(), out.resolve(), config.resolve()
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy(config, out / "star_slam_config.yaml")
    shutil.copy(fast_lio_config, out / "fast_lio_config.yaml")
    _meta(out, image, config, rate, {"bag": str(bag), "mode": "full", **(meta or {})})
    _docker(out, out / "star_slam_config.yaml", image,
            [f"{bag.parent}:/data:ro", f"{out / 'fast_lio_config.yaml'}:/config.yaml:ro"],
            ["--bag", f"/data/{bag.name}", "--fast-lio-config", "/config.yaml", "--rate", str(rate)])
    info = json.loads((out / "run_info.json").read_text())
    print("exporting trajectories, frames and map ...")
    info["export"] = export.export_run(out / "record.bag", out)
    (out / "traj_imu.tum").rename(out / "traj_fast_lio.tum")
    info["export"].update(_export(out))
    (out / "run_info.json").write_text(json.dumps(info, indent=2))
    if not keep_record:
        (out / "record.bag").unlink()
    return info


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
    info["export"] = _export(out)
    (out / "run_info.json").write_text(json.dumps(info, indent=2))
    return info
