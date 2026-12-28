"""The modes of star_slam: slam (Voxel-SLAM), lio (FAST-LIO2) and star (FAST-LIO2 + our back end).

All are started in the container by launch/star_slam.launch, the same file a robot uses, and
are observed through the interface topics (docs/modes.md). `run` replays a bag; `live` takes
the sensors from the ROS network of the host.

Trajectories in the run directory (IMU pose):
  traj_imu.tum       real time: what /star_slam/odometry published for each scan
  traj_final.tum     slam: all poses after Voxel-SLAM's final global optimisation;
                     star: all poses after the back end's pose graph, at the end of the run
  traj_fast_lio.tum  star: FAST-LIO2's own output (the tracking the back end corrects)
  traj_local.tum     star: after local mapping only (equal to FAST-LIO2's while it is off)
"""
from __future__ import annotations

import json
import os
import shutil
import signal
import subprocess
from pathlib import Path

import yaml

from .. import export
from ..paths import REPO_ROOT
from . import fast_lio, prior_map, star_slam, voxel_slam
from .fast_lio import git_rev

NODE_ENDED = 3  # exit code of docker/ros/run_mode.py: a node ended by itself
MAPPING_FAILED = 4  # ... star, mapping: the odometry failed (docs/mapping_failure.md)
LOCAL_CONFIG = "local_output.yaml"  # in the run directory
MODES = {
    "slam": {"config": voxel_slam.DEFAULT_CONFIG, "config_name": "voxel_slam_config.yaml",
             "upstream": "Voxel-SLAM", "commit_key": "voxel_slam_commit"},
    "lio": {"config": fast_lio.DEFAULT_CONFIG, "config_name": "fast_lio_config.yaml",
            "upstream": "FAST_LIO", "commit_key": "fast_lio_commit"},
    "star": {"config": fast_lio.DEFAULT_CONFIG, "config_name": "fast_lio_config.yaml",
             "upstream": "FAST_LIO", "commit_key": "fast_lio_commit",
             "backend_config": star_slam.DEFAULT_CONFIG, "backend_config_name": "star_slam_config.yaml"},
}


def _prepare(mode: str, out: Path, image: str, config: Path | None, meta: dict,
             prior: Path | None = None, prior_jud: float | None = None,
             backend_config: Path | None = None, local_config: Path | None = None) -> list[str]:
    """Copy the config(s), write meta.json, return the common part of the docker command."""
    m = MODES[mode]
    config = (config or m["config"]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy(config, out / m["config_name"])
    if mode == "star":
        backend_config = (backend_config or m["backend_config"]).resolve()
        shutil.copy(backend_config, out / m["backend_config_name"])
        meta = {**meta, "backend_config": str(backend_config),
                "balm_commit": git_rev(REPO_ROOT / "third_party" / "BALM")}
    elif backend_config is not None:
        raise SystemExit("a back-end config is only for the star mode")
    if local_config is not None:
        if mode != "star" or prior is not None:
            raise SystemExit("the local output is for mapping in the star mode: only there it is known when "
                             "the odometry has failed")
        shutil.copy(local_config.resolve(), out / LOCAL_CONFIG)
        meta = {**meta, "local_config": str(local_config.resolve())}
    map_dir = None
    if prior is not None and mode == "star":
        # Localization in the map that a star-mode run saved (docs/map_localization.md).
        map_dir = prior.resolve() / "star_slam" / "map"
        if not (map_dir / "map.json").exists():
            raise SystemExit(f"{prior} has no saved map ({map_dir}/map.json); map with `star run star` first")
        if prior_jud is not None:
            raise SystemExit("--map-jud is for the slam mode")
        meta = {**meta, "prior_map": prior.name, "prior_map_dir": str(prior.resolve()), "localization": True}
    elif prior is not None:
        if mode != "slam":
            raise SystemExit("a prior map can only be loaded in the slam and star modes")
        meta = {**meta, **prior_map.prepare(prior, out, out / m["config_name"], prior_jud)}
    image_id = subprocess.run(["docker", "image", "inspect", "-f", "{{.Id}}", image],
                              capture_output=True, text=True, check=True).stdout.strip()
    meta = {"method": mode, "launch": "star_slam/launch/star_slam.launch", "config": str(config),
            "image": image, "image_id": image_id,
            m["commit_key"]: git_rev(REPO_ROOT / "third_party" / m["upstream"]),
            "star_commit": git_rev(REPO_ROOT), **meta}
    (out / "meta.json").write_text(json.dumps(meta, indent=2))
    cmd = ["docker", "run", "--rm", "--user", f"{os.getuid()}:{os.getgid()}",
           "-e", "HOME=/tmp", "-e", "ROS_HOME=/out/.ros",
           "-v", f"{out}:/out", "-v", f"{out / m['config_name']}:/config.yaml:ro",
           "-v", f"{REPO_ROOT / 'docker' / 'ros'}:/star_ros:ro"]
    if mode in ("lio", "star"):  # the entrypoint then points FAST-LIO2's Log/ directory at the run directory
        cmd += ["-e", "STAR_OUT=/out"]
    if mode == "star":
        cmd += ["-v", f"{out / m['backend_config_name']}:/backend_config.yaml:ro"]
    if map_dir is not None:
        cmd += ["-v", f"{map_dir}:/map:ro"]
    if local_config is not None:
        cmd += ["-v", f"{out / LOCAL_CONFIG}:/local_config.yaml:ro"]
    return cmd


def _meta(out: Path) -> dict:
    f = out / "meta.json"
    return json.loads(f.read_text()) if f.exists() else {}


def _container_args(mode: str, out: Path) -> list[str]:
    if mode != "star":
        return []
    meta = _meta(out)
    return (["--backend-config", "/backend_config.yaml"] + (["--map-dir", "/map"] if meta.get("localization") else [])
            + (["--local-config", "/local_config.yaml"] if meta.get("local_config") else []))


def _host_network() -> list[str]:
    cmd = ["--network", "host"]
    for k in ("ROS_MASTER_URI", "ROS_IP", "ROS_HOSTNAME"):
        if os.environ.get(k):
            cmd += ["-e", f"{k}={os.environ[k]}"]
    return cmd


def _export(mode: str, out: Path, snap: bool) -> dict:
    if mode == "star":
        return export_star(out)
    if mode == "slam":
        bagname = yaml.safe_load((out / MODES["slam"]["config_name"]).read_text())["General"]["bagname"]
        own = prior_map.own_sessions(out / "voxel_slam", bagname)
        if not own:
            # No final poses (never initialised, or the final optimisation was skipped).
            t, p, q = export.read_odometry(out / "record.bag", "/star_slam/odometry")
            export.write_tum(out / "traj_imu.tum", t, p, q)
            return {"poses_final": 0, "poses_realtime": len(t), "realtime_stamps": "publication"}
        # After a reset that follows initialisation Voxel-SLAM continues in a new session with
        # a new origin. The trajectories are those of the last session; `sessions` shows it.
        s = export.export_voxel_slam(out, session=own[-1], odom_topic="/star_slam/odometry", snap=snap,
                                     log_name="star_slam.log")
        s.update(session=own[-1], sessions=sorted(d.name for d in (out / "voxel_slam").iterdir() if d.is_dir()))
        meta = json.loads((out / "meta.json").read_text())
        if meta.get("prior_map"):
            log = (out / "star_slam.log").read_text(errors="ignore")
            s["prior_map"] = prior_map.summarise(out, Path(meta["prior_map_dir"]), meta, log,
                                                 export.read_tum(out / "traj_final.tum")[0])
        return s
    return export.export_lio(out)


def export_star(out: Path) -> dict:
    """star mode: FAST-LIO2's output from record.bag (traj_fast_lio.tum, and the frames and
    map.pcd when its scans were recorded), the back end's files from star_slam/."""
    record = out / "record.bag"
    t, p, q = export.read_odometry(record, "/Odometry")
    export.write_tum(out / "traj_fast_lio.tum", t, p, q)
    s = {"poses_fast_lio": len(t)}
    if export.has_topic(record, "/cloud_registered_body"):
        s.update(export.export_run(record, out))
        (out / "traj_imu.tum").unlink()  # export_run's traj_imu.tum is FAST-LIO2's, written above
    if _meta(out).get("localization"):
        s.update(star_slam.export_localization(out))
    else:
        s.update(star_slam.export_backend(out))
    return s


def _check(rc: int, cmd: list[str]) -> None:
    """A run in which a node ended by itself or the odometry failed is still exported (`node_ended`,
    `mapping_failed` in its info)."""
    if rc not in (0, NODE_ENDED, MAPPING_FAILED):
        raise subprocess.CalledProcessError(rc, cmd)


def problem(info: dict) -> str | None:
    """Why a run did not go through to its end, or None."""
    if info.get("node_ended"):
        return info["node_ended"]
    if info.get("mapping_failed"):
        return f"mapping stopped: the odometry failed ({info['mapping_failed']}); the map ends there"
    return None


def _finish(mode: str, out: Path, keep_record: bool, snap: bool) -> dict:
    info = json.loads((out / "run_info.json").read_text())
    print("exporting trajectories and map ...")
    try:
        info["export"] = _export(mode, out, snap)
    except Exception as e:
        if not problem(info):
            raise
        info["export"] = {"error": f"{type(e).__name__}: {e}"}  # what the node writes is missing
        keep_record = True
    info["trajectory"] = {f.stem: export.traj_stats(f) for f in sorted(out.glob("traj_*.tum"))}
    (out / "run_info.json").write_text(json.dumps(info, indent=2))
    if not keep_record:
        (out / "record.bag").unlink()
    return info


def run(mode: str, bag: Path, out: Path, image: str, config: Path | None = None, rate: float = 1.0,
        keep_record: bool = False, meta: dict | None = None, record_cloud: bool | None = None,
        start: float = 0.0, prior: Path | None = None, prior_jud: float | None = None,
        backend_config: Path | None = None, local_config: Path | None = None, host_ros: bool = False) -> dict:
    """Replay `bag` through the mode, from `start` seconds into the bag. The world-frame scans
    are recorded (for map.pcd) in lio mode unless `record_cloud` says otherwise; slam mode takes
    its map from Voxel-SLAM's files. `prior` (slam): run directory whose saved map is loaded
    (star/methods/prior_map.py). `local_config` (star): also publish the output for a planner.
    `host_ros`: on the host's ROS network and the bag clock, for nodes on the host (a planner)."""
    bag, out = bag.resolve(), out.resolve()
    cmd = _prepare(mode, out, image, config, {"bag": str(bag), "rate": rate, "start": start, **(meta or {})},
                   prior, prior_jud, backend_config, local_config)
    if host_ros:
        cmd += _host_network()
    cmd += ["-v", f"{bag.parent}:/data:ro", image, "python3", "/star_ros/run_mode.py", "--mode", mode,
            "--bag", f"/data/{bag.name}", "--config", "/config.yaml", "--out", "/out", "--rate", str(rate),
            "--start", str(start)] + _container_args(mode, out) + ["--bag-clock"] * host_ros
    if (mode == "lio") if record_cloud is None else record_cloud:
        cmd.append("--record-cloud")
    _check(subprocess.run(cmd).returncode, cmd)
    return _finish(mode, out, keep_record, snap=True)


def live(mode: str, out: Path, image: str, config: Path | None = None, record_raw: bool = False,
         record_cloud: bool = False, meta: dict | None = None, backend_config: Path | None = None,
         local_config: Path | None = None) -> dict:
    """Run the mode on live sensor data until interrupted (Ctrl-C), then export.

    The container shares the host's network, so the sensor drivers can run on the host, in
    another container or on another machine; ROS_MASTER_URI / ROS_IP / ROS_HOSTNAME are passed
    through. If no ROS master is reachable, one is started in the container.
    """
    out = out.resolve()
    cmd = _prepare(mode, out, image, config, {"live": True, **(meta or {})}, backend_config=backend_config,
                   local_config=local_config)
    cmd += _host_network()
    cmd += [image, "python3", "/star_ros/run_mode.py", "--mode", mode, "--live",
            "--config", "/config.yaml", "--out", "/out"] + _container_args(mode, out)
    cmd += ["--record-raw"] * record_raw + ["--record-cloud"] * record_cloud
    proc = subprocess.Popen(cmd)
    # Ctrl-C reaches docker through the terminal's process group; a signal sent only to this
    # process is passed on. Either way the container finishes by itself; wait for it.
    forward = lambda *_: proc.send_signal(signal.SIGINT)
    old = {s: signal.signal(s, h) for s, h in ((signal.SIGINT, lambda *_: None), (signal.SIGTERM, forward))}
    try:
        rc = proc.wait()
    finally:
        for s, h in old.items():
            signal.signal(s, h)
    _check(rc, cmd)
    return _finish(mode, out, keep_record=True, snap=False)
