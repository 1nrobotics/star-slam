"""Voxel-SLAM runner: replay a bag in the container, then export on the host."""
from __future__ import annotations

import json
import os
import shutil
import subprocess
from pathlib import Path

from .. import export
from ..paths import REPO_ROOT
from .fast_lio import git_rev

DEFAULT_CONFIG = REPO_ROOT / "configs" / "rtk_slam" / "voxel_slam_mid360.yaml"


def run(bag: Path, out: Path, image: str, config: Path = DEFAULT_CONFIG, rate: float = 1.0,
        keep_record: bool = False, meta: dict | None = None) -> dict:
    bag, out, config = bag.resolve(), out.resolve(), config.resolve()
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy(config, out / "voxel_slam_config.yaml")
    image_id = subprocess.run(["docker", "image", "inspect", "-f", "{{.Id}}", image],
                              capture_output=True, text=True, check=True).stdout.strip()
    meta = {"method": "voxel_slam", "bag": str(bag), "config": str(config), "rate": rate,
            "image": image, "image_id": image_id,
            "voxel_slam_commit": git_rev(REPO_ROOT / "third_party" / "Voxel-SLAM"),
            "star_commit": git_rev(REPO_ROOT), **(meta or {})}
    (out / "meta.json").write_text(json.dumps(meta, indent=2))

    cmd = ["docker", "run", "--rm", "--user", f"{os.getuid()}:{os.getgid()}",
           "-e", "HOME=/tmp", "-e", "ROS_HOME=/out/.ros",
           "-v", f"{bag.parent}:/data:ro", "-v", f"{out}:/out",
           "-v", f"{out / 'voxel_slam_config.yaml'}:/config.yaml:ro",
           "-v", f"{REPO_ROOT / 'docker' / 'ros'}:/star_ros:ro",
           image, "python3", "/star_ros/run_voxel_slam.py",
           "--bag", f"/data/{bag.name}", "--config", "/config.yaml", "--out", "/out",
           "--rate", str(rate)]
    subprocess.run(cmd, check=True)
    info = json.loads((out / "run_info.json").read_text())
    print("exporting trajectories and map ...")
    info["export"] = export.export_voxel_slam(out)
    (out / "run_info.json").write_text(json.dumps(info, indent=2))
    if not keep_record:
        (out / "record.bag").unlink()
    return info
