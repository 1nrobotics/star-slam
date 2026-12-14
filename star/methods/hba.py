"""HBA runner: offline global bundle adjustment of an existing run (`star refine hba`).

The source run must have per-frame scans and poses (frames/full{i}.pcd, frames/alidarPose.csv).
The result is a new run directory: `traj_imu.tum` is the source's real-time trajectory (copied),
`traj_final.tum` holds the refined poses.
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .. import export
from ..paths import REPO_ROOT
from .fast_lio import git_rev


def write_hba_poses(path: Path, p: np.ndarray, q_xyzw: np.ndarray) -> None:
    """tx ty tz qw qx qy qz per line. No trailing newline: upstream's reader would otherwise
    read the last pose twice."""
    lines = ["%.9f %.9f %.9f %.9f %.9f %.9f %.9f" % (*pi, qi[3], qi[0], qi[1], qi[2])
             for pi, qi in zip(p, q_xyzw)]
    Path(path).write_text("\n".join(lines))


def read_hba_poses(path: Path):
    a = np.loadtxt(path, ndmin=2)
    return a[:, :3], a[:, [4, 5, 6, 3]]


def reanchor(p0, q0, p, q):
    """HBA writes poses relative to the first one; put them back into the source world frame."""
    R0 = Rotation.from_quat(q0)
    return R0.apply(p) + p0, (R0 * Rotation.from_quat(q)).as_quat()


def refine(src: Path, out: Path, image: str, layers: int = 3, passes: int = 1,
           threads: int = 16) -> dict:
    src, out = src.resolve(), out.resolve()
    t, p, R = export.read_balm_poses(src / "frames" / "alidarPose.csv")
    q = Rotation.from_matrix(R).as_quat()
    data = out / "hba"
    (data / "pcd").mkdir(parents=True)
    for i in range(len(t)):
        os.link(src / "frames" / f"full{i}.pcd", data / "pcd" / f"{i}.pcd")
    write_hba_poses(data / "pose.json", p, q)
    shutil.copy(data / "pose.json", data / "pose_in.json")
    shutil.copy(src / "traj_imu.tum", out / "traj_imu.tum")
    src_meta = json.loads((src / "meta.json").read_text())
    image_id = subprocess.run(["docker", "image", "inspect", "-f", "{{.Id}}", image],
                              capture_output=True, text=True, check=True).stdout.strip()
    meta = {**src_meta, "method": f"{src_meta.get('method')}+hba", "source_run": src.name,
            "image": image, "image_id": image_id, "hba_commit": git_rev(REPO_ROOT / "third_party" / "HBA"),
            "hba": {"layers": layers, "passes": passes, "threads": threads},
            "star_commit": git_rev(REPO_ROOT)}
    (out / "meta.json").write_text(json.dumps(meta, indent=2))

    cmd = ["docker", "run", "--rm", "--user", f"{os.getuid()}:{os.getgid()}",
           "-e", "HOME=/tmp", "-e", "ROS_HOME=/out/.ros", "-v", f"{out}:/out",
           "-v", f"{REPO_ROOT / 'docker' / 'ros'}:/star_ros:ro",
           image, "python3", "/star_ros/run_hba.py", "--out", "/out",
           "--layers", str(layers), "--passes", str(passes), "--threads", str(threads)]
    subprocess.run(cmd, check=True)
    info = json.loads((out / "run_info.json").read_text())
    p2, q2 = read_hba_poses(data / "pose.json")
    if len(p2) != len(t):
        raise RuntimeError(f"HBA returned {len(p2)} poses for {len(t)} scans")
    p2, q2 = reanchor(p[0], q[0], p2, q2)
    export.write_tum(out / "traj_final.tum", t, p2, q2)
    d = np.linalg.norm(p2 - p, axis=1)
    info["export"] = {"poses_final": len(t), "moved_m_p50_p99_max": [float(np.percentile(d, 50)),
                                                                     float(np.percentile(d, 99)), float(d.max())]}
    (out / "run_info.json").write_text(json.dumps(info, indent=2))
    return info
