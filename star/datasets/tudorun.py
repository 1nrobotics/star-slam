"""RESPLE "TudoRun" (a Unitree Go2 with a Livox Mid-360 in a motion-capture hall): download,
conversion and file locations. What was verified about the data: datasets/tudorun/README.md."""
from __future__ import annotations

from pathlib import Path

import yaml

from ..data import fetch
from ..paths import REPO_ROOT, data_root

MANIFEST = REPO_ROOT / "datasets" / "tudorun" / "manifest.yaml"


def manifest() -> dict:
    return yaml.safe_load(MANIFEST.read_text())


def sequences() -> list[str]:
    return list(manifest()["sequences"])


def root() -> Path:
    return data_root() / "tudorun"


def raw_dir(seq: str) -> Path:
    """The ROS2 bag as downloaded."""
    return root() / "raw" / seq


def gt_path(seq: str) -> Path:
    """Motion-capture trajectory, TUM format."""
    return root() / "raw" / "GT" / f"{seq}_gt.txt"


def bag_path(seq: str, hz: int = 10) -> Path:
    """The converted ROS1 bag: the scans as recorded (30 Hz) or three scans as one (10 Hz)."""
    return root() / "bags" / {10: f"{seq}.10hz.bag", 30: f"{seq}.bag"}[hz]


def gt_lever(lidar_in_pose_frame) -> list[float]:
    """The ground truth's point in the frame of our poses (the IMU), given the LiDAR's position in
    that frame (`extrinsic_T` of the configuration; the two frames have the same orientation)."""
    return [a + b for a, b in zip(lidar_in_pose_frame, manifest()["t_L_gt"])]


def fetch_sequence(seq: str) -> None:
    """Download the files of `seq` at the pinned revision and check size and sha256."""
    m = manifest()
    for path, info in {**m["common"], **m["sequences"][seq]}.items():
        out = root() / "raw" / path
        if out.exists():
            continue
        out.parent.mkdir(parents=True, exist_ok=True)
        print(f"fetching {path} -> {out}")
        fetch.fetch_full(m["hf"]["url"].format(revision=m["hf"]["revision"], path=path), out, info["size"], info["sha256"])
    (root() / "raw" / "REVISION").write_text(m["hf"]["revision"] + "\n")


def convert_sequence(seq: str) -> None:
    """Write the two ROS1 bags of `seq`: LiDAR and IMU only, under the topic names our
    configurations use. Nothing else is changed (the acceleration stays in g)."""
    from ..convert.bag import Options, rewrite

    topics = manifest()["topics"]
    for hz, merge in ((30, 1), (10, 3)):
        out = bag_path(seq, hz)
        if out.exists():
            print(f"{out} exists, skipping")
            continue
        out.parent.mkdir(parents=True, exist_ok=True)
        counts = rewrite(raw_dir(seq), out, Options(include_topics=list(topics), rename=topics, livox_merge=merge))
        print(f"{out}: " + ", ".join(f"{n} {t}" for t, n in sorted(counts.items())))
