"""slam mode on top of a map saved by an earlier slam run (docs/map_reuse.md).

Voxel-SLAM has no localisation-only mode. What it has is multi-session SLAM: sessions named in
`General/previous_map` are loaded from `save_path`, the new session runs as usual from its own
origin, and once the loop detector matches it to a loaded session the two are joined in one
pose graph and the new session continues in the frame of the old one.
"""
from __future__ import annotations

import re
import shutil
from pathlib import Path

import numpy as np
import yaml

STATE = "alidarState.txt"


def sessions(vdir: Path) -> list[str]:
    """Names of the sessions under a run's voxel_slam/ that have optimised poses."""
    return sorted(d.name for d in vdir.iterdir() if (d / STATE).exists()) if vdir.is_dir() else []


def own_sessions(vdir: Path, bagname: str) -> list[str]:
    """Sessions written by the run with this bagname, oldest first. A reset after
    initialisation starts a new session `<bagname><n>`."""
    return sorted((s for s in sessions(vdir) if re.fullmatch(re.escape(bagname) + r"\d*", s)), key=len)


def _set(text: str, key: str, value: str, note: str) -> str:
    text, n = re.subn(rf'(?m)^(\s*{key}:\s*)"[^"]*".*$', lambda m: f'{m.group(1)}"{value}"  # [star] {note}', text)
    if n != 1:
        raise ValueError(f"expected one `{key}: \"...\"` line in the config, found {n}")
    return text


def prepare(prior_run: Path, out: Path, config: Path, jud: float | None = None) -> dict:
    """Copy the sessions of `prior_run` into `out` and rewrite `config` (the run's own copy) to
    load them. The copy is needed because Voxel-SLAM rewrites the poses of loaded sessions.
    `jud`: loop score threshold for the loaded sessions; default the config's Loop/jud_default."""
    src = prior_run / "voxel_slam"
    names = sessions(src)
    if not names:
        raise SystemExit(f"{prior_run} has no saved Voxel-SLAM session (voxel_slam/<name>/{STATE})")
    text = config.read_text()
    if jud is None:
        jud = float(yaml.safe_load(text)["Loop"]["jud_default"])
    name = f"session_{len(names) + 1}"
    if any(s.startswith(name) for s in names):
        raise SystemExit(f"session name {name} is taken in {src}")
    dst = out / "voxel_slam"
    dst.mkdir(parents=True, exist_ok=True)
    for s in names:
        shutil.copytree(src / s, dst / s)
    if (src / "edge.txt").exists():
        shutil.copy(src / "edge.txt", dst / "edge.txt")
    text = _set(text, "previous_map", ", ".join(f"{s}: {jud:g}" for s in names),
                f"--map {prior_run.name}: its sessions, each with the loop score threshold")
    text = _set(text, "bagname", name, "--map: this session; the other names are the map's")
    config.write_text(text)
    return {"prior_map": prior_run.name, "prior_map_dir": str(prior_run), "prior_sessions": names,
            "prior_jud": jud, "session": name}


_FIND = re.compile(r"Find Loop in session(\d+): (\d+) (\d+)")


def loop_events(log: str) -> list[dict]:
    """Loop candidates printed by Voxel-SLAM's loop thread, in order.

    `Find Loop in session<s>: <scan> <keyframe>` then `score:`; when the score is above the
    threshold and the plane ICP succeeds, `drift:`; `addedge:` when the edge enters an existing
    graph (the first edge to another session builds the graph and prints no `addedge`).
    scan: number of scans of the current session processed by the loop thread at that moment.
    """
    ev: list[dict] = []
    for line in log.splitlines():
        m = _FIND.search(line)
        if m:
            ev.append({"session": int(m.group(1)), "scan": int(m.group(2)), "keyframe": int(m.group(3)),
                       "score": None, "drift": None, "addedge": False})
        elif ev and ev[-1]["score"] is None and (m := re.match(r"score: ([-\d.eE+]+)", line)):
            ev[-1]["score"] = float(m.group(1))
        elif ev and ev[-1]["drift"] is None and (m := re.match(r"drift: ([-\d.eE+]+) ([-\d.eE+]+)", line)):
            ev[-1]["drift"] = float(m.group(1))
        elif ev and line.startswith("addedge:"):
            ev[-1]["addedge"] = True
    return ev


def summarise(out: Path, prior_run: Path, info: dict, log: str, stamps: np.ndarray) -> dict:
    """What the loop thread did with the loaded sessions. `stamps`: scan-end times of the
    current session's final poses."""
    n_prior = len(info["prior_sessions"])
    cross = [e for e in loop_events(log) if e["session"] < n_prior]
    passed = [e for e in cross if e["drift"] is not None]
    res = {"candidates": len(cross), "above_threshold": sum(e["score"] is not None and e["score"] > info["prior_jud"]
                                                           for e in cross),
           "icp_passed": len(passed), "edges_added_later": sum(e["addedge"] for e in cross),
           "best_score": max((e["score"] for e in cross if e["score"] is not None), default=None),
           "relocalised": bool(passed)}
    if passed:
        k = min(passed[0]["scan"], len(stamps)) - 1
        res.update(first_edge_scan=passed[0]["scan"], first_edge_time=float(stamps[k]),
                   first_edge_after_s=float(stamps[k] - stamps[0]), first_edge_drift=passed[0]["drift"])
    moved = {}
    for s in info["prior_sessions"]:
        a = np.loadtxt(prior_run / "voxel_slam" / s / STATE, ndmin=2)[:, 1:4]
        b = np.loadtxt(out / "voxel_slam" / s / STATE, ndmin=2)[:, 1:4]
        d = np.linalg.norm(a - b, axis=1) if a.shape == b.shape else np.array([np.nan])
        moved[s] = {"poses": len(a), "mean_m": float(d.mean()), "max_m": float(d.max())}
    res["prior_poses_moved"] = moved
    return res
