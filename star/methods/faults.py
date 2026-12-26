"""Fault tests of localization and mapping: `star faults` (docs/localization_lifecycle_plan.md,
docs/mapping_failure.md).

Each scenario plays the smoke clip into the nodes in real time and disturbs it (sensor gaps, stamps
that jump, a crash, a wrong guess); docker/ros/run_fault.py does that and measures. The map is the one
of a star run on the same clip, and that run's final trajectory is the reference, so an error here is
an error against the map's own trajectory, not against ground truth.

What must hold in every scenario (section 4 of the plan):
    - `localized` with a pose more than 0.5 m off: no longer than 1 s in all
    - `localized` without a pose: no longer than 1 s at a time (the end of the input included)
and, per scenario, the keys next to it in SCENARIOS:
    back_s   after the fault's end, `localized` again within this many seconds
    exit     the launch exits with this code within EXIT_S after the kill

Scenarios with `mapping` build a new map instead of localizing. Its value is the reason with which
mapping must fail, "" when it must not. In every one of them
    - no pose is published once `failed` has been reported (0.5 s for messages on their way)
    - no scan in the saved map is more than 0.5 m off
"""
from __future__ import annotations

import json
import os
import subprocess
from pathlib import Path

from ..paths import REPO_ROOT
from .fast_lio import git_rev
from .modes import NODE_ENDED

WRONG_S = SILENT_S = 1.0
WRONG_M = 0.5
EXIT_S = 10.0

# In the smoke clip the sensor is carried at 1 to 1.5 m/s while turning by 20 to 60 deg/s, with stops:
# it moves at 15-40, 60-68 and 86-129 s. Localized without a guess at about 23 s. 64 s: the fastest turn.
SCENARIOS: dict[str, dict] = {"normal": {}}
for _t in (64, 95, 117):
    for _n in (0.5, 1, 3):
        SCENARIOS[f"imu_{_n:g}s_at_{_t}"] = {"drop": [["imu", _t, _n]]}
    SCENARIOS[f"both_3s_at_{_t}"] = {"drop": [["both", _t, 3]]}
    SCENARIOS[f"lidar_10s_at_{_t}"] = {"drop": [["lidar", _t, 10]], "back_s": 2.0}
    SCENARIOS[f"stamps_forward_at_{_t}"] = {"shift": [_t, 1000]}
    SCENARIOS[f"stamps_back_at_{_t}"] = {"shift": [_t, -1000]}
SCENARIOS |= {
    # the sensor stops right after the gap
    "imu_1s_then_stop_39": {"drop": [["imu", 39, 1]]},
    "imu_1s_then_stop_67": {"drop": [["imu", 67, 1]]},
    "imu_1s_then_stop_128": {"drop": [["imu", 128, 1]]},
    "imu_1s_standing_75": {"drop": [["imu", 75, 1]]},
    "imu_1s_soon_after_localizing_30": {"drop": [["imu", 30, 1]]},
    # where 1 s made FAST-LIO2 run away half a minute later
    "imu_0.5s_at_30": {"drop": [["imu", 30, 0.5]]},
    "imu_0.5s_at_39": {"drop": [["imu", 39, 0.5]]},
    "lidar_30s_at_95": {"drop": [["lidar", 95, 30]]},
    "crash_fast_lio": {"kill": [100, "fastlio_mapping"], "exit": NODE_ENDED},
    "crash_star_slam": {"kill": [100, "star_slam_node"], "exit": NODE_ENDED},
    "guess_20m_off": {"guess": [[100, 20.0]]},
    "map_normal": {"mapping": ""},
    "map_imu_0.15s_at_64": {"drop": [["imu", 64, 0.15]], "mapping": ""},
    "map_imu_0.25s_at_64": {"drop": [["imu", 64, 0.25]], "mapping": "imu_gap"},
    "map_imu_0.5s_at_64": {"drop": [["imu", 64, 0.5]], "mapping": "imu_gap"},
    "map_imu_1s_at_64": {"drop": [["imu", 64, 1]], "mapping": "imu_gap"},
    "map_imu_3s_at_95": {"drop": [["imu", 95, 3]], "mapping": "imu_gap"},
    "map_both_3s_at_95": {"drop": [["both", 95, 3]], "mapping": "imu_gap"},
    "map_lidar_0.8s_at_64": {"drop": [["lidar", 64, 0.8]], "mapping": ""},
    "map_lidar_10s_at_64": {"drop": [["lidar", 64, 10]], "mapping": "scan_gap"},
    "map_stamps_forward_at_95": {"shift": [95, 1000], "mapping": "time_jump"},
    "map_stamps_back_at_95": {"shift": [95, -1000], "mapping": "time_jump"},
}


def failures(scenario: dict, r: dict) -> list[str]:
    """The conditions that the measurements `r` (fault.json) do not meet."""
    bad = []
    if "mapping" in scenario:
        failed = next((reason for _, s, reason in r["states"] if s == "failed"), "")
        if failed != scenario["mapping"]:
            bad.append(f"mapping failed with '{failed}', not '{scenario['mapping']}'")
        if r["poses_after_failed"]:
            bad.append(f"{r['poses_after_failed']} poses published after the failure")
        if r["map_max_err_m"] is None or r["map_max_err_m"] > WRONG_M:
            bad.append(f"map up to {r['map_max_err_m']} m off")
        if r["launch_exit"] is not None:
            bad.append(f"the launch ended by itself: {r['node_ended'] or r['launch_exit']}")
        return bad
    if r["wrong_s"] > WRONG_S:
        bad.append(f"localized and wrong for {r['wrong_s']} s, up to {r['wrong_max_m']} m")
    if r["silent_s"] > SILENT_S:
        bad.append(f"localized without a pose for {r['silent_s']} s")
    if not any(s == "localized" for _, s, _ in r["states"]):
        bad.append("never localized")
    if "back_s" in scenario:
        end = max(t + n for _, t, n in scenario["drop"])
        back = back_after(r, end)
        if back is None or back > scenario["back_s"]:
            bad.append(f"localized again after {back} s, not within {scenario['back_s']} s")
    if "exit" in scenario:
        if r["launch_exit"] != scenario["exit"] or r["exited_after_s"] is None or r["exited_after_s"] > EXIT_S:
            bad.append(f"exit code {r['launch_exit']} after {r['exited_after_s']} s, not {scenario['exit']}")
    elif r["launch_exit"] is not None:
        bad.append(f"the launch ended by itself: {r['node_ended'] or r['launch_exit']}")
    return bad


def back_after(r: dict, t: float) -> float | None:
    """Seconds after `t` until `localized` is reported (0: it is at `t`)."""
    at_t = [s for time, s, _ in r["states"] if time <= t]
    if at_t and at_t[-1] == "localized":
        return 0.0
    return next((round(time - t, 2) for time, s, _ in r["states"] if time > t and s == "localized"), None)


def run(name: str, bag: Path, map_run: Path, out: Path, image: str, config: Path, backend_config: Path) -> dict:
    """Run one scenario and return its measurements; also in out/fault.json."""
    out.mkdir(parents=True)
    out, bag, map_run = out.resolve(), bag.resolve(), map_run.resolve()
    if not (map_run / "star_slam" / "map" / "map.json").exists():
        raise SystemExit(f"{map_run} has no saved map")
    image_id = subprocess.run(["docker", "image", "inspect", "-f", "{{.Id}}", image],
                              capture_output=True, text=True, check=True).stdout.strip()
    (out / "meta.json").write_text(json.dumps(
        {"fault": name, "scenario": SCENARIOS[name], "bag": str(bag), "map_run": map_run.name, "image": image,
         "image_id": image_id, "config": str(config), "backend_config": str(backend_config),
         "fast_lio_commit": git_rev(REPO_ROOT / "third_party" / "FAST_LIO"), "star_commit": git_rev(REPO_ROOT)},
        indent=2))
    subprocess.run(
        ["docker", "run", "--rm", "--user", f"{os.getuid()}:{os.getgid()}", "-e", "HOME=/tmp",
         "-e", "ROS_HOME=/out/.ros", "-e", "STAR_OUT=/out", "-v", f"{out}:/out", "-v", f"{bag.parent}:/data:ro",
         "-v", f"{map_run}:/map_run:ro", "-v", f"{config.resolve()}:/config.yaml:ro",
         "-v", f"{backend_config.resolve()}:/backend_config.yaml:ro",
         "-v", f"{REPO_ROOT / 'docker' / 'ros'}:/star_ros:ro", image, "python3", "/star_ros/run_fault.py",
         "--scenario", json.dumps(SCENARIOS[name]), "--bag", f"/data/{bag.name}", "--config", "/config.yaml",
         "--backend-config", "/backend_config.yaml", "--reference", "/map_run/traj_final.tum", "--out", "/out"]
        + ([] if "mapping" in SCENARIOS[name] else ["--map-dir", "/map_run/star_slam/map"]), check=True)
    r = json.loads((out / "fault.json").read_text())
    r["failures"] = failures(SCENARIOS[name], r)
    (out / "fault.json").write_text(json.dumps(r, indent=1))
    return r
