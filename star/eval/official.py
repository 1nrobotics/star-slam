"""Cross-check against the dataset's own evaluation script (rtk-slam-eval/eval).

The script has no license, so it is not vendored: it is copied from the clone in
$STAR_DATA_ROOT into a scratch directory next to our trajectory and run unmodified in a
subprocess, which returns its metrics at full precision.
"""
from __future__ import annotations

import json
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

METHOD = "star"

_RUNNER = """
import json, sys
sys.path.insert(0, {evaldir!r})
import eval as E
res = E._run_sequence({method!r}, {seq!r})
print(json.dumps([[kind, metrics, err] for kind, metrics, err in res]))
"""


def run(eval_repo: Path, seq: str, t: np.ndarray, enu: np.ndarray, enu_origin, workdir: Path) -> dict:
    """Run the official script on a base-center trajectory given in the local ENU frame."""
    root = workdir / "official"
    if root.exists():
        shutil.rmtree(root)
    (root / "eval").mkdir(parents=True)
    for f in (eval_repo / "eval").glob("*.py"):
        shutil.copy(f, root / "eval" / f.name)
    (root / "ground_truth").symlink_to(eval_repo / "ground_truth")
    (root / "data").symlink_to(eval_repo / "data")
    d = root / "trajectories" / METHOD / seq
    d.mkdir(parents=True)
    with open(d / "traj_offline.txt", "w") as f:
        for ti, p in zip(t, enu):
            f.write("%.9f %.6f %.6f %.6f 0 0 0 1\n" % (ti, *p))
    (d / "enu_origin.json").write_text(json.dumps(list(enu_origin)))
    code = _RUNNER.format(evaldir=str(root / "eval"), method=METHOD, seq=seq)
    out = subprocess.run([sys.executable, "-I", "-c", code], capture_output=True, text=True, check=True)
    res = json.loads(out.stdout.strip().splitlines()[-1])
    kinds = {kind: (metrics, err) for kind, metrics, err in res}
    metrics, err = kinds["offline"]
    if metrics is None:
        raise RuntimeError(f"official evaluation failed: {err}")
    return metrics  # n_pts, rmse_3d (no alignment), rmse_3d_rel (SE3)
