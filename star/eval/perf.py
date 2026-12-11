"""Runtime statistics from FAST_LIO's time log and the container resource sampler."""
from __future__ import annotations

from pathlib import Path

import numpy as np


def frame_times_ms(time_log: Path) -> np.ndarray:
    """Per-frame processing time (FAST_LIO 'total time' = t5 - t0 in the mapping loop)."""
    a = np.genfromtxt(time_log, delimiter=",", skip_header=1, ndmin=2)
    return a[:, 1] * 1e3


def summarize(run_dir: Path) -> dict:
    out = {}
    tl = run_dir / "fast_lio" / "Log" / "fast_lio_time_log.csv"
    if tl.exists():
        ms = frame_times_ms(tl)
        out["frame_ms"] = {"n": int(len(ms)), "p50": float(np.percentile(ms, 50)),
                           "p99": float(np.percentile(ms, 99)), "mean": float(ms.mean()),
                           "max": float(ms.max())}
    rc = run_dir / "resources.csv"
    if rc.exists():
        r = np.genfromtxt(rc, delimiter=",", names=True, ndmin=1)
        if r.size:
            out["cpu_percent"] = {"mean": float(np.mean(r["cpu_percent"])),
                                  "p95": float(np.percentile(r["cpu_percent"], 95))}
            out["rss_mb"] = {"peak": float(np.max(r["rss_mb"])), "final": float(r["rss_mb"][-1])}
    return out
