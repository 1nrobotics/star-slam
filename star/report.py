"""`star report`: one Markdown table across evaluated runs."""
from __future__ import annotations

import json
from pathlib import Path


def _f(x, nd=3):
    return "—" if x is None else f"{x:.{nd}f}"


def load(run_dir: Path, name: str = "eval") -> dict:
    s = json.loads((run_dir / name / "summary.json").read_text())
    s["run"] = run_dir.name
    return s


def load_all(run_dir: Path) -> list[dict]:
    """Real-time result, plus the final (post-optimisation) one when the method has it."""
    out = [load(run_dir)]
    if (run_dir / "eval_final" / "summary.json").exists():
        out.append(load(run_dir, "eval_final"))
    return out


def table(summaries: list[dict]) -> str:
    rows = ["| run | trajectory | sequence | checkpoints | A: RTK-aligned RMSE 3D / h / v [m] | B: SE(3) RMSE 3D [m] "
            "| official SE3 [m] (Δ vs ours, nearest-pose) | frame p50 / p99 [ms] | CPU mean [%] | peak RSS [MB] |",
            "|---|---|---|---|---|---|---|---|---|---|"]
    for s in summaries:
        m = s["main"]
        a = m["alignments"].get("rtk", {}).get("stats", {}).get("all", {})
        b = m["alignments"].get("checkpoints", {}).get("stats", {}).get("all", {})
        cc = s.get("cross_check")
        off = "—" if not cc else f"{_f(cc['official'].get('rmse_3d_rel'))} ({cc['diff_se3'] * 1e3:.2f} mm)"
        pf = s.get("performance", {})
        fm = pf.get("frame_ms", {})
        rows.append(
            f"| {s['run']} | {'final' if s.get('trajectory') == 'traj_final.tum' else 'real-time'} | {s['input']} | {m['checkpoints_matched']}/{m['checkpoints_in_span']} "
            f"| {_f(a.get('rmse_3d'))} / {_f(a.get('rmse_h'))} / {_f(a.get('rmse_v'))} "
            f"| {_f(b.get('rmse_3d'))} | {off} | {_f(fm.get('p50'), 1)} / {_f(fm.get('p99'), 1)} "
            f"| {_f(pf.get('cpu_percent', {}).get('mean'), 0)} | {_f(pf.get('rss_mb', {}).get('peak'), 0)} |")
    return "\n".join(rows)
