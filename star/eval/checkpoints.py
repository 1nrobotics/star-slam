"""Checkpoint evaluation for RTK-SLAM.

1. Stationary periods are detected on the base-center trajectory and matched to the
   checkpoint visit times of the ground truth; each checkpoint's estimate is the mean
   base-center position over its stationary period (fallback: nearest pose).
2. Lever arm: base = p_imu + R_imu * base_center (calib.yaml reference_offsets).
3. Two alignments, both rigid SE(3), both evaluated on the same checkpoint estimates:
   A ("rtk"): SLAM GNSS-antenna trajectory fitted to RTK fixed solutions;
   B ("checkpoints"): fitted to all checkpoints (same as the official SE3 metric).
"""
from __future__ import annotations

import csv
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from . import align, geo

FIXED = 4  # rtk.txt status: NMEA GGA quality 4 = RTK fixed


@dataclass
class Calib:
    base_center: np.ndarray
    antenna: np.ndarray

    @classmethod
    def load(cls, path: Path) -> "Calib":
        c = yaml.safe_load(Path(path).read_text())["reference_offsets"]
        return cls(np.array(c["base_center"], float), np.array(c["gnss_antenna_phase_center"], float))


@dataclass
class GroundTruth:
    ids: list
    env: list
    t: np.ndarray
    enu: np.ndarray


def load_gt(path: Path, frame: geo.EnuFrame | None, geoid="gcg2016"):
    rows = list(csv.DictReader(open(path, newline="")))
    e = np.array([float(r["easting"]) for r in rows])
    n = np.array([float(r["northing"]) for r in rows])
    H = np.array([float(r["height"]) for r in rows])
    lat, lon, h = geo.utm_to_geodetic(e, n, H, geoid)
    if frame is None:
        frame = geo.EnuFrame(lat[0], lon[0], h[0])
    gt = GroundTruth([r["point_id"] for r in rows], [r.get("env", "") for r in rows],
                     np.array([float(r["timestamp"]) for r in rows]), frame.from_geodetic(lat, lon, h))
    return gt, frame


def load_rtk(path: Path, frame: geo.EnuFrame):
    a = np.loadtxt(path, comments="#", ndmin=2)  # timestamp lat lon height status blh_std
    return {"t": a[:, 0], "enu": frame.from_geodetic(a[:, 1], a[:, 2], a[:, 3]),
            "status": a[:, 4].astype(int), "std": a[:, 5]}


# --- stationary periods ---------------------------------------------------------

@dataclass
class StationaryParams:
    # Base-center speed over a 1 s window is bimodal on RTK-SLAM (smoke clip: held still
    # < 0.1 m/s, walking 0.8-2 m/s); 0.05 m/s split visits apart because of hand jitter.
    max_speed: float = 0.10     # m/s, base-center speed over `window`
    window: float = 1.0         # s
    min_duration: float = 2.0   # s
    trim: float = 0.5           # s dropped at both ends of a period before averaging
    max_gap: float = 2.0        # s, checkpoint time to nearest stationary period


def stationary_segments(t, p, prm: StationaryParams = StationaryParams()):
    """[(t_start, t_end)] where the point `p(t)` stays (nearly) still."""
    h = prm.window / 2
    pa, pb = align.interp_positions(t, p, t - h), align.interp_positions(t, p, t + h)
    speed = np.linalg.norm(pb - pa, axis=1) / prm.window
    still = np.nan_to_num(speed, nan=np.inf) < prm.max_speed
    segs, start = [], None
    for i, s in enumerate(still):
        if s and start is None:
            start = i
        if (not s or i == len(still) - 1) and start is not None:
            end = i if s else i - 1
            if t[end] - t[start] >= prm.min_duration:
                segs.append((t[start], t[end]))
            start = None
    return segs


@dataclass
class Association:
    mode: str                     # "stationary" | "nearest" | "none"
    t_used: float = np.nan
    seg: tuple = (np.nan, np.nan)
    gt_in_segment: bool = False
    est: np.ndarray = field(default_factory=lambda: np.full(3, np.nan))


def associate(t, base, gt_t, mode="stationary", prm=StationaryParams(), max_dt=2.0):
    """Estimated base position for each checkpoint time.

    mode="stationary": mean over the stationary period containing (or nearest to) the
    checkpoint time; falls back to the nearest pose. mode="nearest": the official
    script's rule (single nearest pose within `max_dt`).
    """
    segs = stationary_segments(t, base, prm) if mode == "stationary" else []
    out = []
    for tc in gt_t:
        if segs:
            d = [0.0 if a <= tc <= b else min(abs(tc - a), abs(tc - b)) for a, b in segs]
            k = int(np.argmin(d))
            if d[k] <= prm.max_gap:
                a, b = segs[k]
                m = (t >= a + prm.trim) & (t <= b - prm.trim)
                if not m.any():
                    m = (t >= a) & (t <= b)
                out.append(Association("stationary", 0.5 * (a + b), (a, b), d[k] == 0.0,
                                       base[m].mean(0)))
                continue
        i = int(np.argmin(np.abs(t - tc)))
        if abs(t[i] - tc) <= max_dt:
            out.append(Association("nearest", t[i], est=base[i].copy()))
        else:
            out.append(Association("none"))
    return out


# --- metrics ----------------------------------------------------------------------

def error_stats(err: np.ndarray) -> dict:
    """err: (n, 3) residual vectors in ENU."""
    if len(err) == 0:
        return {"n": 0}
    d3 = np.linalg.norm(err, axis=1)
    dh = np.linalg.norm(err[:, :2], axis=1)
    return {"n": int(len(err)), "rmse_3d": float(np.sqrt(np.mean(d3 ** 2))),
            "mean_3d": float(d3.mean()), "max_3d": float(d3.max()),
            "rmse_h": float(np.sqrt(np.mean(dh ** 2))),
            "rmse_v": float(np.sqrt(np.mean(err[:, 2] ** 2)))}


def grouped_stats(err, env):
    out = {"all": error_stats(err)}
    for e in sorted(set(env)):
        m = np.array([x == e for x in env])
        out[e] = error_stats(err[m])
    return out


@dataclass
class RtkFitParams:
    status: int = FIXED
    max_std: float = 0.10    # m, blh_std column
    max_pose_gap: float = 0.15  # s, skip RTK epochs that fall into gaps of the trajectory
    reject: float = 0.5      # m, refit once without residuals above this


def fit_rtk(t, p, q, calib: Calib, rtk: dict, prm: RtkFitParams = RtkFitParams()):
    """SE(3) from the SLAM world frame to ENU using the antenna track vs RTK fixes."""
    ant = align.lever(p, q, calib.antenna)
    m = (rtk["status"] == prm.status) & (rtk["std"] <= prm.max_std)
    m &= (rtk["t"] >= t[0]) & (rtk["t"] <= t[-1])
    tr = rtk["t"][m]
    j = np.clip(np.searchsorted(t, tr), 1, len(t) - 1)
    m2 = (t[j] - t[j - 1]) <= prm.max_pose_gap
    tr, dst = tr[m2], rtk["enu"][m][m2]
    src = align.interp_positions(t, ant, tr)
    if len(src) < 3:
        raise ValueError(f"only {len(src)} usable RTK fixes in the trajectory span")
    R, tt = align.umeyama_se3(src, dst)
    res = np.linalg.norm(align.apply(R, tt, src) - dst, axis=1)
    keep = res <= prm.reject
    if keep.sum() >= 3 and not keep.all():
        R, tt = align.umeyama_se3(src[keep], dst[keep])
        res = np.linalg.norm(align.apply(R, tt, src) - dst, axis=1)
    info = {"epochs_used": int(keep.sum()), "epochs_rejected": int((~keep).sum()),
            "residual_rmse": float(np.sqrt(np.mean(res[keep] ** 2))),
            "span_s": float(tr[keep][-1] - tr[keep][0]) if keep.any() else 0.0}
    return R, tt, info


def evaluate(traj, gt: GroundTruth, rtk: dict | None, calib: Calib, mode="stationary",
             stationary=StationaryParams(), rtk_prm=RtkFitParams()):
    """traj: (t, p, q_xyzw) IMU poses in the SLAM world frame. Returns a result dict."""
    t, p, q = traj
    base = align.lever(p, q, calib.base_center)
    in_span = (gt.t >= t[0] - stationary.max_gap) & (gt.t <= t[-1] + stationary.max_gap)
    idx = np.flatnonzero(in_span)
    assoc = associate(t, base, gt.t[idx], mode, stationary)
    ok = [k for k, a in enumerate(assoc) if a.mode != "none"]
    est = np.array([assoc[k].est for k in ok]).reshape(-1, 3)
    ref = gt.enu[idx[ok]]
    env = [gt.env[i] for i in idx[ok]]

    result = {"association": mode, "checkpoints_in_span": int(len(idx)),
              "checkpoints_matched": int(len(ok)), "alignments": {}, "points": []}
    errs = {}
    if len(ok) >= 3:
        R, tt = align.umeyama_se3(est, ref)
        errs["checkpoints"] = align.apply(R, tt, est) - ref
        result["alignments"]["checkpoints"] = {"R": R.tolist(), "t": tt.tolist(),
                                               "stats": grouped_stats(errs["checkpoints"], env)}
    if rtk is not None:
        R, tt, info = fit_rtk(t, p, q, calib, rtk, rtk_prm)
        errs["rtk"] = align.apply(R, tt, est) - ref
        result["alignments"]["rtk"] = {"R": R.tolist(), "t": tt.tolist(), "fit": info,
                                       "stats": grouped_stats(errs["rtk"], env)}
    for n, k in enumerate(ok):
        a, i = assoc[k], idx[k]
        row = {"id": gt.ids[i], "env": gt.env[i], "t_gt": float(gt.t[i]), "assoc": a.mode,
               "t_used": float(a.t_used), "seg_start": float(a.seg[0]), "seg_end": float(a.seg[1]),
               "gt_in_segment": bool(a.gt_in_segment)}
        for name, e in errs.items():
            row[f"err_{name}"] = e[n].tolist()
        result["points"].append(row)
    result["unmatched"] = [gt.ids[idx[k]] for k, a in enumerate(assoc) if a.mode == "none"]
    return result
