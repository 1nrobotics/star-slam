"""Rigid alignment and trajectory helpers."""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation


def umeyama_se3(src: np.ndarray, dst: np.ndarray):
    """R, t minimising sum |R src_i + t - dst_i|^2 (no scale, proper rotation)."""
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    if len(src) < 3:
        raise ValueError("SE(3) alignment needs at least 3 points")
    sc, dc = src.mean(0), dst.mean(0)
    U, _, Vt = np.linalg.svd((src - sc).T @ (dst - dc))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, dc - R @ sc


def apply(R, t, p):
    return np.asarray(p) @ R.T + t


def lever(p, q_xyzw, offset):
    """World position of a point fixed at `offset` in the body frame."""
    return np.asarray(p) + Rotation.from_quat(q_xyzw).apply(np.asarray(offset, float))


def interp_positions(t, p, tq):
    """Linear interpolation of positions; NaN outside [t0, t1]."""
    out = np.stack([np.interp(tq, t, p[:, k], left=np.nan, right=np.nan) for k in range(3)], -1)
    return out
