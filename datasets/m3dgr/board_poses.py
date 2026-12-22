"""Pose of the marker board in the first and the last colour image of the corridor sequences.

    python datasets/m3dgr/board_poses.py > datasets/m3dgr/board_poses.yaml

The dataset publishes only the relative pose between the first and the last image of each
sequence. This finds the board itself, which gives (1) a check of the published pose and (2) the
pose between the two sequences, which start and end in front of the same board (used to evaluate
Corridor02 in the map of Corridor01, star/eval/ends.py). See README.md, section 5.

Reads the bags as downloaded ($STAR_DATA_ROOT/m3dgr/raw). Needs opencv >= 4.7, which star-slam
itself does not: run it in an environment of its own.
"""
import sys
from pathlib import Path

import cv2
import numpy as np
from rosbags.highlevel import AnyReader
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from star.datasets import m3dgr  # noqa: E402

IMAGES = "/camera/color/image_raw/compressed"
K = np.array([[607.79772949218, 0, 328.79772949218], [0, 607.83526613281, 245.53321838378], [0, 0, 1]])  # calibration.md, no distortion
SIDE = 0.04         # [m] marker side: NOT published; it makes our translation for Corridor02 fit the published one


def first_and_last_image(bag: Path) -> dict:
    with AnyReader([bag]) as r:
        con = [c for c in r.connections if c.topic == IMAGES]
        out = {}
        for key, (start, stop) in {"first": (r.start_time, r.start_time + 10**9), "last": (r.end_time - 10**9, r.end_time + 1)}.items():
            msgs = [r.deserialize(raw, c.msgtype) for c, _, raw in r.messages(con, start=start, stop=stop)]
            m = msgs[0 if key == "first" else -1]
            out[key] = (m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, cv2.imdecode(np.asarray(m.data), cv2.IMREAD_GRAYSCALE))
    return out


def corners(image) -> dict:
    prm = cv2.aruco.DetectorParameters()
    prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250), prm)
    c, ids, _ = det.detectMarkers(image)
    return {int(i): x.reshape(4, 2) for i, x in zip(ids.ravel(), c) if i < 12}


def board(gap: float) -> dict:
    """Corners of the 12 markers (3 per row, in the order of their ids), in units of the marker side."""
    sq = ((0, 0), (1, 0), (1, 1), (0, 1))
    return {n: np.array([[n % 3 * (1 + gap) + u, n // 3 * (1 + gap) + v, 0] for u, v in sq], float) for n in range(12)}


def solve(c: dict, gap: float):
    b = board(gap)
    obj, img = np.concatenate([b[i] for i in c]), np.concatenate([c[i] for i in c])
    _, rv, tv = cv2.solvePnP(obj, img, K, None, flags=cv2.SOLVEPNP_IPPE)
    rv, tv = cv2.solvePnPRefineLM(obj, img, K, None, rv, tv)
    e = cv2.projectPoints(obj, rv, tv, K, None)[0].reshape(-1, 2) - img
    return cv2.Rodrigues(rv)[0], tv.ravel(), float(np.sqrt((e ** 2).sum(1).mean()))


def main():
    found = {}
    for seq in m3dgr.sequences():
        for key, (t, image) in first_and_last_image(m3dgr.raw_bag(seq)).items():
            found[seq, key] = (t, corners(image))
    gap = float(minimize(lambda g: sum(solve(c, g[0])[2] ** 2 for _, c in found.values()), [0.25], method="Nelder-Mead").x[0])
    print("# Written by datasets/m3dgr/board_poses.py: pose of the marker board in the colour camera's optical")
    print("# frame, p_camera = R(q) p_board + t, in the first and the last image of each sequence.")
    print(f"marker_side_m: {SIDE}   # not published, see README.md section 5")
    print(f"marker_gap_over_side: {gap:.4f}   # fitted to the four images")
    print("poses:")
    for (seq, key), (t, c) in found.items():
        R, tv, rms = solve(c, gap)
        if key == "first":
            print(f"  {seq}:")
        q = Rotation.from_matrix(R).as_quat()
        print(f"    {key}: {{stamp: {t:.6f}, markers: {len(c)}, reprojection_px: {rms:.2f}, "
              f"t: [{', '.join(f'{v:.6f}' for v in tv * SIDE)}], q_xyzw: [{', '.join(f'{v:.7f}' for v in q)}]}}")


if __name__ == "__main__":
    main()
