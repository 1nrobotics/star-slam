"""Turn a recorded FAST_LIO run (record.bag) into method-independent outputs.

- traj_imu.tum: IMU pose in the FAST_LIO world frame (camera_init), stamped at scan end
- frames/full{i}.pcd + frames/alidarPose.csv: per-frame body (IMU) frame scans and poses in
  the BALM2 benchmark_realworld input format (see docs/balm_notes.md once written):
  4 lines per pose, row-major 4x4 world_T_body, comma after every value, element (3,3)
  holds the timestamp instead of 1
- map.pcd: all frames in the world frame, voxel-filtered
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation

from .convert.livox import pc2_fields


def write_pcd(path: Path, xyzi: np.ndarray) -> None:
    """Binary PCD with float32 x y z intensity (readable as pcl::PointXYZI)."""
    xyzi = np.ascontiguousarray(xyzi, dtype=np.float32)
    n = len(xyzi)
    header = ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity\n"
              "SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
              f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n")
    with open(path, "wb") as f:
        f.write(header.encode())
        f.write(xyzi.tobytes())


def read_pcd_xyzi(path: Path) -> np.ndarray:
    """Read a binary PCD written by write_pcd (used by tests and tools)."""
    data = Path(path).read_bytes()
    end = data.index(b"DATA binary\n") + len(b"DATA binary\n")
    return np.frombuffer(data[end:], dtype=np.float32).reshape(-1, 4)


def write_tum(path: Path, t: np.ndarray, p: np.ndarray, q_xyzw: np.ndarray) -> None:
    with open(path, "w") as f:
        f.write("# timestamp tx ty tz qx qy qz qw\n")
        for ti, pi, qi in zip(t, p, q_xyzw):
            f.write("%.9f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n" % (ti, *pi, *qi))


def read_tum(path: Path):
    a = np.loadtxt(path, comments="#", ndmin=2)
    return a[:, 0], a[:, 1:4], a[:, 4:8]


def write_balm_poses(path: Path, t: np.ndarray, p: np.ndarray, R: np.ndarray) -> None:
    with open(path, "w") as f:
        for ti, pi, Ri in zip(t, p, R):
            T = np.eye(4)
            T[:3, :3], T[:3, 3], T[3, 3] = Ri, pi, ti
            for row in T:
                f.write("".join("%.6f," % v for v in row) + "\n")


def read_balm_poses(path: Path):
    vals = np.array([float(x) for x in Path(path).read_text().replace("\n", "").split(",") if x])
    T = vals.reshape(-1, 4, 4)
    return T[:, 3, 3].copy(), T[:, :3, 3].copy(), T[:, :3, :3].copy()


class VoxelMap:
    """Keeps the first point per voxel (bounded memory, order independent enough for a map)."""

    def __init__(self, size: float):
        self.size = size
        self.keys: set = set()
        self.pts: list[np.ndarray] = []

    def add(self, xyzi: np.ndarray) -> None:
        idx = np.floor(xyzi[:, :3] / self.size).astype(np.int64)
        idx, first = np.unique(idx, axis=0, return_index=True)
        off = idx + (1 << 20)  # exact packing for |index| < 2^20 voxels (100 km at 0.1 m)
        keys = (off[:, 0] << 42) | (off[:, 1] << 21) | off[:, 2]
        keep = [i for i, k in zip(first, keys.tolist()) if k not in self.keys]
        self.keys.update(keys.tolist())
        if keep:
            self.pts.append(xyzi[np.array(keep)])

    def points(self) -> np.ndarray:
        return np.concatenate(self.pts) if self.pts else np.zeros((0, 4), np.float32)


def export_run(record_bag: Path, out: Path, map_voxel: float = 0.1, frames: bool = True) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    odo_t, odo_p, odo_q = [], [], []
    with AnyReader([record_bag]) as r:
        odo = [c for c in r.connections if c.topic == "/Odometry"]
        for c, _, raw in r.messages(connections=odo):
            m = r.deserialize(raw, c.msgtype)
            odo_t.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            pp, qq = m.pose.pose.position, m.pose.pose.orientation
            odo_p.append((pp.x, pp.y, pp.z))
            odo_q.append((qq.x, qq.y, qq.z, qq.w))
    t, p, q = np.array(odo_t), np.array(odo_p), np.array(odo_q)
    if len(t) == 0:
        raise RuntimeError(f"no /Odometry in {record_bag}")
    write_tum(out / "traj_imu.tum", t, p, q)
    R = Rotation.from_quat(q).as_matrix()

    stats = {"poses": len(t), "frames": 0, "map_points": 0}
    if not frames:
        return stats
    fdir = out / "frames"
    fdir.mkdir(exist_ok=True)
    vmap = VoxelMap(map_voxel)
    ft, fp, fR = [], [], []
    with AnyReader([record_bag]) as r:
        cl = [c for c in r.connections if c.topic == "/cloud_registered_body"]
        for c, _, raw in r.messages(connections=cl):
            m = r.deserialize(raw, c.msgtype)
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            i = int(np.argmin(np.abs(t - stamp)))
            if abs(t[i] - stamp) > 1e-6:  # both are stamped with lidar_end_time
                continue
            a = pc2_fields(m)
            xyzi = np.stack([a["x"], a["y"], a["z"], a["intensity"]], axis=1).astype(np.float32)
            write_pcd(fdir / f"full{len(ft)}.pcd", xyzi)
            world = xyzi.copy()
            world[:, :3] = xyzi[:, :3] @ R[i].T + p[i]
            vmap.add(world)
            ft.append(t[i]); fp.append(p[i]); fR.append(R[i])
    write_balm_poses(fdir / "alidarPose.csv", np.array(ft), np.array(fp), np.array(fR))
    pts = vmap.points()
    write_pcd(out / "map.pcd", pts)
    stats.update(frames=len(ft), map_points=len(pts), map_voxel=map_voxel)
    return stats


def snap_times(stamps: np.ndarray, ref: np.ndarray, tol: float = 0.05):
    """Index of the nearest `ref` time for each stamp, and whether it is within `tol`."""
    j = np.clip(np.searchsorted(ref, stamps), 1, len(ref) - 1)
    j = np.where(np.abs(ref[j - 1] - stamps) < np.abs(ref[j] - stamps), j - 1, j)
    return j, np.abs(ref[j] - stamps) < tol


def export_voxel_slam(out: Path, map_voxel: float = 0.1, session: str = "session") -> dict:
    """Voxel-SLAM run -> traj_imu.tum (real-time), traj_final.tum (after global BA), map.pcd.

    Final: `alidarState.txt`, one line per scan: scan-end time, IMU position, quaternion xyzw, ...
    Real-time: the TF /camera_init -> /aft_mapped recorded under sim time. Its stamp is the bag
    clock when the pose was published (100 Hz clock, so within about +-10 ms of the scan end);
    each one is moved to the scan-end time of the matching final pose. Poses published before
    the first final pose come from initialisation attempts that upstream then reset, in frames
    that no longer exist, and are dropped. Poses after the last final pose (the scans still in
    the sliding window at the end) keep their clock stamp.
    """
    sdir = out / "voxel_slam" / session
    st = np.loadtxt(sdir / "alidarState.txt", ndmin=2)
    ft, fp, fq = st[:, 0], st[:, 1:4], st[:, 4:8]
    write_tum(out / "traj_final.tum", ft, fp, fq)

    ts, ps, qs = [], [], []
    with AnyReader([out / "record.bag"]) as r:
        for c, _, raw in r.messages(connections=[c for c in r.connections if c.topic == "/tf"]):
            for tr in r.deserialize(raw, c.msgtype).transforms:
                if tr.child_frame_id.strip("/") != "aft_mapped":
                    continue
                v, q = tr.transform.translation, tr.transform.rotation
                ts.append(tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9)
                ps.append((v.x, v.y, v.z))
                qs.append((q.x, q.y, q.z, q.w))
    ts, ps, qs = np.array(ts), np.array(ps), np.array(qs)
    j, ok = snap_times(ts, ft)
    offset = ts[ok] - ft[j[ok]]
    tail = ~ok & (ts > ft[-1])
    t_rt = np.where(ok, ft[j], ts)
    keep = np.flatnonzero(ok | tail)
    keep = keep[np.r_[True, np.diff(t_rt[keep]) > 0]]  # one pose per time stamp
    write_tum(out / "traj_imu.tum", t_rt[keep], ps[keep], qs[keep])

    vmap = VoxelMap(map_voxel)
    Rf = Rotation.from_quat(fq).as_matrix()
    n_frames = 0
    for i in range(len(ft)):
        f = sdir / f"{i}.pcd"
        if not f.exists():
            continue
        xyzi = read_pcd_xyzi(f).copy()
        xyzi[:, :3] = xyzi[:, :3] @ Rf[i].T + fp[i]
        vmap.add(xyzi)
        n_frames += 1
    pts = vmap.points()
    write_pcd(out / "map.pcd", pts)

    log = out / "voxel_slam.log"
    resets = log.read_text(errors="ignore").count("]: Reset") if log.exists() else None
    pct = (lambda a: [float(x) for x in np.percentile(a, [1, 50, 99])]) if ok.any() else (lambda a: [])
    return {"poses_final": len(ft), "poses_realtime": len(keep), "tf_received": len(ts),
            "tf_matched_to_scan": int(ok.sum()), "tf_dropped_before_init": int((~ok & ~tail).sum()),
            "tf_stamp_minus_scan_end_s_p1_p50_p99": pct(offset),
            "resets_logged": resets, "frames": n_frames, "map_points": len(pts), "map_voxel": map_voxel}
