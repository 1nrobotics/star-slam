#!/usr/bin/env python3
"""Run one fault scenario of localization (--map-dir) or mapping inside the container
(star/methods/faults.py).

A bag is played in real time and its two sensor topics reach the nodes through this script, which
drops messages, shifts their stamps, kills a node or publishes a guess at given times. The state and
the poses the system reports meanwhile are compared with a reference trajectory in the map's frame.

--scenario is JSON; times are seconds of sensor time since the first message:
    drop   [[lidar|imu|both, start, length], ...]
    shift  [start, seconds]      add this to the stamps from `start` on
    kill   [time, process]       SIGKILL
    guess  [[time, offset], ...] /initialpose at the reference pose, `offset` m off in x

Outputs in --out: fault.json (the measurements), events.txt, star_slam.log, star_slam/ (mapping:
with the map, compared scan by scan with the reference).
"""
import argparse
import json
import math
import os
import struct
import subprocess
import threading
import time

import numpy as np
import psutil
import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
from livox_ros_driver.msg import CustomMsg
from nav_msgs.msg import Odometry
from rospy.msg import AnyMsg
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger

from run_fast_lio import stop, wait_master
from run_mode import node_ended, wait_finish_service

LIDAR, IMU = "/livox/lidar", "/livox/imu"
WRONG_M = 0.5     # a pose further off than this is wrong (docs/false_localization_plan.md)
AFTER_END = 8.0   # s to keep watching after the bag


def raw_type(cls):
    """`cls` for the ROS network, but holding the serialized bytes."""
    return type("Raw" + cls.__name__, (AnyMsg,),
                {"_type": cls._type, "_md5sum": cls._md5sum, "_full_text": cls._full_text})


class Fault:
    def __init__(self, scenario, reference, out):
        self.sc = scenario
        self.ref = np.loadtxt(reference)
        self.lock = threading.RLock()
        self.events = open(os.path.join(out, "events.txt"), "w")
        self.t0, self.now, self.shift = None, 0.0, 0
        self.state, self.reason, self.states = None, "", []
        self.pose_wall, self.pose_t = None, None   # last pose: arrival, stamp
        self.localized_wall = None                 # since when `localized` has been reported
        self.wrong_s = self.wrong_max_m = self.max_err_m = self.max_err_deg = self.silent_s = 0.0
        self.wrong_spans = []
        self.failed_wall, self.poses_after_failed = None, 0

    def say(self, text):
        with self.lock:
            self.events.write(f"{self.now:6.1f}  {text}\n")
            self.events.flush()

    def truth(self, t):
        i = int(np.argmin(np.abs(self.ref[:, 0] - t)))
        return self.ref[i] if abs(self.ref[i, 0] - t) < 0.06 else None

    def relay(self, kind, cls, topic, queue):
        typ = raw_type(cls)
        pub = rospy.Publisher(topic, typ, queue_size=queue)

        def on_message(m):
            b = m._buff  # Header: seq, stamp.secs, stamp.nsecs
            sec, nsec = struct.unpack_from("<II", b, 4)
            with self.lock:
                self.t0 = sec + nsec * 1e-9 if self.t0 is None else self.t0
                t = sec + nsec * 1e-9 - self.t0
                self.now = max(self.now, t)
            if any(k in (kind, "both") and s <= t < s + n for k, s, n in self.sc.get("drop", [])):
                return
            if "shift" in self.sc and t >= self.sc["shift"][0]:
                self.shift = int(self.sc["shift"][1])
                b = b[:4] + struct.pack("<I", sec + self.shift) + b[8:]
            r = typ()
            r._buff = b
            pub.publish(r)
        return rospy.Subscriber("/bag" + topic, AnyMsg, on_message, queue_size=queue, buff_size=2 ** 26)

    def on_status(self, m):
        s = json.loads(m.data)
        with self.lock:
            state, reason = s.get("loc_state") or s.get("state"), s.get("reason", "")
            if (state, reason) == (self.state, self.reason):
                return
            if state == "localized" and self.state != "localized":
                self.localized_wall = time.time()
            if state == "failed" and self.failed_wall is None:
                self.failed_wall = time.time()
            self.state, self.reason = state, reason
            self.states.append([round(self.now, 2), state, reason])
            self.say(f"{state} {reason}")

    def on_pose(self, m):
        wall, t = time.time(), m.header.stamp.to_sec() - self.shift
        ref = self.truth(t)
        with self.lock:
            dt = min(max(t - self.pose_t, 0.0), 0.3) if self.pose_t else 0.0
            self.pose_wall, self.pose_t = wall, t
            if self.failed_wall and wall - self.failed_wall > 0.5:
                self.poses_after_failed += 1
            if ref is None or self.state != "localized":
                return
            p, q = m.pose.pose.position, m.pose.pose.orientation
            err = math.dist((p.x, p.y, p.z), ref[1:4])
            dot = abs(float(np.dot((q.x, q.y, q.z, q.w), ref[4:8])))
            self.max_err_m = max(self.max_err_m, err)
            self.max_err_deg = max(self.max_err_deg, math.degrees(2 * math.acos(min(dot, 1.0))))
            if err > WRONG_M:
                self.wrong_s += dt
                self.wrong_max_m = max(self.wrong_max_m, err)
                if not self.wrong_spans or self.now - self.wrong_spans[-1][1] > 0.5:
                    self.wrong_spans.append([round(self.now, 2), 0])
                    self.say(f"wrong while localized: {err:.2f} m")
                self.wrong_spans[-1][1] = round(self.now, 2)

    def map_error(self, scan_poses):
        """Largest distance of a scan in the saved map from the reference [m]; None: no scans."""
        a = np.loadtxt(scan_poses, comments="#", ndmin=2)
        d = [math.dist(p[1:4], r[1:4]) for p in a if (r := self.truth(p[0])) is not None]
        return round(max(d), 3) if d else None

    def watch_silence(self):
        """How long `localized` has been reported without a pose."""
        with self.lock:
            if self.state == "localized":
                self.silent_s = max(self.silent_s, time.time() - max(self.pose_wall or 0.0, self.localized_wall))


def main():
    ap = argparse.ArgumentParser()
    for a in ("--scenario", "--bag", "--config", "--backend-config", "--reference", "--out"):
        ap.add_argument(a, required=True)
    ap.add_argument("--map-dir")
    args = ap.parse_args()
    fault = Fault(json.loads(args.scenario), args.reference, args.out)
    sc = fault.sc
    node_dir = os.path.join(args.out, "star_slam")  # matches.txt says why a pose was taken or not
    os.makedirs(node_dir)
    log = open(os.path.join(args.out, "star_slam.log"), "w")
    procs = [subprocess.Popen(["roscore"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)]
    try:
        wait_master()
        launch = subprocess.Popen(
            ["rosrun", "star_slam", "star_slam_launch", "mode:=star", f"config:={args.config}",
             f"backend_config:={args.backend_config}", f"out_dir:={node_dir}"]
            + ([f"map_dir:={args.map_dir}"] if args.map_dir else []),
            stdout=log, stderr=subprocess.STDOUT, cwd=args.out)
        procs.append(launch)
        rospy.init_node("star_fault", disable_signals=True)
        rospy.Subscriber("/star_slam/status", String, fault.on_status, queue_size=20)
        rospy.Subscriber("/star_slam/odometry", Odometry, fault.on_pose, queue_size=1000)
        guess_pub = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=1)
        wait_finish_service(launch, log.name)
        relays = [fault.relay("lidar", CustomMsg, LIDAR, 100), fault.relay("imu", Imu, IMU, 2000)]
        time.sleep(3.0)
        play = subprocess.Popen(["rosbag", "play", "--quiet", "-d", "2", args.bag, "--topics", LIDAR, IMU,
                                 f"{LIDAR}:=/bag{LIDAR}", f"{IMU}:=/bag{IMU}"])
        procs.append(play)

        guesses, killed, ended, exited_after = list(sc.get("guess", [])), None, None, None
        while ended is None or time.time() - ended < AFTER_END:
            time.sleep(0.05)
            if launch.poll() is not None:
                exited_after = time.time() - killed if killed else None
                fault.say(f"star_slam_launch exited with {launch.returncode}")
                break
            fault.watch_silence()
            if guesses and fault.now >= guesses[0][0]:
                off, ref = guesses.pop(0)[1], fault.truth(fault.t0 + fault.now)
                m = PoseWithCovarianceStamped()
                m.header.frame_id = "map"
                p, q = m.pose.pose.position, m.pose.pose.orientation
                p.x, p.y, p.z = ref[1] + off, ref[2], ref[3]
                q.x, q.y, q.z, q.w = ref[4:8]
                guess_pub.publish(m)
                fault.say(f"guess, {off:g} m off")
            if "kill" in sc and killed is None and fault.now >= sc["kill"][0]:
                for c in psutil.Process(launch.pid).children(recursive=True):
                    if c.name() == sc["kill"][1]:
                        c.kill()
                        killed = time.time()
                        fault.say(f"killed {sc['kill'][1]}")
            if play.poll() is not None and ended is None:
                ended = time.time()
                fault.say("the input ended")
        launch_exit = launch.poll()
        map_max_err = None
        if not args.map_dir and launch_exit is None:
            fault.say(rospy.ServiceProxy("/star_slam/finish", Trigger)().message)
            map_max_err = fault.map_error(os.path.join(node_dir, "scan_poses.txt"))
        stop(play)
        stop(launch)
        result = {"scenario": sc, "sensor_time_s": round(fault.now, 1), "states": fault.states,
                  "wrong_s": round(fault.wrong_s, 2), "wrong_max_m": round(fault.wrong_max_m, 2),
                  "wrong_spans": fault.wrong_spans, "max_err_m": round(fault.max_err_m, 3),
                  "max_err_deg": round(fault.max_err_deg, 2), "silent_s": round(fault.silent_s, 2),
                  "launch_exit": launch_exit, "exited_after_s": exited_after and round(exited_after, 1),
                  "node_ended": node_ended(log.name),
                  "poses_after_failed": fault.poses_after_failed, "map_max_err_m": map_max_err}
        with open(os.path.join(args.out, "fault.json"), "w") as f:
            json.dump(result, f, indent=1)
        del relays
    finally:
        for p in reversed(procs):
            stop(p, timeout=10)
        log.close()


if __name__ == "__main__":
    main()
