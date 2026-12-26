#!/usr/bin/env python3
"""Replay for the star_slam back end inside the container (development and ablations).

--replay: the record.bag of an earlier `star` mode run; only the back end runs, fed with the
recorded /Odometry and /cloud_registered_body. The coupling is one way, so the FAST_LIO output
is the same as in the full run. Full runs (FAST_LIO + back end) go through
launch/star_slam.launch mode:=star (run_mode.py), the entry point a robot uses.

Outputs in --out: star_slam/ (scan_poses.txt, scan_poses_local.txt, realtime_poses.txt,
keyframes.txt, loops.txt, timing.csv, map.pcd), resources_backend.csv, star_slam.log,
run_info.json.
"""
import argparse
import json
import os
import subprocess
import threading
import time

import rosbag
import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger

from run_fast_lio import RECORD_TOPICS, sample_resources, stop, wait_master
from run_mode import mapping_failed

NODE = os.environ.get("STAR_SLAM_NODE")  # development: path of a node built outside the image


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--replay", required=True)
    ap.add_argument("--config", required=True, help="star_slam parameters (yaml with a star_slam: section)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--rate", type=float, default=1.0)
    ap.add_argument("--idle", type=float, default=10.0, help="s without odometry after play = done")
    args = ap.parse_args()
    sdir = os.path.join(args.out, "star_slam")
    os.makedirs(sdir, exist_ok=True)

    src = args.replay
    with rosbag.Bag(src) as b:
        info = b.get_type_and_topic_info().topics
        n_in = info["/Odometry"].message_count
        bag_start, bag_end = b.get_start_time(), b.get_end_time()

    log = open(os.path.join(args.out, "star_slam.log"), "w")
    procs, samplers = [], []
    halt = threading.Event()
    core = subprocess.Popen(["roscore"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        wait_master()
        subprocess.run(["rosparam", "load", args.config], check=True)
        subprocess.run(["rosparam", "set", "/star_slam/out_dir", sdir], check=True)
        subprocess.run(["rosparam", "set", "/star_slam/record_realtime", "true"], check=True)
        rospy.init_node("star_runner", anonymous=True, disable_signals=True)
        count = {"odom": 0, "out": 0, "last": time.time(), "status": None}

        def on(key):
            def cb(_):
                count[key] += 1
                count["last"] = time.time()
            return cb
        rospy.Subscriber("/Odometry", Odometry, on("odom"), queue_size=1000)
        rospy.Subscriber("/star_slam/odometry", Odometry, on("out"), queue_size=1000)
        rospy.Subscriber("/star_slam/status", String, lambda m: count.update(status=m.data), queue_size=1)

        def watch(proc, name):
            th = threading.Thread(target=sample_resources, args=(proc, os.path.join(args.out, name), halt))
            th.start()
            samplers.append(th)

        back = subprocess.Popen([NODE] if NODE else ["rosrun", "star_slam", "star_slam_node"],
                                stdout=log, stderr=subprocess.STDOUT)
        procs.append(back)
        watch(back, "resources_backend.csv")
        rospy.wait_for_service("/star_slam/finish", timeout=30)
        time.sleep(3.0)  # let subscribers connect before the first message

        t_play = time.time()
        # Wait after advertising, or the back end misses the first one or two messages, which
        # shifts every keyframe boundary and makes two replays of one bag differ.
        play = subprocess.Popen(["rosbag", "play", "--quiet", "-r", str(args.rate), "-d", "2", src, "--topics"]
                                + RECORD_TOPICS)
        procs.append(play)
        while play.poll() is None and not mapping_failed(count["status"]):
            time.sleep(0.2)
        if play.poll():
            raise SystemExit(f"rosbag play failed with exit code {play.returncode}")
        stop(play)
        t_played = time.time()
        while time.time() - count["last"] < args.idle and back.poll() is None:
            time.sleep(0.5)
        t_done = count["last"]

        t0 = time.time()
        resp = rospy.ServiceProxy("/star_slam/finish", Trigger)()
        finish_s = time.time() - t0
        halt.set()
        for th in samplers:
            th.join()
        stop(back)
        result = {
            "bag": src, "mode": "replay", "rate": args.rate,
            "scans_in_bag": n_in, "odometry_received": count["odom"], "star_slam_odometry_received": count["out"],
            "bag_start": bag_start, "bag_end": bag_end,
            "play_wall_s": t_played - t_play, "process_wall_s": t_done - t_play,
            "finish_wall_s": finish_s, "finish_message": resp.message,
            "star_slam_exit": back.returncode, "mapping_failed": mapping_failed(count["status"]),
        }
        with open(os.path.join(args.out, "run_info.json"), "w") as f:
            json.dump(result, f, indent=2)
        print(json.dumps(result, indent=2))
    finally:
        halt.set()
        for p in procs:
            stop(p, timeout=10)
        stop(core, timeout=10)
        log.close()


if __name__ == "__main__":
    main()
