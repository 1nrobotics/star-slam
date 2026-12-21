#!/usr/bin/env python3
"""Run Voxel-SLAM on a bag inside the container.

roscore (sim time) -> load params -> voxelslam + rosbag record /tf -> rosbag play --clock ->
wait until the pose stops -> `rosparam set finish true` (upstream's way to start the final
global BA) -> wait for alidarState.txt -> SIGINT.

Voxel-SLAM has no odometry topic. Its only per-scan pose output is the TF
/camera_init -> /aft_mapped, stamped with ros::Time::now(); under sim time that is the bag
clock at the moment of publication, i.e. scan end + processing delay.

Outputs in --out: record.bag (/tf), voxel_slam/session/{<i>.pcd, alidarState.txt, ...},
resources.csv, voxel_slam.log, run_info.json.
"""
import argparse
import json
import os
import subprocess
import threading
import time

import rosbag
import rospy
from tf2_msgs.msg import TFMessage

from run_fast_lio import sample_resources, stop, wait_master


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--config", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--rate", type=float, default=1.0)
    ap.add_argument("--idle", type=float, default=10.0, help="s without a pose after play = done")
    ap.add_argument("--finish-timeout", type=float, default=3600.0,
                    help="s to wait for the final global BA and the pose file")
    args = ap.parse_args()
    session = os.path.join(args.out, "voxel_slam", "session")
    os.makedirs(os.path.dirname(session), exist_ok=True)
    state_file = os.path.join(session, "alidarState.txt")

    with rosbag.Bag(args.bag) as b:
        n_scans = b.get_type_and_topic_info().topics["/livox/lidar"].message_count
        bag_start, bag_end = b.get_start_time(), b.get_end_time()

    log = open(os.path.join(args.out, "voxel_slam.log"), "w")
    procs = []
    core = subprocess.Popen(["roscore"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        wait_master()
        subprocess.run(["rosparam", "set", "use_sim_time", "true"], check=True)
        subprocess.run(["rosparam", "load", args.config], check=True)
        rospy.init_node("star_runner", anonymous=True, disable_signals=True)
        count = {"n": 0, "last": time.time()}

        def on_tf(_):
            count["n"] += 1
            count["last"] = time.time()
        rospy.Subscriber("/tf", TFMessage, on_tf, queue_size=1000)

        slam = subprocess.Popen(["rosrun", "voxel_slam", "voxelslam"], stdout=log,
                                stderr=subprocess.STDOUT, cwd=args.out)
        procs.append(slam)
        rec = subprocess.Popen(["rosbag", "record", "-b", "512", "-O", os.path.join(args.out, "record.bag"),
                                "/tf"], stdout=log, stderr=subprocess.STDOUT)
        procs.append(rec)
        halt = threading.Event()
        sampler = threading.Thread(target=sample_resources,
                                   args=(slam, os.path.join(args.out, "resources.csv"), halt))
        sampler.start()
        time.sleep(3.0)  # let subscribers connect before the first message

        t_play = time.time()
        subprocess.run(["rosbag", "play", "--quiet", "--clock", "-r", str(args.rate), args.bag,
                        "--topics", "/livox/lidar", "/livox/imu"], check=True)
        t_played = time.time()
        while time.time() - count["last"] < args.idle and slam.poll() is None:
            time.sleep(0.5)
        t_done = count["last"]

        subprocess.run(["rosparam", "set", "finish", "true"], check=True)
        t_fin = time.time()
        size = -1
        while slam.poll() is None and time.time() - t_fin < args.finish_timeout:
            time.sleep(2.0)
            new = os.path.getsize(state_file) if os.path.exists(state_file) else -1
            if new > 0 and new == size:
                break
            size = new
        t_saved = time.time()

        stop(slam)
        halt.set()
        sampler.join()
        time.sleep(1.0)
        stop(rec)
        result = {
            "bag": args.bag, "rate": args.rate, "scans_in_bag": n_scans,
            "poses_received": count["n"], "bag_start": bag_start, "bag_end": bag_end,
            "play_wall_s": t_played - t_play, "process_wall_s": t_done - t_play,
            "finish_wall_s": t_saved - t_fin, "state_file_written": size > 0,
            "voxel_slam_exit": slam.returncode,
        }
        with open(os.path.join(args.out, "run_info.json"), "w") as f:
            json.dump(result, f, indent=2)
        print(json.dumps(result, indent=2))
    finally:
        for p in procs:
            stop(p, timeout=10)
        stop(core, timeout=10)
        log.close()


if __name__ == "__main__":
    main()
