#!/usr/bin/env python3
"""Run FAST_LIO on a bag inside the container.

roscore -> load params -> fastlio_mapping + rosbag record -> rosbag play ->
wait until odometry stops -> SIGINT (FAST_LIO then writes Log/*) -> summary.

Outputs in --out: record.bag (/Odometry, /cloud_registered_body), resources.csv
(1 Hz CPU/RSS of fastlio_mapping), fast_lio/Log/* (via entrypoint symlink),
fast_lio.log, run_info.json.
"""
import argparse
import json
import os
import signal
import subprocess
import threading
import time

import psutil
import rosbag
import rospy
from nav_msgs.msg import Odometry

RECORD_TOPICS = ["/Odometry", "/cloud_registered_body"]


def wait_master(timeout=30):
    import rosgraph
    t0 = time.time()
    while not rosgraph.is_master_online():
        if time.time() - t0 > timeout:
            raise RuntimeError("roscore did not start")
        time.sleep(0.2)


def sample_resources(proc, path, stop, period=1.0):
    p = psutil.Process(proc.pid)
    p.cpu_percent(None)
    with open(path, "w") as f:
        f.write("wall_time,cpu_percent,rss_mb,threads\n")
        while not stop.is_set():
            time.sleep(period)
            try:
                f.write("%.3f,%.1f,%.1f,%d\n" % (time.time(), p.cpu_percent(None),
                                                 p.memory_info().rss / 2**20, p.num_threads()))
                f.flush()
            except psutil.NoSuchProcess:
                break


def stop(proc, sig=signal.SIGINT, timeout=120):
    if proc.poll() is None:
        proc.send_signal(sig)
        try:
            proc.wait(timeout)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--config", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--rate", type=float, default=1.0)
    ap.add_argument("--idle", type=float, default=10.0, help="s without odometry after play = done")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    with rosbag.Bag(args.bag) as b:
        info = b.get_type_and_topic_info().topics
        n_scans = info["/livox/lidar"].message_count
        bag_start, bag_end = b.get_start_time(), b.get_end_time()

    log = open(os.path.join(args.out, "fast_lio.log"), "w")
    procs = []
    core = subprocess.Popen(["roscore"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        wait_master()
        subprocess.run(["rosparam", "load", args.config], check=True)
        rospy.init_node("star_runner", anonymous=True, disable_signals=True)
        count = {"n": 0, "last": time.time()}

        def on_odom(_):
            count["n"] += 1
            count["last"] = time.time()
        rospy.Subscriber("/Odometry", Odometry, on_odom, queue_size=1000)

        lio = subprocess.Popen(["rosrun", "fast_lio", "fastlio_mapping"], stdout=log, stderr=subprocess.STDOUT)
        procs.append(lio)
        rec = subprocess.Popen(["rosbag", "record", "-b", "2048", "-O", os.path.join(args.out, "record.bag")]
                               + RECORD_TOPICS, stdout=log, stderr=subprocess.STDOUT)
        procs.append(rec)
        halt = threading.Event()
        sampler = threading.Thread(target=sample_resources,
                                   args=(lio, os.path.join(args.out, "resources.csv"), halt))
        sampler.start()
        time.sleep(3.0)  # let subscribers connect before the first message

        t_play = time.time()
        subprocess.run(["rosbag", "play", "--quiet", "-r", str(args.rate), args.bag,
                        "--topics", "/livox/lidar", "/livox/imu"], check=True)
        t_played = time.time()
        while time.time() - count["last"] < args.idle and lio.poll() is None:
            time.sleep(0.5)
        t_done = count["last"]

        stop(lio)  # FAST_LIO writes Log/ on exit
        halt.set()
        sampler.join()
        time.sleep(2.0)
        stop(rec)
        result = {
            "bag": args.bag, "rate": args.rate, "scans_in_bag": n_scans,
            "odometry_received": count["n"], "bag_start": bag_start, "bag_end": bag_end,
            "play_wall_s": t_played - t_play, "process_wall_s": t_done - t_play,
            "fast_lio_exit": lio.returncode,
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
