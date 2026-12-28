#!/usr/bin/env python3
"""Run one of the modes (slam = Voxel-SLAM, lio = FAST-LIO2, star = FAST-LIO2 + our back end)
inside the container.

Both go through launch/star_slam.launch, the same file a robot uses, and are observed only
through the interface topics (docs/modes.md).

--bag:  roscore -> roslaunch -> rosbag record -> rosbag play -> wait until the poses stop ->
        /star_slam/finish -> stop.
--live: the same launch and recording, input from the sensor drivers on the ROS network;
        runs until SIGINT/SIGTERM, then finishes in the same way. A second signal skips the
        wait for the final optimisation.

--local-config (star, mapping): also publish /star_slam/local_odometry and /star_slam/local_cloud
for a planner (docs/modes.md, section 3b); the poses are recorded.
--bag-clock: --bag on the bag clock also in the other modes, for nodes outside that compare stamps
with the time, as they would on a robot.

slam mode with --bag runs on the bag clock (rosbag play --clock): Voxel-SLAM stamps its poses
with ros::Time::now(), and only on the bag clock can they be matched to scans afterwards.

Outputs in --out: record.bag (/star_slam/odometry, /star_slam/status, optionally
/star_slam/cloud_registered; star: also FAST-LIO2's /Odometry and, with --bag or
--record-cloud, /cloud_registered_body), raw.bag (--record-raw: the sensor topics),
resources.csv (the upstream node; star: also resources_backend.csv), star_slam.log,
run_info.json, and what the nodes write themselves (voxel_slam/<session>/..., fast_lio/Log/...,
star: star_slam/ with the back end's poses, keyframes, loops, timing and map.pcd).

Exit code 3: a node ended by itself; `node_ended` in run_info.json says which one.
Exit code 4: star, mapping: FAST-LIO2's odometry has failed (docs/mapping_failure.md). The run ends
there, with the map up to the failure; `mapping_failed` in run_info.json is the reason.
"""
import argparse
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
import types

import psutil
import rosbag
import rosgraph
import rospy
import yaml
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Trigger

from run_fast_lio import RECORD_TOPICS, sample_resources, stop, wait_master

NODE_ENDED = 3  # exit code of star_slam_launch and of this script: a node ended by itself
MAPPING_FAILED = 4
UPSTREAM = {"slam": {"process": "voxelslam", "section": "General"},
            "lio": {"process": "fastlio_mapping", "section": "common"},
            "star": {"process": "fastlio_mapping", "section": "common", "backend": "star_slam_node"}}


def node_pid(launch, name, timeout=30.0):
    """PID of the upstream node started by roslaunch."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            for c in psutil.Process(launch.pid).children(recursive=True):
                if c.name() == name:
                    return c.pid
        except psutil.NoSuchProcess:
            pass
        time.sleep(0.2)
    raise RuntimeError(f"{name} did not start; see star_slam.log")


def wait_finish_service(launch, log_name, timeout=60.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if launch.poll() is not None:
            raise SystemExit(node_ended(log_name) or f"the launch file did not start; see {log_name}")
        try:
            return rospy.wait_for_service("/star_slam/finish", timeout=1)
        except rospy.ROSException:
            pass
    raise SystemExit(f"/star_slam/finish did not appear within {timeout:.0f} s; see {log_name}")


def run_clock_on(bag_end, halt):
    """Publish /clock from the bag's end on, until `halt` is set. FAST-LIO2's loop sleeps on
    this clock: while it stands still the node does not end on SIGINT, and is killed before it has
    written its Log/."""
    pub = rospy.Publisher("/clock", Clock, queue_size=10)
    t0 = time.time()
    while not halt.wait(0.005):
        pub.publish(Clock(clock=rospy.Time.from_sec(bag_end + time.time() - t0)))


def node_ended(log_name):
    """What star_slam_launch says about a node that ended by itself, or None."""
    with open(log_name, errors="ignore") as f:
        found = re.findall(r"^star_slam_launch: (node ended by itself: .*)$", f.read(), re.M)
    return found[-1] if found else None


def mapping_failed(status):
    """Why mapping has failed according to a /star_slam/status message, or None."""
    s = json.loads(status) if status else {}
    return s["reason"] if s.get("state") == "failed" else None


def state_files(save_path, bagname):
    """Pose files of this run's sessions, oldest first. Voxel-SLAM starts a new session
    (`<bagname><n>`) when it resets after initialisation; only the last one, and the earlier
    ones a loop connects to it, get a pose file."""
    names = [d for d in os.listdir(save_path) if re.fullmatch(re.escape(bagname) + r"\d*", d)
             and os.path.exists(os.path.join(save_path, d, "alidarState.txt"))] \
        if os.path.isdir(save_path) else []
    return [os.path.join(save_path, d, "alidarState.txt") for d in sorted(names, key=len)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", required=True, choices=sorted(UPSTREAM))
    ap.add_argument("--config", required=True, help="parameters of the upstream node (star: FAST-LIO2's)")
    ap.add_argument("--backend-config", help="star: the back end's parameters")
    ap.add_argument("--local-config", help="star, mapping: parameters of the output for a planner")
    ap.add_argument("--bag-clock", action="store_true", help="--bag: play with the bag clock (slam always does)")
    ap.add_argument("--map-dir", help="star: localize in this saved map (docs/map_localization.md)")
    ap.add_argument("--out", required=True)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--bag")
    src.add_argument("--live", action="store_true")
    ap.add_argument("--rate", type=float, default=1.0)
    ap.add_argument("--start", type=float, default=0.0, help="--bag: skip this many seconds of the bag")
    ap.add_argument("--record-cloud", action="store_true", help="also record /star_slam/cloud_registered")
    ap.add_argument("--record-raw", action="store_true", help="--live: record the sensor topics to raw.bag")
    ap.add_argument("--idle", type=float, default=10.0, help="--bag: s without a pose after play = done")
    ap.add_argument("--finish-timeout", type=float, default=3600.0,
                    help="slam: s to wait for the final global optimisation and the pose file")
    args = ap.parse_args()
    if (args.mode == "star") != bool(args.backend_config):
        ap.error("--backend-config is for the star mode, and it needs one")
    if args.map_dir and args.mode != "star":
        ap.error("--map-dir is for the star mode")
    if args.local_config and (args.mode != "star" or args.map_dir):
        ap.error("--local-config is for mapping in the star mode")
    os.makedirs(args.out, exist_ok=True)
    with open(args.config) as f:
        cfg = yaml.safe_load(f)
    sec = cfg[UPSTREAM[args.mode]["section"]]
    sensor_topics = [sec["lid_topic"], sec["imu_topic"]]
    if args.mode == "slam":
        os.makedirs(sec["save_path"], exist_ok=True)
    backend_dir = os.path.join(args.out, "star_slam")
    if args.mode == "star":
        os.makedirs(backend_dir, exist_ok=True)

    result = {"mode": args.mode, "live": args.live, "sensor_topics": sensor_topics}
    if args.bag:
        with rosbag.Bag(args.bag) as b:
            topics = b.get_type_and_topic_info().topics
            missing = [t for t in sensor_topics if t not in topics]
            if missing:
                raise SystemExit(f"{args.bag} has no {missing}; topics in the bag: {sorted(topics)}")
            result.update(bag=args.bag, rate=args.rate, start=args.start,
                          scans_in_bag=topics[sensor_topics[0]].message_count,
                          lidar_type=topics[sensor_topics[0]].msg_type,
                          bag_start=b.get_start_time(), bag_end=b.get_end_time())

    signals = {"n": 0}
    done = threading.Event()

    def on_signal(*_):
        signals["n"] += 1
        done.set()
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    log = open(os.path.join(args.out, "star_slam.log"), "w")
    procs = []
    core = None
    if not rosgraph.is_master_online():
        core = subprocess.Popen(["roscore"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        wait_master()
        sim_time = bool(args.bag) and (args.mode == "slam" or args.bag_clock)
        launch_args = [f"mode:={args.mode}", f"config:={args.config}", f"sim_time:={str(sim_time).lower()}"]
        if args.mode == "star":
            launch_args += [f"backend_config:={args.backend_config}", f"out_dir:={backend_dir}", "record_realtime:=true"]
            if args.map_dir:
                launch_args.append(f"map_dir:={args.map_dir}")
            if args.local_config:
                launch_args.append(f"local_config:={args.local_config}")
        launch = subprocess.Popen(["rosrun", "star_slam", "star_slam_launch"] + launch_args,
                                  stdout=log, stderr=subprocess.STDOUT, cwd=args.out)
        procs.append(launch)
        rospy.init_node("star_runner", anonymous=True, disable_signals=True)
        count = {"n": 0, "last": time.time(), "status": None}

        def on_odom(_):
            count["n"] += 1
            count["last"] = time.time()

        def on_status(m):
            count["status"] = m.data
            if mapping_failed(m.data):
                done.set()
        rospy.Subscriber("/star_slam/odometry", Odometry, on_odom, queue_size=1000)
        rospy.Subscriber("/star_slam/status", String, on_status, queue_size=1)
        wait_finish_service(launch, log.name)
        upstream = types.SimpleNamespace(pid=node_pid(launch, UPSTREAM[args.mode]["process"]))

        rec_topics = ["/star_slam/odometry", "/star_slam/status"]
        if args.record_cloud:
            rec_topics.append("/star_slam/cloud_registered")
        if args.mode == "star":  # FAST-LIO2's own output, for traj_fast_lio.tum and the frames
            rec_topics += RECORD_TOPICS if (args.bag or args.record_cloud) else RECORD_TOPICS[:1]
        if args.local_config:
            rec_topics.append("/star_slam/local_odometry")
        rec = subprocess.Popen(["rosbag", "record", "-b", "2048", "-O", os.path.join(args.out, "record.bag")]
                               + rec_topics, stdout=log, stderr=subprocess.STDOUT)
        procs.append(rec)
        raw = None
        if args.live and args.record_raw:
            raw = subprocess.Popen(["rosbag", "record", "-b", "2048", "-O", os.path.join(args.out, "raw.bag")]
                                   + sensor_topics, stdout=log, stderr=subprocess.STDOUT)
            procs.append(raw)
        halt = threading.Event()
        samplers = [threading.Thread(target=sample_resources,
                                     args=(upstream, os.path.join(args.out, "resources.csv"), halt))]
        if args.mode == "star":
            backend = types.SimpleNamespace(pid=node_pid(launch, UPSTREAM["star"]["backend"]))
            samplers.append(threading.Thread(target=sample_resources,
                                             args=(backend, os.path.join(args.out, "resources_backend.csv"), halt)))
        for th in samplers:
            th.start()
        time.sleep(3.0)  # let subscribers connect before the first message

        t_start = time.time()
        if args.bag:
            # -d: wait after advertising each topic. With rosbag's default (0.2 s) the first
            # ~50 ms of a bag that is not in the page cache did not arrive (4 of 5 trials), and
            # on stadtgarten_seq2 that changes how Voxel-SLAM initialises (docs/results/modes.md).
            play = subprocess.Popen(["rosbag", "play", "--quiet", "-d", "2.0", "-r", str(args.rate)]
                                    + (["-s", str(args.start)] if args.start else [])
                                    + (["--clock"] if sim_time else [])
                                    # finer than the 100 Hz default: loops of 100 Hz wait on this clock
                                    + (["--hz", "1000"] if args.bag_clock else [])
                                    + [args.bag, "--topics"] + sensor_topics)
            procs.append(play)
            while play.poll() is None and launch.poll() is None and not done.is_set():
                time.sleep(0.2)
            result["play_exit"] = play.poll()
            t_played = time.time()
            while time.time() - count["last"] < args.idle and launch.poll() is None and not done.is_set():
                time.sleep(0.5)
            result.update(play_wall_s=t_played - t_start, process_wall_s=count["last"] - t_start)
        else:
            print(f"star_slam {args.mode} mode is running; waiting for {sensor_topics}. Ctrl-C to finish.",
                  flush=True)
            shown = None
            while launch.poll() is None and not done.wait(5.0):
                if count["status"] != shown:
                    shown = count["status"]
                    print(shown, flush=True)
            result["live_wall_s"] = time.time() - t_start
        if raw is not None:
            stop(raw)

        t_fin = time.time()
        result["upstream_alive_at_finish"] = launch.poll() is None
        if launch.poll() is None:
            result["finish_message"] = rospy.ServiceProxy("/star_slam/finish", Trigger)().message
        if args.mode == "slam":
            size, seen = -1, signals["n"]
            while launch.poll() is None and time.time() - t_fin < args.finish_timeout and signals["n"] == seen:
                time.sleep(2.0)
                files = state_files(sec["save_path"], sec["bagname"])
                new = os.path.getsize(files[-1]) if files else -1
                if new > 0 and new == size:
                    break
                size = new
            result.update(state_file_written=size > 0, state_files=state_files(sec["save_path"], sec["bagname"]))
        result["finish_wall_s"] = time.time() - t_fin

        time.sleep(1.5)  # one more status message
        clock_halt = threading.Event()
        if args.bag and args.bag_clock and play.poll() is not None:
            threading.Thread(target=run_clock_on, args=(result["bag_end"], clock_halt), daemon=True).start()
        stop(launch)  # FAST-LIO2 writes Log/ on exit
        clock_halt.set()
        halt.set()
        for th in samplers:
            th.join()
        time.sleep(2.0)
        stop(rec)
        result.update(odometry_received=count["n"], launch_exit=launch.returncode, signals=signals["n"],
                      status=json.loads(count["status"]) if count["status"] else None)
        if launch.returncode == NODE_ENDED:
            result["node_ended"] = node_ended(log.name)
        if mapping_failed(count["status"]):
            result["mapping_failed"] = mapping_failed(count["status"])
        with open(os.path.join(args.out, "run_info.json"), "w") as f:
            json.dump(result, f, indent=2)
        print(json.dumps(result, indent=2), flush=True)
        if launch.returncode == NODE_ENDED:
            return NODE_ENDED
        if "mapping_failed" in result:
            return MAPPING_FAILED
    finally:
        for p in procs:
            stop(p, timeout=10)
        if core is not None:
            stop(core, timeout=10)
        log.close()


if __name__ == "__main__":
    sys.exit(main())
