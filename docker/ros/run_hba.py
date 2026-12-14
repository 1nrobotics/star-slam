#!/usr/bin/env python3
"""Run HBA (hierarchical bundle adjustment) on <out>/hba/ inside the container.

Input (prepared on the host): <out>/hba/pcd/<i>.pcd (body frame) and <out>/hba/pose.json
(tx ty tz qw qx qy qz per line). HBA overwrites pose.json with the refined poses, expressed
relative to the first pose. Each pass is one run of the upstream program.

Outputs in --out: hba.log, resources.csv (1 Hz CPU/RSS of hba), run_info.json.
"""
import argparse
import glob
import json
import os
import shutil
import subprocess
import threading
import time

from run_fast_lio import sample_resources, stop, wait_master


def find_hba():
    # Upstream sets CMAKE_RUNTIME_OUTPUT_DIRECTORY to ../bin, so the binary is not under devel/lib.
    hits = [p for p in glob.glob("/catkin_ws/**/hba", recursive=True)
            if os.path.isfile(p) and os.access(p, os.X_OK)]
    if not hits:
        raise RuntimeError("hba executable not found")
    return hits[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--layers", type=int, default=3)
    ap.add_argument("--threads", type=int, default=16)
    ap.add_argument("--passes", type=int, default=1)
    args = ap.parse_args()
    data = os.path.join(args.out, "hba") + "/"
    exe = find_hba()
    log = open(os.path.join(args.out, "hba.log"), "w")
    core = subprocess.Popen(["roscore"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    passes = []
    try:
        wait_master()
        for k in range(args.passes):
            t0 = time.time()
            proc = subprocess.Popen([exe, "_data_path:=" + data, "_total_layer_num:=%d" % args.layers,
                                     "_pcd_name_fill_num:=0", "_thread_num:=%d" % args.threads],
                                    stdout=log, stderr=subprocess.STDOUT)
            halt = threading.Event()
            sampler = threading.Thread(target=sample_resources, args=(
                proc, os.path.join(args.out, "resources.csv" if k == 0 else "resources_pass%d.csv" % (k + 1)), halt))
            sampler.start()
            code = proc.wait()
            halt.set()
            sampler.join()
            passes.append({"wall_s": time.time() - t0, "exit": code})
            shutil.copy(data + "pose.json", data + "pose_pass%d.json" % (k + 1))
            if code != 0:
                break
        log.flush()
        text = open(log.name).read()
        result = {"hba_passes": passes, "layers": args.layers, "threads": args.threads,
                  "completed": text.count("iteration complete")}
        with open(os.path.join(args.out, "run_info.json"), "w") as f:
            json.dump(result, f, indent=2)
        print(json.dumps(result, indent=2))
    finally:
        stop(core, timeout=10)
        log.close()


if __name__ == "__main__":
    main()
