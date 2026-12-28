"""star: one entry point for building, fetching, running and evaluating."""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

from .paths import REPO_ROOT

IMAGE = "star-slam:dev"


def cmd_build(args):
    subprocess.run(["git", "-C", str(REPO_ROOT), "submodule", "update", "--init", "--recursive"], check=True)
    subprocess.run(["docker", "build", "-f", str(REPO_ROOT / "docker" / "Dockerfile"),
                    "-t", args.image, str(REPO_ROOT)], check=True)


def cmd_fetch(args):
    from .datasets import m3dgr, rtk_slam, tudorun

    if args.dataset == "tudorun":
        for seq in tudorun.sequences() if args.seq == ["all"] else (args.seq or []):
            tudorun.fetch_sequence(seq)
            tudorun.convert_sequence(seq)
        return
    if args.dataset == "m3dgr":
        m3dgr.fetch_repo()
        for seq in m3dgr.sequences() if args.seq == ["all"] else (args.seq or []):
            m3dgr.fetch_sequence(seq)
            m3dgr.convert_sequence(seq)
        return
    rtk_slam.fetch_eval_repo()
    if args.clip:
        rtk_slam.fetch_clip(args.clip)
    seqs = rtk_slam.sequences() if args.seq == ["all"] else (args.seq or [])
    for seq in seqs:
        rtk_slam.fetch_sequence(seq, slim=not args.full)


def cmd_convert(args):
    from .convert.bag import Options, rewrite

    pc2 = dict(x.split(":", 1) for x in args.pc2_to_custom)
    opts = Options(include_topics=args.topics, exclude_topics=args.exclude or (),
                   t_start=args.start, t_end=args.end, relative_time=args.relative,
                   livox=args.livox, livox_merge=args.livox_merge,
                   rename=dict(x.split(":", 1) for x in args.rename), pc2_to_custom=pc2, pc2_time_field=args.pc2_time_field,
                   pc2_time_unit=args.pc2_time_unit, pc2_drop_invalid=args.pc2_drop_invalid,
                   imu_g_to_ms2=args.imu_g_to_ms2, gravity=args.gravity)
    counts = rewrite(Path(args.src), Path(args.dst), opts, overwrite=args.overwrite)
    for topic, n in sorted(counts.items()):
        print(f"{n:8d}  {topic}")


def cmd_run(args):
    import time

    from .datasets import rtk_slam
    from .methods import fast_lio, modes, star_slam, voxel_slam
    from .paths import runs_root

    if args.replay:
        if args.method != "star_slam":
            sys.exit("--replay is only for star_slam")
        src = _run_dirs([args.replay])[0]
        out = runs_root() / (args.name or f"star_slam_replay_{src.name}_{time.strftime('%Y%m%d-%H%M%S')}")
        kw = {"config": Path(args.config)} if args.config else {}
        star_slam.replay(src, out, args.image, rate=args.rate, **kw)
        print(f"run directory: {out}")
        return
    if bool(args.seq) == bool(args.bag):
        sys.exit("give either --seq or --bag")
    if args.bag:  # any bag with the sensor topics of the config; no ground truth, no `star eval`
        inputs = [(Path(args.bag).stem, Path(args.bag), {"input": str(Path(args.bag).resolve())})]
    else:
        inputs = []
        for name in rtk_slam.sequences() if args.seq == ["all"] else args.seq:
            is_clip = name in rtk_slam.manifest().get("clips", {})
            seq = rtk_slam.clip_seq(name) if is_clip else name
            inputs.append((name, rtk_slam.find_bag(name), {"dataset": "rtk_slam", "sequence": seq, "input": name}))
    failed = []
    for name, bag, meta in inputs:
        run_id = args.name or f"{args.method}_{name}_{time.strftime('%Y%m%d-%H%M%S')}"
        out = runs_root() / run_id
        print(f"== {run_id}: {bag}")
        kw = {"config": Path(args.config)} if args.config else {}
        if args.backend_config:
            if args.method != "star":
                sys.exit("--backend-config is only for star")
            kw["backend_config"] = Path(args.backend_config)
        if args.local_config:
            kw["local_config"] = Path(args.local_config)
        if args.host_ros:
            kw["host_ros"] = True
        if kw.keys() & {"local_config", "host_ros"} and args.method not in modes.MODES:
            sys.exit("--local-config and --host-ros are only for the modes")
        if args.method == "star_slam":
            sys.exit("full runs of the back end are the star mode: star run star --seq ... "
                     "(star_slam is only for --replay)")
        if args.method in modes.MODES:
            info = modes.run(args.method, bag, out, args.image, rate=args.rate, keep_record=args.keep_record,
                             meta=meta, record_cloud=True if args.record_cloud else None,
                             start=args.start, prior=_run_dirs([args.map])[0] if args.map else None,
                             prior_jud=args.map_jud, **kw)
            _print_trajectories(info)
            if modes.problem(info):
                failed.append(f"{run_id}: {modes.problem(info)}")
        else:
            if args.start or args.map:
                sys.exit("--start and --map are only for the modes")
            method = {"fast_lio": fast_lio, "voxel_slam": voxel_slam}[args.method]
            method.run(bag, out, args.image, rate=args.rate, keep_record=args.keep_record, meta=meta, **kw)
        print(f"run directory: {out}")
    if failed:
        sys.exit("\n".join(failed))


def _print_trajectories(info):
    for name, s in info.get("trajectory", {}).items():
        print(f"{name}: {s['poses']} poses, {s['duration_s']:.1f} s, path {s['path_length_m']:.1f} m, "
              f"end to start {s['end_to_start_m']:.3f} m (z {s['end_to_start_z_m']:+.3f} m), "
              f"largest step {s['max_step_m']:.3f} m")
    ex = info.get("export", {})
    if len(ex.get("sessions", [])) > 1 and "prior_map" not in ex:
        print(f"WARNING: Voxel-SLAM reset after initialising; sessions {ex['sessions']}, "
              f"the trajectories are those of {ex['session']} only")
    m = ex.get("prior_map")
    loc = ex.get("localization")
    if loc:
        print(f"localization: {loc['accepted']} / {loc['tried']} matches with the map accepted; " +
              (f"first one at the keyframe of {loc['first_match_time']:.2f}, poses published from "
               f"{m['realtime_from']:.2f}" if m["relocalised"] else "NOT localized: nothing was published"))
    elif m:
        print(f"prior map: {m['candidates']} loop candidates, {m['above_threshold']} above the threshold, "
              f"{m['icp_passed']} passed ICP; " +
              (f"first loop to the map at the scan {m['first_edge_after_s']:.1f} s after the first pose" if m["relocalised"]
               else "NOT relocalised: the trajectories are in this session's own frame"))


def cmd_live(args):
    import time

    from .methods import modes
    from .paths import runs_root

    out = runs_root() / (args.name or f"{args.mode}_live_{time.strftime('%Y%m%d-%H%M%S')}")
    print(f"== {out.name}: {args.mode} mode on live data; Ctrl-C to finish")
    if args.backend_config and args.mode != "star":
        sys.exit("--backend-config is only for star")
    info = modes.live(args.mode, out, args.image, config=Path(args.config) if args.config else None,
                      record_raw=args.record_raw, record_cloud=args.record_cloud,
                      backend_config=Path(args.backend_config) if args.backend_config else None,
                      local_config=Path(args.local_config) if args.local_config else None)
    _print_trajectories(info)
    print(f"run directory: {out}")
    if modes.problem(info):
        sys.exit(modes.problem(info))


def cmd_faults(args):
    import time

    from .datasets import rtk_slam
    from .methods import fast_lio, faults, star_slam
    from .paths import runs_root

    if args.list:
        print("\n".join(f"{n}  {json.dumps(s)}" for n, s in faults.SCENARIOS.items()))
        return
    if not args.map:
        sys.exit("--map is needed: a star run on the smoke clip (for mapping: the reference trajectory)")
    unknown = set(args.only or []) - set(faults.SCENARIOS)
    if unknown:
        sys.exit(f"no such scenario: {', '.join(sorted(unknown))} (see --list)")
    root = runs_root() / (args.name or f"faults_{time.strftime('%Y%m%d-%H%M%S')}")
    bag, map_run, failed = rtk_slam.find_bag("smoke"), _run_dirs([args.map])[0], []
    for name in args.only or faults.SCENARIOS:
        r = faults.run(name, bag, map_run, root / name, args.image,
                       Path(args.config) if args.config else fast_lio.DEFAULT_CONFIG,
                       Path(args.backend_config) if args.backend_config else star_slam.DEFAULT_CONFIG)
        what = (f"ended {' '.join(r['states'][-1][1:]) if r['states'] else 'without a state'}, "
                f"map up to {r['map_max_err_m']} m off" if "mapping" in r["scenario"] else
                f"wrong {r['wrong_s']} s, up to {r['wrong_max_m']} m; silent {r['silent_s']} s")
        print(f"{'FAIL' if r['failures'] else 'ok':5} {name}: {what}; " + "; ".join(r["failures"]), flush=True)
        if r["failures"]:
            failed.append(name)
    print(f"run directory: {root}")
    if failed:
        sys.exit(f"{len(failed)} scenario(s) failed: {', '.join(failed)}")


def cmd_refine(args):
    from .methods import hba
    from .paths import runs_root

    src = _run_dirs([args.run])[0]
    out = runs_root() / (args.name or f"{src.name}_hba")
    info = hba.refine(src, out, args.image, layers=args.layers, passes=args.passes, init=args.init)
    print(info)
    print(f"run directory: {out}")


def _run_dirs(names):
    from .paths import runs_root

    dirs = []
    for n in names:
        p = Path(n)
        dirs.append(p if p.is_dir() else runs_root() / n)
    return dirs


def cmd_eval(args):
    from .eval.run_eval import evaluate_run, format_summary

    failures = []
    for d in _run_dirs(args.runs):
        s = evaluate_run(d, cross_check=not args.no_cross_check)
        print(format_summary(s) + "\n")
        for name in ("final", "local", "fast_lio"):  # further trajectories of the same run
            if (d / f"traj_{name}.tum").exists():
                sf = evaluate_run(d, cross_check=not args.no_cross_check, traj=f"traj_{name}.tum",
                                  out_name=f"eval_{name}")
                print(format_summary(sf) + "\n")
        if json.loads((d / "meta.json").read_text()).get("prior_map"):
            _eval_map_frame(d, tuple(args.map_exclude))
        cc = s.get("cross_check")
        if cc is not None and not (cc["se3_agrees"] and cc["n_match"]):
            failures.append(f"{d.name}: cross-check with the official script failed")
        m = s["main"]
        if args.require_all and (m["unmatched"] or m["checkpoints_in_span"] == 0):
            failures.append(f"{d.name}: unmatched checkpoints {m['unmatched']}")
        if args.max_rmse is not None:
            for name, a in m["alignments"].items():
                r = a["stats"]["all"]["rmse_3d"]
                if r > args.max_rmse:
                    failures.append(f"{d.name}: {name} RMSE {r:.3f} > {args.max_rmse}")
    if failures:
        sys.exit("\n".join(failures))


def _eval_map_frame(d, exclude):
    """Runs started with --map: errors in the frame of the map (alignment M). The real-time
    trajectory is in that frame only once the first loop to the map has reached the odometry."""
    from .eval import map_frame

    reloc = json.loads((d / "run_info.json").read_text())["export"]["prior_map"]
    if not reloc["relocalised"]:
        print(f"{d.name}: no loop to the prior map, so its poses are not in the map frame; "
              "no map-frame evaluation\n")
        return
    from .export import read_tum
    if "realtime_from" in reloc:
        # star localization: only map-frame poses are published, from this time on
        rt = {"time": reloc["realtime_from"], "after_first_edge_s": reloc["realtime_from"] - reloc["first_edge_time"]}
    else:
        rt = map_frame.in_map_frame_from(read_tum(d / "traj_imu.tum"), read_tum(d / "traj_final.tum"),
                                         reloc["first_edge_time"])
    if rt is None:
        print(f"{d.name}: the real-time trajectory never came into the map frame; only the final one is evaluated\n")
    for ex in [()] + ([exclude] if exclude else []):
        tag = "_without_" + "_".join(ex) if ex else ""
        res = map_frame.evaluate_run(d, "traj_final.tum", "eval_map_final" + tag, map_exclude=ex)
        print(map_frame.format_summary(res) + "\n")
        if rt is not None:
            res = map_frame.evaluate_run(d, "traj_imu.tum", "eval_map" + tag, after=rt["time"], map_exclude=ex,
                                         realtime=rt)
            print(map_frame.format_summary(res) + "\n")


def cmd_report(args):
    from . import report

    text = report.table([s for d in _run_dirs(args.runs) for s in report.load_all(d)])
    print(text)
    if args.out:
        Path(args.out).write_text(text + "\n")


def main(argv=None):
    p = argparse.ArgumentParser(prog="star")
    sub = p.add_subparsers(dest="cmd", required=True)

    b = sub.add_parser("build", help="build the Docker image (ROS + methods from submodules)")
    b.add_argument("--image", default=IMAGE)
    b.set_defaults(func=cmd_build)

    f = sub.add_parser("fetch", help="download dataset files into $STAR_DATA_ROOT")
    f.add_argument("dataset", choices=["rtk_slam", "tudorun", "m3dgr"])
    f.add_argument("--seq", nargs="+", help="sequence names, or 'all'")
    f.add_argument("--clip", help="named excerpt from the manifest (e.g. smoke)")
    f.add_argument("--full", action="store_true", help="whole bag incl. camera (default: slim)")
    f.set_defaults(func=cmd_fetch)

    c = sub.add_parser("convert", help="convert/filter bags (ROS1 .bag <-> ROS2 dir)")
    c.add_argument("src")
    c.add_argument("dst", help="*.bag for ROS1, otherwise a ROS2 bag directory")
    c.add_argument("--topics", nargs="+", help="keep only these topics")
    c.add_argument("--exclude", nargs="+")
    c.add_argument("--start", type=float, help="bag time [s] (see --relative)")
    c.add_argument("--end", type=float)
    c.add_argument("--relative", action="store_true", help="--start/--end relative to bag start")
    c.add_argument("--livox", choices=["v1", "v2"], help="rewrite Livox CustomMsg to driver v1/v2")
    c.add_argument("--livox-merge", type=int, default=1, metavar="N",
                   help="every N consecutive CustomMsg become one scan (a 30 Hz recording as 10 Hz: 3)")
    c.add_argument("--rename", nargs="+", default=[], metavar="SRC:DST", help="rename topic SRC to DST")
    c.add_argument("--pc2-to-custom", nargs="+", default=[], metavar="SRC:DST",
                   help="convert PointCloud2 topic SRC to CustomMsg topic DST")
    c.add_argument("--pc2-time-field", default="offset_time")
    c.add_argument("--pc2-time-unit", default="ns", choices=["s", "ms", "us", "ns"])
    c.add_argument("--pc2-drop-invalid", action="store_true")
    c.add_argument("--imu-g-to-ms2", nargs="+", default=[], metavar="TOPIC")
    c.add_argument("--gravity", type=float, default=9.80665)
    c.add_argument("--overwrite", action="store_true")
    c.set_defaults(func=cmd_convert)

    r = sub.add_parser("run", help="run a mode (slam, lio, star) or a baseline method on a bag")
    r.add_argument("method", choices=["slam", "lio", "star", "star_slam", "fast_lio", "voxel_slam"],
                   help="slam = Voxel-SLAM, lio = FAST-LIO2 and star = FAST-LIO2 + our back end, "
                        "through launch/star_slam.launch and the interface topics; fast_lio and "
                        "voxel_slam run the same upstreams directly (baselines); star_slam: --replay "
                        "of the back end only")
    r.add_argument("--seq", nargs="+", help="sequence or clip names, or 'all'")
    r.add_argument("--bag", help="a bag file instead of a dataset sequence (e.g. recorded on a robot)")
    r.add_argument("--record-cloud", action="store_true",
                   help="modes: record /star_slam/cloud_registered (lio does by default, for map.pcd)")
    r.add_argument("--replay", metavar="RUN", help="star_slam only: run the back end on the recorded "
                   "FAST_LIO output (record.bag) of this run instead of a dataset bag")
    r.add_argument("--rate", type=float, default=1.0, help="rosbag play rate")
    r.add_argument("--start", type=float, default=0.0, metavar="S",
                   help="modes: skip the first S seconds of the bag")
    r.add_argument("--map", metavar="RUN", help="star: localize in the map saved by this star run "
                   "(docs/map_localization.md); slam: load the map saved by this slam run and relocalise "
                   "in it (Voxel-SLAM multi-session, docs/map_reuse.md)")
    r.add_argument("--map-jud", type=float, metavar="X", help="--map: loop score threshold for the loaded "
                   "sessions (default: Loop/jud_default of the config)")
    r.add_argument("--config", help="override the method config file (star: FAST-LIO2's)")
    r.add_argument("--backend-config", help="star: override the back end's config file")
    r.add_argument("--local-config", metavar="FILE", help="star, mapping: also publish /star_slam/local_odometry "
                   "and /star_slam/local_cloud for a planner, with this robot's parameters (docs/modes.md, 3b)")
    r.add_argument("--host-ros", action="store_true", help="modes: on the host's ROS network (its master, if one is "
                   "running) and the bag clock, for a planner on the host")
    r.add_argument("--name", help="run id (default: <method>_<seq>_<time>)")
    r.add_argument("--keep-record", action="store_true", help="keep the raw recorded bag")
    r.add_argument("--image", default=IMAGE)
    r.set_defaults(func=cmd_run)

    lv = sub.add_parser("live", help="run a mode on live sensor data (container on the host network)")
    lv.add_argument("mode", choices=["slam", "lio", "star"])
    lv.add_argument("--config", help="parameter file of the mode (star: FAST-LIO2's; default: the Mid-360 config)")
    lv.add_argument("--name", help="run id (default: <mode>_live_<time>)")
    lv.add_argument("--record-raw", action="store_true", help="also record the sensor topics (raw.bag)")
    lv.add_argument("--record-cloud", action="store_true", help="also record /star_slam/cloud_registered "
                    "(star: and FAST-LIO2's /cloud_registered_body)")
    lv.add_argument("--backend-config", help="star: the back end's parameters (default: the Mid-360 config)")
    lv.add_argument("--local-config", metavar="FILE", help="star, mapping: also publish /star_slam/local_odometry "
                   "and /star_slam/local_cloud for a planner, with this robot's parameters (docs/modes.md, 3b)")
    lv.add_argument("--image", default=IMAGE)
    lv.set_defaults(func=cmd_live)

    fl = sub.add_parser("faults", help="fault tests of localization and mapping on the smoke clip "
                        "(sensor gaps, stamp jumps, crashes; about 3 min each)")
    fl.add_argument("--map", metavar="RUN", help="star run on the smoke clip: its map and reference trajectory")
    fl.add_argument("--only", nargs="+", metavar="NAME", help="scenarios to run (default: all)")
    fl.add_argument("--list", action="store_true", help="list the scenarios")
    fl.add_argument("--config", help="FAST-LIO2's parameters (default: the Mid-360 config)")
    fl.add_argument("--backend-config", help="our parameters (default: the Mid-360 config)")
    fl.add_argument("--name", help="run id (default: faults_<time>)")
    fl.add_argument("--image", default=IMAGE)
    fl.set_defaults(func=cmd_faults)

    rf = sub.add_parser("refine", help="offline global BA of an existing run (new run directory)")
    rf.add_argument("method", choices=["hba"])
    rf.add_argument("run", help="source run id or path (needs frames/)")
    rf.add_argument("--name", help="run id of the result (default: <run>_hba)")
    rf.add_argument("--layers", type=int, default=3, help="HBA total_layer_num (upstream launch: 3)")
    rf.add_argument("--passes", type=int, default=1, help="number of consecutive HBA runs")
    rf.add_argument("--init", help="start from this trajectory file of the run (e.g. traj_final.tum) "
                    "instead of the poses stored with the frames")
    rf.add_argument("--image", default=IMAGE)
    rf.set_defaults(func=cmd_refine)

    e = sub.add_parser("eval", help="checkpoint evaluation of run directories")
    e.add_argument("runs", nargs="+", help="run ids (under $STAR_DATA_ROOT/runs) or paths")
    e.add_argument("--no-cross-check", action="store_true")
    e.add_argument("--max-rmse", type=float, help="fail if any alignment's RMSE 3D exceeds this [m]")
    e.add_argument("--require-all", action="store_true", help="fail if a checkpoint is unmatched")
    e.add_argument("--map-exclude", nargs="*", default=[], metavar="ID",
                   help="runs started with --map: also leave these checkpoints of the map run out of the "
                        "map's alignment (written to eval_map*_without_<ids>)")
    e.set_defaults(func=cmd_eval)

    rp = sub.add_parser("report", help="Markdown table of evaluated runs")
    rp.add_argument("runs", nargs="+")
    rp.add_argument("--out", help="also write the table to this file")
    rp.set_defaults(func=cmd_report)

    args = p.parse_args(argv)
    args.func(args)


if __name__ == "__main__":
    main()
