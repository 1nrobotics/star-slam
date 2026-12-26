// star-slam back end. FAST-LIO2 (unmodified) does the tracking; this class turns its
// per-scan output into keyframes, refines them in a sliding window (local mapping, BALM2),
// closes loops on a keyframe pose graph, and provides the correction that turns FAST-LIO2's
// odometry pose into the system's pose.
//
// The coupling is one way: nothing here feeds back into FAST-LIO2.
//
// Frames:
//   odom frame   FAST-LIO2's world (camera_init)
//   local frame  keyframe poses after local mapping (L). Starts equal to the odom frame.
//   world frame  keyframe poses after pose-graph optimisation (G). Equal to the local frame
//                until the first loop closure.
#pragma once

#include <condition_variable>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

#include "star_slam/local_ba.h"
#include "star_slam/map_io.h"
#include "star_slam/loop_closer.h"
#include "star_slam/mapping_check.h"
#include "star_slam/match_check.h"
#include "star_slam/pose_graph.h"
#include "star_slam/types.h"

namespace star_slam {

struct BackendParams {
  int scans_per_keyframe = 10;
  double keyframe_min_trans = 0.1;     // [m]   a group of scans that moved less than both
  double keyframe_min_rot_deg = 5.0;   // [deg] thresholds joins the previous keyframe
  double keyframe_downsample = 0.1;    // [m]
  int window = 10;                     // keyframes in the local-mapping window (the oldest is fixed)
  int fixed_neighbors = 10;            // older keyframes near the newest one, added as fixed
  double neighbor_radius = 10.0;       // [m]
  int fixed_preceding = 0;             // keyframes just before the window, added as fixed
  bool enable_local_ba = true;
  bool enable_loop = true;
  LocalBaParams ba;
  LoopParams loop;
  // A loop must hold all 6 directions (match_check.h): along a corridor that looks the same
  // everywhere the registration agrees with whatever the odometry says.
  DegeneracyParams loop_degeneracy;
  PoseGraphParams graph;
  // Every keyframe against the submap of the `check_submap` before it: while a translation direction
  // is not held (match_check.h), it waits outside the pose graph. After `max_unconstrained` in a row
  // the odometry counts as failed (docs/mapping_failure.md). 0: no check.
  int max_unconstrained = 10;
  int check_submap = 10;
  double check_none_trans = 0.005;
};

// What the node reports in its status message.
struct BackendStats {
  int keyframes = 0;     // created so far
  int processed = 0;     // went through local mapping
  int in_graph = 0;      // in the pose graph
  int queue = 0;         // waiting for the worker thread
  int loops = 0;         // accepted loop closures
  double last_ms = 0;    // wall time the worker spent on the newest processed keyframe
  int unconstrained = 0; // newest keyframes in a row that wait outside the graph
  MapFailure failure = MapFailure::none;
  double failure_time = 0;  // sensor time
};

class Backend {
 public:
  explicit Backend(const BackendParams &params);
  ~Backend();

  // One FAST-LIO2 scan: stamp, pose in the odom frame, cloud in the body frame.
  // Returns the pose in the world frame with the correction known at this moment.
  Pose add_scan(double stamp, const Pose &odom, const Cloud::ConstPtr &body_cloud);

  // FAST-LIO2's odometry has failed at `stamp`: scans are ignored from now on. What was built before
  // stays; keyframes that are not held by the ones before them are left out. The back end calls this
  // itself for MapFailure::unconstrained. Only the first call counts.
  void fail(MapFailure why, double stamp);

  // Processes everything that is pending, puts all keyframes (after a failure: those before it)
  // into the pose graph and writes scan_poses.txt, keyframes.txt, loops.txt and timing.csv into
  // `out_dir` (nothing is written when it is empty).
  void finish(const std::string &out_dir);

  // The keyframe clouds placed with their pose-graph poses, one point per `voxel` (the centroid
  // of the points in it), as a binary PCD. Call after finish(). Returns the number of points.
  size_t write_map(const std::string &path, double voxel) const;

  // The keyframes in the pose graph with their pose-graph poses and clouds, the odometry edges
  // between them and the accepted loops: the content of a map directory (map_io.h) without the
  // gravity. Can be called while running (keyframes not yet in the graph are left out).
  PriorMap snapshot() const;

  int keyframes() const;
  int loops_accepted() const;
  BackendStats stats() const;

 private:
  struct Scan {
    double t;
    Pose odom;
    int kf;  // keyframe this scan belongs to (-1 until its group is closed)
  };
  struct Keyframe {
    double t;
    Pose odom;        // odom pose of the reference (first) scan
    Pose local;       // L
    Pose world;       // G, valid once in_graph
    Cloud::Ptr cloud; // in the keyframe's body frame
    bool in_graph = false;
    int scans = 0;
  };
  struct LoopLog {
    int from, to;
    double wall_ms;
    LoopResult r;       // accepted: by the registration
    Observability obs;  // only when the registration accepts it
    int constrained;    // directions (of 6) it holds; the loop is used with 6
    bool used() const { return r.accepted && constrained == 6; }
  };
  struct Timing {
    int kf;
    double stamp, queue_ms, ba_ms, loop_ms, total_ms;
    LocalBaResult ba;
    int window, fixed;
    double min_eig_trans;  // of the constraint check; -1: not checked
  };

  void close_group();                 // caller holds mu_
  void worker();
  void process(int k);
  void finalize_until(int last);      // adds keyframes [graph_n_, last] to the pose graph
  void try_loop(int f, Timing &tm);
  Cloud::Ptr submap(int center, int lo, int hi) const;
  void refresh_correction();
  double weakest_translation(int k) const;  // eigenvalue, keyframe k against the submap before it
  void set_failure(MapFailure why, double stamp);  // caller holds mu_

  BackendParams prm_;
  PoseGraph graph_;

  mutable std::mutex mu_;             // guards scans_, group_*, queue_, correction_, stop_, busy_
  std::condition_variable cv_, idle_cv_;
  std::vector<Scan> scans_;
  std::vector<int> group_scans_;
  Cloud::Ptr group_cloud_;            // in the body frame of the group's first scan
  std::deque<std::pair<int, double>> queue_;  // keyframe index, wall time when queued
  Pose correction_ = Pose::Identity();        // world_T_odom for the newest processed keyframe
  bool stop_ = false, busy_ = false;
  double last_ms_ = 0;                // guarded by mu_

  // Owned by the worker thread; kfs_ is appended under mu_ by add_scan (deque: stable refs).
  std::deque<Keyframe> kfs_;
  int processed_ = 0;                 // keyframes that went through process()
  int graph_n_ = 0;                   // keyframes in the pose graph
  int held_last_ = 0;                 // newest keyframe that is constrained; later ones wait
  MapFailure failure_ = MapFailure::none;  // guarded by mu_
  double failure_time_ = 0;
  int loops_accepted_ = 0;
  std::vector<LoopLog> loop_log_;    // appended under mu_ (read by snapshot())
  std::vector<Timing> timing_;
  std::thread thread_;
};

}  // namespace star_slam
