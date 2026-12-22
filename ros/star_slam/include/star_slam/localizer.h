// star-slam localization on a prior map (docs/map_localization.md, section 2.2). No ROS.
//
// FAST-LIO2 (unmodified) tracks in its own odom frame; this class makes keyframes from its output
// as the back end does, registers each new keyframe (with the few before it) against the map
// keyframes near its predicted position (GICP, the checks of the loop closer) and fuses the
// accepted matches with FAST-LIO2's relative poses in a pose graph of this run's keyframes. The
// map is fixed: it is not in the graph. Output: map_T_odom, the correction that puts FAST-LIO2's
// pose into the map frame.
//
// Frames: map = the map's frame (map_io.h); odom = FAST-LIO2's world frame of this run.
#pragma once

#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "star_slam/loop_closer.h"
#include "star_slam/map_io.h"
#include "star_slam/pose_graph.h"
#include "star_slam/types.h"

namespace star_slam {

struct LocalizerParams {
  LocalizerParams() {
    coarse.downsample = 0.4;
    coarse.max_correspondence = 2.0;
    coarse.inlier_distance = 0.4;
  }
  int scans_per_keyframe = 10;       // as the back end (BackendParams)
  double keyframe_min_trans = 0.1;   // [m]
  double keyframe_min_rot_deg = 5.0; // [deg]
  double keyframe_downsample = 0.1;  // [m]
  int source_keyframes = 3;          // this keyframe and the ones before it, registered together
  double target_radius = 10.0;       // [m] map keyframes this close to the predicted position ...
  int target_keyframes = 10;         // ... at most this many, nearest first
  LoopParams match;                  // registration and its checks (search_radius etc. unused)
  double match_sigma_rot = 0.003;    // [rad] an accepted match as a prior on the keyframe
  double match_sigma_trans = 0.03;   // [m]
  PoseGraphParams graph;             // odometry edges between this run's keyframes

  // Search (state searching or lost): candidate positions are the guess and the map keyframes
  // within the search radius (thinned to `search_spacing`, at most `search_positions`), each
  // with `360 / search_yaw_step_deg` headings about the gravity axis; roll and pitch from gravity.
  double search_radius = 5.0;        // [m] around the guess (searching)
  double lost_radius_per_m = 0.1;    // lost: search_radius + this x path since the last match ...
  double max_search_radius = 30.0;   // [m] ... up to this
  double search_spacing = 2.0;       // [m]
  int search_positions = 8;
  double search_yaw_step_deg = 20.0;
  LoopParams coarse;                 // coarse registration of every candidate (only scored)
  int coarse_best = 3;               // the best this many (inlier ratio) are refined with `match`
  // Two refined candidates that both pass but differ by more than this, with inlier ratios
  // closer than `ambiguous_margin`: ambiguous, none is taken.
  double distinct_trans = 1.0, distinct_rot_deg = 10.0, ambiguous_margin = 0.05;
  // A found pose becomes `localized` only when the next keyframe, predicted with it, matches with
  // a correction no larger than this.
  double confirm_trans = 0.3;        // [m]
  double confirm_rot_deg = 2.0;
  int lost_after = 10;               // localized -> lost after this many keyframes without a match
};

enum class LocState { searching, localized, lost };
const char *to_string(LocState s);

struct LocStats {
  LocState state = LocState::searching;
  int keyframes = 0, queue = 0;
  int tried = 0, accepted = 0;
  int searches = 0, found = 0;       // searches run, and those that found a candidate
  int lost = 0;                      // times localized -> lost
  int misses = 0;                    // keyframes without a match since the last accepted one
  double last_match_stamp = -1;      // sensor time of the keyframe of the last accepted match
  double dist_since_match = 0;       // [m] FAST-LIO2 path since then (0 before the first one)
  double last_correction = 0;        // [m] how far the last update moved the newest keyframe
  double last_ms = 0;                // wall time of the newest keyframe's processing
};

class Localizer {
 public:
  // `initial` = guess of map_T_body of the first keyframe of this run (by default the map's first
  // keyframe, i.e. starting where the map was started); the search runs around it.
  Localizer(const LocalizerParams &params, std::shared_ptr<const PriorMap> map, const Pose &initial);

  // Gravity (unit, down) in this run's odom frame, for the search's roll and pitch. Zero (the
  // default) or a map without gravity: candidates keep the guess's roll and pitch.
  void set_odom_gravity(const Eigen::Vector3d &down);
  // A new guess (e.g. /initialpose): map_T_odom. Goes to `searching` around it.
  void set_guess(const Pose &map_T_odom);
  ~Localizer();

  // One FAST-LIO2 scan. Returns true and map_T_odom when localized.
  bool add_scan(double stamp, const Pose &odom, const Cloud::ConstPtr &body_cloud, Pose *map_T_odom);

  // Processes everything pending and writes, when `out_dir` is not empty:
  //   scan_poses.txt   every scan in the map frame from the final pose graph (scans before the
  //                    first match: by FAST-LIO2's relative pose to the first keyframe in the graph)
  //   keyframes.txt    this run's keyframes: odom pose, final map pose (or nan)
  //   matches.txt      every registration tried
  void finish(const std::string &out_dir);

  LocStats stats() const;

 private:
  struct Scan {
    double t;
    Pose odom;
    int kf;
  };
  struct Keyframe {
    double t;
    Pose odom;
    Cloud::Ptr cloud;   // body frame; released when no longer needed as a source
    bool in_graph = false;
    Pose map = Pose::Identity();
    double path = 0;    // FAST-LIO2 path length from the first keyframe [m]
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
  struct MatchLog {
    int kf, anchor, targets;
    char kind;          // 't' tracking, 's' search (best refined candidate), 'c' confirmation
    double wall_ms;
    Pose guess;         // anchor_T_body from the prediction
    LoopResult r;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

  void close_group();   // caller holds mu_
  void worker();
  void process(int k);
  Cloud::Ptr source_cloud(int k) const;  // caller holds mu_
  // Map keyframes near `p`, nearest first; the first one is the anchor.
  std::vector<int> targets(const Eigen::Vector3d &p) const;
  Cloud::Ptr target_cloud(const std::vector<int> &ids) const;
  // One registration of the keyframe cloud `src` posed at map_T_body `predicted`.
  MatchLog match(int k, char kind, const Cloud::Ptr &src, const Pose &predicted, const LoopParams &prm) const;
  // Search around `center` (map_T_body of keyframe k); true and map_T_body of k if found.
  bool search(int k, const Cloud::Ptr &src, const Pose &center, double radius, Pose *found, MatchLog *best);
  void add_to_graph(int k, const Pose &odom, const Pose *measured);  // caller holds mu_

  LocalizerParams prm_;
  std::shared_ptr<const PriorMap> map_;
  Pose initial_;
  PoseGraph graph_;

  mutable std::mutex mu_;
  std::condition_variable cv_, idle_cv_;
  std::vector<Scan> scans_;
  std::vector<int> group_scans_;
  Cloud::Ptr group_cloud_;
  std::deque<int> queue_;
  std::deque<Keyframe, Eigen::aligned_allocator<Keyframe>> kfs_;
  bool stop_ = false, busy_ = false;
  bool localized_ = false;             // a map_T_odom is known (localized, or lost after it)
  Pose map_T_odom_ = Pose::Identity();
  Pose guess_ = Pose::Identity();      // searching: map_T_odom guess
  bool have_guess_ = false;            // guess_ set (else: from initial_ and the first keyframe)
  bool pending_ = false;               // a search found map_T_odom = pending_T_, to confirm
  Pose pending_T_ = Pose::Identity();
  Eigen::Vector3d odom_down_ = Eigen::Vector3d::Zero();
  int graph_first_ = -1;
  LocStats stats_;
  std::vector<MatchLog, Eigen::aligned_allocator<MatchLog>> log_;  // worker only
  std::thread thread_;
};

}  // namespace star_slam
