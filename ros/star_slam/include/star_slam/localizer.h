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

#include "star_slam/bbs.h"
#include "star_slam/loc_covariance.h"
#include "star_slam/loop_closer.h"
#include "star_slam/map_io.h"
#include "star_slam/match_check.h"
#include "star_slam/pose_graph.h"
#include "star_slam/types.h"

namespace star_slam {

struct LocalizerParams {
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

  // How far a match is trusted per direction (match_check.h). Tracking matches get a Huber kernel
  // (`huber_k`, on the norm of the whitened 6-vector) while the keyframe before had a match that
  // constrained everything; after a gap or a degenerate stretch the correction is large for good
  // reason, and a kernel would hold it back.
  DegeneracyParams degeneracy;
  double huber_k = 3.55;             // sqrt of the 95 % quantile of chi^2 with 6 degrees of freedom

  // Search: branch and bound (bbs.h), its candidates refined with `match`
  // (docs/false_localization_plan.md). Searching with a guess somebody gave: around it only. Without
  // one: the whole map (`global_search` off: around the map's first keyframe). Lost: around the
  // prediction, then the whole map; the whole map at once when lost during `probation_path`.
  BbsParams bbs;
  bool global_search = true;
  double search_radius = 5.0;        // [m] around the guess (searching)
  double lost_radius_per_m = 0.1;    // lost: search_radius + this x path since the last match ...
  double max_search_radius = 30.0;   // [m] ... up to this
  // The best candidate that passes and another one that differs by more than this, with an inlier
  // ratio not lower by `ambiguous_margin`: ambiguous, none is taken. The other one need not pass the
  // checks: the right place may be the one they just refuse.
  double distinct_trans = 1.0, distinct_rot_deg = 10.0, ambiguous_margin = 0.05;
  // Searched and confirming matches must also fit better than tracking ones, pass the free-space
  // check and hold all 6 directions.
  double search_min_inlier = 0.6;
  FreeSpaceParams free_space;
  double max_free_space_conflict = 0.25;
  // ... and hold each translation direction with at least this information (match_check.h), more than
  // tracking asks for: in a corridor another one fits as well, with the way along it just above `none`.
  double search_min_trans = 0.025;
  // A found pose becomes `localized` only when the next `confirm_matches` keyframes, each predicted
  // with the match before, match with a correction no larger than this.
  int confirm_matches = 2;
  double confirm_trans = 0.3;        // [m]
  double confirm_rot_deg = 2.0;
  // ... and, unless it was found around a given guess, only after matching along this much new path:
  // the next keyframes still see the same walls. Stretches without such a match do not count, nor
  // does going back over the same ground (Candidate). A confirmation that only fails to hold all
  // directions neither counts nor starts over.
  double confirm_path = 5.0;         // [m]
  int lost_after = 10;               // localized -> lost after this many keyframes without a match ...
  double probation_path = 15.0;      // [m] ... during this much path after `localized`: after
  int probation_misses = 3;          // this many
  GrowthParams growth;               // ... or when the position's largest sigma (loc_covariance.h)
  double lost_sigma = 0.5;           // [m] passes this: degenerate for too long
  // ... or when this many keyframes in a row fit well, hold every direction and agree with each other
  // (confirm_*), but only further from the prediction than a match may correct: FAST-LIO2 has jumped.
  int shifted_matches = 3;

  // Interruptions (docs/localization_lifecycle_plan.md, first part). No scan for longer than
  // `max_scan_gap`: FAST-LIO2 went on with the IMU alone, so the next keyframe must match first, with
  // the checks of a confirmation; `probation_misses` without that: lost.
  double max_scan_gap = 0.5;         // [s]
  // After odometry_jumped() the last pose before is only known up to what the robot can have moved
  // meanwhile. A place found around it needs no `confirm_path` when all this took no longer than
  // `resume_max_gap` and FAST-LIO2 has gone at most `search_radius` since.
  double max_speed = 1.5;            // [m/s]
  double max_turn_deg = 90;          // [deg/s] for the covariance only
  double resume_max_gap = 10;        // [s]
  // Not after an IMU gap longer than this, nor after a jump of the time stamps: FAST-LIO2 fits the map
  // for a while and runs away later, so nothing is taken from it any more until it is started again.
  double restart_gap = 0.6;          // [s]
};

// stale: no new data, or FAST-LIO2's pose cannot be trusted; the last pose may no longer be right.
enum class LocState { searching, localized, lost, stale };
const char *to_string(LocState s);
// Why the state is not `localized` any more.
enum class LocReason { none, no_lidar, no_imu, no_odometry, imu_gap, time_jump, misses, shifted, sigma };
const char *to_string(LocReason r);

struct LocStats {
  LocState state = LocState::searching;
  LocReason reason = LocReason::none;
  LocState last_state = LocState::searching;  // while the input is interrupted: the state before
  int interruptions = 0;             // of the scans or of FAST-LIO2's odometry ...
  int odometry_jumps = 0;            // ... the latter
  bool restart_needed = false;       // FAST-LIO2 is not used any more (`restart_gap`): `lost` for good
  int keyframes = 0, queue = 0;
  int tried = 0, accepted = 0;
  int searches = 0, found = 0;       // searches run, and those that found a candidate
  int lost = 0;                      // times localized -> lost
  int lost_degenerate = 0;           // ... of these, because of `lost_sigma`
  int misses = 0;                    // keyframes without a match since the last accepted one
  double last_match_stamp = -1;      // sensor time of the keyframe of the last accepted match
  double dist_since_match = 0;       // [m] FAST-LIO2 path since then (0 before the first one)
  double last_correction = 0;        // [m] how far the last update moved the newest keyframe
  double last_ms = 0;                // wall time of the newest keyframe's processing
  int constrained = 0;               // directions (of 6) the last accepted match holds
  int degenerate = 0;                // accepted matches that held fewer than 6
  double dist_since_full = 0;        // [m] FAST-LIO2 path since the last match that held all 6
  double sigma_trans = 0;            // [m] largest sigma of the position at the last scan (0 before
  Eigen::Vector3d sigma_dir = Eigen::Vector3d::Zero();  // the first match) and its direction in the map
  double sigma_rot = 0;              // [rad]
  bool guided = false;               // searching around a given guess (not in the whole map)
  int guess_searches = 0;            // ... searches since it was given
  double confirm_left = -1;          // [m] a place was found: new path left before `localized` (-1: none)
};

class Localizer {
 public:
  // `initial` = guess of map_T_body of the first keyframe of this run; the search runs around it.
  // `given` false: nobody gave one (`initial` = e.g. the map's first keyframe), search everywhere.
  Localizer(const LocalizerParams &params, std::shared_ptr<const PriorMap> map, const Pose &initial, bool given = true);

  // Gravity (unit, down) in this run's odom frame, for the search's roll and pitch. Zero (the
  // default) or a map without gravity: candidates keep the guess's roll and pitch.
  void set_odom_gravity(const Eigen::Vector3d &down);
  // A new guess (e.g. /initialpose): map_T_odom. Goes to `searching` around it. False, and nothing
  // happens, when FAST-LIO2 has to be started again first.
  bool set_guess(const Pose &map_T_odom);
  // No input at the moment: `stale` until the next scan.
  void input_stopped(LocReason why);
  // FAST-LIO2's pose is not continuous over sensor time `from` (it integrates an IMU gap in one
  // step); `gap` = how long the robot was not observed. `stale` until the first scan after `from`,
  // which then goes on from the last pose before, as `lost`. Past `restart_gap`: odometry_failed at once.
  void odometry_jumped(double from, double gap, LocReason why);
  // FAST-LIO2 has to be started again: `lost` from now on, no more searches.
  void odometry_failed(LocReason why);
  // The end of the scan lies in an IMU gap that has just ended. For the lidar scans that waited for the
  // IMU, FAST-LIO2 puts out the cloud and the pose of the last scan before the gap again, with the new
  // stamps (ImuProcess::Process returns early without IMU data). They must not reach add_scan: they
  // match perfectly, and say nothing about where the robot is.
  bool without_imu(double stamp) const;
  ~Localizer();

  // Blocks until every keyframe so far is processed (offline tools and tests).
  void wait_idle();

  // One FAST-LIO2 scan. Returns true and map_T_odom once localized (also when lost after it).
  // `cov`: of the pose map_T_odom * odom, map axes, order rotation, translation.
  bool add_scan(double stamp, const Pose &odom, const Cloud::ConstPtr &body_cloud, Pose *map_T_odom,
                Eigen::Matrix<double, 6, 6> *cov = nullptr);

  // Processes everything pending and writes, when `out_dir` is not empty:
  //   scan_poses.txt   every scan in the map frame from the final pose graph (scans before the
  //                    first match: by FAST-LIO2's relative pose to the first keyframe in the graph)
  //   keyframes.txt    this run's keyframes: odom pose, final map pose (or nan)
  //   matches.txt      every registration tried (kind 1 with anchor -1: a search with no candidate)
  //   states.txt       when the state changed, in sensor time of the scans (as published)
  //   sigmas.txt       every scan once localized: the largest sigmas of the published covariance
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
    int segment = 0, odom_id = 0;  // as segment_ and odom_id_ when it was made
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
  // Why a registration was not used (matches.txt).
  enum Reject { kUsed = 0, kRegistration, kFreeSpace, kDegenerate, kBoundary, kAmbiguous, kConfirm, kStale, kPrediction, kShifted };
  struct MatchLog {
    int kf, anchor, targets;
    char kind;          // 't' tracking, 's' search (best refined candidate), 'c' confirmation, 'r' first after an interruption
    double wall_ms;
    Pose guess;         // anchor_T_body from the prediction
    LoopResult r;
    int reject = kRegistration;
    FreeSpace fs;       // search and confirmation only
    Observability obs;
    int constrained = 0;
    int visible = 0;    // target keyframes the matched position is not hidden from (hidden_from)
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity();
    double score = 0;   // of the branch and bound (search only), with the time and the nodes of
    double bbs_ms = 0;  // all its passes for this keyframe
    long bbs_nodes = 0;
    double rival_ratio = 0, rival_trans = 0, rival_rot_deg = 0;  // ambiguous: the other place, from this one
    MatchLog(int kf_, char kind_) : kf(kf_), anchor(-1), targets(0), kind(kind_), wall_ms(0), guess(Pose::Identity()) {}
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

  void close_group();   // caller holds mu_, also for the next eight
  void drop_group();
  LocState reported() const;
  double path_at(const Pose &odom) const;
  bool resuming(double path) const;
  void set_lost(LocReason why, double path);
  void scans_interrupted(double gap);
  void odometry_interrupted(const Pose &odom);
  void fail(LocReason why, double path);
  void worker();
  void process(int k);
  Cloud::Ptr source_cloud(int k) const;  // caller holds mu_
  // Map keyframes near `p`, nearest first; the first one is the anchor.
  std::vector<int> targets(const Eigen::Vector3d &p) const;
  Cloud::Ptr target_cloud(const std::vector<int> &ids) const;
  // One registration of the keyframe cloud `src` posed at map_T_body `predicted`, with the checks
  // for its kind.
  MatchLog match(int k, char kind, const Cloud::Ptr &src, const Pose &predicted) const;
  // What a search may find, and a confirmation may correct it to, when lost because of `lost_sigma`:
  // until then the matches agreed, so the place found differs from the predicted pose by at most
  // distinct_* plus 3 sigma, per direction. No limit along a direction whose sigma has reached the
  // end of its growth.
  struct Gate {
    bool on = false;
    Pose predicted = Pose::Identity();
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Zero();
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
  bool agrees(const Gate &gate, const Pose &found) const;
  // Search for keyframe k: with `nearby` around `center` (map_T_body), then, with `whole_map`,
  // everywhere; true and map_T_body if found, `near`: in the first of the two.
  bool search(int k, const Cloud::Ptr &src, const Pose &center, double radius, bool nearby, bool whole_map,
              const Gate &gate, Pose *found, MatchLog *best, bool *near);
  // One of the two (radius <= 0: whole map). `ambiguous`: more than one place fits.
  bool search_within(int k, const Cloud::Ptr &src, const Eigen::Matrix3d &R, const Eigen::Vector3d &center,
                     double radius, const Gate &gate, Pose *found, MatchLog *best, bool *ambiguous);
  // `apart`: found again so far from the prediction that FAST-LIO2's path does not lead there; the
  // graph goes on from the measured pose without an edge to the keyframe before. The same after an
  // interruption, where keyframes before the next match stay out of the graph. Caller holds mu_.
  void add_to_graph(int k, const Pose &odom, const Pose *measured, const MatchLog &log, bool apart);

  LocalizerParams prm_;
  std::shared_ptr<const PriorMap> map_;
  Pose initial_;
  PoseGraph graph_;
  BbsMap bbs_;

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
  bool given_ = false;                 // the guess, whichever of the two, is somebody's
  // What a search found, until enough keyframes confirm it.
  struct Candidate {
    int matches = 0;                   // so far, the search's included (0: no candidate)
    Pose map_T_odom = Pose::Identity();
    double needed = 0, seen = 0;       // [m] new path to match along, and matched along so far
    double path = 0;                   // ... of the last keyframe tried
    std::vector<Eigen::Vector3d> at;   // positions of the matched keyframes (odom frame)
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
  Candidate pending_;
  double full_stamp_ = -1;             // keyframe time of the last match that held all 6 directions
  double localized_at_ = 0;            // path when last found
  bool doubtful_ = false;              // lost during `probation_path`: the pose may never have been right
  bool lost_by_sigma_ = false;         // lost: because of `lost_sigma`, not of missing matches
  Eigen::Vector3d odom_down_ = Eigen::Vector3d::Zero();
  int graph_first_ = -1;
  LocStats stats_;
  std::vector<MatchLog, Eigen::aligned_allocator<MatchLog>> log_;  // worker only
  std::vector<std::pair<double, LocState>> states_;                 // state changes, at add_scan
  struct Sigma {
    double t, trans, rot;
    Eigen::Vector3d dir;
  };
  std::vector<Sigma> sigmas_;          // at add_scan
  LocCovariance cov_;
  int epoch_ = 0;                      // counts state changes made outside the worker
  LocReason reason_ = LocReason::none;
  int last_match_kf_ = -1;
  // Interruptions.
  LocReason stopped_ = LocReason::none;  // input_stopped, until the next scan
  struct Jump {
    LocReason why = LocReason::none;     // odometry_jumped, until a scan after `from`
    double from = 0, gap = 0, until = 0;
  };
  Jump jump_;
  int segment_ = 0;                    // counts interruptions: clouds and graph edges do not reach across
  int odom_id_ = 0;                    // counts the jumps of FAST-LIO2's odometry
  Pose path_odom_ = Pose::Identity();  // where path_from_ was reached: the last keyframe or jump
  double path_from_ = 0;
  double gap_trans_ = 0, gap_rot_ = 0; // [m], [rad] sigmas from the interruptions since the last match
  bool resume_ = false;                // lost by a jump of the odometry only, `localized` before
  double resume_gap_ = 0, resume_path_ = 0;
  int shifted_ = 0;                    // matches in a row that agree on `shifted_map_T_odom_`
  Pose shifted_map_T_odom_ = Pose::Identity();
  std::thread thread_;
};

}  // namespace star_slam
