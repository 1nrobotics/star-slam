// The published correction map_T_odom follows the pose graph's at a limited speed; a large
// difference is taken in one step and reported (docs/map_localization.md, section 10.3). No ROS.
#pragma once

#include <algorithm>

#include "star_slam/types.h"

namespace star_slam {

struct SmootherParams {
  bool enable = true;
  double speed = 0.1;           // [m/s] of the published pose, on top of the robot's motion
  double rot_speed_deg = 2.0;   // [deg/s]
  double jump_trans = 0.3;      // [m] a larger difference is a jump: taken at once
  double jump_rot_deg = 3.0;    // [deg]
};

class CorrectionSmoother {
 public:
  explicit CorrectionSmoother(const SmootherParams &params = SmootherParams()) : prm_(params) {}

  struct Step {
    Pose correction = Pose::Identity();  // map_T_odom to publish
    bool jump = false;                   // taken in one step; poses in the map frame moved by `moved`
    Pose moved = Pose::Identity();       // new_T_old in the map frame (jump only)
    double pending = 0;                  // [m] at the robot, still to come
  };

  // One scan: sensor time, the correction to follow, FAST-LIO2's pose. Differences are taken at
  // the robot, not at the origin of odom, where a small rotation is a large translation.
  Step update(double t, const Pose &target, const Pose &odom) {
    Step s;
    if (!have_ || !prm_.enable) {
      have_ = true;
      t_ = t;
      s.correction = pub_ = target;
      return s;
    }
    const double dt = std::max(0.0, t - t_);
    t_ = t;
    const Pose want = target * odom, now = pub_ * odom;
    const Eigen::Vector3d dp = want.translation() - now.translation();
    const Eigen::Quaterniond q0(now.linear()), q1(want.linear());
    const double d = dp.norm(), a = q0.angularDistance(q1) * 180 / M_PI;
    if (d > prm_.jump_trans || a > prm_.jump_rot_deg) {
      s.jump = true;
      s.moved = normalized(target * pub_.inverse());
      s.correction = pub_ = target;
      return s;
    }
    const double fp = d > 1e-9 ? std::min(1.0, prm_.speed * dt / d) : 1.0;
    const double fr = a > 1e-9 ? std::min(1.0, prm_.rot_speed_deg * dt / a) : 1.0;
    Pose next = make_pose(q0.slerp(fr, q1), now.translation() + fp * dp);
    pub_ = fp == 1.0 && fr == 1.0 ? target : normalized(next * odom.inverse());
    s.correction = pub_;
    s.pending = (1 - fp) * d;
    return s;
  }

  // FAST-LIO2's pose went from `last` to `odom` in one step while the robot stayed about where it was:
  // the published pose stays, which is not a jump of the correction.
  void odometry_jumped(const Pose &last, const Pose &odom) { pub_ = normalized(pub_ * last * odom.inverse()); }

 private:
  SmootherParams prm_;
  bool have_ = false;
  double t_ = 0;
  Pose pub_ = Pose::Identity();
};

}  // namespace star_slam
