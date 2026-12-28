// star-slam mapping: the pose and the scan for a planner (docs/modes.md, section 3b): the robot's body
// instead of the IMU, in a level frame that starts where it is told to, without the jumps of the loop
// closures. No ROS.
#pragma once

#include <cmath>

#include "star_slam/map_io.h"
#include "star_slam/types.h"

namespace star_slam {

struct LocalFrameParams {
  double level_seconds = 3.0;               // [s] gravity is averaged over this long before the first pose
  Pose imu_T_body = Pose::Identity();       // how the body sits in the IMU frame
  Eigen::Vector3d start = Eigen::Vector3d::Zero();  // [m] the body at the first scan, in the local frame
  double start_yaw = 0;                     // [rad]
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// Fixed once, never corrected afterwards: a frame that moves would be a jump for the planner.
class LocalFrame {
 public:
  explicit LocalFrame(const LocalFrameParams &prm = LocalFrameParams()) : prm_(prm) {}

  // Every scan that is used, with FAST-LIO2's pose of the IMU. False while the frame is not fixed.
  bool add_scan(double stamp, const Pose &odom_T_imu, const Gravity &gravity) {
    if (!started_) {
      started_ = true;
      t0_ = stamp;
      first_ = odom_T_imu * prm_.imu_T_body;
    }
    if (!fixed_ && stamp - t0_ >= prm_.level_seconds && gravity.samples > 0) {
      const Eigen::Quaterniond level = Eigen::Quaterniond::FromTwoVectors(-gravity.down, Eigen::Vector3d::UnitZ());
      const Eigen::Vector3d ahead = level * first_.linear().col(0);
      const double turn = prm_.start_yaw - std::atan2(ahead.y(), ahead.x());
      local_T_odom_.linear() = (Eigen::AngleAxisd(turn, Eigen::Vector3d::UnitZ()) * level).toRotationMatrix();
      local_T_odom_.translation() = prm_.start - local_T_odom_.linear() * first_.translation();
      fixed_ = true;
    }
    return fixed_;
  }
  bool fixed() const { return fixed_; }
  Pose imu(const Pose &odom_T_imu) const { return local_T_odom_ * odom_T_imu; }  // local_T_imu, for the scan
  Pose body(const Pose &odom_T_imu) const { return normalized(imu(odom_T_imu) * prm_.imu_T_body); }

 private:
  LocalFrameParams prm_;
  bool started_ = false, fixed_ = false;
  double t0_ = 0;
  Pose first_ = Pose::Identity(), local_T_odom_ = Pose::Identity();

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

}  // namespace star_slam
