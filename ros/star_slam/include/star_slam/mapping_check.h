// star-slam mapping: notices that FAST-LIO2's odometry has failed, so that what follows does not
// get into the map (docs/mapping_failure.md). No ROS.
#pragma once

#include <algorithm>

#include "star_slam/input_watch.h"
#include "star_slam/types.h"

namespace star_slam {

enum class MapFailure { none, jump, scan_gap, imu_gap, time_jump, unconstrained };

inline const char *to_string(MapFailure f) {
  switch (f) {
    case MapFailure::jump: return "jump";
    case MapFailure::scan_gap: return "scan_gap";
    case MapFailure::imu_gap: return "imu_gap";
    case MapFailure::time_jump: return "time_jump";
    case MapFailure::unconstrained: return "unconstrained";
    default: return "";
  }
}

struct MappingCheckParams {
  double max_step = 0.3;      // [m]
  double max_scan_gap = 1.0;  // [s]
  double max_imu_gap = 0.2;   // [s]
};

// The checks of the input and of FAST-LIO2's poses, in the order they arrive. The first failure
// stays. How well the scans constrain the pose is checked by the back end, per keyframe.
class MappingCheck {
 public:
  explicit MappingCheck(const MappingCheckParams &prm = MappingCheckParams()) : prm_(prm) {}

  // An interruption noticed by InputWatch::on_imu. Before the first scan nothing can go wrong.
  MapFailure on_interruption(const InputWatch::Jump &j) {
    if (j.why == LocReason::none || scans_ == 0) return MapFailure::none;
    if (j.why == LocReason::time_jump) return MapFailure::time_jump;
    if (j.gap > prm_.max_imu_gap) return MapFailure::imu_gap;
    gap_from_ = j.from;
    gap_until_ = j.from + j.gap;
    return MapFailure::none;
  }

  // FAST-LIO2 publishes its last scan again with new stamps while the IMU is missing.
  bool without_imu(double stamp) const { return stamp > gap_from_ && stamp < gap_until_; }

  // Every scan that is used. The step is compared with the one before it at the same speed.
  MapFailure on_scan(double stamp, const Pose &odom) {
    const double dt = stamp - stamp_;
    MapFailure f = MapFailure::none;
    if (scans_ > 0) {
      if (dt < 0) return MapFailure::time_jump;
      if (dt > prm_.max_scan_gap) return MapFailure::scan_gap;
      if (dt < 1e-3) return f;  // the same scan again
      const Eigen::Vector3d p = odom.translation();
      const double limit = prm_.max_step * std::max(1.0, dt / kStepTime);
      deviation_ = scans_ > 1 ? (p - p_ - v_ * dt).norm() : 0;
      if (!(deviation_ <= limit)) f = MapFailure::jump;  // also when the pose is not a number
      v_ = (p - p_) / dt;
    }
    p_ = odom.translation();
    stamp_ = stamp;
    ++scans_;
    return f;
  }
  double deviation() const { return deviation_; }  // [m] of the last scan

 private:
  static constexpr double kStepTime = 0.3;  // [s] up to here `max_step` does not grow with the time
  MappingCheckParams prm_;
  Eigen::Vector3d p_ = Eigen::Vector3d::Zero(), v_ = Eigen::Vector3d::Zero();
  double stamp_ = 0, deviation_ = 0, gap_from_ = 0, gap_until_ = 0;
  long scans_ = 0;
};

}  // namespace star_slam
