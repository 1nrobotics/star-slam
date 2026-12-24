// star-slam localization: notices that the input stops or is interrupted
// (docs/localization_lifecycle_plan.md, first part). No ROS.
//
// FAST-LIO2 integrates the time between two IMU samples in one step, so its pose jumps over an IMU gap
// and it runs away over a jump of the time stamps, while it goes on publishing. The localizer has to
// know before the next scan, so the raw topics are watched, not FAST-LIO2's output only.
#pragma once

#include <algorithm>

#include "star_slam/localizer.h"

namespace star_slam {

// `now`: a clock that only goes forward [s]; `stamp`: of the message [s].
class InputWatch {
 public:
  InputWatch() {}
  InputWatch(double max_scan_gap, double max_imu_gap, double now)
      : max_scan_gap_(max_scan_gap), max_imu_gap_(max_imu_gap), imu_(now), lidar_(now), scan_(now) {}

  struct Jump {
    LocReason why = LocReason::none;
    double from = 0;  // the last stamp before
    double gap = 0;   // how long nothing was measured [s]
  };
  Jump on_imu(double stamp, double now) {
    Jump j;
    if (any_) {
      const double step = stamp - stamp_, elapsed = now - imu_;
      // Stamps that go back, or ahead by much more than the time that has passed.
      if (step < -max_imu_gap_ || (step > kClockStep && elapsed < 0.1 * step))
        j = {LocReason::time_jump, stamp_, std::max(0.0, elapsed)};
      else if (step > max_imu_gap_)
        j = {LocReason::imu_gap, stamp_, step};
    }
    if (!any_ || stamp > stamp_ || j.why != LocReason::none) stamp_ = stamp;
    any_ = true;
    imu_ = now;
    return j;
  }
  void on_lidar(double now) { lidar_ = now; }
  void on_scan(double now) { scan_ = now; }  // from FAST-LIO2

  // What is missing when FAST-LIO2 has not delivered a scan for `max_scan_gap`; none: all is well.
  LocReason no_input(double now) const {
    if (now - scan_ <= max_scan_gap_) return LocReason::none;
    if (now - imu_ > max_scan_gap_) return LocReason::no_imu;
    return now - lidar_ > max_scan_gap_ ? LocReason::no_lidar : LocReason::no_odometry;
  }

 private:
  static constexpr double kClockStep = 10;  // [s]
  double max_scan_gap_ = 0.5, max_imu_gap_ = 0.3;
  double imu_ = 0, lidar_ = 0, scan_ = 0, stamp_ = 0;
  bool any_ = false;
};

}  // namespace star_slam
