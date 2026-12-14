// Loop verification: registers two submaps with GICP and checks the overlap.
#pragma once

#include "star_slam/types.h"

namespace star_slam {

struct LoopParams {
  double search_radius = 3.0;      // [m] candidate keyframes within this distance
  double min_time_gap = 30.0;      // [s] ... and at least this much older
  int every_n_keyframes = 3;       // try a loop for every n-th keyframe only
  int submap_half_width = 2;       // target submap: candidate keyframe +- this many keyframes
  double downsample = 0.2;         // [m] voxel size of both submaps for registration
  double max_correspondence = 1.0; // [m] GICP correspondence distance
  double inlier_distance = 0.2;    // [m] a source point is an inlier if its nearest target point is closer
  double min_inlier_ratio = 0.5;
  double max_inlier_rmse = 0.15;   // [m]
  double max_correction_trans = 2.0;  // [m] reject when GICP moves the initial guess further than this
  double max_correction_rot_deg = 10.0;
};

struct LoopResult {
  bool accepted = false;
  bool converged = false;
  Pose target_T_source = Pose::Identity();
  double inlier_ratio = 0, inlier_rmse = 0, correction_trans = 0, correction_rot_deg = 0;
};

// source in frame S, target in frame T, `guess` = T_T_S.
LoopResult verify_loop(const Cloud::ConstPtr &source, const Cloud::ConstPtr &target,
                       const Pose &guess, const LoopParams &params);

}  // namespace star_slam
