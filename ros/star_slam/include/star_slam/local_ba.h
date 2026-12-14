// Sliding-window LiDAR bundle adjustment on keyframe clouds, computed by BALM2.
#pragma once

#include "star_slam/types.h"

namespace star_slam {

struct LocalBaParams {
  double voxel_size = 1.0;                      // root voxel edge [m]
  double eigen_thresholds[3] = {1.0 / 16, 1.0 / 16, 1.0 / 9};  // plane test per octree layer
  int max_iterations = 10;
  int min_planes_per_frame = 20;  // BALM2 terminates the process below this; we skip instead
  // Odometry prior between consecutive free poses (0 = off). Without it nothing holds the
  // directions that the planes of a window do not constrain.
  double odom_sigma_rot = 0;      // [rad] per keyframe step
  double odom_sigma_trans = 0;    // [m]
};

struct LocalBaResult {
  bool optimized = false;      // false: too few planes, poses untouched
  int planes = 0;              // plane voxels in the problem
  int min_planes_per_frame = 0;
  int iterations = 0;
  int accepted_steps = 0;
  double residual_before = 0;  // BA cost: sum of squared point-to-plane distances [m^2]
  double residual_after = 0;
  double point_sigma = 0;      // [m] sqrt(residual_before / points): scales the BA cost against the prior
  double prior_after = 0;      // odometry prior cost (chi^2) at the result
  double mean_gain_ratio = 0;  // actual / predicted decrease of accepted steps (about 1 when
                               // the Jacobian matches the update rule)
};

// clouds[i] is in the body frame of poses[i]. The first n_fixed (>= 1) poses are held fixed;
// the others are refined in place. `odom` holds the odometry poses of the same keyframes; the
// prior ties each free pose i to pose i - 1 by their relative odometry pose.
// Not reentrant (BALM2 keeps its configuration in globals).
LocalBaResult local_ba(const std::vector<Cloud::ConstPtr> &clouds, PoseVec &poses, int n_fixed,
                       const PoseVec &odom, const LocalBaParams &params);

}  // namespace star_slam
