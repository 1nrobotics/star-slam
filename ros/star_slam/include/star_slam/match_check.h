// Checks on a registration against a prior map, beyond the overlap test of the loop closer
// (docs/map_localization.md, sections 9, 10.1 and 10.2). No ROS.
#pragma once

#include "star_slam/types.h"

namespace star_slam {

// Does the scan look through surfaces of the map? Both clouds in the sensor's frame at the pose to
// check. Per direction cell: the range at which the scan sees something against the nearest map
// surface. ratio = share of the compared cells in which the scan sees clearly further.
struct FreeSpaceParams {
  double cell_deg = 2.0;       // azimuth and elevation
  double scan_voxel = 0.2;     // [m] the scan is thinned to this
  double min_range = 1.0, max_range = 40.0;  // [m] of scan points
  double min_map_range = 0.7;  // [m] of map points
  double rel_margin = 0.15, abs_margin = 0.5;  // conflict: scan > (1 + rel) * map + abs [m]
};
struct FreeSpace {
  double ratio = 0;
  int cells = 0;               // compared cells
};
FreeSpace free_space_conflict(const Cloud &scan, const Cloud &map, const FreeSpaceParams &params);

// Is `position` (map frame) hidden from a map keyframe behind a surface that keyframe saw? Looks at
// the points of its cloud within `half_angle_deg` of the direction. No surface there: not hidden.
struct MapKeyframe;
bool hidden_from(const MapKeyframe &keyframe, const Eigen::Vector3d &position, double half_angle_deg = 2.0,
                 double margin = 0.5);

// How well the geometry holds the pose: information of the point-to-plane residuals of the inliers,
// H = mean(J J^T), J = [p x n / r, n], perturbation in the source's body frame, r^2 = mean |p|^2
// (so H has no unit). For translation and for rotation: the marginal information (Schur
// complement), its eigenvalues (ascending) and eigenvectors. Planes in all directions alike give
// 1/3 for each translation direction; a direction nothing constrains gives 0.
struct Observability {
  Eigen::Vector3d eig_trans = Eigen::Vector3d::Zero(), eig_rot = Eigen::Vector3d::Zero();
  Eigen::Matrix3d dir_trans = Eigen::Matrix3d::Identity(), dir_rot = Eigen::Matrix3d::Identity();
  int points = 0;
};
Observability observability(const Cloud::ConstPtr &source, const Cloud::ConstPtr &target,
                            const Pose &target_T_source, double voxel, double inlier_distance);

// The covariance of a match as a prior on the pose (order rotation, translation; body frame):
// eigenvalue >= well: the given sigma; below: sigma * sqrt(well / eigenvalue); <= none: the
// direction is not measured (a sigma of 1e3). `constrained` = directions out of 6 that are measured.
struct DegeneracyParams {
  double well_trans = 0.05, none_trans = 0.005;
  double well_rot = 0.05, none_rot = 0.002;
};
Eigen::Matrix<double, 6, 6> match_covariance(const Observability &o, const DegeneracyParams &params,
                                             double sigma_rot, double sigma_trans, int *constrained);

}  // namespace star_slam
