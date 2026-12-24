// Global search of a scan in a prior map by branch and bound on a voxel grid (docs/
// map_localization.md, section 10.4). Own implementation of the idea of Hess et al., ICRA 2016
// (Cartographer) and Aoki et al., ICRA 2024 (3D-BBS); on the CPU. No ROS.
//
// Searched: position (one grid cell steps) near the map's keyframes and heading; roll and pitch are
// given (gravity). Score: share of the scan's voxels that fall into occupied cells. A node of level
// h stands for 2^h x 2^h (x 2^min(h, kLevelsZ)) positions; its score counts a voxel when any of
// them would put it into an occupied cell, so it is never below the best score inside. Nodes are
// opened best first: the first position reached is the best one of the whole search space.
#pragma once

#include <cstdint>
#include <vector>

#include "star_slam/map_io.h"
#include "star_slam/types.h"

namespace star_slam {

struct BbsParams {
  double resolution = 0.5;        // [m] grid cell
  double yaw_step_deg = 2.0;
  double max_range = 25.0;        // [m] scan points further away are not used (heading steps smear them)
  double map_range = 40.0;        // [m] points of a map keyframe further away from it are not used
  double position_radius = 10.0;  // [m] horizontally from a map keyframe ...
  double position_height = 2.0;   // [m] ... and vertically: where the robot may be
  double min_score = 0.5;         // candidates below this are not returned
  double relative_score = 0.8;    // ... nor those below this share of the best one's score
  int max_points = 500;           // scan voxels used at most (evenly picked)
  int candidates = 20;            // the best this many, pairwise distinct:
  double distinct_trans = 1.0;    // [m]
  double distinct_rot_deg = 10.0;
  long max_nodes = 3000000;       // give up after opening this many nodes
};

struct BbsCandidate {
  double score = 0;
  Pose map_T_body = Pose::Identity();
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
using BbsCandidates = std::vector<BbsCandidate, Eigen::aligned_allocator<BbsCandidate>>;

struct BbsStats {
  long nodes = 0;                 // scored
  int points = 0;                 // scan voxels
  bool complete = true;           // false: stopped at max_nodes, the result may not be the best
};

class BbsMap {
 public:
  // Builds the grid; `down` = gravity in the map frame (zero: the map's z axis is taken as up).
  BbsMap(const PriorMap &map, const BbsParams &params);

  // `scan` in its body frame, `R` = map_R_body with the right roll and pitch and any heading.
  // `center` (map frame), `radius`: only positions this close to it horizontally; radius <= 0: all.
  BbsCandidates search(const Cloud::ConstPtr &scan, const Eigen::Matrix3d &R, const Eigen::Vector3d &center,
                       double radius, BbsStats *stats) const;

  size_t cells() const { return occ_.size(); }

  static constexpr int kLevels = 6;   // 0 .. 5: 32 cells
  static constexpr int kLevelsZ = 2;  // at most 4 cells in height

 private:
  size_t index(int x, int y, int z) const { return (size_t(z) * n_[1] + y) * n_[0] + x; }
  void pyramid(std::vector<uint8_t> *grid) const;

  BbsParams prm_;
  Eigen::Matrix3d level_R_map_;
  Eigen::Vector3d origin_;             // level frame, corner of cell (0, 0, 0)
  Eigen::Vector3i n_;
  std::vector<uint8_t> occ_, allowed_;  // bit h: anything in the block of level h starting here
};

}  // namespace star_slam
