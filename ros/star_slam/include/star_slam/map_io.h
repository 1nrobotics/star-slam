// star-slam map directory: what a mapping run of the `star` mode leaves behind for a later
// localization run (docs/map_localization.md, section 2.1). No ROS.
//
//   <dir>/map.json        version, keyframe count, voxel sizes, gravity, what the frames are
//   <dir>/keyframes.txt   id t points x y z qx qy qz qw   (pose in the map frame)
//   <dir>/clouds/<id>.pcd keyframe cloud in its own body frame (binary)
//   <dir>/graph.txt       odometry and loop edges of the pose graph (not needed to localize)
//   <dir>/map.pcd         all keyframe clouds in the map frame, one point per voxel (written by
//                         Backend::write_map, not by save_map)
//
// The map frame is FAST-LIO2's world frame of the mapping run after pose-graph optimisation: the
// IMU frame at start-up, not levelled. `gravity` says where down is in it.
#pragma once

#include <string>
#include <vector>

#include "star_slam/types.h"

namespace star_slam {

struct MapKeyframe {
  int id = 0;
  double t = 0;
  Pose pose = Pose::Identity();  // map_T_body
  Cloud::Ptr cloud;              // body frame
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct MapEdge {
  int from = 0, to = 0;
  bool loop = false;
  Pose from_T_to = Pose::Identity();
  double sigma_rot = 0, sigma_trans = 0;  // [rad], [m]
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct Gravity {
  // Unit vector pointing down, in the map frame, from the mean of all IMU specific forces of the
  // run rotated into the map frame (zero when no IMU message was seen).
  Eigen::Vector3d down = Eigen::Vector3d::Zero();
  long samples = 0;
  double mean_norm = 0;  // |mean rotated specific force|, in the IMU's unit (about g when static)
  // The same from the first IMU messages only, as FAST-LIO2 initialises its gravity
  // (IMU_Processing.hpp, IMU_init): its initial gravity expressed in the map frame.
  Eigen::Vector3d down_init = Eigen::Vector3d::Zero();
  long init_samples = 0;

  // The better one while a run is going on: a start in motion makes `down_init` wrong by several
  // degrees (5-8 deg on construction_seq2 from 300 s, where the mean is within 2 deg after 1 s).
  const Eigen::Vector3d &best() const { return samples >= init_samples ? down : down_init; }
};

struct PriorMap {
  std::vector<MapKeyframe, Eigen::aligned_allocator<MapKeyframe>> keyframes;
  std::vector<MapEdge, Eigen::aligned_allocator<MapEdge>> edges;
  Gravity gravity;
  double keyframe_voxel = 0;  // [m] voxel of the keyframe clouds
  // Not empty: the odometry failed during mapping (mapping_check.h) at this sensor time; the map ends
  // before it.
  std::string failure;
  double failure_time = 0;
};

// Creates `dir` (and dir/clouds) if needed and writes map.json, keyframes.txt, clouds/, graph.txt.
// Returns false with a message in `err` on failure.
bool save_map(const std::string &dir, const PriorMap &map, std::string *err);
bool load_map(const std::string &dir, PriorMap *map, std::string *err);

// Accumulates the IMU specific force rotated into the odom/map frame. Feed every IMU message
// (add_imu) and every scan pose (add_pose), both in time order; samples between two poses are
// rotated with the slerp of the two orientations; samples before the first pose are dropped
// from the mean. The first `init_samples` messages (FAST-LIO2 uses the IMU messages of its first
// scan, about 20 at 200 Hz) give the initial estimate, rotated with the first pose.
class GravityEstimator {
 public:
  explicit GravityEstimator(int init_samples = 20) : init_n_(init_samples) {}
  void add_imu(double t, const Eigen::Vector3d &acc);
  void add_pose(double t, const Eigen::Quaterniond &q);
  // Current estimate (down, mean_norm, samples and the initial one).
  Gravity result() const;

 private:
  struct Sample {
    double t;
    Eigen::Vector3d acc;
  };
  int init_n_;
  std::vector<Sample> pending_;
  Eigen::Vector3d init_sum_ = Eigen::Vector3d::Zero();
  long init_count_ = 0;
  bool have_pose_ = false;
  Eigen::Quaterniond q_first_ = Eigen::Quaterniond::Identity();  // rotates the initial samples
  double t0_ = 0;
  Eigen::Quaterniond q0_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d sum_ = Eigen::Vector3d::Zero();
  long count_ = 0;
};

}  // namespace star_slam
