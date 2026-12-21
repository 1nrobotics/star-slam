// star-slam back end: common types.
#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <vector>

namespace star_slam {

using Cloud = pcl::PointCloud<pcl::PointXYZ>;
using Pose = Eigen::Isometry3d;  // world_T_body
using PoseVec = std::vector<Pose, Eigen::aligned_allocator<Pose>>;

inline Pose make_pose(const Eigen::Quaterniond &q, const Eigen::Vector3d &p) {
  Pose T = Pose::Identity();
  T.linear() = q.normalized().toRotationMatrix();
  T.translation() = p;
  return T;
}

// Isometry3d::inverse() transposes the rotation, so round-off in a rotation matrix grows with
// every composition unless it is put back onto SO(3). Call this on every stored pose.
inline Pose normalized(const Pose &T) {
  Pose out = T;
  out.linear() = Eigen::Quaterniond(T.linear()).normalized().toRotationMatrix();
  return out;
}

}  // namespace star_slam
