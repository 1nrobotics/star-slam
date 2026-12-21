#include "star_slam/loop_closer.h"

#include <cmath>

#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/gicp.h>

namespace star_slam {

namespace {
Cloud::Ptr downsample(const Cloud::ConstPtr &in, double leaf) {
  Cloud::Ptr out(new Cloud);
  pcl::VoxelGrid<pcl::PointXYZ> vg;
  vg.setLeafSize(leaf, leaf, leaf);
  vg.setInputCloud(in);
  vg.filter(*out);
  return out;
}
}  // namespace

LoopResult verify_loop(const Cloud::ConstPtr &source, const Cloud::ConstPtr &target,
                       const Pose &guess, const LoopParams &prm) {
  LoopResult res;
  Cloud::Ptr src = downsample(source, prm.downsample), tgt = downsample(target, prm.downsample);
  if (src->size() < 100 || tgt->size() < 100) return res;

  pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
  gicp.setMaxCorrespondenceDistance(prm.max_correspondence);
  gicp.setMaximumIterations(50);
  gicp.setInputSource(src);
  gicp.setInputTarget(tgt);
  Cloud aligned;
  gicp.align(aligned, guess.matrix().cast<float>());
  res.converged = gicp.hasConverged();
  if (!res.converged) return res;
  res.target_T_source.matrix() = gicp.getFinalTransformation().cast<double>();
  // Re-orthonormalise the rotation (float result).
  res.target_T_source.linear() = Eigen::Quaterniond(res.target_T_source.linear()).normalized().toRotationMatrix();

  const Pose d = guess.inverse() * res.target_T_source;
  res.correction_trans = d.translation().norm();
  res.correction_rot_deg = Eigen::AngleAxisd(d.linear()).angle() * 180.0 / M_PI;

  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(tgt);
  std::vector<int> idx(1);
  std::vector<float> d2(1);
  size_t inliers = 0;
  double sum = 0;
  const double thr2 = prm.inlier_distance * prm.inlier_distance;
  for (const auto &p : aligned.points)
    if (tree.nearestKSearch(p, 1, idx, d2) == 1 && d2[0] < thr2) {
      inliers++;
      sum += d2[0];
    }
  res.inlier_ratio = double(inliers) / aligned.size();
  res.inlier_rmse = inliers ? std::sqrt(sum / inliers) : 0;
  res.accepted = res.inlier_ratio >= prm.min_inlier_ratio && res.inlier_rmse <= prm.max_inlier_rmse &&
                 res.correction_trans <= prm.max_correction_trans &&
                 res.correction_rot_deg <= prm.max_correction_rot_deg;
  return res;
}

}  // namespace star_slam
