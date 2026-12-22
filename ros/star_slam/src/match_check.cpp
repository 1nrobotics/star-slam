#include "star_slam/match_check.h"

#include "star_slam/map_io.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

namespace star_slam {

namespace {

// For every direction cell with at least `min_points` points: the 10th percentile of the range
// (nearest surface, without single stray points); -1 for the others.
std::vector<float> nearest_ranges(const Cloud &c, double cell_deg, double min_range, double max_range,
                                  int min_points) {
  const int na = std::ceil(360.0 / cell_deg), ne = std::ceil(180.0 / cell_deg) + 1;
  std::vector<std::pair<int, float>> v;
  v.reserve(c.size());
  for (const auto &p : c.points) {
    const double r = std::sqrt(double(p.x) * p.x + double(p.y) * p.y + double(p.z) * p.z);
    if (!(r > min_range && r < max_range)) continue;
    const double az = std::atan2(p.y, p.x) * 180 / M_PI + 180, el = std::asin(p.z / r) * 180 / M_PI + 90;
    v.emplace_back(int(el / cell_deg) * na + std::min(na - 1, int(az / cell_deg)), r);
  }
  std::sort(v.begin(), v.end());
  std::vector<float> out(na * ne, -1.f);
  for (size_t i = 0; i < v.size();) {
    size_t j = i;
    while (j < v.size() && v[j].first == v[i].first) j++;
    if (int(j - i) >= min_points) out[v[i].first] = v[i + (j - i - 1) / 10].second;
    i = j;
  }
  return out;
}

Cloud::Ptr downsample(const Cloud::ConstPtr &in, double leaf) {
  Cloud::Ptr out(new Cloud);
  pcl::VoxelGrid<pcl::PointXYZ> vg;
  vg.setLeafSize(leaf, leaf, leaf);
  vg.setInputCloud(in);
  vg.filter(*out);
  return out;
}

}  // namespace

FreeSpace free_space_conflict(const Cloud &scan, const Cloud &map, const FreeSpaceParams &prm) {
  const Cloud::Ptr s = downsample(scan.makeShared(), prm.scan_voxel);
  const std::vector<float> seen = nearest_ranges(*s, prm.cell_deg, prm.min_range, prm.max_range, 2);
  const std::vector<float> wall = nearest_ranges(map, prm.cell_deg, prm.min_map_range, 1e9, 3);
  FreeSpace out;
  int bad = 0;
  for (size_t i = 0; i < seen.size(); i++) {
    if (seen[i] < 0 || wall[i] < 0) continue;
    out.cells++;
    bad += seen[i] > (1 + prm.rel_margin) * wall[i] + prm.abs_margin;
  }
  out.ratio = out.cells ? double(bad) / out.cells : 0;
  return out;
}

bool hidden_from(const MapKeyframe &k, const Eigen::Vector3d &position, double half_angle_deg, double margin) {
  const Eigen::Vector3d v = k.pose.inverse() * position;
  const double d = v.norm();
  if (d <= margin) return false;
  const Eigen::Vector3f u = (v / d).cast<float>();
  const float c = std::cos(half_angle_deg * M_PI / 180);
  std::vector<float> r;
  for (const auto &p : k.cloud->points) {
    const float n = p.getVector3fMap().norm();
    if (n > 0.7f && p.getVector3fMap().dot(u) > c * n) r.push_back(n);
  }
  if (r.size() < 3) return false;
  std::nth_element(r.begin(), r.begin() + (r.size() - 1) / 10, r.end());
  return r[(r.size() - 1) / 10] < d - margin;
}

Observability observability(const Cloud::ConstPtr &source, const Cloud::ConstPtr &target,
                            const Pose &target_T_source, double voxel, double inlier_distance) {
  Observability out;
  const Cloud::Ptr src = downsample(source, voxel), tgt = downsample(target, voxel);
  if (src->empty() || tgt->size() < 10) return out;
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(tgt);
  Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
  const Eigen::Matrix3d Rt = target_T_source.linear().transpose();
  const int kNeighbors = 10;
  std::vector<int> idx;
  std::vector<float> d2;
  double r2 = 0;
  for (const auto &q : src->points) {
    const Eigen::Vector3d p = q.getVector3fMap().cast<double>();
    pcl::PointXYZ t;
    t.getVector3fMap() = (target_T_source * p).cast<float>();
    if (tree.nearestKSearch(t, kNeighbors, idx, d2) < kNeighbors || d2[0] > inlier_distance * inlier_distance) continue;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    Eigen::Matrix3d C = Eigen::Matrix3d::Zero();
    for (int i : idx) mean += tgt->points[i].getVector3fMap().cast<double>();
    mean /= kNeighbors;
    for (int i : idx) {
      const Eigen::Vector3d e = tgt->points[i].getVector3fMap().cast<double>() - mean;
      C += e * e.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(C);
    // Not a plane (bushes, edges, a single scan line): its normal says nothing.
    if (es.eigenvalues()[0] > 0.1 * es.eigenvalues()[1]) continue;
    const Eigen::Vector3d n = Rt * es.eigenvectors().col(0);
    Eigen::Matrix<double, 6, 1> J;
    J << p.cross(n), n;
    H += J * J.transpose();
    r2 += p.squaredNorm();
    out.points++;
  }
  if (out.points < 10) return out;
  H /= out.points;
  r2 /= out.points;
  const double r = std::sqrt(r2);
  H.topLeftCorner<3, 3>() /= r2;
  H.topRightCorner<3, 3>() /= r;
  H.bottomLeftCorner<3, 3>() /= r;
  // The small diagonal term only keeps the inverse defined where nothing is constrained.
  const Eigen::Matrix3d eps = 1e-9 * Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d Hrr = H.topLeftCorner<3, 3>(), Hrt = H.topRightCorner<3, 3>(), Htt = H.bottomRightCorner<3, 3>();
  const Eigen::Matrix3d Mt = Htt - Hrt.transpose() * (Hrr + eps).inverse() * Hrt;
  const Eigen::Matrix3d Mr = Hrr - Hrt * (Htt + eps).inverse() * Hrt.transpose();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> et(0.5 * (Mt + Mt.transpose())), er(0.5 * (Mr + Mr.transpose()));
  out.eig_trans = et.eigenvalues().cwiseMax(0);
  out.eig_rot = er.eigenvalues().cwiseMax(0);
  out.dir_trans = et.eigenvectors();
  out.dir_rot = er.eigenvectors();
  return out;
}

Eigen::Matrix<double, 6, 6> match_covariance(const Observability &o, const DegeneracyParams &prm,
                                             double sigma_rot, double sigma_trans, int *constrained) {
  *constrained = 0;
  auto block = [&](const Eigen::Vector3d &eig, const Eigen::Matrix3d &dir, double well, double none, double sigma) {
    Eigen::Vector3d var;
    for (int i = 0; i < 3; i++) {
      if (eig[i] <= none) {
        var[i] = 1e6;
        continue;
      }
      ++*constrained;
      var[i] = sigma * sigma * std::max(1.0, well / eig[i]);
    }
    return Eigen::Matrix3d(dir * var.asDiagonal() * dir.transpose());
  };
  Eigen::Matrix<double, 6, 6> C = Eigen::Matrix<double, 6, 6>::Zero();
  C.topLeftCorner<3, 3>() = block(o.eig_rot, o.dir_rot, prm.well_rot, prm.none_rot, sigma_rot);
  C.bottomRightCorner<3, 3>() = block(o.eig_trans, o.dir_trans, prm.well_trans, prm.none_trans, sigma_trans);
  return C;
}

}  // namespace star_slam
