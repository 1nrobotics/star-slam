#include "star_slam/bbs.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <queue>

#include <pcl/filters/voxel_grid.h>

namespace star_slam {

constexpr int BbsMap::kLevels;
constexpr int BbsMap::kLevelsZ;

BbsMap::BbsMap(const PriorMap &map, const BbsParams &params) : prm_(params) {
  level_R_map_ = map.gravity.down.norm() > 0.5
                     ? Eigen::Quaterniond::FromTwoVectors(map.gravity.down, -Eigen::Vector3d::UnitZ()).toRotationMatrix()
                     : Eigen::Matrix3d::Identity();
  const double res = prm_.resolution;
  Eigen::Vector3d lo = Eigen::Vector3d::Constant(1e18), hi = -lo;
  auto for_points = [&](const std::function<void(const Eigen::Vector3d &)> &f) {
    for (const MapKeyframe &k : map.keyframes) {
      const Eigen::Matrix3d R = level_R_map_ * k.pose.linear();
      const Eigen::Vector3d t = level_R_map_ * k.pose.translation();
      for (const auto &q : k.cloud->points) {
        const Eigen::Vector3d p = q.getVector3fMap().cast<double>();
        if (p.squaredNorm() < prm_.map_range * prm_.map_range) f(R * p + t);
      }
    }
  };
  for_points([&](const Eigen::Vector3d &p) {
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
  });
  // The positions searched must be inside the grid too.
  const Eigen::Vector3d reach(prm_.position_radius, prm_.position_radius, prm_.position_height);
  for (const MapKeyframe &k : map.keyframes) {
    const Eigen::Vector3d t = level_R_map_ * k.pose.translation();
    lo = lo.cwiseMin(t - reach);
    hi = hi.cwiseMax(t + reach);
  }
  // A block that starts below the grid can reach into it: one largest block of margin.
  const int pad = 1 << (kLevels - 1);
  origin_ = lo - Eigen::Vector3d::Constant((pad + 1) * res);
  for (int i = 0; i < 3; i++) n_[i] = int(std::ceil((hi[i] - origin_[i]) / res)) + 2;
  occ_.assign(size_t(n_[0]) * n_[1] * n_[2], 0);
  allowed_.assign(occ_.size(), 0);
  for_points([&](const Eigen::Vector3d &p) {
    const Eigen::Vector3i c = ((p - origin_) / res).array().floor().cast<int>();
    occ_[index(c[0], c[1], c[2])] = 1;
  });
  const int rh = std::ceil(prm_.position_radius / res), rv = std::ceil(prm_.position_height / res);
  for (const MapKeyframe &k : map.keyframes) {
    const Eigen::Vector3i c =
        ((level_R_map_ * k.pose.translation() - origin_) / res).array().floor().cast<int>();
    for (int z = std::max(0, c[2] - rv); z <= std::min(n_[2] - 1, c[2] + rv); z++)
      for (int y = std::max(0, c[1] - rh); y <= std::min(n_[1] - 1, c[1] + rh); y++)
        for (int x = std::max(0, c[0] - rh); x <= std::min(n_[0] - 1, c[0] + rh); x++)
          if ((x - c[0]) * (x - c[0]) + (y - c[1]) * (y - c[1]) <= rh * rh) allowed_[index(x, y, z)] = 1;
  }
  pyramid(&occ_);
  pyramid(&allowed_);
}

void BbsMap::pyramid(std::vector<uint8_t> *grid) const {
  std::vector<uint8_t> &g = *grid;
  for (int h = 0; h + 1 < kLevels; h++) {
    const int s = 1 << h, sz = h < kLevelsZ ? s : 0;
    const uint8_t from = 1 << h, to = 1 << (h + 1);
    for (int z = 0; z < n_[2]; z++)
      for (int y = 0; y < n_[1]; y++)
        for (int x = 0; x < n_[0]; x++) {
          bool any = false;
          for (int dz = 0; dz <= (sz ? 1 : 0) && !any; dz++)
            for (int dy = 0; dy <= 1 && !any; dy++)
              for (int dx = 0; dx <= 1 && !any; dx++) {
                const int X = x + dx * s, Y = y + dy * s, Z = z + dz * sz;
                any = X < n_[0] && Y < n_[1] && Z < n_[2] && (g[index(X, Y, Z)] & from);
              }
          if (any) g[index(x, y, z)] |= to;
        }
  }
}

BbsCandidates BbsMap::search(const Cloud::ConstPtr &scan, const Eigen::Matrix3d &R, const Eigen::Vector3d &center,
                             double radius, BbsStats *stats) const {
  BbsStats st;
  BbsCandidates out;
  const double res = prm_.resolution;
  Cloud thin;
  pcl::VoxelGrid<pcl::PointXYZ> vg;
  vg.setLeafSize(res, res, res);
  vg.setInputCloud(scan);
  vg.filter(thin);
  std::vector<Eigen::Vector3d> pts;  // level frame axes, heading 0, from the body
  const Eigen::Matrix3d level_R_body = level_R_map_ * R;
  for (const auto &q : thin.points) {
    const Eigen::Vector3d p = q.getVector3fMap().cast<double>();
    if (p.squaredNorm() < prm_.max_range * prm_.max_range) pts.push_back(level_R_body * p);
  }
  if (int(pts.size()) > prm_.max_points) {
    const double step = double(pts.size()) / prm_.max_points;
    for (int i = 0; i < prm_.max_points; i++) pts[i] = pts[size_t(i * step)];
    pts.resize(prm_.max_points);
  }
  const int np = pts.size();
  st.points = np;
  const int steps = std::max(1, int(std::lround(360.0 / prm_.yaw_step_deg)));
  std::vector<Eigen::Vector3i> off(size_t(steps) * np);
  for (int a = 0; a < steps; a++) {
    const Eigen::Matrix3d Rz = Eigen::AngleAxisd(2 * M_PI * a / steps, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    for (int i = 0; i < np; i++) off[size_t(a) * np + i] = (Rz * pts[i] / res).array().floor().cast<int>();
  }
  int need = std::max(1, int(std::ceil(prm_.min_score * np)));  // raised once the best is known
  // Hits of a node; stops counting (returns less than `need`) when `need` is out of reach.
  auto hits = [&](int a, int x, int y, int z, int h) {
    const Eigen::Vector3i *o = &off[size_t(a) * np];
    const uint8_t bit = 1 << h;
    int n = 0;
    for (int i = 0; i < np; i++) {
      if (i % 32 == 0 && n + np - i < need) return n;
      const int X = x + o[i][0], Y = y + o[i][1], Z = z + o[i][2];
      if (unsigned(X) < unsigned(n_[0]) && unsigned(Y) < unsigned(n_[1]) && unsigned(Z) < unsigned(n_[2]))
        n += (occ_[index(X, Y, Z)] & bit) != 0;
    }
    return n;
  };
  const Eigen::Vector3d c = (level_R_map_ * center - origin_) / res;  // in cells
  const double rc = radius / res;
  auto inside = [&](int x, int y, int z, int h) {
    if (x >= n_[0] || y >= n_[1] || z >= n_[2] || !(allowed_[index(x, y, z)] & (1 << h))) return false;
    if (radius <= 0) return true;
    const int s = (1 << h) - 1;
    const double dx = std::max({x - c[0], 0.0, c[0] - (x + s)}), dy = std::max({y - c[1], 0.0, c[1] - (y + s)});
    return dx * dx + dy * dy <= rc * rc;
  };
  struct Node {
    int hits;
    int16_t a, h;
    int x, y, z;
    // Best first; among equals the finer one, to reach a position soon.
    bool operator<(const Node &o) const { return hits != o.hits ? hits < o.hits : h > o.h; }
  };
  std::priority_queue<Node> open;
  auto push = [&](int a, int x, int y, int z, int h) {
    if (!inside(x, y, z, h)) return;
    st.nodes++;
    const int n = hits(a, x, y, z, h);
    if (n >= need) open.push({n, int16_t(a), int16_t(h), x, y, z});
  };
  const int H = kLevels - 1, B = 1 << H, BZ = 1 << std::min(H, kLevelsZ);
  if (np > 0)
    for (int z = 0; z < n_[2]; z += BZ)
      for (int y = 0; y < n_[1]; y += B)
        for (int x = 0; x < n_[0]; x += B)
          if (inside(x, y, z, H))
            for (int a = 0; a < steps; a++) push(a, x, y, z, H);
  std::vector<Node> taken;
  const double dc = prm_.distinct_trans / res, da = prm_.distinct_rot_deg / (360.0 / steps);
  while (!open.empty() && int(taken.size()) < prm_.candidates) {
    const Node n = open.top();
    open.pop();
    if (n.hits < need) break;
    if (n.h == 0) {
      bool distinct = true;
      for (const Node &m : taken) {
        const double d2 = double(n.x - m.x) * (n.x - m.x) + double(n.y - m.y) * (n.y - m.y) + double(n.z - m.z) * (n.z - m.z);
        const int t = std::abs(n.a - m.a);
        distinct = distinct && (d2 > dc * dc || std::min(t, steps - t) > da);
      }
      if (distinct) taken.push_back(n);
      need = std::max(need, int(std::ceil(prm_.relative_score * taken[0].hits)));
      continue;
    }
    if (st.nodes > prm_.max_nodes) {
      st.complete = false;
      break;
    }
    const int h = n.h - 1, s = 1 << h, nz = n.h <= kLevelsZ ? 2 : 1;
    for (int k = 0; k < nz; k++)
      for (int j = 0; j < 2; j++)
        for (int i = 0; i < 2; i++) push(n.a, n.x + i * s, n.y + j * s, n.z + k * s, h);
  }
  for (const Node &n : taken) {
    BbsCandidate b;
    b.score = double(n.hits) / np;
    b.map_T_body.linear() = level_R_map_.transpose() *
                            Eigen::AngleAxisd(2 * M_PI * n.a / steps, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                            level_R_body;
    b.map_T_body.translation() = level_R_map_.transpose() * (origin_ + res * Eigen::Vector3d(n.x, n.y, n.z));
    b.map_T_body = normalized(b.map_T_body);
    out.push_back(b);
  }
  if (stats) *stats = st;
  return out;
}

}  // namespace star_slam
