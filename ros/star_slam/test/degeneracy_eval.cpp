// How small may an eigenvalue of `observability` be before the match stops holding that direction?
// (docs/map_localization.md, section 10.6.) For keyframes of a finished localization run: match from
// the run's final pose, push that result along its weakest translation direction (and, separately,
// about its weakest rotation axis), match again, and print how much of the push is left.
//
//   star_slam_degeneracy_eval MAP_DIR RUN_DIR [every=5] [push_m=0.5] [push_deg=2]
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <fstream>
#include <mutex>
#include <sstream>
#include <thread>

#include <pcl/common/io.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>

#include "star_slam/localizer.h"

using namespace star_slam;

struct Row {
  double t;
  Pose T;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
using Rows = std::vector<Row, Eigen::aligned_allocator<Row>>;

int main(int argc, char **argv) {
  if (argc < 3) {
    fprintf(stderr, "usage: %s MAP_DIR RUN_DIR [every=5] [push_m=0.5] [push_deg=2]\n", argv[0]);
    return 2;
  }
  const int every = argc > 3 ? atoi(argv[3]) : 5;
  const double push_m = argc > 4 ? atof(argv[4]) : 0.5, push_deg = argc > 5 ? atof(argv[5]) : 2;
  const std::string run = argv[2];
  PriorMap map;
  std::string err;
  if (!load_map(argv[1], &map, &err)) {
    fprintf(stderr, "%s\n", err.c_str());
    return 1;
  }
  Rows ref;  // scan poses in the map; row i is frames/full<i>.pcd
  std::ifstream f(run + "/star_slam/scan_poses.txt");
  for (std::string line; std::getline(f, line);) {
    if (line[0] == '#') continue;
    std::stringstream s(line);
    double t, x, y, z, a, b, c, w;
    s >> t >> x >> y >> z >> a >> b >> c >> w;
    ref.push_back({t, make_pose(Eigen::Quaterniond(w, a, b, c), Eigen::Vector3d(x, y, z))});
  }
  const LocalizerParams prm;
  std::atomic<int> next{0};
  std::mutex mu;
  printf("# t eig_trans_min left_m eig_rot_min left_deg inlier_ratio inlier_after_push_m inlier_after_push_deg\n");
  auto work = [&] {
    for (int i; (i = (next += prm.scans_per_keyframe * every)) + prm.scans_per_keyframe < int(ref.size());) {
      const Pose at = ref[i].T;
      // Source: as the localizer, the scans of three keyframes.
      Cloud::Ptr src(new Cloud);
      for (int j = std::max(0, i - (prm.source_keyframes - 1) * prm.scans_per_keyframe); j < i + prm.scans_per_keyframe; j++) {
        pcl::PointCloud<pcl::PointXYZI> c;
        Cloud p;
        if (pcl::io::loadPCDFile(run + "/frames/full" + std::to_string(j) + ".pcd", c) != 0) continue;
        pcl::copyPointCloud(c, p);
        pcl::transformPointCloud(p, p, (at.inverse() * ref[j].T).matrix().cast<float>());
        *src += p;
      }
      std::vector<std::pair<double, int>> near;
      for (size_t j = 0; j < map.keyframes.size(); j++) {
        const double d = (map.keyframes[j].pose.translation() - at.translation()).norm();
        if (d < prm.target_radius) near.emplace_back(d, j);
      }
      if (near.empty()) continue;
      std::sort(near.begin(), near.end());
      if (int(near.size()) > prm.target_keyframes) near.resize(prm.target_keyframes);
      const Pose anchor = map.keyframes[near[0].second].pose;
      Cloud::Ptr tgt(new Cloud);
      for (const auto &n : near) {
        Cloud p;
        pcl::transformPointCloud(*map.keyframes[n.second].cloud, p,
                                 (anchor.inverse() * map.keyframes[n.second].pose).matrix().cast<float>());
        *tgt += p;
      }
      const LoopResult r = verify_loop(src, tgt, anchor.inverse() * at, prm.match);
      if (!r.accepted) continue;
      const Observability o = observability(src, tgt, r.target_T_source, prm.match.downsample, prm.match.inlier_distance);
      // The push is in the body frame, as the directions are.
      Pose dt = Pose::Identity(), dr = Pose::Identity();
      dt.translation() = push_m * o.dir_trans.col(0);
      dr.linear() = Eigen::AngleAxisd(push_deg * M_PI / 180, Eigen::Vector3d(o.dir_rot.col(0))).toRotationMatrix();
      const LoopResult a = verify_loop(src, tgt, r.target_T_source * dt, prm.match);
      const LoopResult b = verify_loop(src, tgt, r.target_T_source * dr, prm.match);
      const double left_m = std::fabs((r.target_T_source.inverse() * a.target_T_source).translation().dot(o.dir_trans.col(0)));
      const Eigen::AngleAxisd e(Eigen::Matrix3d((r.target_T_source.inverse() * b.target_T_source).linear()));
      std::lock_guard<std::mutex> lk(mu);
      printf("%.3f %.5f %.4f %.5f %.4f %.3f %.3f %.3f\n", ref[i].t, o.eig_trans[0], left_m, o.eig_rot[0],
             std::fabs(e.angle() * e.axis().dot(o.dir_rot.col(0))) * 180 / M_PI, r.inlier_ratio, a.inlier_ratio, b.inlier_ratio);
    }
  };
  std::vector<std::thread> th;
  for (unsigned i = 0; i < std::max(1u, std::thread::hardware_concurrency() / 2); i++) th.emplace_back(work);
  for (auto &t : th) t.join();
  return 0;
}
