// Offline trials of the localizer on recorded runs (docs/map_localization.md, section 10.5): starts
// it cold at many times of a run and compares what it publishes with a reference.
//
//   star_slam_loc_eval MAP_DIR RUN_DIR GRAVITY_MAP_DIR OUT_DIR [key=value ...]
//
// RUN_DIR          a finished localization run: frames/ (scans in the body frame), and star_slam/
//                  scan_poses.txt, its final poses in the map, the reference (ref=0: a run in the
//                  map of another place, everything published counts as wrong)
// GRAVITY_MAP_DIR  map directory made from the same bag: its down_init is the gravity in this run's
//                  odom frame
// cut=R            takes the map keyframes within R m of the run's path during the trial (from the
//                  reference) out of the map: the robot is where the map has nothing, whatever is
//                  published is wrong
// wrong_deg=A      a pose within 0.5 m of the reference whose orientation is off by more than A deg is
//                  counted apart (default 5: about 0.5 m at a point 6 m away)
// after=N          follows a trial for up to N scans more once localized, or to its end (stop=0)
// OUT_DIR/<n>/     the localizer's files of trial n
//
// Unlike on a robot, the localizer is waited for after every scan: results do not depend on the
// machine's speed; `search_ms` tells what the first search took.
#include <sys/stat.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <thread>

#include <pcl/common/io.h>
#include <pcl/io/pcd_io.h>

#include "star_slam/localizer.h"

using namespace star_slam;

int main(int argc, char **argv) {
  if (argc < 5) {
    fprintf(stderr, "usage: %s MAP_DIR RUN_DIR GRAVITY_MAP_DIR OUT_DIR [step=30] [scans=80] [threads=6] [ref=1] [cut=0] [after=0] [stop=1] ...\n", argv[0]);
    return 2;
  }
  std::map<std::string, double> opt{{"step", 30}, {"scans", 80}, {"threads", 6}, {"ref", 1}, {"global", 1},
                                    {"min_score", 0.5}, {"yaw", 2}, {"res", 0.5}, {"candidates", 20}, {"range", 25},
                                    {"stop", 1}, {"rel", 0.8}, {"points", 500}, {"radius", 5},
                                    {"cut", 0}, {"after", 0}, {"wrong_deg", 5}};
  for (int i = 5; i < argc; i++) {
    const std::string a = argv[i];
    const size_t e = a.find('=');
    if (e == std::string::npos || !opt.count(a.substr(0, e))) {
      fprintf(stderr, "unknown option %s\n", argv[i]);
      return 2;
    }
    opt[a.substr(0, e)] = std::stod(a.substr(e + 1));
  }
  const std::string run = argv[2], out = argv[4];
  mkdir(out.c_str(), 0777);
  std::string err;
  auto map = std::make_shared<PriorMap>();
  PriorMap own;
  if (!load_map(argv[1], map.get(), &err) || !load_map(argv[3], &own, &err)) {
    fprintf(stderr, "%s\n", err.c_str());
    return 1;
  }
  struct Frame {
    double t;
    Pose odom;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
  std::vector<Frame, Eigen::aligned_allocator<Frame>> fr;
  {
    // 4 x 4 per frame, row by row; the stamp in the corner.
    std::ifstream f(run + "/frames/alidarPose.csv");
    std::vector<double> v;
    for (std::string line; std::getline(f, line);) {
      std::stringstream s(line);
      for (std::string x; std::getline(s, x, ',');)
        if (!x.empty()) v.push_back(std::stod(x));
    }
    for (size_t i = 0; i + 16 <= v.size(); i += 16) {
      Eigen::Matrix4d M = Eigen::Map<Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(&v[i]);
      Frame x;
      x.t = M(3, 3);
      M(3, 3) = 1;
      x.odom.matrix() = M;
      x.odom = normalized(x.odom);
      fr.push_back(x);
    }
  }
  std::vector<std::pair<double, Pose>, Eigen::aligned_allocator<std::pair<double, Pose>>> ref;
  if (opt["ref"] > 0) {
    std::ifstream f(run + "/star_slam/scan_poses.txt");
    for (std::string line; std::getline(f, line);) {
      if (line[0] == '#') continue;
      std::stringstream s(line);
      double t, x, y, z, a, b, c, w;
      s >> t >> x >> y >> z >> a >> b >> c >> w;
      ref.emplace_back(t, make_pose(Eigen::Quaterniond(w, a, b, c), Eigen::Vector3d(x, y, z)));
    }
  }
  std::vector<size_t> starts;
  for (size_t i = 0; i + 50 < fr.size();) {
    starts.push_back(i);
    const double t = fr[i].t + opt["step"];
    while (i < fr.size() && fr[i].t < t) i++;
  }
  LocalizerParams prm;
  prm.global_search = opt["global"] > 0;
  prm.search_radius = opt["radius"];
  prm.bbs.min_score = opt["min_score"];
  prm.bbs.yaw_step_deg = opt["yaw"];
  prm.bbs.resolution = opt["res"];
  prm.bbs.max_range = opt["range"];
  prm.bbs.relative_score = opt["rel"];
  prm.bbs.max_points = opt["points"];
  prm.bbs.candidates = opt["candidates"];
  std::atomic<size_t> next{0};
  std::mutex mu;
  // Localized trials by their largest errors: right, wrong place, right place but wrong heading. The
  // angle is that of the whole rotation, not of the yaw alone.
  int right = 0, wrong = 0, turned = 0, both = 0;
  std::vector<double> right_deg;
  printf("# trial start_s localized_after_s searches found err_m err_deg max_err_m path_m search_ms lost_at_s end_s max_err_deg\n");
  // The map without what lies around the run's path in scans [s0, s1).
  auto without = [&](size_t s0, size_t s1) {
    std::vector<Eigen::Vector3d> at;
    for (const auto &r : ref)
      if (r.first >= fr[s0].t - 0.02 && r.first <= fr[s1 - 1].t + 0.02) at.push_back(r.second.translation());
    auto m = std::make_shared<PriorMap>(*map);
    m->keyframes.clear();
    for (const MapKeyframe &k : map->keyframes) {
      double d = 1e9;
      for (const auto &p : at) d = std::min(d, (p - k.pose.translation()).norm());
      if (d > opt["cut"]) m->keyframes.push_back(k);
    }
    return m;
  };
  int skipped = 0;
  auto work = [&] {
    for (size_t n; (n = next++) < starts.size();) {
      const size_t s0 = starts[n];
      const size_t s1 = std::min(fr.size(), s0 + size_t(opt["scans"])), s2 = std::min(fr.size(), s1 + size_t(opt["after"]));
      const std::shared_ptr<PriorMap> m = opt["cut"] > 0 ? without(s0, s2) : map;
      if (m->keyframes.size() < 10) {
        std::lock_guard<std::mutex> lk(mu);
        skipped++;
        continue;
      }
      Localizer loc(prm, m, m->keyframes.front().pose, false);
      loc.set_odom_gravity(own.gravity.down_init);
      double at = -1, et = -1, er = -1, worst = 0, worst_deg = 0, path = 0, ms = 0, lost_at = -1, end = 0;
      for (size_t i = s0; i < (at < 0 ? s1 : s2); i++) {
        end = fr[i].t - fr[s0].t;
        pcl::PointCloud<pcl::PointXYZI> c;
        Cloud::Ptr cloud(new Cloud);
        if (pcl::io::loadPCDFile(run + "/frames/full" + std::to_string(i) + ".pcd", c) != 0) break;
        pcl::copyPointCloud(c, *cloud);
        Pose C;
        const bool ok = loc.add_scan(fr[i].t, fr[i].odom, cloud, &C);
        loc.wait_idle();
        const LocStats st = loc.stats();
        if (st.searches == 1 && ms == 0) ms = st.last_ms;
        if (i > s0) path += (fr[i].odom.translation() - fr[i - 1].odom.translation()).norm();
        if (!ok) continue;
        if (lost_at < 0 && st.state == LocState::lost) lost_at = end;
        double e = 1e9, a = 180;
        for (const auto &r : ref)
          if (std::fabs(r.first - fr[i].t) < 0.02) {
            const Pose d = r.second.inverse() * (C * fr[i].odom);
            e = d.translation().norm();
            a = Eigen::AngleAxisd(d.linear()).angle() * 180 / M_PI;
          }
        worst = std::max(worst, e);
        worst_deg = std::max(worst_deg, a);
        if (at < 0) {
          at = fr[i].t - fr[s0].t;
          et = e;
          er = a;
          if (opt["stop"] > 0) break;
        }
      }
      const std::string d = out + "/" + std::to_string(n);
      mkdir(d.c_str(), 0777);
      loc.finish(d);
      const LocStats st = loc.stats();
      std::lock_guard<std::mutex> lk(mu);
      const bool heading = worst_deg <= opt["wrong_deg"];
      if (at >= 0) (worst >= 0.5 ? wrong : heading ? right : turned)++;
      if (at >= 0 && worst >= 0.5 && !heading) both++;
      if (at >= 0 && worst < 0.5 && heading) right_deg.push_back(worst_deg);
      printf("%zu %.0f %.1f %d %d %.3f %.2f %.3f %.1f %.0f %.1f %.1f %.2f\n", n, fr[s0].t - fr[0].t, at, st.searches, st.found, et, er, worst, path, ms, lost_at, end, worst_deg);
      fflush(stdout);
    }
  };
  std::vector<std::thread> th;
  for (int i = 0; i < int(opt["threads"]); i++) th.emplace_back(work);
  for (auto &t : th) t.join();
  const int n = starts.size() - skipped;
  printf("== %d starts: %d right, %d wrong (> 0.5 m), %d right place but wrong heading (> %.0f deg), %d not localized within %.0f scans",
         n, right, wrong, turned, opt["wrong_deg"], n - right - wrong - turned, opt["scans"]);
  printf(skipped ? "; %d skipped, less than 10 map keyframes left\n" : "\n", skipped);
  if (opt["ref"] > 0 && wrong) printf("== of the %d wrong ones %d also have a wrong heading\n", wrong, both);
  if (!right_deg.empty()) {
    std::sort(right_deg.begin(), right_deg.end());
    printf("== largest rotation error of a right one: median %.2f deg, worst %.2f deg\n", right_deg[right_deg.size() / 2],
           right_deg.back());
  }
  return 0;
}
