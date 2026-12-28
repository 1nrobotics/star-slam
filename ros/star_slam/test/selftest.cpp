// Self-test of the back-end modules on synthetic data. Run at image build time and by
// `rosrun star_slam star_slam_selftest`; exits non-zero on failure.
// `star_slam_selftest extended` runs the longer regression tests of the localizer instead (not at
// build time): many random seeds, and known failures, which are reported as such as long as they
// are there and fail the test once they are gone (then the documents need an update).
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <random>
#include <thread>

#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>

#include "star_slam/backend.h"
#include "star_slam/local_ba.h"
#include "star_slam/bbs.h"
#include "star_slam/correction_smoother.h"
#include "star_slam/loc_covariance.h"
#include "star_slam/input_watch.h"
#include "star_slam/localizer.h"
#include "star_slam/match_check.h"
#include "star_slam/loop_closer.h"
#include "star_slam/map_io.h"
#include "star_slam/local_frame.h"
#include "star_slam/mapping_check.h"
#include "star_slam/pose_graph.h"

using namespace star_slam;

static int failures = 0;
#define CHECK(cond, ...)                                  \
  do {                                                    \
    const bool ok_ = (cond);                              \
    printf("%s  ", ok_ ? "ok  " : "FAIL");                \
    printf(__VA_ARGS__);                                  \
    printf("\n");                                         \
    if (!ok_) failures++;                                 \
  } while (0)

// A failure that is known and documented: `cond` is true while it is still there.
#define KNOWN(cond, ...)                                  \
  do {                                                    \
    const bool there_ = (cond);                           \
    printf("%s  ", there_ ? "known issue" : "GONE       "); \
    printf(__VA_ARGS__);                                  \
    printf("\n");                                         \
    if (!there_) failures++;                              \
  } while (0)

static std::mt19937 rng(1);

// Points on the inside of a 12 x 8 x 3 m room with two pillars, seen from `T` (world_T_body),
// returned in the body frame with `noise` m of Gaussian noise.
static Cloud::Ptr room_scan(const Pose &T, int n, double noise) {
  std::uniform_real_distribution<double> uni(0, 1);
  std::normal_distribution<double> gauss(0, noise);
  Cloud world;
  for (int i = 0; i < n; i++) {
    const double a = uni(rng), b = uni(rng);
    Eigen::Vector3d p;
    switch (i % 8) {
      case 0: p = {12 * a, 8 * b, 0}; break;
      case 1: p = {12 * a, 8 * b, 3}; break;
      case 2: p = {12 * a, 0, 3 * b}; break;
      case 3: p = {12 * a, 8, 3 * b}; break;
      case 4: p = {0, 8 * a, 3 * b}; break;
      case 5: p = {12, 8 * a, 3 * b}; break;
      case 6: p = {4 + a, 3, 3 * b}; break;   // pillar faces
      default: p = {8, 4 + a, 3 * b}; break;
    }
    p += Eigen::Vector3d(gauss(rng), gauss(rng), gauss(rng));
    world.push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
  }
  Cloud::Ptr body(new Cloud);
  pcl::transformPointCloud(world, *body, T.inverse().matrix().cast<float>());
  return body;
}

// The same room as a lidar sees it: one point per ray, on the first surface it meets (room_scan
// samples every surface, also those behind a pillar, which the free-space check would hold against
// it). `sx`, `sy` stretch the room, for a room of another shape.
static Cloud::Ptr room_rays(const Pose &T, int n, double noise, double sx = 1, double sy = 1) {
  std::uniform_real_distribution<double> uni(0, 1);
  std::normal_distribution<double> gauss(0, noise);
  const Eigen::Vector3d o = T.translation(), hi(12 * sx, 8 * sy, 3);
  Cloud::Ptr body(new Cloud);
  for (int i = 0; i < n; i++) {
    const double az = 2 * M_PI * uni(rng), sz = 2 * uni(rng) - 1, c = std::sqrt(1 - sz * sz);
    const Eigen::Vector3d local(c * std::cos(az), c * std::sin(az), sz), d = T.linear() * local;
    double r = 1e9;
    for (int k = 0; k < 3; k++)
      if (std::fabs(d[k]) > 1e-9) r = std::min(r, ((d[k] > 0 ? hi[k] : 0) - o[k]) / d[k]);
    auto pillar = [&](int k, double at, double from, double to) {  // face at p[k] = at
      const double t = (at - o[k]) / d[k];
      const double q = o[1 - k] + t * d[1 - k];
      if (t > 0 && t < r && q > from && q < to) r = t;
    };
    pillar(1, 3 * sy, 4 * sx, 5 * sx);
    pillar(0, 8 * sx, 4 * sy, 5 * sy);
    const Eigen::Vector3d p = (r + gauss(rng)) * local;
    body->push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
  }
  return body;
}

static Pose pose(double x, double y, double z, double yaw_deg, double pitch_deg = 0) {
  Pose T = Pose::Identity();
  T.linear() = (Eigen::AngleAxisd(yaw_deg * M_PI / 180, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(pitch_deg * M_PI / 180, Eigen::Vector3d::UnitY())).toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, z);
  return T;
}

static void error(const Pose &a, const Pose &b, double &trans, double &rot_deg) {
  const Pose d = a.inverse() * b;
  trans = d.translation().norm();
  rot_deg = Eigen::AngleAxisd(d.linear()).angle() * 180 / M_PI;
}

static void test_local_ba() {
  const int n = 8;
  PoseVec truth, noisy;
  std::vector<Cloud::ConstPtr> clouds;
  std::normal_distribution<double> g(0, 1);
  for (int i = 0; i < n; i++) {
    truth.push_back(pose(2 + i, 2 + 0.4 * i, 1.2 + 0.05 * i, 20 * i, 3 * i));
    clouds.push_back(room_scan(truth[i], 12000, 0.01));
    Pose e = pose(0.03 * g(rng), 0.03 * g(rng), 0.03 * g(rng), 0.5 * g(rng), 0.5 * g(rng));
    noisy.push_back(i < 2 ? truth[i] : normalized(truth[i] * e));
  }
  LocalBaParams prm;
  double worst_t = 0, worst_r = 0, t, r;

  // 1. no prior, two fixed poses: BA alone recovers the perturbed poses. The plane voxels are
  //    cut with the poses given, so one call does not fully converge; the back end re-optimises
  //    every keyframe in several consecutive windows, imitated here by repeated calls.
  PoseVec est = noisy;
  LocalBaResult res = local_ba(clouds, est, 2, PoseVec(), prm);
  const LocalBaResult first = res;
  for (int pass = 1; pass < 4; pass++) res = local_ba(clouds, est, 2, PoseVec(), prm);
  for (int i = 2; i < n; i++) {
    error(truth[i], est[i], t, r);
    worst_t = std::max(worst_t, t);
    worst_r = std::max(worst_r, r);
  }
  CHECK(first.optimized && worst_t < 0.005 && worst_r < 0.1,
        "local BA recovers 3 cm / 0.5 deg perturbations in 4 passes: worst %.4f m %.4f deg, planes %d -> %d",
        worst_t, worst_r, first.planes, res.planes);
  CHECK(std::fabs(first.mean_gain_ratio - 1) < 0.2, "BA step matches its quadratic model (gain ratio %.3f)",
        first.mean_gain_ratio);
  CHECK(res.point_sigma < first.point_sigma && res.point_sigma < 0.02,
        "point sigma %.4f -> %.4f m (simulated 0.01)", first.point_sigma, res.point_sigma);

  // 2. with the prior from the true relative poses the result stays as good and the gain ratio
  //    stays near 1 (checks the prior's Jacobian against its residual).
  est = noisy;
  prm.odom_sigma_rot = 0.001;
  prm.odom_sigma_trans = 0.01;
  for (int pass = 0; pass < 4; pass++) res = local_ba(clouds, est, 2, truth, prm);
  worst_t = worst_r = 0;
  for (int i = 2; i < n; i++) {
    error(truth[i], est[i], t, r);
    worst_t = std::max(worst_t, t);
    worst_r = std::max(worst_r, r);
  }
  CHECK(res.optimized && worst_t < 0.005 && worst_r < 0.1 && std::fabs(res.mean_gain_ratio - 1) < 0.2,
        "local BA with odometry prior: worst %.4f m %.4f deg, gain ratio %.3f", worst_t, worst_r, res.mean_gain_ratio);

  // 3. a very strong prior from the noisy poses keeps them where they are.
  est = noisy;
  prm.odom_sigma_rot = 1e-7;
  prm.odom_sigma_trans = 1e-6;
  res = local_ba(clouds, est, 2, noisy, prm);
  worst_t = 0;
  for (int i = 2; i < n; i++) {
    error(noisy[i], est[i], t, r);
    worst_t = std::max(worst_t, t);
  }
  CHECK(worst_t < 1e-3, "a strong prior holds the poses (moved %.5f m)", worst_t);

  // 3a. gravity prior from the true attitudes: result as good, gain ratio near 1 (checks its
  //     Jacobian); a very strong one from the noisy attitudes holds their roll and pitch.
  const auto tilt_deg = [](const Pose &a, const Pose &b) {
    const Eigen::Vector3d z = Eigen::Vector3d::UnitZ();
    return std::acos(std::min(1.0, (a.linear().transpose() * z).dot(b.linear().transpose() * z))) * 180 / M_PI;
  };
  LocalBaParams grav;
  grav.gravity_sigma = 0.002;
  est = noisy;
  for (int pass = 0; pass < 4; pass++) res = local_ba(clouds, est, 2, truth, grav);
  worst_t = worst_r = 0;
  for (int i = 2; i < n; i++) {
    error(truth[i], est[i], t, r);
    worst_t = std::max(worst_t, t);
    worst_r = std::max(worst_r, r);
  }
  CHECK(res.optimized && worst_t < 0.005 && worst_r < 0.1 && std::fabs(res.mean_gain_ratio - 1) < 0.2,
        "local BA with gravity prior: worst %.4f m %.4f deg, gain ratio %.3f", worst_t, worst_r, res.mean_gain_ratio);
  grav.gravity_sigma = 1e-7;
  est = noisy;
  res = local_ba(clouds, est, 2, noisy, grav);
  double worst_tilt = 0, noisy_tilt = 0;
  for (int i = 2; i < n; i++) {
    worst_tilt = std::max(worst_tilt, tilt_deg(noisy[i], est[i]));
    noisy_tilt = std::max(noisy_tilt, tilt_deg(noisy[i], truth[i]));
  }
  CHECK(worst_tilt < 0.01 && noisy_tilt > 0.1, "a strong gravity prior holds roll and pitch (moved %.4f deg, "
        "noisy input is %.3f deg off)", worst_tilt, noisy_tilt);

  // 3b. voxel grid fixed in the world frame, also when shifted: same result as test 1.
  for (double offset : {0.0, 0.37}) {
    LocalBaParams wg;
    wg.world_grid = true;
    wg.grid_offset = offset;
    est = noisy;
    for (int pass = 0; pass < 4; pass++) res = local_ba(clouds, est, 2, PoseVec(), wg);
    worst_t = worst_r = 0;
    for (int i = 2; i < n; i++) {
      error(truth[i], est[i], t, r);
      worst_t = std::max(worst_t, t);
      worst_r = std::max(worst_r, r);
    }
    CHECK(res.optimized && worst_t < 0.005 && worst_r < 0.1, "world voxel grid, offset %.2f m: worst %.4f m %.4f deg",
          offset, worst_t, worst_r);
  }

  // 4. too few planes: no exit(), poses untouched.
  std::vector<Cloud::ConstPtr> sparse;
  for (int i = 0; i < n; i++) sparse.push_back(room_scan(truth[i], 40, 0.01));
  est = noisy;
  res = local_ba(sparse, est, 1, PoseVec(), LocalBaParams());
  error(noisy[3], est[3], t, r);
  CHECK(!res.optimized && t == 0, "window with too few planes is skipped (min planes per frame %d)",
        res.min_planes_per_frame);
}

static void test_loop() {
  const Pose Ta = pose(3, 3, 1.2, 10), Tb = pose(3.6, 2.7, 1.3, 25);
  Cloud::Ptr a = room_scan(Ta, 30000, 0.01), b = room_scan(Tb, 30000, 0.01);
  const Pose truth = Ta.inverse() * Tb;  // a_T_b
  const Pose guess = truth * pose(0.3, -0.2, 0.05, 3);
  LoopResult r = verify_loop(b, a, guess, LoopParams());
  double t, rot;
  error(truth, r.target_T_source, t, rot);
  CHECK(r.accepted && t < 0.03 && rot < 0.3, "loop registration from a 0.36 m / 3 deg guess: error %.4f m %.3f deg, "
        "inliers %.2f, rmse %.3f", t, rot, r.inlier_ratio, r.inlier_rmse);
  // a different place must be rejected: the same room against a shifted, sparser pillar-less box
  Cloud::Ptr other(new Cloud);
  for (const auto &p : b->points)
    if (std::fabs(p.z) < 0.3) other->push_back(pcl::PointXYZ(p.x * 0.3f, p.y * 2.0f, p.z));
  r = verify_loop(other, a, guess, LoopParams());
  CHECK(!r.accepted, "non-matching cloud is rejected (inliers %.2f)", r.inlier_ratio);
}

static void test_pose_graph() {
  // Square path, 40 steps of 1 m, odometry with a small yaw bias; a loop edge closes it.
  const int n = 41;
  PoseVec truth, drift;
  for (int i = 0; i < n; i++) {
    const int side = std::min(i / 10, 3), k = i - 10 * side;
    const double x = side == 0 ? k : side == 1 ? 10 : side == 2 ? 10 - k : 0;
    const double y = side == 0 ? 0 : side == 1 ? k : side == 2 ? 10 : 10 - k;
    truth.push_back(pose(x, y, 0, 90 * side));
  }
  const Pose bias = pose(0, 0, 0, 0.02);  // deg per step, within the odometry sigma
  drift.push_back(truth[0]);
  for (int i = 1; i < n; i++) drift.push_back(normalized(drift[i - 1] * truth[i - 1].inverse() * truth[i] * bias));
  double t0, r0, t1, r1;
  error(truth[n - 1], drift[n - 1], t0, r0);
  PoseGraph g{PoseGraphParams()};
  for (int i = 0; i < n; i++) {
    g.add_keyframe(i, drift[i], i ? drift[i - 1].inverse() * drift[i] : Pose::Identity());
    g.update();
  }
  g.add_loop(0, n - 1, truth[0].inverse() * truth[n - 1]);
  g.update(5);
  error(truth[n - 1], g.pose(n - 1), t1, r1);
  double mid0, mid1, r;
  error(truth[20], drift[20], mid0, r);
  error(truth[20], g.pose(20), mid1, r);
  CHECK(t1 < 0.2 * t0 && mid1 < mid0, "pose graph closes the loop: end error %.3f -> %.3f m, middle %.3f -> %.3f m",
        t0, t1, mid0, mid1);
}

static void test_backend() {
  // 60 scans along a straight line in the room; perfect odometry: the corrected poses stay put.
  BackendParams prm;
  prm.scans_per_keyframe = 3;
  prm.window = 5;
  prm.enable_loop = false;
  prm.ba.odom_sigma_rot = 0.001;
  prm.ba.odom_sigma_trans = 0.01;
  Backend backend(prm);
  PoseVec truth;
  double worst = 0, t, r;
  for (int i = 0; i < 60; i++) {
    truth.push_back(pose(1.5 + 0.15 * i, 2 + 0.05 * i, 1.2, 2 * i));
    backend.add_scan(100 + 0.1 * i, truth[i], room_scan(truth[i], 6000, 0.01));
  }
  backend.finish("");  // empty: process everything, write nothing
  // 20 keyframes of a 6000-point scan of the same room: the map is the room once, at 0.1 m.
  const size_t map_points = backend.write_map("/tmp/star_slam_selftest_map.pcd", 0.1);
  Cloud map;
  const bool loaded = pcl::io::loadPCDFile("/tmp/star_slam_selftest_map.pcd", map) == 0;
  CHECK(loaded && map.size() == map_points && map_points > 1000 && map_points < 20 * 6000,
        "map of the keyframes: %zu points written, %zu read back", map_points, map.size());
  // The map directory: written and read back unchanged.
  PriorMap saved = backend.snapshot();
  saved.gravity.down = Eigen::Vector3d(0.1, -0.2, -0.97).normalized();
  saved.gravity.samples = 1234;
  std::string err;
  PriorMap loaded_map;
  const bool io_ok = save_map("/tmp/star_slam_selftest_mapdir", saved, &err) &&
                     load_map("/tmp/star_slam_selftest_mapdir", &loaded_map, &err);
  double pose_err = 0;
  bool clouds_equal = io_ok && loaded_map.keyframes.size() == saved.keyframes.size() &&
                      loaded_map.edges.size() == saved.edges.size();
  for (size_t i = 0; clouds_equal && i < saved.keyframes.size(); i++) {
    const MapKeyframe &a = saved.keyframes[i], &b = loaded_map.keyframes[i];
    error(a.pose, b.pose, t, r);
    pose_err = std::max(pose_err, t + r);
    clouds_equal = a.id == b.id && a.t == b.t && a.cloud->size() == b.cloud->size();
    for (size_t j = 0; clouds_equal && j < a.cloud->size(); j++)
      clouds_equal = a.cloud->points[j].getVector3fMap() == b.cloud->points[j].getVector3fMap();
  }
  CHECK(clouds_equal && pose_err < 1e-9 && saved.edges.size() == saved.keyframes.size() - 1 &&
            (loaded_map.gravity.down - saved.gravity.down).norm() < 1e-12 && loaded_map.gravity.samples == 1234,
        "map directory: %zu keyframes, %zu edges written and read back (pose difference %.1e)%s%s",
        loaded_map.keyframes.size(), loaded_map.edges.size(), pose_err, err.empty() ? "" : ", ", err.c_str());

  const Pose last = backend.add_scan(106.0, truth.back(), room_scan(truth.back(), 6000, 0.01));
  error(truth.back(), last, t, r);
  worst = t;
  CHECK(backend.keyframes() == 20 && worst < 0.01, "back end on perfect odometry: %d keyframes, correction moves the "
        "pose by %.4f m", backend.keyframes(), worst);
}

static Cloud::Ptr corridor_scan(const Pose &T, int n, double noise, bool end);

static void test_loop_degeneracy() {
  // Along the middle of a corridor, and 40 s later the same way again. With
  // a wall in sight the loops are used; without an end nothing holds them along the corridor.
  for (const bool end : {true, false}) {
    BackendParams prm;
    prm.scans_per_keyframe = 2;
    prm.enable_local_ba = false;
    prm.max_unconstrained = 0;  // mapping would end here: test_mapping_failure
    Backend backend(prm);
    for (int i = 0; i < 40; i++) {
      const Pose T = pose(6 + 0.15 * (i % 20), 1.5, 1.2, 0);
      backend.add_scan(100 + 0.1 * i + (i < 20 ? 0 : 40), T, corridor_scan(T, 8000, 0.01, end));
    }
    backend.finish("");
    const int loops = backend.stats().loops;
    CHECK(end ? loops > 0 : loops == 0, "corridor %s: %d loops used", end ? "with an end wall" : "without an end", loops);
  }
}

// Mapping stops when the odometry has failed (docs/mapping_failure.md).
static void test_mapping_failure() {
  // The input and the poses, 10 Hz at 1 m/s.
  auto steady = [](MappingCheck &c, int n) {
    MapFailure f = MapFailure::none;
    for (int i = 0; i < n && f == MapFailure::none; i++) f = c.on_scan(100 + 0.1 * i, pose(0.1 * i, 0, 0, 0));
    return f;
  };
  InputWatch::Jump gap;
  gap.why = LocReason::imu_gap;
  gap.from = 101.85;
  gap.gap = 1;
  {
    MappingCheck c;
    const MapFailure before = c.on_interruption(gap);
    const MapFailure run = steady(c, 20), small = c.on_scan(102.0, pose(2.25, 0, 0, 0));
    CHECK(before == MapFailure::none && run == MapFailure::none && small == MapFailure::none,
          "mapping goes on: gap before the first scan, 1 m/s, a step of 0.25 m too much");
  }
  {
    MappingCheck a, b, c, d, e;
    for (MappingCheck *m : {&a, &b, &c, &d, &e}) steady(*m, 20);  // the last one at 101.9 s, 1.9 m
    const MapFailure jump = a.on_scan(102.0, pose(2.0, 0.4, 0, 0));
    const MapFailure ok = b.on_scan(102.5, pose(2.5, 0.5, 0, 0));  // 0.6 s: twice the limit
    const MapFailure late = c.on_scan(103.0, pose(3.0, 0, 0, 0)), back = d.on_scan(50, pose(2, 0, 0, 0));
    const MapFailure nan = e.on_scan(102.0, pose(NAN, 0, 0, 0));
    CHECK(jump == MapFailure::jump && ok == MapFailure::none && late == MapFailure::scan_gap && back == MapFailure::time_jump &&
              nan == MapFailure::jump,
          "mapping fails: 0.4 m aside (%s; not after 0.6 s), 1.1 s without a scan (%s), stamps back (%s), not a number (%s)",
          to_string(jump), to_string(late), to_string(back), to_string(nan));
  }
  {
    MappingCheck c;
    steady(c, 19);
    const MapFailure lost = c.on_interruption(gap);
    gap.gap = 0.24;
    const MapFailure two = c.on_interruption(gap);
    gap.gap = 0.18;
    const MapFailure kept = c.on_interruption(gap);
    CHECK(lost == MapFailure::imu_gap && two == MapFailure::imu_gap && kept == MapFailure::none && !c.without_imu(101.8) &&
              c.without_imu(102.0) && !c.without_imu(102.1),
          "1 s and 0.24 s without IMU: %s; 0.18 s: only the scan in it is left out", to_string(lost));
    gap.why = LocReason::time_jump;
    CHECK(c.on_interruption(gap) == MapFailure::time_jump, "IMU stamps that jump: time_jump");
  }
  // Out of a room into a corridor without an end: `open` keyframes in it, then the room again.
  for (const int open : {6, 14}) {
    BackendParams prm;
    prm.scans_per_keyframe = 1;
    prm.enable_local_ba = false;
    prm.enable_loop = false;
    prm.check_submap = 3;
    Backend backend(prm);
    int held = 0;
    for (int i = 0; i < 5 + open + 3; i++) {
      const bool room = i < 5 || i >= 5 + open;
      const Pose T = pose(2 + 0.3 * i, 1.5, 1.2, 0);
      backend.add_scan(100 + i, T, corridor_scan(T, 8000, 0.01, room));
      for (int w = 0; w < 500 && backend.stats().processed <= i && backend.stats().failure == MapFailure::none; w++)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      held = std::max(held, backend.stats().unconstrained);
    }
    const BackendStats mid = backend.stats();
    backend.finish("/tmp");
    const BackendStats s = backend.stats();
    PriorMap m = backend.snapshot(), back;
    std::string err;
    const bool io = save_map("/tmp/star_slam_selftest_failed", m, &err) && load_map("/tmp/star_slam_selftest_failed", &back, &err);
    if (open < prm.max_unconstrained)
      CHECK(s.failure == MapFailure::none && held >= open - 1 && mid.in_graph == s.keyframes && io && back.failure.empty(),
            "%d keyframes nothing holds along the corridor: up to %d wait, then all %d are in the map", open, held, s.in_graph);
    else
      CHECK(s.failure == MapFailure::unconstrained && s.in_graph < s.processed && s.in_graph <= 8 && io &&
                back.failure == "unconstrained" && back.failure_time == s.failure_time &&
                (int)back.keyframes.size() == s.in_graph,
            "%d in a row: %s at %.0f s, the map has the %d keyframes before", open, back.failure.c_str(), s.failure_time,
            s.in_graph);
  }
  // Failed for another reason: nothing is taken any more, the scans before stay.
  BackendParams prm;
  prm.scans_per_keyframe = 3;
  prm.enable_local_ba = false;
  Backend backend(prm);
  for (int i = 0; i < 20; i++) {
    if (i == 11) backend.fail(MapFailure::jump, 101.1);
    const Pose T = pose(2 + 0.15 * i, 2, 1.2, 0);
    backend.add_scan(100 + 0.1 * i, T, room_scan(T, 6000, 0.01));
  }
  backend.fail(MapFailure::imu_gap, 105);
  backend.finish("");
  const BackendStats s = backend.stats();
  CHECK(s.in_graph == 3 && s.failure == MapFailure::jump && s.failure_time == 101.1,
        "failed after 11 scans: %d keyframes of 3 scans in the map, reason %s", s.in_graph, to_string(s.failure));
}

static void test_gravity() {
  // A body turning about a tilted axis while it stands still: the specific force is -g in the
  // body frame. The odom frame is the body frame at the first pose, tilted by 20 deg.
  const Eigen::Vector3d g_level(0, 0, -9.81);
  const Eigen::Quaterniond tilt(Eigen::AngleAxisd(20 * M_PI / 180, Eigen::Vector3d(1, 1, 0).normalized()));
  GravityEstimator est;
  for (int i = 0; i <= 2000; i++) {  // 10 s at 200 Hz, poses at 10 Hz
    const double t = 0.005 * i;
    const Eigen::Quaterniond yaw(Eigen::AngleAxisd(0.6 * t, Eigen::Vector3d::UnitZ()));
    const Eigen::Quaterniond level_T_body = yaw * tilt;          // body attitude in a level frame
    const Eigen::Quaterniond odom_T_body = tilt.inverse() * level_T_body;  // odom = body at t = 0
    if (i % 20 == 0) est.add_pose(t, odom_T_body);
    est.add_imu(t, level_T_body.inverse() * -g_level);
  }
  const Gravity g = est.result();
  const Eigen::Vector3d truth = tilt.inverse() * g_level.normalized();  // down in the odom frame
  const double a = std::acos(std::min(1.0, g.down.dot(truth))) * 180 / M_PI;
  const double a0 = std::acos(std::min(1.0, g.down_init.dot(truth))) * 180 / M_PI;
  CHECK(a < 0.01 && a0 < 0.01 && std::fabs(g.mean_norm - 9.81) < 1e-3,
        "gravity in a tilted odom frame: %.4f deg (mean of %ld samples), %.4f deg (first %ld)", a, g.samples, a0,
        g.init_samples);

  // Started while walking: the first samples carry the step's acceleration.
  GravityEstimator walk;
  for (int i = 0; i <= 2000; i++) {
    const double t = 0.005 * i;
    if (i % 20 == 0) walk.add_pose(t, Eigen::Quaterniond::Identity());
    walk.add_imu(t, Eigen::Vector3d(4 * std::cos(2 * M_PI * t), 0, 9.81));
  }
  const Eigen::Vector3d down = -Eigen::Vector3d::UnitZ();
  const double w = std::acos(std::min(1.0, walk.result().best().dot(down))) * 180 / M_PI;
  const double w0 = std::acos(std::min(1.0, walk.result().down_init.dot(down))) * 180 / M_PI;
  CHECK(w < 0.1 && w0 > 5, "gravity of a start in motion: %.3f deg (first samples only: %.1f deg)", w, w0);
}

static void test_local_frame() {
  // The IMU is mounted turned and pitched on the body and the robot stands on a slope at the start; it
  // moves from the first second on. The odom frame is the IMU frame at the first scan.
  LocalFrameParams prm;
  prm.imu_T_body = pose(0.1, -0.05, -0.2, 90, 30);
  prm.start = Eigen::Vector3d(4, -2, 0.34);
  prm.start_yaw = 0.7;
  LocalFrame frame(prm);
  GravityEstimator est;
  const auto level_T_body = [](double t) { return pose(0.5 * std::max(0.0, t - 1), 0.1 * t, 0.3, 20 * t, 8); };
  const Pose level_T_odom = level_T_body(0) * prm.imu_T_body.inverse();
  double first = -1, trans = 0, rot = 0, point = 0;
  for (int i = 0; i <= 2000; i++) {
    const double t = 0.005 * i;
    const Pose level_T_imu = level_T_body(t) * prm.imu_T_body.inverse();
    const Pose odom_T_imu = level_T_odom.inverse() * level_T_imu;
    if (i % 20 == 0) {
      est.add_pose(t, Eigen::Quaterniond(odom_T_imu.linear()));
      if (frame.add_scan(t, odom_T_imu, est.result())) {
        if (first < 0) first = t;
        // The start pose has the wanted position and heading; roll and pitch are the slope's.
        const Pose local_T_level = pose(4, -2, 0.34, 0.7 * 180 / M_PI) *
                                   pose(level_T_body(0).translation().x(), level_T_body(0).translation().y(),
                                        level_T_body(0).translation().z(), 0).inverse();
        double dt, dr;
        error(frame.body(odom_T_imu), local_T_level * level_T_body(t), dt, dr);
        trans = std::max(trans, dt);
        rot = std::max(rot, dr);
        const Eigen::Vector3d p(3, 1, 0.5);  // fixed in the level frame
        point = std::max(point, (frame.imu(odom_T_imu) * (level_T_imu.inverse() * p) - local_T_level * p).norm());
      }
    }
    est.add_imu(t, level_T_imu.linear().transpose() * Eigen::Vector3d(0, 0, 9.81));
  }
  CHECK(std::fabs(first - 3.0) < 1e-6, "local frame: first pose after %.2f s", first);
  CHECK(trans < 2e-3 && rot < 0.02 && point < 2e-3, "local frame: body off by %.4f m, %.4f deg, a fixed point by %.4f m",
        trans, rot, point);
}

// Two parallel walls, floor and ceiling, open at both ends: nothing holds the pose along x. With
// `end`, a wall across at x = 0.
static Cloud::Ptr corridor_scan(const Pose &T, int n, double noise, bool end) {
  std::uniform_real_distribution<double> uni(0, 1);
  std::normal_distribution<double> gauss(0, noise);
  Cloud world;
  for (int i = 0; i < n; i++) {
    const double x = T.translation().x() + 40 * uni(rng) - 20, b = uni(rng);
    Eigen::Vector3d p;
    switch (i % (end ? 5 : 4)) {
      case 0: p = {x, 3 * b, 0}; break;
      case 1: p = {x, 3 * b, 3}; break;
      case 2: p = {x, 0, 3 * b}; break;
      case 3: p = {x, 3, 3 * b}; break;
      default: p = {0, 3 * uni(rng), 3 * b}; break;
    }
    p += Eigen::Vector3d(gauss(rng), gauss(rng), gauss(rng));
    world.push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
  }
  Cloud::Ptr body(new Cloud);
  pcl::transformPointCloud(world, *body, T.inverse().matrix().cast<float>());
  return body;
}

static void test_match_check() {
  const Pose A = pose(3, 3, 1.2, 20), B = pose(4, 3.5, 1.3, 35);
  const Observability room = observability(room_scan(A, 30000, 0.01), room_scan(B, 30000, 0.01), B.inverse() * A, 0.2, 0.2);
  int c = 0;
  const DegeneracyParams dp;
  const auto Cr = match_covariance(room, dp, 0.003, 0.03, &c);
  CHECK(c == 6 && std::fabs(std::sqrt(Cr(5, 5)) - 0.03) < 0.01,
        "room: %d of 6 directions held, eigenvalues trans %.3f %.3f %.3f rot %.3f %.3f %.3f", c, room.eig_trans[0],
        room.eig_trans[1], room.eig_trans[2], room.eig_rot[0], room.eig_rot[1], room.eig_rot[2]);
  const Pose P = pose(10, 1.5, 1.2, 25), Q = pose(11, 1.4, 1.2, 0);
  const Observability cor =
      observability(corridor_scan(P, 30000, 0.01, false), corridor_scan(Q, 30000, 0.01, false), Q.inverse() * P, 0.2, 0.2);
  const auto Cc = match_covariance(cor, dp, 0.003, 0.03, &c);
  const Eigen::Vector3d along = P.linear().transpose() * Eigen::Vector3d::UnitX(), across = P.linear().transpose() * Eigen::Vector3d::UnitY();
  const Eigen::Matrix3d Ct = Cc.bottomRightCorner<3, 3>();
  CHECK(c == 5 && std::sqrt(along.dot(Ct * along)) > 10 && std::sqrt(across.dot(Ct * across)) < 0.2,
        "corridor: %d of 6 held, sigma along it %.1f m, across %.3f m; eigenvalues trans %.4f %.3f %.3f rot %.3f %.3f %.3f", c,
        std::sqrt(along.dot(Ct * along)), std::sqrt(across.dot(Ct * across)), cor.eig_trans[0], cor.eig_trans[1],
        cor.eig_trans[2], cor.eig_rot[0], cor.eig_rot[1], cor.eig_rot[2]);
  // A pose graph with a match 1 m off along the corridor: the odometry holds that direction.
  PoseGraph g((PoseGraphParams()));
  g.add_start(0, P);
  g.add_prior(0, P, 0.003, 0.03);
  g.add_keyframe(1, P, Pose::Identity());
  Pose off = P;
  off.translation() += Eigen::Vector3d(1.0, 0.02, 0);
  g.add_prior(1, off, Cc, 3.55);
  g.update(2);
  const Eigen::Vector3d d = g.pose(1).translation() - P.translation();
  CHECK(std::fabs(d.x()) < 0.02, "a match 1 m off along the corridor moves the keyframe by %.4f m along, %.4f m across", d.x(), d.y());

  // Free space: the room seen in its own map, and in the map of a room whose wall is 3 m closer.
  auto conflict = [&](double sy) {
    Cloud map;
    pcl::transformPointCloud(*room_rays(B, 60000, 0.01, 1, sy), map, (A.inverse() * B).matrix().cast<float>());
    return free_space_conflict(*room_rays(A, 30000, 0.01), map, FreeSpaceParams());
  };
  const FreeSpace same = conflict(1), closer = conflict(5.0 / 8);
  CHECK(same.ratio < 0.05 && same.cells > 1000 && closer.ratio > 0.25,
        "free space: conflict %.3f (%d cells) in the right map, %.3f with one wall 3 m closer", same.ratio, same.cells, closer.ratio);
}

static void test_smoother() {
  CorrectionSmoother s;
  const Pose odom = pose(50, 0, 0, 10);
  Pose C = pose(1, 2, 0, 5);
  CHECK((s.update(0, C, odom).correction.matrix() - C.matrix()).norm() < 1e-12, "smoother: the first correction is taken as it is");
  // 0.2 m at the robot: 0.1 m/s, so 2 s in steps of at most 1 cm.
  Pose W = C * odom;
  W.translation().x() += 0.2;
  const Pose C2 = normalized(W * odom.inverse());
  double largest = 0;
  bool jump = false;
  Pose prev = C * odom;
  int steps = 0;
  for (int i = 1; i <= 30; i++) {
    const auto r = s.update(0.1 * i, C2, odom);
    const Pose now = r.correction * odom;
    largest = std::max(largest, (now.translation() - prev.translation()).norm());
    jump |= r.jump;
    prev = now;
    if ((now.translation() - W.translation()).norm() > 1e-6) steps = i;
  }
  CHECK(!jump && largest < 0.0101 && steps >= 18 && steps <= 20 && (prev.translation() - W.translation()).norm() < 1e-9,
        "smoother: 0.2 m fades in over %d scans, largest step %.4f m", steps + 1, largest);
  W.translation().y() += 1.0;
  const auto r = s.update(3.1, normalized(W * odom.inverse()), odom);
  CHECK(r.jump && std::fabs((r.moved * prev).translation().y() - W.translation().y()) < 1e-9 &&
            ((r.correction * odom).translation() - W.translation()).norm() < 1e-9,
        "smoother: 1 m is taken at once and reported as new_T_old");
}

static void test_bbs() {
  // The room as a map, tilted by a gravity direction of its own; small grid, compared with trying
  // every position and heading.
  PriorMap map;
  const Pose tilt = pose(1, 2, 3, 40, 12);  // map_T_room
  map.gravity.down = tilt.linear() * -Eigen::Vector3d::UnitZ();
  for (int i = 0; i < 4; i++) {
    MapKeyframe k;
    const Pose P = pose(3 + 2 * i, 3 + 0.3 * i, 1.2, 25 * i);
    k.pose = tilt * P;
    k.cloud = room_scan(P, 20000, 0.01);
    map.keyframes.push_back(k);
  }
  BbsParams prm;
  prm.position_radius = 4;
  prm.position_height = 0.5;
  prm.yaw_step_deg = 5;
  const BbsMap bbs(map, prm);
  const Pose truth = pose(6.2, 4.1, 1.3, 133);
  const Eigen::Matrix3d R = (tilt * pose(0, 0, 0, 20)).linear();  // right roll and pitch, wrong heading
  BbsStats st;
  const BbsCandidates c = bbs.search(room_scan(truth, 12000, 0.01), R, Eigen::Vector3d::Zero(), 0, &st);
  // The room turned by 180 deg looks almost the same at 0.5 m: the truth must be among the
  // candidates, which of them it is the refinement decides (test_localizer).
  double t = 1e9, r = 1e9;
  bool sorted = true;
  for (size_t i = 0; i < c.size(); i++) {
    double ti, ri;
    error(tilt * truth, c[i].map_T_body, ti, ri);
    if (ti < 0.9 && ri < 5 && ti < t) t = ti, r = ri;
    sorted = sorted && (i == 0 || c[i].score <= c[i - 1].score);
  }
  CHECK(t < 0.9 && sorted, "branch and bound: one of %zu candidates is %.2f m %.1f deg from the truth, best score %.3f, %ld nodes",
        c.size(), t, r, c.empty() ? 0 : c[0].score, st.nodes);
  // The bound: searching a small disc around each candidate must not find anything better than the
  // best of the whole search, and the disc around the best one must find the same score.
  double other = 0, same = 0;
  rng.seed(5);
  const Cloud::Ptr scan = room_scan(truth, 12000, 0.01);
  const BbsCandidates whole = bbs.search(scan, R, Eigen::Vector3d::Zero(), 0, nullptr);
  for (int x = 0; x < 12; x++)
    for (int y = 0; y < 8; y++) {
      const BbsCandidates l = bbs.search(scan, R, tilt * Eigen::Vector3d(x + 0.5, y + 0.5, 1.2), 0.8, nullptr);
      if (!l.empty()) other = std::max(other, l[0].score);
    }
  const BbsCandidates l = bbs.search(scan, R, whole[0].map_T_body.translation(), 1.0, nullptr);
  if (!l.empty()) same = l[0].score;
  CHECK(other <= whole[0].score + 1e-9 && std::fabs(same - whole[0].score) < 1e-9,
        "branch and bound: whole map %.3f, best of 96 small searches %.3f, around the best one %.3f", whole[0].score, other, same);
}

// The covariance of a localized pose, and `lost` when a direction is not held for too long.
static void test_loc_covariance() {
  const Pose P = pose(10, 1.5, 1.2, 25), Q = pose(11, 1.4, 1.2, 0);
  const Observability cor =
      observability(corridor_scan(P, 30000, 0.01, false), corridor_scan(Q, 30000, 0.01, false), Q.inverse() * P, 0.2, 0.2);
  const Observability room = observability(room_scan(pose(3, 3, 1.2, 20), 30000, 0.01), room_scan(pose(4, 3.5, 1.3, 35), 30000, 0.01),
                                           pose(4, 3.5, 1.3, 35).inverse() * pose(3, 3, 1.2, 20), 0.2, 0.2);
  const DegeneracyParams dp;
  const Eigen::Matrix<double, 6, 1> none = Eigen::Matrix<double, 6, 1>::Zero();
  LocCovariance c;
  Eigen::Vector3d dir;
  auto sigma = [&](double t) { return LocCovariance::largest(c.at(t, 0).bottomRightCorner<3, 3>(), &dir); };
  c.match(0, 0, P.linear(), room, dp, 0.003, 0.03, none);
  const double still = sigma(100);
  c.match(100, 0, P.linear(), cor, dp, 0.003, 0.03, none);
  c.match(102, 0, P.linear(), cor, dp, 0.003, 0.03, none);  // a second match that does not hold it changes nothing
  const double s0 = sigma(100), s4 = sigma(104);
  const double along = std::fabs(dir.x());
  const double across = std::sqrt(c.at(104, 0)(4, 4));
  c.match(104, 0, P.linear(), room, dp, 0.003, 0.03, none);
  const double after = sigma(104);
  CHECK(still < 0.05 && s0 < 0.2 && std::fabs(s4 - std::hypot(0.4, 0.03)) < 0.01 && along > 0.99 && across < 0.1 && after < 0.05,
        "sigma: %.3f m at rest after a full match, along a corridor %.3f m after 4 s (across %.3f), %.3f m once held again",
        still, s4, across, after);

  // A corridor whose end, the wall of a hall across it, is seen only from x < 8 m. FAST-LIO2 loses
  // 20 % of the way beyond. (With an end of the corridor's own width, 2.5 % of the points, places
  // further along fit almost as well: ambiguous, never localized.)
  auto hall_scan = [&](const Pose &T, int n, bool end) {
    Cloud::Ptr c = corridor_scan(T, n, 0.01, end);
    std::uniform_real_distribution<double> uni(0, 1);
    for (int i = 0; end && i < n / 3; i++) {
      const Eigen::Vector3d p = T.inverse() * Eigen::Vector3d(0.01 * uni(rng), -8 + 19 * uni(rng), 3 * uni(rng));
      c->push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
    }
    return c;
  };
  auto map = std::make_shared<PriorMap>();
  for (int i = 0; i < 12; i++) {
    MapKeyframe k;
    k.id = i;
    k.pose = pose(2 + 2 * i, 1.5, 1.2, 0);
    k.cloud = hall_scan(k.pose, 20000, true);
    map->keyframes.push_back(k);
  }
  LocalizerParams prm;
  prm.scans_per_keyframe = 2;
  prm.confirm_path = 1;  // the end is in view for 2 m only
  // Drives 1 m/s for 4 s with the end in view, `blind` seconds without, then `tail` s with it again,
  // in which the odometry slips `side` m sideways per scan.
  double tail = 2, side = 0;
  auto drive = [&](double blind, LocStats *st, double *peak, double *err, double *lost_at) {
    Localizer loc(prm, map, pose(4, 1.5, 1.2, 0));
    Pose est;
    double x = 4, ox = 0, oy = 0;
    *peak = 0;
    *lost_at = -1;
    for (int i = 0; i < (int)std::lround(10 * (4 + blind + tail)); i++) {
      const double t = 0.1 * i;
      const bool end = t < 4 || t >= 4 + blind;
      const Pose T = pose(x, 1.5, 1.2, 0), O = pose(ox, oy, 0, 0);
      loc.add_scan(t, O, hall_scan(T, 6000, end), &est);
      loc.wait_idle();
      *st = loc.stats();
      *peak = std::max(*peak, st->sigma_trans);
      if (st->state == LocState::lost && *lost_at < 0) *lost_at = t - 4;
      *err = ((est * O).translation() - T.translation()).norm();
      x += 0.1;
      ox += end ? 0.1 : 0.08;
      oy += t >= 4 + blind ? side : 0;
    }
  };
  LocStats st;
  double peak, err, lost_at;
  drive(3, &st, &peak, &err, &lost_at);
  CHECK(st.state == LocState::localized && st.lost == 0 && st.degenerate > 5 && peak > 0.15 && peak < 0.5 && err < 0.06,
        "3 s without the corridor's end: stays localized, sigma up to %.2f m, 0.6 m of slip corrected to %.3f m (%d degenerate matches)",
        peak, err, st.degenerate);
  drive(9, &st, &peak, &err, &lost_at);
  CHECK(st.lost == 1 && st.lost_degenerate == 1 && lost_at > 3.5 && lost_at < 6 && st.state == LocState::localized && err < 0.06,
        "9 s: lost after %.1f s, found again with the end in view, error %.3f m", lost_at, err);
  // Found again near the prediction, but every confirmation is 0.24 m further from it: the
  // prediction still counts then, not only for the search.
  prm.confirm_path = 2.5;
  tail = 3;
  side = 0.12;
  drive(9, &st, &peak, &err, &lost_at);
  CHECK(st.found > 0 && st.state == LocState::lost, "9 s, then confirmations that move away from the prediction: not localized (%d found)",
        st.found);
  prm.confirm_path = 1;
  tail = 2;
  side = 0;
  // The same corridor once more 5 m beside this one, turned by 180 deg: the scan fits both, only the
  // prediction tells them apart.
  auto beside = [&](const Pose &T) {
    map->keyframes.resize(12);
    for (int i = 0; i < 12; i++) {
      MapKeyframe k = map->keyframes[i];
      k.id = 12 + i;
      k.pose = T * k.pose;
      map->keyframes.push_back(k);
    }
  };
  beside(pose(34, 8, 0, 180));
  drive(9, &st, &peak, &err, &lost_at);
  CHECK(st.lost == 1 && st.state == LocState::localized && err < 0.06,
        "9 s, with the same corridor turned round beside it: found again in the right one, error %.3f m", err);
  // Not turned: they differ only across the corridor, which stays known when the sigma along it says
  // nothing any more.
  beside(pose(0, 5, 0, 0));
  prm.growth.max_sigma = 1;
  drive(9, &st, &peak, &err, &lost_at);
  CHECK(st.lost == 1 && st.state == LocState::localized && err < 0.06 && peak > 1,
        "9 s, with a parallel one beside it: found again in the right one, error %.3f m", err);
}

static void test_localizer() {
  // A map of the room from 8 keyframes; a second run along another path in the same room, whose
  // odom frame is the map frame moved by 1.5 m and turned by 30 deg. The initial guess (first
  // keyframe of the run) is the truth off by 0.3 m and 3 deg.
  auto map = std::make_shared<PriorMap>();
  for (int i = 0; i < 8; i++) {
    MapKeyframe k;
    k.id = i;
    k.t = i;
    k.pose = pose(2 + i, 2 + 0.4 * i, 1.2, 15 * i);
    k.cloud = room_scan(k.pose, 20000, 0.01);
    map->keyframes.push_back(k);
  }
  const Pose map_T_odom = pose(1.5, -0.5, 0.1, 30);
  LocalizerParams prm;
  prm.scans_per_keyframe = 2;
  const Pose first = pose(1.5, 2.5, 1.3, 0);  // truth of the run's first keyframe (i = 0 below)
  Localizer loc(prm, map, first * pose(0.2, 0.2, 0.1, 3));
  PoseVec truth;  // map_T_body
  Pose est = Pose::Identity();
  bool localized = false;
  for (int i = 0; i < 30; i++) {
    truth.push_back(pose(1.5 + 0.25 * i, 2.5 + 0.1 * i, 1.3, -1.5 * i));
    const Pose odom = map_T_odom.inverse() * truth[i];
    localized = loc.add_scan(10 + 0.1 * i, odom, room_scan(truth[i], 6000, 0.01), &est);
  }
  loc.finish("");
  const LocStats st = loc.stats();
  localized = loc.add_scan(13.0, map_T_odom.inverse() * truth.back(), room_scan(truth.back(), 6000, 0.01), &est);
  double t, r;
  error(map_T_odom, est, t, r);
  CHECK(localized && st.accepted >= 10 && t < 0.03 && r < 0.3,
        "localization in a prior map from a 0.3 m / 3 deg guess: %d / %d matches, map_T_odom error %.4f m %.3f deg",
        st.accepted, st.tried, t, r);
  // A guess 4 m and 120 deg off: found by the search (radius 5 m, all headings) and confirmed.
  Localizer far(prm, map, first * pose(3, -2.5, 0, 120));
  for (int i = 0; i < 30; i++)
    localized = far.add_scan(10 + 0.1 * i, map_T_odom.inverse() * truth[i], room_scan(truth[i], 6000, 0.01), &est);
  far.finish("");
  const LocStats sf = far.stats();
  localized = far.add_scan(13.0, map_T_odom.inverse() * truth.back(), room_scan(truth.back(), 6000, 0.01), &est);
  error(map_T_odom, est, t, r);
  CHECK(localized && sf.found >= 1 && t < 0.03 && r < 0.3,
        "search from a 4 m / 120 deg guess: %d of %d searches found, map_T_odom error %.4f m %.3f deg", sf.found,
        sf.searches, t, r);
  // Carried to another place of the map with the lidar covered, unnoticed by FAST-LIO2: lost, found by the search, and the
  // pose graph goes on there instead of being bent. With a 4 x 4 x 1 m block in a corner: the room
  // alone looks the same turned by 180 deg.
  auto with_block = [&](const Pose &T, int n) {
    std::uniform_real_distribution<double> uni(0, 1);
    Cloud::Ptr c = room_scan(T, n, 0.01);
    for (int i = 0; i < n / 4; i++) {
      const double a = 4 * uni(rng), b = uni(rng);
      const Eigen::Vector3d p = i % 3 == 0 ? Eigen::Vector3d(a, 4, b) : i % 3 == 1 ? Eigen::Vector3d(4, 4 + a, b)
                                                                                  : Eigen::Vector3d(a, 4 + 4 * b, 1);
      const Eigen::Vector3d q = T.inverse() * p;
      c->push_back(pcl::PointXYZ(q.x(), q.y(), q.z()));
    }
    return c;
  };
  auto block_map = std::make_shared<PriorMap>(*map);
  for (MapKeyframe &k : block_map->keyframes) k.cloud = with_block(k.pose, 20000);
  LocalizerParams near_prm = prm;
  near_prm.confirm_path = 1;  // 2.8 m of travel are left after it was put down
  Localizer moved(near_prm, block_map, first * pose(0.2, 0.2, 0.1, 3));
  const Pose shift = pose(8.5, 1.2, 0, 85);
  Pose there = Pose::Identity();
  Cloud::Ptr cover(new Cloud);
  for (int i = 0; i < 2000; i++) {
    const Eigen::Vector3f p = Eigen::Vector3f::Random().normalized() * 0.6f;
    cover->push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
  }
  for (int i = 0; i < 70; i++) {
    const Pose T = pose(1.5 + 0.1 * i, 2.5, 1.3, 0);
    there = i < 42 ? T : Pose(shift * pose(0.1 * (i - 42), 0, 1.3, 0));
    localized = moved.add_scan(10 + 0.1 * i, map_T_odom.inverse() * T, i < 15 || i >= 42 ? with_block(there, 6000) : cover, &est);
    moved.wait_idle();
  }
  const LocStats sm = moved.stats();
  error(there, est * map_T_odom.inverse() * pose(1.5 + 0.1 * 69, 2.5, 1.3, 0), t, r);
  CHECK(sm.lost == 1 && sm.lost_degenerate == 0 && sm.state == LocState::localized && t < 0.2 && r < 1,
        "carried: lost %d time(s), found again with an error of %.3f m %.3f deg", sm.lost, t, r);
  // A corridor without an end: the poses found there slide along it, so none may be taken.
  auto tube = std::make_shared<PriorMap>();
  for (int i = 0; i < 8; i++) {
    MapKeyframe k;
    k.id = i;
    k.pose = pose(10 + 2 * i, 1.5, 1.2, 0);
    k.cloud = corridor_scan(k.pose, 20000, 0.01, false);
    tube->keyframes.push_back(k);
  }
  Localizer slide(prm, tube, pose(12, 1.5, 1.2, 0), false);
  bool taken = false;
  for (int i = 0; i < 30; i++) {
    const Pose T = pose(12 + 0.25 * i, 1.5, 1.2, 0);
    taken |= slide.add_scan(10 + 0.1 * i, map_T_odom.inverse() * T, corridor_scan(T, 6000, 0.01, false), &est);
  }
  slide.finish("");
  CHECK(!taken && slide.stats().accepted == 0, "in a corridor without an end no position is taken (%d searches)",
        slide.stats().searches);
  // A map of another place (the room stretched to 1.6 x 0.6): nothing is accepted, nothing published.
  auto other = std::make_shared<PriorMap>(*map);
  for (MapKeyframe &k : other->keyframes) {
    k.pose.translation().x() *= 1.6;
    k.pose.translation().y() *= 0.6;
    k.cloud = room_rays(k.pose, 20000, 0.01, 1.6, 0.6);
  }
  // Its own seed, so the scans do not depend on the tests before. 20 seeds were tried (docs/map_localization.md 10.6).
  rng.seed(1);
  Localizer wrong(prm, other, first * pose(0.2, 0.2, 0.1, 3), false);
  bool any = false;
  for (int i = 0; i < 30; i++)
    any |= wrong.add_scan(10 + 0.1 * i, map_T_odom.inverse() * truth[i], room_rays(truth[i], 6000, 0.01), &est);
  wrong.finish("");
  const LocStats sw = wrong.stats();
  CHECK(!any && sw.accepted == 0, "in a map of another place nothing is accepted (%d searches, %d found)",
        sw.searches, sw.found);
}

// What keeps a wrong place from being taken (docs/false_localization_plan.md). `extended`: only the
// known failures.
static void test_false_localization(bool extended) {
  // The room with a block in one corner, mapped along its length; without the block it looks the
  // same turned by 180 deg about (6, 4).
  auto scan = [&](const Pose &T, int n, bool block) {
    std::uniform_real_distribution<double> uni(0, 1);
    Cloud::Ptr c = room_scan(T, n, 0.01);
    for (int i = 0; block && i < n / 4; i++) {
      const double a = 4 * uni(rng), b = uni(rng);
      const Eigen::Vector3d p = i % 3 == 0 ? Eigen::Vector3d(a, 4, b) : i % 3 == 1 ? Eigen::Vector3d(4, 4 + a, b)
                                                                                  : Eigen::Vector3d(a, 4 + 4 * b, 1);
      const Eigen::Vector3d q = T.inverse() * p;
      c->push_back(pcl::PointXYZ(q.x(), q.y(), q.z()));
    }
    return c;
  };
  auto map_of = [&](bool block, double to) {
    auto map = std::make_shared<PriorMap>();
    for (double x = 2; x <= to; x += 1) {
      MapKeyframe k;
      k.id = map->keyframes.size();
      k.pose = pose(x, 2.5, 1.2, 0);
      k.cloud = scan(k.pose, 20000, block);
      map->keyframes.push_back(k);
    }
    return map;
  };
  LocalizerParams prm;
  prm.scans_per_keyframe = 2;
  const Pose map_T_odom = pose(1.5, -0.5, 0.1, 30);
  // Drives `n` scans of 0.1 m from x = 1.5 (or along `at`), `cover`ed from scan `from` on; the scan at which it was
  // first localized and lost (-1: not), and the error of the last pose.
  Cloud::Ptr cover(new Cloud);
  for (int i = 0; i < 2000; i++) {
    const Eigen::Vector3f p = Eigen::Vector3f::Random().normalized() * 2.f;  // fits nothing
    cover->push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
  }
  struct Drive {
    int localized = -1, lost = -1;
    double err = -1;
    LocStats st;
  };
  auto drive = [&](const LocalizerParams &p, const std::shared_ptr<PriorMap> &map, const Pose &initial, bool given,
                   bool block, int n, int from, const std::function<double(int)> &at = nullptr) {
    Localizer loc(p, map, initial, given);
    Drive d;
    Pose est;
    for (int i = 0; i < n; i++) {
      const Pose T = pose(at ? at(i) : 1.5 + 0.1 * i, 2.5, 1.2, 0), O = map_T_odom.inverse() * T;
      loc.add_scan(0.1 * i, O, i < from ? scan(T, 6000, block) : cover, &est);
      loc.wait_idle();
      d.st = loc.stats();
      if (d.localized < 0 && d.st.state == LocState::localized) d.localized = i;
      if (d.lost < 0 && d.st.state == LocState::lost) d.lost = i;
      d.err = ((est * O).translation() - T.translation()).norm();
    }
    return d;
  };
  const Pose start = pose(1.5, 2.5, 1.2, 0), far = pose(10.5, 2.5, 1.2, 0);
  const auto map = map_of(true, 10);
  if (extended) {
    // Where the room turned round lies within the default 5 m of a wrong guess, that is taken.
    const Drive w = drive(prm, map, far, true, true, 20, 1000);
    KNOWN(w.localized >= 0 && w.err > 0.5,
          "a given guess 9 m off, default search radius %.0f m: localized after %d scans, %.1f m from the truth",
          prm.search_radius, w.localized, w.err);
    return;
  }
  const Drive a = drive(prm, map, start, true, true, 20, 1000);
  CHECK(a.localized >= 0 && a.localized < 15 && a.err < 0.05, "with a guess: localized after %.1f m, error %.3f m",
        0.1 * a.localized, a.err);
  const Drive b = drive(prm, map, far, false, true, 75, 1000);
  CHECK(b.localized > 49 && b.localized < 65 && b.err < 0.05,
        "without a guess: found 9 m from the map's start, localized after %.1f m, error %.3f m", 0.1 * b.localized, b.err);
  // To and fro over the same metre: the same view again and again is no confirmation, however long
  // the path. Then straight on.
  auto shuttle = [](int i) { return i < 120 ? 1.5 + 0.1 * std::abs((i + 10) % 20 - 10) : 1.5 + 0.1 * (i - 120); };
  const Drive s = drive(prm, map, far, false, true, 190, 1000, shuttle);
  CHECK(s.localized > 160 && s.localized < 185 && s.err < 0.05,
        "to and fro for 12 m, then straight on: localized %.1f m after that, error %.3f m", 0.1 * (s.localized - 120), s.err);
  // 5 m around the guess would include where the room turned round fits (0.93 of the points): with a
  // guess only what is near it is compared, so a wrong guess can be confirmed there.
  LocalizerParams near = prm;
  near.search_radius = 2;
  const Drive c = drive(near, map, far, true, true, 14, 1000);
  CHECK(c.st.guided && c.st.found == 0 && c.st.guess_searches >= 5 && c.localized < 0,
        "a given guess 9 m off: not searched elsewhere (%d searches)", c.st.guess_searches);
  // The room without the block fits turned round as well.
  const auto twin = map_of(false, 10);
  const Drive e = drive(prm, twin, start, false, false, 20, 1000);
  CHECK(e.st.found == 0 && e.localized < 0, "a room that looks the same turned round: not localized (%d searches)",
        e.st.searches);
  // A corridor whose plain end is all that holds the pose along it: further along, the scan fits
  // almost as well (0.975 of the points), but those places are refused as degenerate. They count.
  auto plain = std::make_shared<PriorMap>();
  for (int i = 0; i < 12; i++) {
    MapKeyframe k;
    k.id = i;
    k.pose = pose(2 + 2 * i, 1.5, 1.2, 0);
    k.cloud = corridor_scan(k.pose, 20000, 0.01, true);
    plain->keyframes.push_back(k);
  }
  Localizer end(prm, plain, pose(4, 1.5, 1.2, 0));
  Pose est;
  for (int i = 0; i < 12; i++) {
    const Pose T = pose(4 + 0.1 * i, 1.5, 1.2, 0);
    end.add_scan(0.1 * i, T, corridor_scan(T, 6000, 0.01, true), &est);
    end.wait_idle();
  }
  const LocStats h = end.stats();
  CHECK(h.searches >= 5 && h.found == 0, "refused places that fit as well count against the best one (%d searches, %d found)",
        h.searches, h.found);
  // A wall across it that is in view for the first and the last metres only: the stretch between, in
  // which nothing holds the pose along the corridor, does not count as confirmed.
  auto hall = [&](const Pose &T, int n, bool end) {
    Cloud::Ptr c = corridor_scan(T, n, 0.01, end);
    std::uniform_real_distribution<double> uni(0, 1);
    for (int i = 0; end && i < n / 3; i++) {
      const Eigen::Vector3d p = T.inverse() * Eigen::Vector3d(0.01 * uni(rng), -8 + 19 * uni(rng), 3 * uni(rng));
      c->push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
    }
    return c;
  };
  for (MapKeyframe &k : plain->keyframes) k.cloud = hall(k.pose, 20000, true);
  Localizer gap(prm, plain, pose(4, 1.5, 1.2, 0), false);
  double at = -1;
  for (int i = 0; i < 120 && at < 0; i++) {
    const Pose T = pose(4 + 0.1 * i, 1.5, 1.2, 0);
    gap.add_scan(0.1 * i, T, hall(T, 6000, i < 10 || i >= 60), &est);
    gap.wait_idle();
    if (gap.stats().state == LocState::localized) at = 0.1 * i;
  }
  // 1 m matched, 5 m not, then the 4 m that are missing.
  CHECK(at > 9.4 && at < 11, "matching for 1 m, then 5 m without a hold along the corridor: localized after %.1f m", at);
  // Covered soon after localizing, and after more than `probation_path`.
  const Drive f = drive(prm, map, start, true, true, 32, 20);
  LocalizerParams shorter = prm;
  shorter.probation_path = 0.5;
  const Drive g = drive(shorter, map, start, true, true, 50, 20);
  CHECK(f.lost > 20 && f.lost < 30 && g.lost > 38,
        "covered: lost after %.1f m soon after localizing, after %.1f m later on", 0.1 * (f.lost - 20), 0.1 * (g.lost - 20));
}

// Interrupted input (docs/localization_lifecycle_plan.md, first part).
static void test_interruptions() {
  {
    InputWatch w(0.5, 0.3, 100);
    CHECK(w.no_input(100.4) == LocReason::none && w.no_input(100.6) == LocReason::no_imu, "nothing arrives: %s after 0.5 s",
          to_string(w.no_input(100.6)));
    w.on_imu(7, 101);
    const LocReason a = w.no_input(101);
    w.on_lidar(101);
    const LocReason b = w.no_input(101);
    w.on_scan(101);
    CHECK(a == LocReason::no_lidar && b == LocReason::no_odometry && w.no_input(101.2) == LocReason::none,
          "without scans: %s, then %s", to_string(a), to_string(b));
    const InputWatch::Jump ok = w.on_imu(7.2, 101.2), gap = w.on_imu(8.2, 102.2);
    CHECK(ok.why == LocReason::none && gap.why == LocReason::imu_gap && gap.from == 7.2 && std::fabs(gap.gap - 1) < 1e-9,
          "an IMU gap of %.1f s", gap.gap);
    const InputWatch::Jump late = w.on_imu(8.205, 105), old = w.on_imu(8.1, 105);  // late or out of order only
    const InputWatch::Jump ahead = w.on_imu(1008, 105.1), back = w.on_imu(9, 105.2), next = w.on_imu(9.1, 105.3);
    CHECK(late.why == LocReason::none && old.why == LocReason::none && ahead.why == LocReason::time_jump && ahead.from == 8.205 &&
              ahead.gap < 0.2 && back.why == LocReason::time_jump && next.why == LocReason::none,
          "stamps 1000 s ahead and back again: %s, %s", to_string(ahead.why), to_string(back.why));
    const InputWatch::Jump pause = w.on_imu(39.1, 135.3);
    CHECK(pause.why == LocReason::imu_gap && std::fabs(pause.gap - 30) < 1e-9, "30 s without IMU: a gap, no jump of the clock");
  }
  // The room with a block in one corner, as in test_false_localization.
  auto scan = [&](const Pose &T, int n) {
    std::uniform_real_distribution<double> uni(0, 1);
    Cloud::Ptr c = room_scan(T, n, 0.01);
    for (int i = 0; i < n / 4; i++) {
      const double a = 4 * uni(rng), b = uni(rng);
      const Eigen::Vector3d p = i % 3 == 0 ? Eigen::Vector3d(a, 4, b) : i % 3 == 1 ? Eigen::Vector3d(4, 4 + a, b)
                                                                                  : Eigen::Vector3d(a, 4 + 4 * b, 1);
      const Eigen::Vector3d q = T.inverse() * p;
      c->push_back(pcl::PointXYZ(q.x(), q.y(), q.z()));
    }
    return c;
  };
  auto map = std::make_shared<PriorMap>();
  for (double x = 2; x <= 10; x += 1) {
    MapKeyframe k;
    k.id = map->keyframes.size();
    k.pose = pose(x, 2.5, 1.2, 0);
    k.cloud = scan(k.pose, 20000);
    map->keyframes.push_back(k);
  }
  LocalizerParams prm;
  prm.scans_per_keyframe = 2;
  prm.probation_path = 1;
  const Pose map_T_odom = pose(1.5, -0.5, 0.1, 30), start = pose(1.5, 2.5, 1.2, 0);
  // Drives 1 m/s for 3 s, then something happens for `gap` s and it stands for 4 s more. `jump`: the
  // odometry is off by that much then, in the body frame. States by scan after the gap.
  struct Run {
    LocState before, during;
    std::vector<LocState> after;
    LocStats st;
    double err;
    bool held = false;  // only the scans that ended in the gap are to be left out
    int localized() const {
      for (size_t i = 0; i < after.size(); i++)
        if (after[i] == LocState::localized) return i;
      return -1;
    }
  };
  auto run = [&](const LocalizerParams &p, double gap, LocReason why, const Pose &jump, double speed = 1) {
    Localizer loc(p, map, start);
    Run r;
    Pose est, T, O;
    for (int i = 0; i < 30; i++) {
      T = pose(1.5 + 0.1 * i, 2.5, 1.2, 0);
      loc.add_scan(0.1 * i, map_T_odom.inverse() * T, scan(T, 6000), &est);
      loc.wait_idle();
    }
    r.before = loc.stats().state;
    if (why == LocReason::imu_gap || why == LocReason::time_jump)
      loc.odometry_jumped(2.9, gap, why);
    else if (why != LocReason::none)
      loc.input_stopped(why);
    r.during = loc.stats().state;
    r.held = !loc.without_imu(2.9) && loc.without_imu(2.9 + 0.5 * gap) && !loc.without_imu(3 + gap);
    T = T * pose(std::min(3.0, speed * gap), 0, 0, 0);
    O = map_T_odom.inverse() * T * jump;
    for (int i = 0; i < 40; i++) {
      loc.add_scan(2.9 + gap + 0.1 * (i + 1), O, scan(T, 6000), &est);
      loc.wait_idle();
      r.after.push_back(loc.stats().state);
    }
    r.st = loc.stats();
    r.err = ((est * O).translation() - T.translation()).norm();
    return r;
  };
  const Pose none = Pose::Identity(), off = pose(3, -2, 0.3, 70);
  const Run a = run(prm, 0, LocReason::no_odometry, none);
  CHECK(a.before == LocState::localized && a.during == LocState::stale && a.localized() == 0 && a.st.interruptions == 0,
        "scans late, none missing: %s, then localized with the next one", to_string(a.during));
  const Run b = run(prm, 3, LocReason::no_lidar, none);
  CHECK(b.during == LocState::stale && b.after[0] == LocState::stale && b.localized() > 0 && b.localized() < 4 && b.st.lost == 0 &&
            b.err < 0.05,
        "3 s without lidar: stale, localized again after %d scans with one match, error %.3f m", b.localized() + 1, b.err);
  // FAST-LIO2 1.5 m and 40 deg off after the gap: not taken, and not found near the last pose only.
  const Run c = run(prm, 3, LocReason::no_lidar, pose(1.5, 0, 0, 40));
  CHECK(c.after[0] == LocState::stale && c.st.lost == 1 && c.localized() < 0, "the same, 40 deg off afterwards: %s",
        to_string(c.st.state));
  const Run d = run(prm, 0.5, LocReason::imu_gap, off);
  CHECK(d.during == LocState::stale && d.after[0] == LocState::lost && d.localized() > 0 && d.localized() < 12 && d.st.lost == 1 &&
            d.err < 0.05,
        "0.5 s without IMU, 3.6 m and 70 deg off: lost, found again standing after %d scans, error %.3f m", d.localized() + 1, d.err);
  CHECK(d.held && !b.held, "scans that end in the IMU gap are left out");
  LocalizerParams on = prm;
  on.restart_gap = 100;
  const Run e = run(on, 12, LocReason::imu_gap, off, 0.2);
  CHECK(e.after[0] == LocState::lost && e.st.found > 0 && e.localized() < 0, "12 s without: found (%d times), not localized standing",
        e.st.found);
  // Longer than `restart_gap`, or a jump of the clock: `lost` for good, although the odometry is right.
  for (const LocReason why : {LocReason::imu_gap, LocReason::time_jump}) {
    const Run g = run(prm, why == LocReason::imu_gap ? 3 : 0.1, why, none);
    CHECK(g.during == LocState::lost && g.after[0] == LocState::lost && g.localized() < 0 && g.st.restart_needed && g.st.reason == why && g.st.searches == a.st.searches &&
              g.st.sigma_trans >= prm.growth.max_sigma,
          "%s: lost for good, no searches, sigma %.0f m", to_string(why), g.st.sigma_trans);
  }
  CHECK(!a.st.restart_needed && !d.st.restart_needed, "a gap of 0.5 s: goes on");
  {
    // Before FAST-LIO2's first scan nothing can be wrong yet; afterwards no guess is taken.
    Localizer loc(prm, map, start);
    Pose est;
    loc.odometry_jumped(-3, 2.9, LocReason::imu_gap);
    for (int i = 0; i < 30; i++) {
      const Pose T = pose(1.5 + 0.1 * i, 2.5, 1.2, 0);
      loc.add_scan(0.1 * i, map_T_odom.inverse() * T, scan(T, 6000), &est);
      loc.wait_idle();
    }
    const LocStats s = loc.stats();
    loc.odometry_failed(LocReason::time_jump);
    CHECK(s.state == LocState::localized && s.interruptions == 0 && !loc.set_guess(map_T_odom) && loc.stats().state == LocState::lost,
          "an IMU gap before the first scan does not matter; no guess is taken once a restart is needed");
  }
  LocalizerParams fresh = prm;
  fresh.probation_path = 15;
  const Run f = run(fresh, 0.5, LocReason::imu_gap, off);
  CHECK(f.after[0] == LocState::lost && f.st.found > 0 && f.localized() < 0, "0.5 s, soon after localizing: not localized standing");
  // Not noticed by anybody: the matches are good, but correct the prediction by 13 deg.
  {
    LocalizerParams shorter = prm;
    shorter.confirm_path = 2;  // the room is not longer
    Localizer loc(shorter, map, start);
    Pose est;
    int lost = -1, shifted = 0;
    double err = 0;
    for (int i = 0; i < 90; i++) {
      const Pose T = pose(1.5 + 0.1 * i, 2.5, 1.2, 0), J = pose(4.5, 2.5, 1.2, 13) * pose(4.5, 2.5, 1.2, 0).inverse();
      const Pose O = map_T_odom.inverse() * (i < 30 ? T : Pose(J * T));
      loc.add_scan(0.1 * i, O, scan(T, 6000), &est);
      loc.wait_idle();
      const LocStats st = loc.stats();
      if (st.state == LocState::lost && lost < 0) lost = i, shifted = st.reason == LocReason::shifted;
      err = ((est * O).translation() - T.translation()).norm();
    }
    CHECK(lost > 30 && lost < 40 && shifted && loc.stats().state == LocState::localized && err < 0.05,
          "13 deg off, unnoticed: lost after %d scans, found again, error %.3f m", lost - 29, err);
  }
  // Registrations slower than the keyframes: lost by the keyframes that came in, not by those processed.
  {
    Cloud::Ptr cover(new Cloud);
    for (int i = 0; i < 6000; i++) {
      const Eigen::Vector3f p = Eigen::Vector3f::Random().normalized() * 2.f;
      cover->push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
    }
    Localizer loc(prm, map, start);
    Pose est;
    for (int i = 0; i < 60; i++) {
      const Pose T = pose(1.5 + 0.1 * i, 2.5, 1.2, 0);
      loc.add_scan(0.1 * i, map_T_odom.inverse() * T, i < 30 ? scan(T, 6000) : cover, &est);
      if (i < 30) loc.wait_idle();
    }
    LocStats st;
    for (int i = 0; i < 5000 && (st = loc.stats()).state != LocState::lost; i++) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    CHECK(st.state == LocState::lost && st.misses < prm.lost_after, "covered, keyframes waiting: lost after %d misses, %d waiting",
          st.misses, st.queue);
  }
}

// A map of another place under many random seeds (test_localizer has one): before the rules of
// docs/false_localization_plan.md 6 of 20 accepted a wrong pose.
static void test_other_place() {
  rng.seed(1);
  std::shared_ptr<PriorMap> other = std::make_shared<PriorMap>();
  for (int i = 0; i < 8; i++) {
    MapKeyframe k;
    k.id = i;
    k.t = i;
    k.pose = pose(1.6 * (2 + i), 0.6 * (2 + 0.4 * i), 1.2, 15 * i);
    k.cloud = room_rays(k.pose, 20000, 0.01, 1.6, 0.6);
    other->keyframes.push_back(k);
  }
  LocalizerParams prm;
  prm.scans_per_keyframe = 2;
  const Pose map_T_odom = pose(1.5, -0.5, 0.1, 30);
  for (int seed = 1; seed <= 20; seed++) {
    rng.seed(seed);
    Localizer loc(prm, other, Pose::Identity(), false);
    Pose est;
    bool any = false;
    for (int i = 0; i < 30; i++) {
      const Pose T = pose(1.5 + 0.25 * i, 2.5 + 0.1 * i, 1.3, -1.5 * i);
      any |= loc.add_scan(10 + 0.1 * i, map_T_odom.inverse() * T, room_rays(T, 6000, 0.01), &est);
      loc.wait_idle();  // every keyframe is searched, whatever the machine's speed
    }
    const LocStats st = loc.stats();
    CHECK(!any && st.accepted == 0 && st.searches > 0, "map of another place, seed %d: nothing accepted (%d searches, %d found)",
          seed, st.searches, st.found);
  }
}

int main(int argc, char **argv) {
  if (argc > 1) {
    if (argc > 2 || std::string(argv[1]) != "extended") {
      fprintf(stderr, "usage: %s [extended]\n", argv[0]);
      return 2;
    }
    test_other_place();
    test_false_localization(true);
    printf(failures ? "\n%d check(s) FAILED\n" : "\nall checks passed\n", failures);
    return failures ? 1 : 0;
  }
  test_local_ba();
  test_loop();
  test_pose_graph();
  test_backend();
  test_gravity();
  test_local_frame();
  test_match_check();
  test_loop_degeneracy();
  test_mapping_failure();
  test_smoother();
  test_bbs();
  test_localizer();
  test_false_localization(false);
  test_interruptions();
  test_loc_covariance();
  printf(failures ? "\n%d check(s) FAILED\n" : "\nall checks passed\n", failures);
  return failures ? 1 : 0;
}
