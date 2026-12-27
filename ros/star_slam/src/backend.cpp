#include "star_slam/backend.h"

#include <chrono>
#include <cmath>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <unordered_map>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>

namespace star_slam {

namespace {
double now_ms() {
  using namespace std::chrono;
  return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}
void write_pose(std::ostream &f, const Pose &T) {
  const Eigen::Quaterniond q(T.linear());
  const Eigen::Vector3d &p = T.translation();
  f << p.x() << ' ' << p.y() << ' ' << p.z() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w();
}
}  // namespace

Backend::Backend(const BackendParams &params)
    : prm_(params), graph_(params.graph), group_cloud_(new Cloud) {
  thread_ = std::thread(&Backend::worker, this);
}

Backend::~Backend() {
  {
    std::lock_guard<std::mutex> lk(mu_);
    stop_ = true;
  }
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
}

Pose Backend::add_scan(double stamp, const Pose &odom, const Cloud::ConstPtr &body_cloud) {
  std::lock_guard<std::mutex> lk(mu_);
  if (failure_ != MapFailure::none) return correction_ * odom;
  scans_.push_back({stamp, odom, -1});
  const int id = scans_.size() - 1;
  const Pose &ref = group_scans_.empty() ? odom : scans_[group_scans_.front()].odom;
  Cloud tmp;
  pcl::transformPointCloud(*body_cloud, tmp, (ref.inverse() * odom).matrix().cast<float>());
  *group_cloud_ += tmp;
  group_scans_.push_back(id);
  if ((int)group_scans_.size() >= prm_.scans_per_keyframe) close_group();
  return correction_ * odom;
}

void Backend::fail(MapFailure why, double stamp) {
  std::lock_guard<std::mutex> lk(mu_);
  set_failure(why, stamp);
}

void Backend::set_failure(MapFailure why, double stamp) {
  if (failure_ != MapFailure::none) return;
  failure_ = why;
  failure_time_ = stamp;
  group_scans_.clear();
  group_cloud_.reset(new Cloud);
  if (why == MapFailure::unconstrained) queue_.clear();
}

void Backend::close_group() {
  if (group_scans_.empty()) return;
  const Scan &first = scans_[group_scans_.front()];
  bool make_kf = kfs_.empty();
  if (!make_kf) {
    const Pose d = kfs_.back().odom.inverse() * first.odom;
    make_kf = d.translation().norm() >= prm_.keyframe_min_trans ||
              Eigen::AngleAxisd(d.linear()).angle() * 180.0 / M_PI >= prm_.keyframe_min_rot_deg;
  }
  if (make_kf) {
    Keyframe kf;
    kf.t = first.t;
    kf.odom = first.odom;
    kf.local = first.odom;
    kf.world = first.odom;
    kf.cloud.reset(new Cloud);
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setLeafSize(prm_.keyframe_downsample, prm_.keyframe_downsample, prm_.keyframe_downsample);
    vg.setInputCloud(group_cloud_);
    vg.filter(*kf.cloud);
    kf.scans = group_scans_.size();
    kfs_.push_back(kf);
    queue_.emplace_back((int)kfs_.size() - 1, now_ms());
    cv_.notify_one();
  } else {
    kfs_.back().scans += group_scans_.size();
  }
  const int k = kfs_.size() - 1;
  for (int i : group_scans_) scans_[i].kf = k;
  group_scans_.clear();
  group_cloud_.reset(new Cloud);
}

void Backend::worker() {
  for (;;) {
    int k;
    double queued;
    {
      std::unique_lock<std::mutex> lk(mu_);
      busy_ = false;
      idle_cv_.notify_all();
      cv_.wait(lk, [&] { return stop_ || !queue_.empty(); });
      if (queue_.empty()) return;
      k = queue_.front().first;
      queued = queue_.front().second;
      queue_.pop_front();
      busy_ = true;
    }
    Timing tm{};
    tm.kf = k;
    tm.queue_ms = now_ms() - queued;
    const double t0 = now_ms();
    process(k);
    Timing &done = timing_.back();
    done.queue_ms = tm.queue_ms;
    done.total_ms = now_ms() - t0;
    std::lock_guard<std::mutex> lk(mu_);
    last_ms_ = done.total_ms;
  }
}

void Backend::process(int k) {
  Timing tm{};
  tm.kf = k;
  Keyframe *kf;
  {
    std::lock_guard<std::mutex> lk(mu_);  // kfs_ may be appended concurrently
    kf = &kfs_[k];
  }
  tm.stamp = kf->t;
  if (k > 0) {
    std::lock_guard<std::mutex> lk(mu_);
    kf->local = normalized(kfs_[k - 1].local * kfs_[k - 1].odom.inverse() * kf->odom);
  }

  const int first = std::max(0, k - prm_.window + 1);
  tm.window = k - first + 1;
  if (prm_.enable_local_ba && tm.window >= 3) {
    std::vector<Cloud::ConstPtr> clouds;
    PoseVec poses, odom;
    std::vector<int> ids;
    {
      std::lock_guard<std::mutex> lk(mu_);
      // Fixed part: older keyframes closest to the newest one (they tie the window to the map
      // built so far, also when coming back to a place), then the oldest keyframe of the window.
      std::vector<std::pair<double, int>> near;
      for (int j = 0; j < first; j++) {
        const double d = (kfs_[j].local.translation() - kf->local.translation()).norm();
        if (d < prm_.neighbor_radius) near.emplace_back(d, j);
      }
      std::sort(near.begin(), near.end());
      if ((int)near.size() > prm_.fixed_neighbors) near.resize(prm_.fixed_neighbors);
      for (const auto &dj : near) ids.push_back(dj.second);
      // The keyframes just before the window: memory along the path, without the old passes
      // through the same place that the nearest-keyframe rule brings in.
      for (int j = std::max(0, first - prm_.fixed_preceding); j < first; j++) ids.push_back(j);
      std::sort(ids.begin(), ids.end());
      ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
      tm.fixed = ids.size() + 1;
      for (int i = first; i <= k; i++) ids.push_back(i);
      for (int i : ids) {
        clouds.push_back(kfs_[i].cloud);
        poses.push_back(kfs_[i].local);
        odom.push_back(kfs_[i].odom);
      }
    }
    const double t0 = now_ms();
    tm.ba = local_ba(clouds, poses, tm.fixed, odom, prm_.ba);
    tm.ba_ms = now_ms() - t0;
    if (tm.ba.optimized) {
      std::lock_guard<std::mutex> lk(mu_);
      for (size_t i = tm.fixed; i < ids.size(); i++) kfs_[ids[i]].local = poses[i];
    }
  }
  tm.min_eig_trans = -1;
  if (prm_.max_unconstrained > 0) {
    tm.min_eig_trans = k > 0 ? weakest_translation(k) : 1;
    std::lock_guard<std::mutex> lk(mu_);
    if (tm.min_eig_trans >= prm_.check_none_trans) held_last_ = k;
    else if (k - held_last_ >= prm_.max_unconstrained) set_failure(MapFailure::unconstrained, kf->t);
  }
  {
    std::lock_guard<std::mutex> lk(mu_);  // read by stats()
    processed_ = k + 1;
  }

  // The first keyframe of the next window is held fixed there, so it and everything older
  // will not change any more: hand them to the pose graph.
  int final_last = prm_.enable_local_ba ? k - prm_.window + 2 : k;
  if (prm_.max_unconstrained > 0) final_last = std::min(final_last, held_last_);
  const int g0 = graph_n_;
  finalize_until(final_last);
  if (prm_.enable_loop) {
    const double t0 = now_ms();
    for (int f = g0; f < graph_n_; f++)
      if (f % prm_.loop.every_n_keyframes == 0) try_loop(f, tm);
    tm.loop_ms = now_ms() - t0;
  }
  refresh_correction();
  timing_.push_back(tm);
}

void Backend::finalize_until(int last) {
  std::lock_guard<std::mutex> lk(mu_);
  bool added = false;
  for (; graph_n_ <= last && graph_n_ < processed_; graph_n_++) {
    const int f = graph_n_;
    Keyframe &kf = kfs_[f];
    if (f == 0) {
      graph_.add_keyframe(0, kf.local, Pose::Identity());
    } else {
      const Pose rel = normalized(kfs_[f - 1].local.inverse() * kf.local);
      graph_.add_keyframe(f, kfs_[f - 1].world * rel, rel);
    }
    graph_.update();
    kf.world = normalized(graph_.pose(f));
    kf.in_graph = true;
    added = true;
  }
  (void)added;
}

double Backend::weakest_translation(int k) const {
  Cloud::Ptr src, tgt;
  Pose guess;
  {
    std::lock_guard<std::mutex> lk(mu_);
    src = kfs_[k].cloud;
    tgt = submap(k - 1, std::max(0, k - prm_.check_submap), k - 1);
    guess = kfs_[k - 1].local.inverse() * kfs_[k].local;
  }
  return observability(src, tgt, guess, prm_.loop.downsample, prm_.loop.inlier_distance).eig_trans.minCoeff();
}

Cloud::Ptr Backend::submap(int center, int lo, int hi) const {
  Cloud::Ptr out(new Cloud);
  const Pose inv = kfs_[center].local.inverse();
  for (int i = lo; i <= hi; i++) {
    Cloud tmp;
    pcl::transformPointCloud(*kfs_[i].cloud, tmp, (inv * kfs_[i].local).matrix().cast<float>());
    *out += tmp;
  }
  return out;
}

void Backend::try_loop(int f, Timing &) {
  int best = -1;
  double best_d = prm_.loop.search_radius;
  Cloud::Ptr src, tgt;
  Pose guess;
  {
    std::lock_guard<std::mutex> lk(mu_);
    const Keyframe &kf = kfs_[f];
    for (int j = 0; j < f; j++) {
      if (kf.t - kfs_[j].t < prm_.loop.min_time_gap) break;
      const double d = (kfs_[j].world.translation() - kf.world.translation()).norm();
      if (d < best_d) {
        best_d = d;
        best = j;
      }
    }
    if (best < 0) return;
    const int h = prm_.loop.submap_half_width;
    src = submap(f, std::max(0, f - h), std::min(processed_ - 1, f + h));
    tgt = submap(best, std::max(0, best - h), std::min(f - 1, best + h));
    guess = kfs_[best].world.inverse() * kf.world;
  }
  const double t0 = now_ms();
  LoopLog log{best, f, 0, verify_loop(src, tgt, guess, prm_.loop), Observability(), 0};
  if (log.r.accepted) {
    log.obs = observability(src, tgt, log.r.target_T_source, prm_.loop.downsample, prm_.loop.inlier_distance);
    match_covariance(log.obs, prm_.loop_degeneracy, 1, 1, &log.constrained);
  }
  log.wall_ms = now_ms() - t0;
  if (log.used()) {
    std::lock_guard<std::mutex> lk(mu_);
    graph_.add_loop(best, f, log.r.target_T_source);
    graph_.update(5);
    for (int i = 0; i < graph_n_; i++) kfs_[i].world = normalized(graph_.pose(i));
    loops_accepted_++;
  }
  std::lock_guard<std::mutex> lk(mu_);
  loop_log_.push_back(log);
}

void Backend::refresh_correction() {
  std::lock_guard<std::mutex> lk(mu_);
  if (processed_ == 0) return;
  const Keyframe &newest = kfs_[processed_ - 1];
  Pose world = newest.local;
  if (graph_n_ > 0) {
    const Keyframe &g = kfs_[graph_n_ - 1];
    world = g.world * g.local.inverse() * newest.local;
  }
  correction_ = normalized(world * newest.odom.inverse());
}

void Backend::finish(const std::string &out_dir) {
  {
    std::unique_lock<std::mutex> lk(mu_);
    close_group();
    idle_cv_.wait(lk, [&] { return queue_.empty() && !busy_; });
  }
  const int g0 = graph_n_;
  finalize_until(failure_ == MapFailure::none ? processed_ - 1 : std::min(processed_ - 1, held_last_));
  if (prm_.enable_loop) {
    Timing tm{};
    for (int f = g0; f < graph_n_; f++)
      if (f % prm_.loop.every_n_keyframes == 0) try_loop(f, tm);
  }
  refresh_correction();
  if (out_dir.empty()) return;

  std::lock_guard<std::mutex> lk(mu_);
  std::ofstream f(out_dir + "/scan_poses.txt");
  f << "# t x y z qx qy qz qw keyframe   (pose after pose-graph optimisation)\n" << std::setprecision(15);
  for (const Scan &s : scans_) {
    if (s.kf < 0 || !kfs_[s.kf].in_graph) continue;
    const Keyframe &kf = kfs_[s.kf];
    f << s.t << ' ';
    write_pose(f, kf.world * kf.odom.inverse() * s.odom);
    f << ' ' << s.kf << '\n';
  }
  std::ofstream fl(out_dir + "/scan_poses_local.txt");
  fl << "# t x y z qx qy qz qw keyframe   (pose after local mapping only)\n" << std::setprecision(15);
  for (const Scan &s : scans_) {
    if (s.kf < 0 || !kfs_[s.kf].in_graph) continue;
    const Keyframe &kf = kfs_[s.kf];
    fl << s.t << ' ';
    write_pose(fl, kf.local * kf.odom.inverse() * s.odom);
    fl << ' ' << s.kf << '\n';
  }
  std::ofstream fk(out_dir + "/keyframes.txt");
  fk << "# id t scans points | odom pose | local pose | world pose   (x y z qx qy qz qw)\n" << std::setprecision(15);
  for (int i = 0; i < graph_n_; i++) {
    const Keyframe &kf = kfs_[i];
    fk << i << ' ' << kf.t << ' ' << kf.scans << ' ' << kf.cloud->size() << ' ';
    write_pose(fk, kf.odom); fk << ' ';
    write_pose(fk, kf.local); fk << ' ';
    write_pose(fk, kf.world); fk << '\n';
  }
  std::ofstream fo(out_dir + "/loops.txt");
  fo << "# from to accepted converged inlier_ratio inlier_rmse correction_trans correction_rot_deg wall_ms | from_T_to | constrained eig_trans(3) eig_rot(3)\n"
     << std::setprecision(9);
  for (const LoopLog &l : loop_log_) {
    fo << l.from << ' ' << l.to << ' ' << l.used() << ' ' << l.r.converged << ' ' << l.r.inlier_ratio << ' '
       << l.r.inlier_rmse << ' ' << l.r.correction_trans << ' ' << l.r.correction_rot_deg << ' ' << l.wall_ms << ' ';
    write_pose(fo, l.r.target_T_source);
    fo << ' ' << l.constrained << ' ' << l.obs.eig_trans.transpose() << ' ' << l.obs.eig_rot.transpose() << '\n';
  }
  std::ofstream ft(out_dir + "/timing.csv");
  ft << "keyframe,stamp,window,fixed,queue_ms,ba_ms,loop_ms,total_ms,ba_optimized,planes,min_planes_per_frame,"
        "iterations,accepted_steps,residual_before,residual_after,mean_gain_ratio,point_sigma,prior_after,"
        "min_eig_trans\n" << std::setprecision(12);
  for (const Timing &t : timing_)
    ft << t.kf << ',' << t.stamp << ',' << t.window << ',' << t.fixed << ',' << t.queue_ms << ',' << t.ba_ms << ',' << t.loop_ms << ','
       << t.total_ms << ',' << t.ba.optimized << ',' << t.ba.planes << ',' << t.ba.min_planes_per_frame << ','
       << t.ba.iterations << ',' << t.ba.accepted_steps << ',' << t.ba.residual_before << ','
       << t.ba.residual_after << ',' << t.ba.mean_gain_ratio << ',' << t.ba.point_sigma << ',' << t.ba.prior_after << ','
       << t.min_eig_trans << '\n';
}

size_t Backend::write_map(const std::string &path, double voxel) const {
  struct Sum {
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    int n = 0;
  };
  // A hash of voxel indices rather than pcl::VoxelGrid, whose int32 index overflows (and then
  // does not filter) for maps of more than about 130 m on each side at 0.1 m.
  struct Hash {
    size_t operator()(const Eigen::Vector3i &v) const {
      return (size_t(v.x()) * 73856093u) ^ (size_t(v.y()) * 19349663u) ^ (size_t(v.z()) * 83492791u);
    }
  };
  struct Eq {
    bool operator()(const Eigen::Vector3i &a, const Eigen::Vector3i &b) const { return a == b; }
  };
  std::unordered_map<Eigen::Vector3i, Sum, Hash, Eq> grid;
  {
    std::lock_guard<std::mutex> lk(mu_);
    for (const Keyframe &kf : kfs_) {
      if (!kf.in_graph) continue;
      const Eigen::Matrix3d R = kf.world.linear();
      const Eigen::Vector3d t = kf.world.translation();
      for (const auto &q : kf.cloud->points) {
        const Eigen::Vector3d p = R * q.getVector3fMap().cast<double>() + t;
        Sum &s = grid[(p / voxel).array().floor().cast<int>().matrix()];
        s.p += p;
        s.n++;
      }
    }
  }
  Cloud map;
  map.reserve(grid.size());
  for (const auto &kv : grid) {
    const Eigen::Vector3d c = kv.second.p / kv.second.n;
    map.push_back(pcl::PointXYZ(c.x(), c.y(), c.z()));
  }
  if (!map.empty()) pcl::io::savePCDFileBinary(path, map);
  return map.size();
}

PriorMap Backend::snapshot() const {
  std::lock_guard<std::mutex> lk(mu_);
  PriorMap m;
  m.keyframe_voxel = prm_.keyframe_downsample;
  m.failure = to_string(failure_);
  m.failure_time = failure_time_;
  for (int f = 0; f < graph_n_; f++) {
    const Keyframe &kf = kfs_[f];
    MapKeyframe k;
    k.id = f;
    k.t = kf.t;
    k.pose = kf.world;
    k.cloud = kf.cloud;
    m.keyframes.push_back(k);
    if (f > 0) {
      MapEdge e;
      e.from = f - 1;
      e.to = f;
      e.from_T_to = normalized(kfs_[f - 1].local.inverse() * kf.local);  // as in finalize_until
      e.sigma_rot = prm_.graph.odom_sigma_rot;
      e.sigma_trans = prm_.graph.odom_sigma_trans;
      m.edges.push_back(e);
    }
  }
  for (const LoopLog &l : loop_log_) {
    if (!l.used() || l.to >= graph_n_) continue;
    MapEdge e;
    e.from = l.from;
    e.to = l.to;
    e.loop = true;
    e.from_T_to = l.r.target_T_source;
    e.sigma_rot = prm_.graph.loop_sigma_rot;
    e.sigma_trans = prm_.graph.loop_sigma_trans;
    m.edges.push_back(e);
  }
  return m;
}

BackendStats Backend::stats() const {
  std::lock_guard<std::mutex> lk(mu_);
  BackendStats s;
  s.keyframes = kfs_.size();
  s.processed = processed_;
  s.in_graph = graph_n_;
  s.queue = queue_.size();
  s.loops = loops_accepted_;
  s.last_ms = last_ms_;
  s.unconstrained = processed_ > 0 ? processed_ - 1 - held_last_ : 0;
  s.failure = failure_;
  s.failure_time = failure_time_;
  return s;
}

int Backend::keyframes() const {
  std::lock_guard<std::mutex> lk(mu_);
  return kfs_.size();
}

int Backend::loops_accepted() const { return loops_accepted_; }

}  // namespace star_slam
