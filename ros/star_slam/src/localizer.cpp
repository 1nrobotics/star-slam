#include "star_slam/localizer.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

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

const char *to_string(LocState s) {
  switch (s) {
    case LocState::searching: return "searching";
    case LocState::localized: return "localized";
    case LocState::lost: return "lost";
  }
  return "?";
}

Localizer::Localizer(const LocalizerParams &params, std::shared_ptr<const PriorMap> map, const Pose &initial)
    : prm_(params), map_(std::move(map)), initial_(initial), graph_(params.graph), group_cloud_(new Cloud) {
  thread_ = std::thread(&Localizer::worker, this);
}

Localizer::~Localizer() {
  {
    std::lock_guard<std::mutex> lk(mu_);
    stop_ = true;
  }
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
}

bool Localizer::add_scan(double stamp, const Pose &odom, const Cloud::ConstPtr &body_cloud, Pose *map_T_odom) {
  std::lock_guard<std::mutex> lk(mu_);
  scans_.push_back({stamp, odom, -1});
  const Pose &ref = group_scans_.empty() ? odom : scans_[group_scans_.front()].odom;
  Cloud tmp;
  pcl::transformPointCloud(*body_cloud, tmp, (ref.inverse() * odom).matrix().cast<float>());
  *group_cloud_ += tmp;
  group_scans_.push_back(scans_.size() - 1);
  if ((int)group_scans_.size() >= prm_.scans_per_keyframe) close_group();
  *map_T_odom = map_T_odom_;
  return localized_;
}

// As Backend::close_group.
void Localizer::close_group() {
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
    kf.cloud.reset(new Cloud);
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setLeafSize(prm_.keyframe_downsample, prm_.keyframe_downsample, prm_.keyframe_downsample);
    vg.setInputCloud(group_cloud_);
    vg.filter(*kf.cloud);
    if (!kfs_.empty())
      kf.path = kfs_.back().path + (kfs_.back().odom.translation() - kf.odom.translation()).norm();
    kfs_.push_back(kf);
    queue_.push_back(kfs_.size() - 1);
    cv_.notify_one();
  }
  const int k = kfs_.size() - 1;
  for (int i : group_scans_) scans_[i].kf = k;
  group_scans_.clear();
  group_cloud_.reset(new Cloud);
}

void Localizer::worker() {
  for (;;) {
    int k;
    {
      std::unique_lock<std::mutex> lk(mu_);
      busy_ = false;
      idle_cv_.notify_all();
      cv_.wait(lk, [&] { return stop_ || !queue_.empty(); });
      if (queue_.empty()) return;
      k = queue_.front();
      queue_.pop_front();
      busy_ = true;
    }
    const double t0 = now_ms();
    process(k);
    std::lock_guard<std::mutex> lk(mu_);
    stats_.last_ms = now_ms() - t0;
  }
}

Cloud::Ptr Localizer::source_cloud(int k) const {
  Cloud::Ptr out(new Cloud);
  const Pose inv = kfs_[k].odom.inverse();
  for (int i = std::max(0, k - prm_.source_keyframes + 1); i <= k; i++) {
    if (!kfs_[i].cloud) continue;
    Cloud tmp;
    pcl::transformPointCloud(*kfs_[i].cloud, tmp, (inv * kfs_[i].odom).matrix().cast<float>());
    *out += tmp;
  }
  return out;
}

std::vector<int> Localizer::targets(const Eigen::Vector3d &p) const {
  std::vector<std::pair<double, int>> near;
  for (size_t j = 0; j < map_->keyframes.size(); j++) {
    const double d = (map_->keyframes[j].pose.translation() - p).norm();
    if (d < prm_.target_radius) near.emplace_back(d, j);
  }
  std::sort(near.begin(), near.end());
  if ((int)near.size() > prm_.target_keyframes) near.resize(prm_.target_keyframes);
  std::vector<int> ids;
  for (const auto &dj : near) ids.push_back(dj.second);
  return ids;
}

Cloud::Ptr Localizer::target_cloud(const std::vector<int> &ids) const {
  Cloud::Ptr out(new Cloud);
  const Pose inv = map_->keyframes[ids[0]].pose.inverse();
  for (int j : ids) {
    const MapKeyframe &m = map_->keyframes[j];
    Cloud tmp;
    pcl::transformPointCloud(*m.cloud, tmp, (inv * m.pose).matrix().cast<float>());
    *out += tmp;
  }
  return out;
}

Localizer::MatchLog Localizer::match(int k, char kind, const Cloud::Ptr &src, const Pose &predicted,
                                     const LoopParams &prm) const {
  MatchLog log{k, -1, 0, kind, 0, Pose::Identity(), LoopResult()};
  const std::vector<int> ids = targets(predicted.translation());
  if (ids.empty()) return log;
  const double t0 = now_ms();
  log.anchor = ids[0];
  log.targets = ids.size();
  log.guess = normalized(map_->keyframes[ids[0]].pose.inverse() * predicted);
  log.r = verify_loop(src, target_cloud(ids), log.guess, prm);
  log.wall_ms = now_ms() - t0;
  return log;
}

bool Localizer::search(int k, const Cloud::Ptr &src, const Pose &center, double radius, Pose *found,
                       MatchLog *best) {
  const double t0 = now_ms();
  // Candidate positions: the guess, then map keyframes by distance, at least search_spacing apart.
  std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>> pos{center.translation()};
  std::vector<std::pair<double, int>> near;
  for (size_t j = 0; j < map_->keyframes.size(); j++) {
    const double d = (map_->keyframes[j].pose.translation() - center.translation()).norm();
    if (d < radius) near.emplace_back(d, j);
  }
  std::sort(near.begin(), near.end());
  for (const auto &dj : near) {
    if ((int)pos.size() >= prm_.search_positions) break;
    const Eigen::Vector3d p = map_->keyframes[dj.second].pose.translation();
    bool far = true;
    for (const auto &q : pos) far = far && (p - q).norm() >= prm_.search_spacing;
    if (far) pos.push_back(p);
  }
  // Orientation: the guess's, turned so that this run's gravity points along the map's.
  Eigen::Matrix3d R = center.linear();
  Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d g_map = map_->gravity.down;
  if (g_map.norm() > 0.5 && odom_down_.norm() > 0.5) {
    Eigen::Vector3d g_body;
    {
      std::lock_guard<std::mutex> lk(mu_);
      g_body = kfs_[k].odom.linear().transpose() * odom_down_;
    }
    R = Eigen::Quaterniond::FromTwoVectors(R * g_body, g_map).toRotationMatrix() * R;
    axis = -g_map;
  }
  struct Cand {
    double score;
    Pose pose;  // map_T_body after the coarse registration
  };
  std::vector<Cand> cands;
  const int steps = std::max(1, (int)std::lround(360.0 / prm_.search_yaw_step_deg));
  for (const auto &p : pos) {
    const std::vector<int> ids = targets(p);
    if (ids.empty()) continue;
    const Cloud::Ptr tgt = target_cloud(ids);
    const Pose &anchor = map_->keyframes[ids[0]].pose;
    for (int i = 0; i < steps; i++) {
      Pose c = Pose::Identity();
      c.linear() = Eigen::AngleAxisd(2 * M_PI * i / steps, axis).toRotationMatrix() * R;
      c.translation() = p;
      const LoopResult r = verify_loop(src, tgt, normalized(anchor.inverse() * c), prm_.coarse);
      if (r.converged) cands.push_back({r.inlier_ratio, normalized(anchor * r.target_T_source)});
    }
  }
  std::sort(cands.begin(), cands.end(), [](const Cand &a, const Cand &b) { return a.score > b.score; });
  if ((int)cands.size() > prm_.coarse_best) cands.resize(prm_.coarse_best);
  struct Refined {
    MatchLog log;
    Pose pose;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
  std::vector<Refined, Eigen::aligned_allocator<Refined>> ok;
  for (const Cand &c : cands) {
    const MatchLog m = match(k, 's', src, c.pose, prm_.match);
    if (m.r.accepted) ok.push_back({m, normalized(map_->keyframes[m.anchor].pose * m.r.target_T_source)});
  }
  if (ok.empty()) {
    if (!cands.empty()) *best = match(k, 's', src, cands[0].pose, prm_.match);
    best->wall_ms = now_ms() - t0;
    return false;
  }
  std::sort(ok.begin(), ok.end(),
            [](const Refined &a, const Refined &b) { return a.log.r.inlier_ratio > b.log.r.inlier_ratio; });
  *best = ok[0].log;
  best->wall_ms = now_ms() - t0;
  for (size_t i = 1; i < ok.size(); i++) {
    const Pose d = ok[0].pose.inverse() * ok[i].pose;
    const bool distinct = d.translation().norm() > prm_.distinct_trans ||
                          Eigen::AngleAxisd(d.linear()).angle() * 180 / M_PI > prm_.distinct_rot_deg;
    if (distinct && ok[0].log.r.inlier_ratio - ok[i].log.r.inlier_ratio < prm_.ambiguous_margin) {
      best->r.accepted = false;  // ambiguous
      return false;
    }
  }
  *found = ok[0].pose;
  return true;
}

void Localizer::add_to_graph(int k, const Pose &odom, const Pose *measured) {
  if (graph_first_ < 0) {
    if (!measured) return;
    graph_.add_start(k, *measured);
    graph_first_ = k;
  } else {
    // Every keyframe after the first match joins the graph, matched or not.
    const Pose rel = normalized(kfs_[k - 1].odom.inverse() * odom);
    graph_.add_keyframe(k, normalized(kfs_[k - 1].map * rel), rel);
  }
  if (measured) graph_.add_prior(k, *measured, prm_.match_sigma_rot, prm_.match_sigma_trans);
  graph_.update();
  for (int i = graph_first_; i <= k; i++) kfs_[i].map = normalized(graph_.pose(i));
  kfs_[k].in_graph = true;
  const Pose before = map_T_odom_ * odom;
  map_T_odom_ = normalized(kfs_[k].map * odom.inverse());
  stats_.last_correction = localized_ ? ((map_T_odom_ * odom).translation() - before.translation()).norm() : 0;
  localized_ = true;
}

void Localizer::process(int k) {
  Cloud::Ptr src;
  Pose odom, center;
  LocState state;
  bool pending, skip;
  double radius = prm_.search_radius;
  {
    std::lock_guard<std::mutex> lk(mu_);
    odom = kfs_[k].odom;
    src = source_cloud(k);
    // Clouds older than the source window are not needed any more.
    const int drop = k - prm_.source_keyframes + 1;
    if (drop > 0) kfs_[drop - 1].cloud.reset();
    state = stats_.state;
    pending = pending_;
    pending_ = false;
    if (state == LocState::localized)
      center = normalized(map_T_odom_ * odom);
    else if (pending)
      center = normalized(pending_T_ * odom);
    else if (state == LocState::lost)
      center = normalized(map_T_odom_ * odom);
    else
      center = normalized((have_guess_ ? guess_ : Pose(initial_ * kfs_[0].odom.inverse())) * odom);
    if (state == LocState::lost)
      radius = std::min(prm_.max_search_radius, prm_.search_radius + prm_.lost_radius_per_m * stats_.dist_since_match);
    // A search takes seconds: run it on the newest keyframe only.
    skip = state != LocState::localized && !pending && !queue_.empty();
  }

  MatchLog log{k, -1, 0, 't', 0, Pose::Identity(), LoopResult()};
  Pose measured;
  bool have = false, searched = false, found = false;
  LocState next = state;
  if (state == LocState::localized) {
    log = match(k, 't', src, center, prm_.match);
    have = log.r.accepted;
  } else if (pending) {
    log = match(k, 'c', src, center, prm_.match);
    have = log.r.accepted && log.r.correction_trans <= prm_.confirm_trans &&
           log.r.correction_rot_deg <= prm_.confirm_rot_deg;
    if (have) next = LocState::localized;
  } else if (!skip) {
    searched = true;
    Pose f;
    found = search(k, src, center, radius, &f, &log);
    if (found) {
      std::lock_guard<std::mutex> lk(mu_);
      pending_ = true;
      pending_T_ = normalized(f * odom.inverse());
    }
  }
  if (have) measured = normalized(map_->keyframes[log.anchor].pose * log.r.target_T_source);

  std::lock_guard<std::mutex> lk(mu_);
  if (log.anchor >= 0 && log.kind != 's') stats_.tried++;
  if (searched) stats_.searches++;
  if (found) stats_.found++;
  if (have) {
    stats_.accepted++;
    stats_.last_match_stamp = kfs_[k].t;
    stats_.misses = 0;
  } else if (state == LocState::localized && ++stats_.misses >= prm_.lost_after) {
    next = LocState::lost;
    stats_.lost++;
  }
  if (have || graph_first_ >= 0) add_to_graph(k, odom, have ? &measured : nullptr);
  stats_.state = next;
  if (stats_.accepted > 0) {
    double since = 0;
    for (int i = k; i > 0 && kfs_[i].t > stats_.last_match_stamp; i--) since += kfs_[i].path - kfs_[i - 1].path;
    stats_.dist_since_match = since;
  }
  if (log.anchor >= 0 || searched) log_.push_back(log);
}

void Localizer::set_odom_gravity(const Eigen::Vector3d &down) {
  std::lock_guard<std::mutex> lk(mu_);
  odom_down_ = down;
}

void Localizer::set_guess(const Pose &map_T_odom) {
  std::lock_guard<std::mutex> lk(mu_);
  guess_ = map_T_odom;
  have_guess_ = true;
  pending_ = false;
  stats_.state = LocState::searching;
}

void Localizer::finish(const std::string &out_dir) {
  {
    std::unique_lock<std::mutex> lk(mu_);
    close_group();
    idle_cv_.wait(lk, [&] { return queue_.empty() && !busy_; });
  }
  if (out_dir.empty()) return;
  std::lock_guard<std::mutex> lk(mu_);
  std::ofstream f(out_dir + "/scan_poses.txt");
  f << "# t x y z qx qy qz qw keyframe   (map frame, final pose graph)\n" << std::setprecision(15);
  if (graph_first_ >= 0) {
    const Keyframe &g0 = kfs_[graph_first_];
    for (const Scan &s : scans_) {
      if (s.kf < 0) continue;
      const Keyframe &kf = kfs_[s.kf].in_graph ? kfs_[s.kf] : g0;
      f << s.t << ' ';
      write_pose(f, kf.map * kf.odom.inverse() * s.odom);
      f << ' ' << s.kf << '\n';
    }
  }
  std::ofstream fk(out_dir + "/keyframes.txt");
  fk << "# id t in_graph | odom pose | map pose (x y z qx qy qz qw; nan when not in the graph)\n"
     << std::setprecision(15);
  for (size_t i = 0; i < kfs_.size(); i++) {
    const Keyframe &kf = kfs_[i];
    fk << i << ' ' << kf.t << ' ' << kf.in_graph << ' ';
    write_pose(fk, kf.odom);
    fk << ' ';
    if (kf.in_graph)
      write_pose(fk, kf.map);
    else
      fk << "nan nan nan nan nan nan nan";
    fk << '\n';
  }
  std::ofstream fm(out_dir + "/matches.txt");
  fm << "# keyframe kind(0 tracking, 1 search: best refined candidate, 2 confirmation) anchor targets accepted converged inlier_ratio inlier_rmse correction_trans correction_rot_deg "
        "wall_ms | guess anchor_T_body | result anchor_T_body\n" << std::setprecision(9);
  for (const MatchLog &l : log_) {
    fm << l.kf << ' ' << (l.kind == 't' ? 0 : l.kind == 's' ? 1 : 2) << ' ' << l.anchor << ' ' << l.targets << ' ' << l.r.accepted << ' ' << l.r.converged << ' '
       << l.r.inlier_ratio << ' ' << l.r.inlier_rmse << ' ' << l.r.correction_trans << ' ' << l.r.correction_rot_deg
       << ' ' << l.wall_ms << ' ';
    write_pose(fm, l.guess);
    fm << ' ';
    write_pose(fm, l.r.target_T_source);
    fm << '\n';
  }
}

LocStats Localizer::stats() const {
  std::lock_guard<std::mutex> lk(mu_);
  LocStats s = stats_;
  s.keyframes = kfs_.size();
  s.queue = queue_.size();
  return s;
}

}  // namespace star_slam
