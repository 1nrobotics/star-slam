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
    case LocState::stale: return "stale";
  }
  return "?";
}

const char *to_string(LocReason r) {
  switch (r) {
    case LocReason::none: return "";
    case LocReason::no_lidar: return "no_lidar";
    case LocReason::no_imu: return "no_imu";
    case LocReason::no_odometry: return "no_odometry";
    case LocReason::imu_gap: return "imu_gap";
    case LocReason::time_jump: return "time_jump";
    case LocReason::misses: return "misses";
    case LocReason::shifted: return "shifted";
    case LocReason::sigma: return "sigma";
  }
  return "?";
}

Localizer::Localizer(const LocalizerParams &params, std::shared_ptr<const PriorMap> map, const Pose &initial, bool given)
    : prm_(params), map_(std::move(map)), initial_(initial), graph_(params.graph),
      bbs_(*map_, params.bbs), group_cloud_(new Cloud), given_(given), cov_(params.growth) {
  stats_.guided = given_;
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

bool Localizer::add_scan(double stamp, const Pose &odom, const Cloud::ConstPtr &body_cloud, Pose *map_T_odom,
                         Eigen::Matrix<double, 6, 6> *cov) {
  std::lock_guard<std::mutex> lk(mu_);
  if (!scans_.empty()) {
    if (jump_.why != LocReason::none && stamp > jump_.from)
      odometry_interrupted(odom);
    else if (stamp - scans_.back().t > prm_.max_scan_gap)
      scans_interrupted(stamp - scans_.back().t);
  } else if (stamp > jump_.from) {
    jump_ = Jump();  // before FAST-LIO2 had started
  }
  stopped_ = LocReason::none;
  scans_.push_back({stamp, odom, -1});
  const Pose &ref = group_scans_.empty() ? odom : scans_[group_scans_.front()].odom;
  Cloud tmp;
  pcl::transformPointCloud(*body_cloud, tmp, (ref.inverse() * odom).matrix().cast<float>());
  *group_cloud_ += tmp;
  group_scans_.push_back(scans_.size() - 1);
  if ((int)group_scans_.size() >= prm_.scans_per_keyframe) close_group();
  *map_T_odom = map_T_odom_;
  if (cov_.valid()) {
    // Per scan, not per keyframe: a robot at rest and a slipping FAST-LIO2 make no keyframes.
    const double path = path_at(odom);
    Eigen::Matrix<double, 6, 6> C = cov_.at(stamp, path);
    if (stats_.state == LocState::localized &&
        LocCovariance::largest(C.bottomRightCorner<3, 3>(), nullptr) > prm_.lost_sigma)
      set_lost(LocReason::sigma, path);
    C.topLeftCorner<3, 3>() += gap_rot_ * gap_rot_ * Eigen::Matrix3d::Identity();
    C.bottomRightCorner<3, 3>() += gap_trans_ * gap_trans_ * Eigen::Matrix3d::Identity();
    C += cov_.offset_term();
    stats_.sigma_trans = LocCovariance::largest(C.bottomRightCorner<3, 3>(), &stats_.sigma_dir);
    stats_.sigma_rot = LocCovariance::largest(C.topLeftCorner<3, 3>(), nullptr);
    sigmas_.push_back({stamp, stats_.sigma_trans, stats_.sigma_rot, stats_.sigma_dir});
    if (cov) *cov = C;
  }
  // The state this scan was published with (the worker changes it later than the keyframe's time
  // when a search takes long).
  const LocState now = reported();
  if (states_.empty() || states_.back().second != now) states_.push_back({stamp, now});
  return localized_;
}

LocState Localizer::reported() const {
  if (stats_.restart_needed) return LocState::lost;
  return stopped_ != LocReason::none || jump_.why != LocReason::none ? LocState::stale : stats_.state;
}

double Localizer::path_at(const Pose &odom) const {
  return path_from_ + (odom.translation() - path_odom_.translation()).norm();
}

bool Localizer::resuming(double path) const {
  return stats_.state == LocState::lost && resume_ && path - resume_path_ <= prm_.search_radius;
}

void Localizer::set_lost(LocReason why, double path) {
  stats_.state = LocState::lost;
  stats_.lost++;
  reason_ = why;
  lost_by_sigma_ = why == LocReason::sigma;
  if (lost_by_sigma_) stats_.lost_degenerate++;
  doubtful_ = !lost_by_sigma_ && path - localized_at_ < prm_.probation_path;
  resume_ = false;
  shifted_ = 0;
  epoch_++;
}

void Localizer::input_stopped(LocReason why) {
  std::lock_guard<std::mutex> lk(mu_);
  stopped_ = why;
}

void Localizer::odometry_jumped(double from, double gap, LocReason why) {
  std::lock_guard<std::mutex> lk(mu_);
  jump_.until = from + gap;
  if (jump_.why == LocReason::none)
    jump_.from = from;
  else
    gap += jump_.gap;  // no scan since the one before
  jump_.gap = gap;
  jump_.why = why;
  // At once: after a jump of the stamps there may be no more scans.
  if (!scans_.empty() && (why == LocReason::time_jump || gap > prm_.restart_gap)) fail(why, path_at(scans_.back().odom));
}

void Localizer::odometry_failed(LocReason why) {
  std::lock_guard<std::mutex> lk(mu_);
  fail(why, scans_.empty() ? 0 : path_at(scans_.back().odom));
}

void Localizer::fail(LocReason why, double path) {
  if (stats_.state == LocState::localized || stats_.state == LocState::stale) set_lost(why, path);
  stats_.state = LocState::lost;
  stats_.restart_needed = true;
  stats_.guided = false;
  stats_.confirm_left = -1;
  reason_ = why;
  lost_by_sigma_ = resume_ = false;
  pending_ = Candidate();
  // Nobody knows how far off its pose will be.
  gap_trans_ = prm_.growth.max_sigma;
  gap_rot_ = M_PI;
  epoch_++;
}

bool Localizer::without_imu(double stamp) const {
  std::lock_guard<std::mutex> lk(mu_);
  return jump_.why == LocReason::imu_gap && stamp > jump_.from && stamp < jump_.until;
}

// The scans of the open group belong to the keyframe before, not to a cloud from both sides of an
// interruption.
void Localizer::drop_group() {
  if (!kfs_.empty() && kfs_.back().odom_id == odom_id_)
    for (int i : group_scans_) scans_[i].kf = (int)kfs_.size() - 1;
  group_scans_.clear();
  group_cloud_.reset(new Cloud);
}

// FAST-LIO2 kept its pose with the IMU alone.
void Localizer::scans_interrupted(double gap) {
  stats_.interruptions++;
  segment_++;
  drop_group();
  gap_trans_ = std::min(prm_.growth.max_sigma, gap_trans_ + 0.5 * prm_.growth.accel * gap * gap);
  gap_rot_ = std::min(M_PI, gap_rot_ + prm_.growth.gyro_deg * gap * M_PI / 180);
  if (stats_.state != LocState::localized) return;
  stats_.state = LocState::stale;
  reason_ = stopped_ != LocReason::none ? stopped_ : LocReason::no_lidar;
  stats_.misses = 0;
  shifted_ = 0;
  epoch_++;
}

// `odom`: of the first scan after the jump. The robot is taken to be where it was before.
void Localizer::odometry_interrupted(const Pose &odom) {
  stats_.interruptions++;
  segment_++;
  drop_group();
  odom_id_++;
  stats_.odometry_jumps++;
  const Pose &last = scans_.back().odom;
  const double path = path_at(last);
  const Pose move = last * odom.inverse();
  if (localized_) map_T_odom_ = normalized(map_T_odom_ * move);
  if (!have_guess_ && !kfs_.empty()) {
    guess_ = initial_ * kfs_[0].odom.inverse();
    have_guess_ = true;
  }
  if (have_guess_) guess_ = normalized(guess_ * move);
  path_from_ = path;
  path_odom_ = odom;
  pending_ = Candidate();
  stats_.confirm_left = -1;
  // 3 sigma = as far as it can have gone and turned.
  gap_trans_ = std::min(prm_.growth.max_sigma, gap_trans_ + prm_.max_speed * jump_.gap / 3);
  gap_rot_ = std::min(M_PI, gap_rot_ + prm_.max_turn_deg * jump_.gap / 3 * M_PI / 180);
  const LocState before = stats_.state;
  const bool again = resuming(path);  // a second jump before it was found
  const double gap = jump_.gap + (again ? resume_gap_ : 0);
  if (before == LocState::localized || before == LocState::stale)
    set_lost(jump_.why, path);
  else if (before == LocState::lost)
    lost_by_sigma_ = false;  // its covariance does not reach across the jump
  resume_ = (before == LocState::localized || again) && !doubtful_ && gap <= prm_.resume_max_gap;
  resume_gap_ = gap;
  if (!again) resume_path_ = path;
  epoch_++;
  jump_ = Jump();
}

// As Backend::close_group.
void Localizer::close_group() {
  if (group_scans_.empty()) return;
  if (stats_.restart_needed) return drop_group();
  const Scan &first = scans_[group_scans_.front()];
  // Moving or not: the first one after an interruption, and until it is known where the robot is.
  bool make_kf = kfs_.empty() || kfs_.back().segment != segment_ || stats_.state == LocState::stale ||
                 resuming(path_at(first.odom));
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
    if (!kfs_.empty()) kf.path = path_at(kf.odom);
    kf.segment = segment_;
    kf.odom_id = odom_id_;
    path_from_ = kf.path;
    path_odom_ = kf.odom;
    kfs_.push_back(kf);
    queue_.push_back(kfs_.size() - 1);
    // Counted when they come in: a registration that fails takes seconds, and the others wait for it.
    if (stats_.state == LocState::localized && stats_.misses > 0 && (int)kfs_.size() - 1 - last_match_kf_ >= prm_.lost_after)
      set_lost(LocReason::misses, kf.path);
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
    if (!kfs_[i].cloud || kfs_[i].segment != kfs_[k].segment) continue;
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

Localizer::MatchLog Localizer::match(int k, char kind, const Cloud::Ptr &src, const Pose &predicted) const {
  MatchLog log(k, kind);
  const std::vector<int> ids = targets(predicted.translation());
  if (ids.empty()) return log;
  const double t0 = now_ms();
  log.anchor = ids[0];
  log.targets = ids.size();
  log.guess = normalized(map_->keyframes[ids[0]].pose.inverse() * predicted);
  const Cloud::Ptr tgt = target_cloud(ids);
  log.r = verify_loop(src, tgt, log.guess, prm_.match);
  if (kind != 't' && log.r.converged) {  // also logged for the ones the registration rejects
    Cloud seen;
    pcl::transformPointCloud(*tgt, seen, log.r.target_T_source.inverse().matrix().cast<float>());
    log.fs = free_space_conflict(*src, seen, prm_.free_space);
  }
  if (log.r.accepted) {
    log.reject = kUsed;
    log.obs = observability(src, tgt, log.r.target_T_source, prm_.match.downsample, prm_.match.inlier_distance);
    log.cov = match_covariance(log.obs, prm_.degeneracy, prm_.match_sigma_rot, prm_.match_sigma_trans, &log.constrained);
    const Eigen::Vector3d at = map_->keyframes[ids[0]].pose * log.r.target_T_source.translation();
    for (int j : ids) log.visible += !hidden_from(map_->keyframes[j], at);
    if (kind != 't') {
      if (log.r.inlier_ratio < prm_.search_min_inlier)
        log.reject = kRegistration;
      else if (log.fs.ratio > prm_.max_free_space_conflict)
        log.reject = kFreeSpace;
      else if (kind == 'c' && (log.r.correction_trans > prm_.confirm_trans || log.r.correction_rot_deg > prm_.confirm_rot_deg))
        log.reject = kConfirm;  // before the next: a degenerate confirmation keeps the candidate
      else if (log.constrained < 6 || log.obs.eig_trans[0] < prm_.search_min_trans)
        log.reject = kDegenerate;
    } else if (log.constrained == 0) {
      log.reject = kDegenerate;
    }
  } else if (kind == 't' && log.r.converged && log.r.inlier_ratio >= prm_.search_min_inlier &&
             log.r.inlier_rmse <= prm_.match.max_inlier_rmse) {  // only the correction is too large
    log.obs = observability(src, tgt, log.r.target_T_source, prm_.match.downsample, prm_.match.inlier_distance);
    match_covariance(log.obs, prm_.degeneracy, prm_.match_sigma_rot, prm_.match_sigma_trans, &log.constrained);
    if (log.constrained == 6) log.reject = kShifted;
  }
  log.wall_ms = now_ms() - t0;
  return log;
}

bool Localizer::agrees(const Gate &gate, const Pose &found) const {
  if (!gate.on) return true;
  const Eigen::Matrix3d C = gate.cov.bottomRightCorner<3, 3>();
  const double sigma_rot = LocCovariance::largest(gate.cov.topLeftCorner<3, 3>(), nullptr);
  const double turn = Eigen::AngleAxisd(gate.predicted.linear().transpose() * found.linear()).angle();
  if (turn > prm_.distinct_rot_deg * M_PI / 180 + 3 * sigma_rot) return false;
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(C);
  const Eigen::Vector3d d = es.eigenvectors().transpose() * (found.translation() - gate.predicted.translation());
  for (int i = 0; i < 3; i++) {
    const double s = std::sqrt(std::max(0.0, es.eigenvalues()[i]));
    if (s < prm_.growth.max_sigma && std::fabs(d[i]) > prm_.distinct_trans + 3 * s) return false;
  }
  return true;
}

bool Localizer::search(int k, const Cloud::Ptr &src, const Pose &center, double radius, bool nearby, bool whole_map,
                       const Gate &gate, Pose *found, MatchLog *best, bool *near) {
  const double t0 = now_ms();
  // Orientation: the guess's, turned so that this run's gravity points along the map's.
  Eigen::Matrix3d R = center.linear();
  const Eigen::Vector3d g_map = map_->gravity.down;
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (g_map.norm() > 0.5 && odom_down_.norm() > 0.5)
      R = Eigen::Quaterniond::FromTwoVectors(R * kfs_[k].odom.linear().transpose() * odom_down_, g_map).toRotationMatrix() * R;
  }
  bool ambiguous = false;
  bool ok = nearby && search_within(k, src, R, center.translation(), radius, gate, found, best, &ambiguous);
  *near = ok;
  // The whole map contains the surroundings: what is ambiguous there stays so.
  if (!ok && !ambiguous && whole_map)
    ok = search_within(k, src, R, center.translation(), 0, gate, found, best, &ambiguous);
  best->wall_ms = now_ms() - t0;
  return ok;
}

bool Localizer::search_within(int k, const Cloud::Ptr &src, const Eigen::Matrix3d &R, const Eigen::Vector3d &center,
                              double radius, const Gate &gate, Pose *found, MatchLog *best, bool *ambiguous) {
  BbsStats bs;
  const double t0 = now_ms(), ms0 = best->bbs_ms;
  const long nodes0 = best->bbs_nodes;
  const BbsCandidates cands = bbs_.search(src, R, center, radius, &bs);
  const double bbs_ms = ms0 + now_ms() - t0;
  best->bbs_ms = bbs_ms;
  best->bbs_nodes = nodes0 + bs.nodes;
  struct Refined {
    MatchLog log;
    Pose pose;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
  std::vector<Refined, Eigen::aligned_allocator<Refined>> ok, rivals;
  const Eigen::Vector3d up = map_->gravity.down.norm() > 0.5 ? Eigen::Vector3d(-map_->gravity.down) : Eigen::Vector3d::UnitZ();
  const double edge = prm_.bbs.resolution;
  bool first = true;
  for (const BbsCandidate &c : cands) {
    MatchLog m = match(k, 's', src, c.map_T_body);
    m.score = c.score;
    m.bbs_ms = bbs_ms;
    m.bbs_nodes = nodes0 + bs.nodes;
    const Pose p = m.r.converged ? normalized(map_->keyframes[m.anchor].pose * m.r.target_T_source) : Pose::Identity();
    if (m.reject == kUsed) {
      // At the edge of what was searched: the best place may be the slope of a better one outside.
      auto horizontal = [&](const Eigen::Vector3d &q) {
        const Eigen::Vector3d d = p.translation() - q;
        return (d - up * up.dot(d)).norm();
      };
      double nearest = 1e18;
      for (const MapKeyframe &j : map_->keyframes) nearest = std::min(nearest, horizontal(j.pose.translation()));
      if (nearest > prm_.bbs.position_radius - edge || (radius > 0 && horizontal(center) > radius - edge))
        m.reject = kBoundary;
      else if (!agrees(gate, p))
        m.reject = kPrediction;
      else
        ok.push_back({m, p});
    }
    if (m.r.converged && agrees(gate, p)) rivals.push_back({m, p});
    if (first) *best = m;  // logged when nothing passes: the candidate with the best score
    first = false;
  }
  if (ok.empty()) return false;
  std::sort(ok.begin(), ok.end(),
            [](const Refined &a, const Refined &b) { return a.log.r.inlier_ratio > b.log.r.inlier_ratio; });
  *best = ok[0].log;
  std::sort(rivals.begin(), rivals.end(),
            [](const Refined &a, const Refined &b) { return a.log.r.inlier_ratio > b.log.r.inlier_ratio; });
  for (const Refined &o : rivals) {
    const Pose d = ok[0].pose.inverse() * o.pose;
    const bool distinct = d.translation().norm() > prm_.distinct_trans ||
                          Eigen::AngleAxisd(d.linear()).angle() * 180 / M_PI > prm_.distinct_rot_deg;
    if (distinct && ok[0].log.r.inlier_ratio - o.log.r.inlier_ratio < prm_.ambiguous_margin) {
      best->reject = kAmbiguous;
      best->rival_ratio = o.log.r.inlier_ratio;
      best->rival_trans = d.translation().norm();
      best->rival_rot_deg = Eigen::AngleAxisd(d.linear()).angle() * 180 / M_PI;
      *ambiguous = true;
      return false;
    }
  }
  *found = ok[0].pose;
  return true;
}

void Localizer::add_to_graph(int k, const Pose &odom, const Pose *measured, const MatchLog &log, bool apart) {
  const bool joined = k > 0 && kfs_[k - 1].in_graph && kfs_[k - 1].segment == kfs_[k].segment;
  if (!joined || apart) {
    if (!measured) return;
    if (graph_first_ < 0) graph_first_ = k;
    graph_.add_start(k, *measured);
  } else {
    // Every keyframe after the first match joins the graph, matched or not.
    const Pose rel = normalized(kfs_[k - 1].odom.inverse() * odom);
    const Pose predicted = normalized(kfs_[k - 1].map * rel);
    // Along directions the match before does not hold, the odometry is as uncertain as the published
    // covariance says: the next match that holds them may move this stretch.
    Eigen::Matrix<double, 6, 6> C, A = Eigen::Matrix<double, 6, 6>::Zero();
    const bool weak = cov_.free_growth(kfs_[k - 1].t, kfs_[k - 1].path, kfs_[k].t, kfs_[k].path, &C);
    A.topLeftCorner<3, 3>() = A.bottomRightCorner<3, 3>() = predicted.linear().transpose();
    if (weak) C = A * C * A.transpose();
    graph_.add_keyframe(k, predicted, rel, weak ? &C : nullptr);
  }
  if (measured) {
    const bool steady = log.kind == 't' && joined && full_stamp_ == kfs_[k - 1].t;
    graph_.add_prior(k, *measured, log.cov, steady ? prm_.huber_k : 0);
  }
  graph_.update();
  kfs_[k].in_graph = true;
  for (int i = graph_first_; i <= k; i++)
    if (kfs_[i].in_graph) kfs_[i].map = normalized(graph_.pose(i));
  if (kfs_[k].odom_id != odom_id_) return;
  const Pose before = map_T_odom_ * odom;
  map_T_odom_ = normalized(kfs_[k].map * odom.inverse());
  stats_.last_correction = localized_ ? ((map_T_odom_ * odom).translation() - before.translation()).norm() : 0;
  localized_ = true;
}

void Localizer::process(int k) {
  Cloud::Ptr src;
  Pose odom, center;
  LocState state;
  int epoch;
  Candidate cand;
  double path;
  bool skip, guided, nearby, resume, before, whole_map = prm_.global_search;
  double radius = prm_.search_radius;
  Gate gate;
  {
    std::lock_guard<std::mutex> lk(mu_);
    odom = kfs_[k].odom;
    src = source_cloud(k);
    // Clouds older than the source window are not needed any more.
    const int drop = k - prm_.source_keyframes + 1;
    if (drop > 0) kfs_[drop - 1].cloud.reset();
    state = stats_.state;
    epoch = epoch_;
    cand = pending_;
    pending_ = Candidate();
    path = kfs_[k].path;
    if (state == LocState::localized || state == LocState::stale)
      center = normalized(map_T_odom_ * odom);
    else if (cand.matches)
      center = normalized(cand.map_T_odom * odom);
    else if (state == LocState::lost)
      center = normalized(map_T_odom_ * odom);
    else
      center = normalized((have_guess_ ? guess_ : Pose(initial_ * kfs_[0].odom.inverse())) * odom);
    if (state == LocState::lost)
      radius = std::min(prm_.max_search_radius,
                        prm_.search_radius + std::max(prm_.lost_radius_per_m * stats_.dist_since_match, 3 * stats_.sigma_trans));
    // (After missing matches the pose may have been wrong before: no gate.)
    if (state == LocState::lost && lost_by_sigma_) {
      gate.on = true;
      gate.predicted = normalized(map_T_odom_ * odom);
      gate.cov = cov_.at(kfs_[k].t, kfs_[k].path);
      whole_map = whole_map && radius >= prm_.max_search_radius;
    }
    guided = state == LocState::searching && given_;
    if (guided) whole_map = false;
    nearby = !whole_map || (state == LocState::lost && !doubtful_);
    // A search takes seconds: run it on the newest keyframe only.
    skip = state != LocState::localized && state != LocState::stale && !cand.matches && !queue_.empty();
    resume = resuming(path);
    // From before an interruption that has changed the state or the odometry: joins the graph only.
    before = stats_.restart_needed || kfs_[k].odom_id != odom_id_ || (state == LocState::stale && kfs_[k].segment != segment_);
  }

  MatchLog log(k, 't');
  Pose measured;
  bool have = false, searched = false, found = false, near = false, keep = false;
  LocState next = state;
  if (before) {
    keep = cand.matches > 0;
  } else if (state == LocState::localized || state == LocState::stale) {
    log = match(k, state == LocState::stale ? 'r' : 't', src, center);
    have = log.reject == kUsed;
    if (have) next = LocState::localized;
  } else if (cand.matches) {
    log = match(k, 'c', src, center);
    if (log.reject == kUsed) {
      const Pose p = normalized(map_->keyframes[log.anchor].pose * log.r.target_T_source);
      if (!agrees(gate, p)) {
        log.reject = kPrediction;
      } else {
        double step = path - cand.path;
        for (const Eigen::Vector3d &q : cand.at) step = std::min(step, (odom.translation() - q).norm());
        cand.seen += step;
        if (cand.matches >= prm_.confirm_matches && cand.seen >= cand.needed) {
          have = true;
          next = LocState::localized;
        } else {
          keep = true;
          cand.matches++;
          cand.map_T_odom = normalized(p * odom.inverse());
          cand.at.push_back(odom.translation());
        }
      }
    } else if (log.reject == kDegenerate) {
      keep = true;
    }
    cand.path = path;
  } else if (!skip) {
    searched = true;
    log.kind = 's';  // stays so when there is no candidate (anchor -1)
    Pose f;
    found = search(k, src, center, radius, nearby, whole_map, gate, &f, &log, &near);
    if (found) {
      keep = true;
      cand.matches = 1;
      cand.map_T_odom = normalized(f * odom.inverse());
      cand.needed = guided || (resume && near) ? 0 : prm_.confirm_path;
      cand.path = path;
      cand.at.push_back(odom.translation());
    }
  }
  if (have) measured = normalized(map_->keyframes[log.anchor].pose * log.r.target_T_source);

  std::lock_guard<std::mutex> lk(mu_);
  if (epoch_ != epoch) {  // lost or a new guess meanwhile: this match belongs to what was before
    have = false;
    next = state = stats_.state;
    if (log.reject == kUsed) log.reject = kStale;
  } else if (keep) {
    pending_ = cand;
  }
  stats_.confirm_left = pending_.matches ? std::max(0.0, pending_.needed - pending_.seen) : -1;
  if (log.anchor >= 0 && log.kind != 's') stats_.tried++;
  if (searched) stats_.searches++;
  if (searched && epoch_ == epoch) stats_.guess_searches++;
  if (found) stats_.found++;
  const bool tracked = !before && epoch_ == epoch && (state == LocState::localized || state == LocState::stale);
  if (have) {
    stats_.accepted++;
    stats_.last_match_stamp = kfs_[k].t;
    stats_.misses = 0;
    last_match_kf_ = k;
    reason_ = LocReason::none;
    resume_ = false;
  } else if (tracked) {
    stats_.misses++;
    if (state == LocState::stale) {
      if (stats_.misses >= prm_.probation_misses) set_lost(LocReason::misses, path);
    } else if (stats_.misses >= (path - localized_at_ < prm_.probation_path ? prm_.probation_misses : prm_.lost_after) ||
               (int)kfs_.size() - 1 - last_match_kf_ >= prm_.lost_after) {
      set_lost(LocReason::misses, path);
    }
    next = stats_.state;
  }
  // Matches that agree with each other but not with the prediction.
  if (tracked && log.reject == kShifted && next == LocState::localized) {
    const Pose p = normalized(map_->keyframes[log.anchor].pose * log.r.target_T_source);
    const Pose d = (shifted_map_T_odom_ * odom).inverse() * p;
    const bool same = shifted_ > 0 && d.translation().norm() <= prm_.confirm_trans &&
                      Eigen::AngleAxisd(d.linear()).angle() * 180 / M_PI <= prm_.confirm_rot_deg;
    shifted_ = same ? shifted_ + 1 : 1;
    shifted_map_T_odom_ = normalized(p * odom.inverse());
    if (shifted_ >= prm_.shifted_matches) {
      set_lost(LocReason::shifted, path);
      next = stats_.state;
    }
  } else {
    shifted_ = 0;
  }
  if (have && state != LocState::localized && state != LocState::stale) localized_at_ = path;
  bool apart = false;
  if (have && state != LocState::localized && graph_first_ >= 0) {
    const Pose d = (map_T_odom_ * odom).inverse() * measured;
    apart = d.translation().norm() > radius || Eigen::AngleAxisd(d.linear()).angle() * 180 / M_PI > prm_.distinct_rot_deg;
  }
  if (have || graph_first_ >= 0) add_to_graph(k, odom, have ? &measured : nullptr, log, apart);
  if (have) {
    const Eigen::Matrix3d &R = kfs_[k].map.linear();
    const Eigen::AngleAxisd turn(measured.linear() * R.transpose());
    Eigen::Matrix<double, 6, 1> offset;
    offset << turn.angle() * turn.axis(), measured.translation() - kfs_[k].map.translation();
    if (state != LocState::localized) cov_ = LocCovariance(prm_.growth);  // found again: nothing left of before
    gap_trans_ = gap_rot_ = 0;
    cov_.match(kfs_[k].t, kfs_[k].path, R, log.obs, prm_.degeneracy, prm_.match_sigma_rot, prm_.match_sigma_trans, offset);
    stats_.constrained = log.constrained;
    if (log.constrained == 6)
      full_stamp_ = kfs_[k].t;
    else
      stats_.degenerate++;
  }
  stats_.state = next;
  stats_.guided = next == LocState::searching && given_;
  if (stats_.accepted > 0) {
    auto since = [&](double t) {
      int i = k;
      while (i > 0 && kfs_[i].t > t) i--;
      return kfs_[k].path - kfs_[i].path;
    };
    stats_.dist_since_match = since(stats_.last_match_stamp);
    stats_.dist_since_full = since(full_stamp_);
  }
  if (log.anchor >= 0 || searched) log_.push_back(log);
}

void Localizer::set_odom_gravity(const Eigen::Vector3d &down) {
  std::lock_guard<std::mutex> lk(mu_);
  odom_down_ = down;
}

bool Localizer::set_guess(const Pose &map_T_odom) {
  std::lock_guard<std::mutex> lk(mu_);
  if (stats_.restart_needed) return false;
  guess_ = map_T_odom;
  have_guess_ = given_ = true;
  pending_ = Candidate();
  stats_.guided = true;
  stats_.guess_searches = 0;
  stats_.confirm_left = -1;
  epoch_++;
  stats_.state = LocState::searching;
  reason_ = LocReason::none;
  resume_ = false;
  return true;
}

void Localizer::wait_idle() {
  std::unique_lock<std::mutex> lk(mu_);
  idle_cv_.wait(lk, [&] { return queue_.empty() && !busy_; });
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
    // From its keyframe, or from the next one in the graph (else the one before) of the same odometry.
    auto anchor = [&](int k) {
      for (int i = k; i < (int)kfs_.size() && kfs_[i].odom_id == kfs_[k].odom_id; i++)
        if (kfs_[i].in_graph) return i;
      for (int i = k; i >= 0 && kfs_[i].odom_id == kfs_[k].odom_id; i--)
        if (kfs_[i].in_graph) return i;
      return -1;
    };
    int last = -1, a = -1;
    for (const Scan &s : scans_) {
      if (s.kf < 0) continue;
      if (s.kf != last) a = anchor(last = s.kf);
      if (a < 0) continue;
      const Keyframe &kf = kfs_[a];
      f << s.t << ' ';
      write_pose(f, kf.map * kf.odom.inverse() * s.odom);
      f << ' ' << s.kf << '\n';
    }
  }
  std::ofstream fs(out_dir + "/states.txt");
  fs << "# t state   (sensor time of the first scan added in that state)\n" << std::setprecision(15);
  for (const auto &x : states_) fs << x.first << ' ' << to_string(x.second) << '\n';
  std::ofstream fg(out_dir + "/sigmas.txt");
  fg << "# t sigma_position[m] sigma_rotation[rad] direction(3) of the first in the map: the largest ones of the "
        "covariance returned with each scan\n" << std::setprecision(15);
  for (const Sigma &s : sigmas_) fg << s.t << ' ' << s.trans << ' ' << s.rot << ' ' << s.dir.transpose() << '\n';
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
  fm << "# keyframe kind(0 tracking, 1 search: best refined candidate, 2 confirmation, 3 first after an interruption) anchor targets accepted converged inlier_ratio inlier_rmse correction_trans correction_rot_deg "
        "wall_ms | guess anchor_T_body | result anchor_T_body | reject(0 used, 1 registration, 2 free space, "
        "3 degenerate, 4 edge of the search, 5 ambiguous, 6 confirmation limits, 7 the state changed meanwhile, 8 against the prediction, 9 correction too large, all else good) free_space_ratio free_space_cells "
        "constrained eig_trans(3) eig_rot(3) bbs_score visible_from bbs_ms bbs_nodes rival_ratio rival_trans rival_rot_deg\n" << std::setprecision(9);
  for (const MatchLog &l : log_) {
    fm << l.kf << ' ' << (l.kind == 't' ? 0 : l.kind == 's' ? 1 : l.kind == 'c' ? 2 : 3) << ' ' << l.anchor << ' ' << l.targets << ' ' << (l.reject == kUsed) << ' ' << l.r.converged << ' '
       << l.r.inlier_ratio << ' ' << l.r.inlier_rmse << ' ' << l.r.correction_trans << ' ' << l.r.correction_rot_deg
       << ' ' << l.wall_ms << ' ';
    write_pose(fm, l.guess);
    fm << ' ';
    write_pose(fm, l.r.target_T_source);
    fm << ' ' << l.reject << ' ' << l.fs.ratio << ' ' << l.fs.cells << ' ' << l.constrained << ' '
       << l.obs.eig_trans.transpose() << ' ' << l.obs.eig_rot.transpose() << ' ' << l.score << ' ' << l.visible << ' ' << l.bbs_ms << ' '
       << l.bbs_nodes << ' ' << l.rival_ratio << ' ' << l.rival_trans << ' ' << l.rival_rot_deg << '\n';
  }
}

LocStats Localizer::stats() const {
  std::lock_guard<std::mutex> lk(mu_);
  LocStats s = stats_;
  s.keyframes = kfs_.size();
  s.queue = queue_.size();
  s.last_state = s.state;
  s.state = reported();
  s.reason = s.restart_needed ? reason_ : jump_.why != LocReason::none ? jump_.why : stopped_ != LocReason::none ? stopped_ : reason_;
  return s;
}

}  // namespace star_slam
