// Covariance of the localized pose (docs/degeneracy_plan.md, section 2). No ROS.
//
// Two parts, both in map axes, order rotation, translation:
//   base    of the last accepted match, in the directions it holds (match_check.h). One match, not
//           the pose graph's marginal: that averages the matches as if their errors were independent;
//   growth  since then, of errors that are not independent from scan to scan, so sigmas add, not
//           variances:
//             all directions: a share of FAST-LIO2's path;
//             directions the last match does not hold: FAST-LIO2 sees the same geometry, so along
//             them only its IMU prediction is left. A constant acceleration error a gives
//             a t^2 / 2 [m], a rate error w gives w t [rad]. They grow with time, also at rest: a
//             slipping FAST-LIO2 reports hardly any motion.
// The next match removes the growth in the directions it holds and leaves the rest.
#pragma once

#include <algorithm>
#include <cmath>

#include "star_slam/match_check.h"
#include "star_slam/types.h"

namespace star_slam {

struct GrowthParams {
  double accel = 0.05;            // [m/s^2] along translation directions that are not held
  double gyro_deg = 0.1;          // [deg/s] about rotation directions that are not held
  double drift_per_m = 0.01;      // of the path, all directions
  double drift_rot_deg_per_m = 0.01;
  double max_sigma = 30.0;        // [m] the growth stops here
};

class LocCovariance {
 public:
  using Matrix6 = Eigen::Matrix<double, 6, 6>;

  explicit LocCovariance(const GrowthParams &params = GrowthParams()) : prm_(params) {}

  // An accepted match of a keyframe at time t, FAST-LIO2 path `path`, map_R_body `R`. `offset`
  // (rotation, translation; map axes) = where the match puts the body minus the pose used.
  void match(double t, double path, const Eigen::Matrix3d &R, const Observability &obs,
             const DegeneracyParams &deg, double sigma_rot, double sigma_trans, const Eigen::Matrix<double, 6, 1> &offset) {
    if (valid_) advance(t, path);
    valid_ = true;
    t_ = t;
    path_ = path;
    free_rot_ = free(R * obs.dir_rot, obs.eig_rot, deg.none_rot);
    free_trans_ = free(R * obs.dir_trans, obs.eig_trans, deg.none_trans);
    rot_ = free_rot_ * rot_ * free_rot_;
    trans_ = free_trans_ * trans_ * free_trans_;
    speed_ = free_trans_ * speed_ * free_trans_;
    int c;
    const Matrix6 C = match_covariance(obs, deg, sigma_rot, sigma_trans, &c);
    base_.setZero();
    base_.topLeftCorner<3, 3>() = held(R * C.topLeftCorner<3, 3>() * R.transpose(), free_rot_, sigma_rot);
    base_.bottomRightCorner<3, 3>() = held(R * C.bottomRightCorner<3, 3>() * R.transpose(), free_trans_, sigma_trans);
    offset_.head<3>() = offset.head<3>() - free_rot_ * offset.head<3>();
    offset_.tail<3>() = offset.tail<3>() - free_trans_ * offset.tail<3>();
  }

  bool valid() const { return valid_; }  // a match was given

  // At a later time (and path). Without the offset: what is not known, not what is still to be corrected.
  Matrix6 at(double t, double path) const {
    LocCovariance c = *this;
    c.advance(t, path);
    Matrix6 C = base_;
    C.topLeftCorner<3, 3>() += c.rot_ * c.rot_;
    C.bottomRightCorner<3, 3>() += c.trans_ * c.trans_;
    return C;
  }
  // The pose used is off the match by `offset`: part of the published pose's error.
  Matrix6 offset_term() const { return offset_ * offset_.transpose(); }

  // Growth from t0 to t1 along the free directions (map axes), for FAST-LIO2's relative pose between
  // the two. False when every direction is held.
  bool free_growth(double t0, double path0, double t1, double path1, Matrix6 *C) const {
    if (!valid_ || (free_rot_.isZero() && free_trans_.isZero())) return false;
    LocCovariance a = *this, b = *this;
    a.advance(t0, path0);
    b.advance(t1, path1);
    const Eigen::Matrix3d r = free_rot_ * (b.rot_ - a.rot_) * free_rot_, p = free_trans_ * (b.trans_ - a.trans_) * free_trans_;
    C->setZero();
    C->topLeftCorner<3, 3>() = r * r;
    C->bottomRightCorner<3, 3>() = p * p;
    return true;
  }

  // Largest sigma of a 3x3 block and its direction.
  static double largest(const Eigen::Matrix3d &C, Eigen::Vector3d *dir) {
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(C);
    if (dir) *dir = es.eigenvectors().col(2);
    return std::sqrt(std::max(0.0, es.eigenvalues()[2]));
  }

 private:
  // Projector on the directions with an eigenvalue <= none.
  static Eigen::Matrix3d free(const Eigen::Matrix3d &dirs, const Eigen::Vector3d &eig, double none) {
    Eigen::Matrix3d F = Eigen::Matrix3d::Zero();
    for (int i = 0; i < 3; i++)
      if (eig[i] <= none) F += dirs.col(i) * dirs.col(i).transpose();
    return F;
  }
  // C in the held directions; in the free ones the sigma of a match, from when they were last held.
  static Eigen::Matrix3d held(const Eigen::Matrix3d &C, const Eigen::Matrix3d &F, double sigma) {
    const Eigen::Matrix3d H = Eigen::Matrix3d::Identity() - F;
    return H * C * H + sigma * sigma * F;
  }
  Eigen::Matrix3d capped(const Eigen::Matrix3d &S) const {
    const double s = S.trace();  // >= the largest eigenvalue
    if (s <= prm_.max_sigma) return S;
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(S);
    return es.eigenvectors() * es.eigenvalues().cwiseMin(prm_.max_sigma).asDiagonal() * es.eigenvectors().transpose();
  }
  void advance(double t, double path) {
    const double dt = std::max(0.0, t - t_), d = std::max(0.0, path - path_), rad = M_PI / 180;
    const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
    trans_ = capped(trans_ + speed_ * dt + 0.5 * prm_.accel * dt * dt * free_trans_ + prm_.drift_per_m * d * I);
    speed_ += prm_.accel * dt * free_trans_;
    rot_ += prm_.gyro_deg * rad * dt * free_rot_ + prm_.drift_rot_deg_per_m * rad * d * I;
    t_ = std::max(t_, t);
    path_ = std::max(path_, path);
  }

  GrowthParams prm_;
  bool valid_ = false;
  double t_ = 0, path_ = 0;
  Matrix6 base_ = Matrix6::Zero();
  Eigen::Matrix<double, 6, 1> offset_ = Eigen::Matrix<double, 6, 1>::Zero();
  // Square roots of the growth's covariance (sigmas), and the rate of the translation's.
  Eigen::Matrix3d rot_ = Eigen::Matrix3d::Zero(), trans_ = Eigen::Matrix3d::Zero(), speed_ = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d free_rot_ = Eigen::Matrix3d::Zero(), free_trans_ = Eigen::Matrix3d::Zero();
};

}  // namespace star_slam
