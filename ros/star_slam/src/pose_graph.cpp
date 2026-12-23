#include "star_slam/pose_graph.h"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

namespace star_slam {

namespace {
gtsam::Pose3 to_gtsam(const Pose &T) { return gtsam::Pose3(T.matrix()); }
gtsam::noiseModel::Diagonal::shared_ptr sigmas(double rot, double trans) {
  gtsam::Vector6 s;
  s << rot, rot, rot, trans, trans, trans;  // GTSAM Pose3 tangent: rotation first
  return gtsam::noiseModel::Diagonal::Sigmas(s);
}
}  // namespace

struct PoseGraph::Impl {
  PoseGraphParams prm;
  gtsam::ISAM2 isam;
  gtsam::NonlinearFactorGraph new_factors;
  gtsam::Values new_values;
  gtsam::Values estimate;
  int n = 0;
  static gtsam::ISAM2Params isam_params() {
    gtsam::ISAM2Params p;
    p.relinearizeThreshold = 0.01;
    p.relinearizeSkip = 1;
    return p;
  }
  explicit Impl(const PoseGraphParams &p) : prm(p), isam(isam_params()) {}
};

PoseGraph::PoseGraph(const PoseGraphParams &params) : impl_(new Impl(params)) {}
PoseGraph::~PoseGraph() = default;

void PoseGraph::add_keyframe(int id, const Pose &initial, const Pose &prev_T_this,
                             const Eigen::Matrix<double, 6, 6> *extra) {
  auto &d = *impl_;
  if (d.n == 0) {
    d.new_factors.add(gtsam::PriorFactor<gtsam::Pose3>(
        id, to_gtsam(initial), sigmas(d.prm.prior_sigma_rot, d.prm.prior_sigma_trans)));
  } else {
    gtsam::SharedNoiseModel noise = sigmas(d.prm.odom_sigma_rot, d.prm.odom_sigma_trans);
    if (extra) {
      Eigen::Matrix<double, 6, 6> C = *extra;
      C.diagonal().head<3>().array() += d.prm.odom_sigma_rot * d.prm.odom_sigma_rot;
      C.diagonal().tail<3>().array() += d.prm.odom_sigma_trans * d.prm.odom_sigma_trans;
      noise = gtsam::noiseModel::Gaussian::Covariance(C);
    }
    d.new_factors.add(gtsam::BetweenFactor<gtsam::Pose3>(id - 1, id, to_gtsam(prev_T_this), noise));
  }
  d.new_values.insert(id, to_gtsam(initial));
  d.n++;
}

void PoseGraph::add_fixed(int id, const Pose &pose) {
  auto &d = *impl_;
  d.new_factors.add(gtsam::PriorFactor<gtsam::Pose3>(id, to_gtsam(pose), sigmas(1e-6, 1e-5)));
  d.new_values.insert(id, to_gtsam(pose));
  d.n++;
}

void PoseGraph::add_start(int id, const Pose &initial) {
  auto &d = *impl_;
  d.new_values.insert(id, to_gtsam(initial));
  d.n++;
}

void PoseGraph::add_prior(int id, const Pose &pose, double sigma_rot, double sigma_trans) {
  // Plain Gaussian, as for loops (add_loop): wrong matches are kept out by the checks.
  impl_->new_factors.add(gtsam::PriorFactor<gtsam::Pose3>(id, to_gtsam(pose), sigmas(sigma_rot, sigma_trans)));
}

void PoseGraph::add_prior(int id, const Pose &pose, const Eigen::Matrix<double, 6, 6> &covariance, double huber_k) {
  gtsam::SharedNoiseModel noise = gtsam::noiseModel::Gaussian::Covariance(covariance);
  if (huber_k > 0)
    noise = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(huber_k), noise);
  impl_->new_factors.add(gtsam::PriorFactor<gtsam::Pose3>(id, to_gtsam(pose), noise));
}

void PoseGraph::add_loop(int from, int to, const Pose &from_T_to) {
  auto &d = *impl_;
  // Plain Gaussian. A robust kernel (Cauchy, as LIO-SAM uses) gives a loop that disagrees with
  // the drifted estimate by many sigma almost no weight, i.e. it refuses exactly the loops that
  // matter. Wrong loops are kept out by the checks in verify_loop instead.
  auto noise = sigmas(d.prm.loop_sigma_rot, d.prm.loop_sigma_trans);
  d.new_factors.add(gtsam::BetweenFactor<gtsam::Pose3>(from, to, to_gtsam(from_T_to), noise));
}

void PoseGraph::update(int extra_iterations) {
  auto &d = *impl_;
  d.isam.update(d.new_factors, d.new_values);
  for (int i = 0; i < extra_iterations; i++) d.isam.update();
  d.new_factors.resize(0);
  d.new_values.clear();
  d.estimate = d.isam.calculateEstimate();
}

Pose PoseGraph::pose(int id) const {
  Pose T;
  T.matrix() = impl_->estimate.at<gtsam::Pose3>(id).matrix();
  return T;
}

int PoseGraph::size() const { return impl_->n; }

}  // namespace star_slam
