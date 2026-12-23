// Keyframe pose graph (GTSAM iSAM2): odometry edges from local mapping, loop edges.
#pragma once

#include <memory>

#include "star_slam/types.h"

namespace star_slam {

struct PoseGraphParams {
  double odom_sigma_rot = 0.0005;   // [rad] per keyframe step
  double odom_sigma_trans = 0.01;   // [m]
  double loop_sigma_rot = 0.003;    // [rad]
  double loop_sigma_trans = 0.03;   // [m]
  double prior_sigma_rot = 1e-4;    // first keyframe of a session without a prior map
  double prior_sigma_trans = 1e-3;
};

class PoseGraph {
 public:
  explicit PoseGraph(const PoseGraphParams &params);
  ~PoseGraph();
  // Adds keyframe `id` (ids are consecutive from 0). The first one gets a prior at `pose`;
  // later ones an odometry edge `prev_T_this` to id - 1. `extra`: covariance on top of the odometry
  // sigmas (body frame of this keyframe, order rotation, translation).
  void add_keyframe(int id, const Pose &initial, const Pose &prev_T_this,
                    const Eigen::Matrix<double, 6, 6> *extra = nullptr);
  // Fixed keyframe (e.g. from a prior map): strong prior, no odometry edge.
  void add_fixed(int id, const Pose &pose);
  void add_loop(int from, int to, const Pose &from_T_to);
  // For localization on a prior map: a first keyframe with no prior of its own (give it one with
  // add_prior before the next update), and an absolute pose measurement of keyframe `id`.
  void add_start(int id, const Pose &initial);
  void add_prior(int id, const Pose &pose, double sigma_rot, double sigma_trans);
  // The same with a full covariance (body frame of `pose`, order rotation, translation) and, for
  // huber_k > 0, a Huber kernel on the norm of the whitened error.
  void add_prior(int id, const Pose &pose, const Eigen::Matrix<double, 6, 6> &covariance, double huber_k);
  void update(int extra_iterations = 0);
  Pose pose(int id) const;
  int size() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace star_slam
