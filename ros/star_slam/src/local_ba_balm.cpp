// The only file that includes BALM2's headers (they define globals and non-inline functions).
//
// BALM2 (third_party/BALM, unmodified) provides the voxel map, the plane selection and the
// residual / Jacobian / Hessian of the BA cost. The Levenberg-Marquardt loop below is ours,
// written after BALM2::damping_iter, for three reasons:
//  - damping_iter calls exit(0) when a frame sees fewer than 20 planes;
//  - its Hessian routine (left_evaluate_acc2) leaks memory on every call, which an online
//    node cannot afford; the right-perturbation routine (acc_evaluate2) does not;
//  - a sliding window needs the oldest pose fixed. damping_iter solves for all poses and
//    re-anchors afterwards.
#include <ros/ros.h>  // bavoxel.hpp uses ros::Time

#include "tools.hpp"

#include "bavoxel.hpp"

#include "star_slam/local_ba.h"

namespace star_slam {

namespace {

Eigen::Matrix3d skew(const Eigen::Vector3d &v) {
  Eigen::Matrix3d m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}

// Odometry prior: sum over free poses b (a = b - 1) of r' W r with
//   r_rot = Log(Rz' Ra' Rb),  r_pos = Ra' (pb - pa) - pz,   (Rz, pz) = relative odometry pose.
// State per pose as in BALM2's right update: R <- R Exp(dtheta), p <- p + dp; order (dtheta, dp).
struct OdomPrior {
  int n_fixed = 1;
  double w_rot = 0, w_pos = 0;
  vector<Eigen::Matrix3d> Rz;  // index b
  vector<Eigen::Vector3d> pz;
  // Gravity prior: sum over free poses of w_g |R' z0 - gz|^2, z0 = world z axis in the working
  // frame, gz = world z axis in the body frame according to the odometry.
  double w_g = 0;
  Eigen::Vector3d z0 = Eigen::Vector3d::UnitZ();
  vector<Eigen::Vector3d> gz;
  bool on() const { return w_rot > 0 || w_g > 0; }

  // Returns the cost; adds Hessian and gradient (of the cost, not half of it) when H != nullptr.
  double eval(const vector<IMUST> &x, Eigen::MatrixXd *H, Eigen::VectorXd *g) const {
    double cost = 0;
    if (!on()) return cost;
    for (int b = n_fixed; w_g > 0 && b < (int)x.size(); b++) {
      const Eigen::Vector3d zb = x[b].R.transpose() * z0;
      const Eigen::Vector3d r = zb - gz[b];
      cost += w_g * r.squaredNorm();
      if (!H) continue;
      const Eigen::Matrix3d J = skew(zb);  // d(R Exp(dtheta))' z0 = skew(R' z0) dtheta
      const int ib = 6 * (b - n_fixed);
      H->block<3, 3>(ib, ib) += 2 * w_g * J.transpose() * J;
      g->segment<3>(ib) += 2 * w_g * J.transpose() * r;
    }
    for (int b = n_fixed; w_rot > 0 && b < (int)x.size(); b++) {
      const int a = b - 1;
      const Eigen::AngleAxisd aa(Eigen::Matrix3d(Rz[b].transpose() * x[a].R.transpose() * x[b].R));
      const Eigen::Vector3d r_rot = aa.angle() * aa.axis();
      const Eigen::Vector3d u = x[a].R.transpose() * (x[b].p - x[a].p);
      const Eigen::Vector3d r_pos = u - pz[b];
      cost += w_rot * r_rot.squaredNorm() + w_pos * r_pos.squaredNorm();
      if (!H) continue;
      Eigen::Matrix<double, 6, 6> Ja = Eigen::Matrix<double, 6, 6>::Zero(), Jb = Ja, W = Ja;
      W.diagonal() << w_rot, w_rot, w_rot, w_pos, w_pos, w_pos;
      Eigen::Matrix<double, 6, 1> r;
      r << r_rot, r_pos;
      Jb.topLeftCorner<3, 3>().setIdentity();
      Jb.bottomRightCorner<3, 3>() = x[a].R.transpose();
      Ja.topLeftCorner<3, 3>() = -x[b].R.transpose() * x[a].R;
      Ja.bottomLeftCorner<3, 3>() = skew(u);
      Ja.bottomRightCorner<3, 3>() = -x[a].R.transpose();
      const int ib = 6 * (b - n_fixed), ia = 6 * (a - n_fixed);
      H->block<6, 6>(ib, ib) += 2 * Jb.transpose() * W * Jb;
      g->segment<6>(ib) += 2 * Jb.transpose() * W * r;
      if (a >= n_fixed) {
        H->block<6, 6>(ia, ia) += 2 * Ja.transpose() * W * Ja;
        H->block<6, 6>(ia, ib) += 2 * Ja.transpose() * W * Jb;
        H->block<6, 6>(ib, ia) += 2 * Jb.transpose() * W * Ja;
        g->segment<6>(ia) += 2 * Ja.transpose() * W * r;
      }
    }
    return cost;
  }
};

}  // namespace

LocalBaResult local_ba(const std::vector<Cloud::ConstPtr> &clouds, PoseVec &poses, int n_fixed,
                       const PoseVec &odom, const LocalBaParams &prm) {
  LocalBaResult res;
  const int n = poses.size();
  if (n_fixed < 1 || n - n_fixed < 1 || (int)clouds.size() != n) return res;

  // Work in the frame of the first pose, as BALM2's benchmark does, or in the world frame.
  Pose T0 = poses[0];
  if (prm.world_grid) {
    T0 = Pose::Identity();
    T0.translation().setConstant(-prm.grid_offset);
  }
  vector<IMUST> x(n);
  for (int i = 0; i < n; i++) {
    const Pose T = T0.inverse() * poses[i];
    x[i].R = T.linear();
    x[i].p = T.translation();
  }

  OdomPrior prior;
  prior.n_fixed = n_fixed;
  if (prm.odom_sigma_rot > 0 && prm.odom_sigma_trans > 0 && (int)odom.size() == n) {
    prior.w_rot = 1 / (prm.odom_sigma_rot * prm.odom_sigma_rot);
    prior.w_pos = 1 / (prm.odom_sigma_trans * prm.odom_sigma_trans);
    prior.Rz.resize(n);
    prior.pz.resize(n);
    for (int b = n_fixed; b < n; b++) {
      const Pose Z = odom[b - 1].inverse() * odom[b];
      prior.Rz[b] = Z.linear();
      prior.pz[b] = Z.translation();
    }
  }
  if (prm.gravity_sigma > 0 && (int)odom.size() == n) {
    prior.w_g = 1 / (prm.gravity_sigma * prm.gravity_sigma);
    prior.z0 = T0.linear().transpose() * Eigen::Vector3d::UnitZ();
    prior.gz.resize(n);
    for (int b = n_fixed; b < n; b++) prior.gz[b] = odom[b].linear().transpose() * Eigen::Vector3d::UnitZ();
  }

  win_size = n;  // must be set before any voxel is created and stay fixed until they are freed
  voxel_size = prm.voxel_size;
  for (int i = 0; i < 3; i++) eigen_value_array[i] = prm.eigen_thresholds[i];

  unordered_map<VOXEL_LOC, OCTO_TREE_ROOT *> surf_map;
  pcl::PointCloud<PointType> pl;
  for (int i = 0; i < n; i++) {
    pl.clear();
    pl.reserve(clouds[i]->size());
    for (const auto &p : clouds[i]->points) {
      PointType q;
      q.x = p.x; q.y = p.y; q.z = p.z;
      pl.push_back(q);
    }
    cut_voxel(surf_map, pl, x[i], i);
  }

  {
    VOX_HESS voxhess;  // holds pointers into surf_map
    for (auto &kv : surf_map) {
      kv.second->recut(win_size);
      kv.second->tras_opt(voxhess, win_size);
    }
    res.planes = voxhess.plvec_voxels.size();
    vector<int> seen(n, 0);
    double points = 0;
    for (const auto *v : voxhess.plvec_voxels)
      for (int j = 0; j < n; j++)
        if ((*v)[j].N != 0) {
          seen[j]++;
          points += (*v)[j].N;
        }
    res.min_planes_per_frame = *min_element(seen.begin(), seen.end());

    if (res.min_planes_per_frame >= prm.min_planes_per_frame) {
      BALM2 opt;
      const int m = 6 * (n - n_fixed);
      Eigen::MatrixXd Hess(6 * n, 6 * n), H(m, m), D(m, m);
      Eigen::VectorXd JacT(6 * n), g(m), dx(m);
      D.setZero();
      vector<IMUST> x_tmp = x, x_ab(n);
      // Total cost = BA cost / point_sigma^2 + prior. point_sigma is the RMS point-to-plane
      // distance of this window before optimisation, so both terms are in units of chi^2.
      double s = 1, ba1 = 0, ba2 = 0;
      double u = 0.01, v = 2, r1 = 0, r2 = 0, gain_sum = 0;
      bool calc_hess = true;
      for (int it = 0; it < prm.max_iterations; it++) {
        res.iterations = it + 1;
        if (calc_hess) {
          ba1 = opt.divide_thread_right(x, voxhess, x_ab, Hess, JacT);
          if (it == 0) {
            res.residual_before = ba1;
            res.point_sigma = sqrt(ba1 / max(points, 1.0));
            if (prior.on() && ba1 > 0) s = max(points, 1.0) / ba1;
          }
          H = s * Hess.bottomRightCorner(m, m);
          g = s * JacT.tail(m);
          r1 = s * ba1 + prior.eval(x, &H, &g);
        }
        D.diagonal() = H.diagonal();
        dx = (H + u * D).ldlt().solve(-g);
        if (!dx.allFinite()) break;
        for (int j = n_fixed; j < n; j++) {  // right update: R <- R Exp(dtheta), p <- p + dp
          x_tmp[j].R = x[j].R * Exp(dx.segment<3>(6 * (j - n_fixed)));
          x_tmp[j].p = x[j].p + dx.segment<3>(6 * (j - n_fixed) + 3);
        }
        const double predicted = 0.5 * dx.dot(u * D * dx - g);
        ba2 = opt.only_residual(x_tmp, voxhess, x_ab);
        r2 = s * ba2 + prior.eval(x_tmp, nullptr, nullptr);
        double q = r1 - r2;
        const bool converged = fabs(r1 - r2) / r1 < 1e-6;
        if (q > 0) {
          x = x_tmp;
          q = q / predicted;
          gain_sum += q;
          res.accepted_steps++;
          v = 2;
          q = 1 - pow(2 * q - 1, 3);
          u *= (q < one_three ? one_three : q);
          calc_hess = true;
          r1 = r2;
          ba1 = ba2;
        } else {
          u = u * v;
          v = 2 * v;
          calc_hess = false;
        }
        if (converged) break;
      }
      res.residual_after = ba1;
      res.prior_after = prior.eval(x, nullptr, nullptr);
      res.optimized = res.accepted_steps > 0;
      if (res.accepted_steps) res.mean_gain_ratio = gain_sum / res.accepted_steps;
    }
  }
  for (auto &kv : surf_map) delete kv.second;
  surf_map.clear();

  if (res.optimized)
    for (int i = n_fixed; i < n; i++) {
      Pose T = Pose::Identity();
      T.linear() = x[i].R;
      T.translation() = x[i].p;
      poses[i] = normalized(T0 * T);
    }
  return res;
}

}  // namespace star_slam
