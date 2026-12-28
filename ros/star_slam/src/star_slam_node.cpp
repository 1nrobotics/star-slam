// star_slam node: the back end behind an unmodified FAST-LIO2 (mode `star` of launch/star_slam.launch).
//
// in   ~odom_topic   nav_msgs/Odometry       FAST-LIO2 pose of the IMU at scan end
//      ~cloud_topic  sensor_msgs/PointCloud2 the same scan, undistorted, in the IMU frame
// out  ~odometry          nav_msgs/Odometry        pose in the world frame, one per scan: the
//                                                  back end's correction x FAST-LIO2's pose. Jumps
//                                                  when a loop is closed
//      ~cloud_registered  sensor_msgs/PointCloud2  the scan in the world frame (only with subscribers)
//      ~status            std_msgs/String (JSON)   1 Hz (wall clock)
//      TF ~world_frame -> ~body_frame (~publish_tf)
//      ~local_odometry    nav_msgs/Odometry        only with ~local_output: the robot's body in a level
//      ~local_cloud       sensor_msgs/PointCloud2  frame, without the jumps, and the scan in that frame
//                                                  (local_frame.h; docs/modes.md, section 3b)
//      ~finish (std_srvs/Trigger)  process what is pending, optimise the pose graph once more
//                                  and, with ~out_dir set, write the result files, map.pcd and
//                                  the map directory out_dir/map
//      ~save_map (std_srvs/Trigger) write the map directory now (keyframes in the pose graph so
//                                  far) to ~map_save_dir, default out_dir/map
// in   IMU (~imu_topic, default: FAST-LIO2's common/imu_topic) only for the gravity direction
//      stored with the map (map_io.h)
//
// The outputs have the names and meaning of the other two modes (docs/modes.md, section 3).
// Stamps are FAST-LIO2's: scan end. Twist is not filled; the covariance is FAST-LIO2's,
// copied without rotating it by the correction (mapping; localization: below).
//
// Files: nothing is written unless ~out_dir is set. ~record_realtime additionally writes every
// published pose to out_dir/realtime_poses.txt as it is published (the offline runs use it).
//
// Localization (~map_dir set: a map directory written by a mapping run, map_io.h): the map is
// loaded and fixed, nothing is mapped (docs/map_localization.md). Outputs then:
//      TF ~odom_frame -> ~body_frame   FAST-LIO2's pose, from the first scan on
//      TF ~map_frame -> ~odom_frame    the correction, once localized
//      ~odometry, ~cloud_registered    in ~map_frame, once localized; the covariance is that of
//                                      the pose in the map (loc_covariance.h; rotation about the
//                                      map's axes), also while lost
//      ~correction_jump geometry_msgs/TransformStamped  the correction was changed in one step by
//                                      more than the smoother's limits: new_T_old in ~map_frame
//                                      (correction_smoother.h); smaller changes fade in
//      ~status also at once when loc_state changes
//      ~finish writes scan_poses.txt, keyframes.txt, matches.txt (and realtime_poses.txt) to out_dir
// in   the IMU and the lidar topic (common/lid_topic; only when its messages arrive) to notice that
//      the input stops or is interrupted (input_watch.h)
//
// Mapping: when FAST-LIO2's odometry has failed (mapping_check.h, docs/mapping_failure.md) ~status
// says `failed` and why, no more poses are published and nothing more gets into the map. It has to
// be started again; the map up to the failure can still be saved.
// Localization: when the input stamps go backwards (a bag started again) the localizer starts from
// scratch. Counted in `resets`.
#include <cmath>
#include <deque>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <nav_msgs/Odometry.h>
#include <pcl/common/io.h>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <tf2_ros/transform_broadcaster.h>
#include <topic_tools/shape_shifter.h>

#include <sensor_msgs/Imu.h>

#include "star_slam/backend.h"
#include "star_slam/correction_smoother.h"
#include "star_slam/input_watch.h"
#include "star_slam/local_frame.h"
#include "star_slam/localizer.h"
#include "star_slam/map_io.h"
#include "star_slam/mapping_check.h"

using namespace star_slam;

namespace {

BackendParams read_params(ros::NodeHandle &pnh) {
  BackendParams prm;
  pnh.param("keyframe/scans", prm.scans_per_keyframe, prm.scans_per_keyframe);
  pnh.param("keyframe/min_trans", prm.keyframe_min_trans, prm.keyframe_min_trans);
  pnh.param("keyframe/min_rot_deg", prm.keyframe_min_rot_deg, prm.keyframe_min_rot_deg);
  pnh.param("keyframe/downsample", prm.keyframe_downsample, prm.keyframe_downsample);
  pnh.param("local_ba/enable", prm.enable_local_ba, prm.enable_local_ba);
  pnh.param("local_ba/window", prm.window, prm.window);
  pnh.param("local_ba/fixed_neighbors", prm.fixed_neighbors, prm.fixed_neighbors);
  pnh.param("local_ba/neighbor_radius", prm.neighbor_radius, prm.neighbor_radius);
  pnh.param("local_ba/fixed_preceding", prm.fixed_preceding, prm.fixed_preceding);
  pnh.param("local_ba/odom_sigma_rot", prm.ba.odom_sigma_rot, prm.ba.odom_sigma_rot);
  pnh.param("local_ba/odom_sigma_trans", prm.ba.odom_sigma_trans, prm.ba.odom_sigma_trans);
  pnh.param("local_ba/gravity_sigma", prm.ba.gravity_sigma, prm.ba.gravity_sigma);
  pnh.param("local_ba/world_grid", prm.ba.world_grid, prm.ba.world_grid);
  pnh.param("local_ba/grid_offset", prm.ba.grid_offset, prm.ba.grid_offset);
  pnh.param("local_ba/voxel_size", prm.ba.voxel_size, prm.ba.voxel_size);
  pnh.param("local_ba/max_iterations", prm.ba.max_iterations, prm.ba.max_iterations);
  pnh.param("local_ba/min_planes_per_frame", prm.ba.min_planes_per_frame, prm.ba.min_planes_per_frame);
  std::vector<double> eig;
  if (pnh.getParam("local_ba/eigen_thresholds", eig) && eig.size() == 3)
    for (int i = 0; i < 3; i++) prm.ba.eigen_thresholds[i] = eig[i];
  pnh.param("loop/enable", prm.enable_loop, prm.enable_loop);
  pnh.param("loop/search_radius", prm.loop.search_radius, prm.loop.search_radius);
  pnh.param("loop/min_time_gap", prm.loop.min_time_gap, prm.loop.min_time_gap);
  pnh.param("loop/every_n_keyframes", prm.loop.every_n_keyframes, prm.loop.every_n_keyframes);
  pnh.param("loop/submap_half_width", prm.loop.submap_half_width, prm.loop.submap_half_width);
  pnh.param("loop/downsample", prm.loop.downsample, prm.loop.downsample);
  pnh.param("loop/max_correspondence", prm.loop.max_correspondence, prm.loop.max_correspondence);
  pnh.param("loop/inlier_distance", prm.loop.inlier_distance, prm.loop.inlier_distance);
  pnh.param("loop/min_inlier_ratio", prm.loop.min_inlier_ratio, prm.loop.min_inlier_ratio);
  pnh.param("loop/max_inlier_rmse", prm.loop.max_inlier_rmse, prm.loop.max_inlier_rmse);
  pnh.param("loop/max_correction_trans", prm.loop.max_correction_trans, prm.loop.max_correction_trans);
  pnh.param("loop/max_correction_rot_deg", prm.loop.max_correction_rot_deg, prm.loop.max_correction_rot_deg);
  pnh.param("loop/none_trans", prm.loop_degeneracy.none_trans, prm.loop_degeneracy.none_trans);
  pnh.param("loop/none_rot", prm.loop_degeneracy.none_rot, prm.loop_degeneracy.none_rot);
  pnh.param("mapping/none_trans", prm.check_none_trans, prm.check_none_trans);
  pnh.param("mapping/unconstrained_keyframes", prm.max_unconstrained, prm.max_unconstrained);
  pnh.param("mapping/submap_keyframes", prm.check_submap, prm.check_submap);
  pnh.param("graph/odom_sigma_rot", prm.graph.odom_sigma_rot, prm.graph.odom_sigma_rot);
  pnh.param("graph/odom_sigma_trans", prm.graph.odom_sigma_trans, prm.graph.odom_sigma_trans);
  pnh.param("graph/loop_sigma_rot", prm.graph.loop_sigma_rot, prm.graph.loop_sigma_rot);
  pnh.param("graph/loop_sigma_trans", prm.graph.loop_sigma_trans, prm.graph.loop_sigma_trans);
  return prm;
}

MappingCheckParams read_check_params(ros::NodeHandle &pnh) {
  MappingCheckParams p;
  pnh.param("mapping/max_step", p.max_step, p.max_step);
  pnh.param("mapping/max_scan_gap", p.max_scan_gap, p.max_scan_gap);
  pnh.param("mapping/max_imu_gap", p.max_imu_gap, p.max_imu_gap);
  return p;
}

LocalizerParams read_loc_params(ros::NodeHandle &pnh, const BackendParams &b) {
  LocalizerParams p;
  p.scans_per_keyframe = b.scans_per_keyframe;
  p.keyframe_min_trans = b.keyframe_min_trans;
  p.keyframe_min_rot_deg = b.keyframe_min_rot_deg;
  p.keyframe_downsample = b.keyframe_downsample;
  p.match = b.loop;  // the loop closer's registration and checks, unless given below
  p.graph = b.graph;
  p.match_sigma_rot = b.graph.loop_sigma_rot;
  p.match_sigma_trans = b.graph.loop_sigma_trans;
  pnh.param("localization/source_keyframes", p.source_keyframes, p.source_keyframes);
  pnh.param("localization/target_radius", p.target_radius, p.target_radius);
  pnh.param("localization/target_keyframes", p.target_keyframes, p.target_keyframes);
  pnh.param("localization/match_sigma_rot", p.match_sigma_rot, p.match_sigma_rot);
  pnh.param("localization/match_sigma_trans", p.match_sigma_trans, p.match_sigma_trans);
  pnh.param("localization/downsample", p.match.downsample, p.match.downsample);
  pnh.param("localization/max_correspondence", p.match.max_correspondence, p.match.max_correspondence);
  pnh.param("localization/inlier_distance", p.match.inlier_distance, p.match.inlier_distance);
  pnh.param("localization/min_inlier_ratio", p.match.min_inlier_ratio, p.match.min_inlier_ratio);
  pnh.param("localization/max_inlier_rmse", p.match.max_inlier_rmse, p.match.max_inlier_rmse);
  pnh.param("localization/max_correction_trans", p.match.max_correction_trans, p.match.max_correction_trans);
  pnh.param("localization/max_correction_rot_deg", p.match.max_correction_rot_deg, p.match.max_correction_rot_deg);
  pnh.param("localization/search_radius", p.search_radius, p.search_radius);
  pnh.param("localization/lost_radius_per_m", p.lost_radius_per_m, p.lost_radius_per_m);
  pnh.param("localization/max_search_radius", p.max_search_radius, p.max_search_radius);
  pnh.param("localization/global_search", p.global_search, p.global_search);
  pnh.param("localization/bbs_resolution", p.bbs.resolution, p.bbs.resolution);
  pnh.param("localization/bbs_yaw_step_deg", p.bbs.yaw_step_deg, p.bbs.yaw_step_deg);
  pnh.param("localization/bbs_max_range", p.bbs.max_range, p.bbs.max_range);
  pnh.param("localization/bbs_position_radius", p.bbs.position_radius, p.bbs.position_radius);
  pnh.param("localization/bbs_position_height", p.bbs.position_height, p.bbs.position_height);
  pnh.param("localization/bbs_min_score", p.bbs.min_score, p.bbs.min_score);
  pnh.param("localization/bbs_candidates", p.bbs.candidates, p.bbs.candidates);
  pnh.param("localization/bbs_relative_score", p.bbs.relative_score, p.bbs.relative_score);
  pnh.param("localization/bbs_max_points", p.bbs.max_points, p.bbs.max_points);
  pnh.param("localization/max_free_space_conflict", p.max_free_space_conflict, p.max_free_space_conflict);
  pnh.param("localization/search_min_trans", p.search_min_trans, p.search_min_trans);
  pnh.param("localization/search_min_inlier", p.search_min_inlier, p.search_min_inlier);
  pnh.param("localization/well_trans", p.degeneracy.well_trans, p.degeneracy.well_trans);
  pnh.param("localization/none_trans", p.degeneracy.none_trans, p.degeneracy.none_trans);
  pnh.param("localization/well_rot", p.degeneracy.well_rot, p.degeneracy.well_rot);
  pnh.param("localization/none_rot", p.degeneracy.none_rot, p.degeneracy.none_rot);
  pnh.param("localization/huber_k", p.huber_k, p.huber_k);
  pnh.param("localization/confirm_matches", p.confirm_matches, p.confirm_matches);
  pnh.param("localization/distinct_trans", p.distinct_trans, p.distinct_trans);
  pnh.param("localization/distinct_rot_deg", p.distinct_rot_deg, p.distinct_rot_deg);
  pnh.param("localization/ambiguous_margin", p.ambiguous_margin, p.ambiguous_margin);
  pnh.param("localization/confirm_trans", p.confirm_trans, p.confirm_trans);
  pnh.param("localization/confirm_rot_deg", p.confirm_rot_deg, p.confirm_rot_deg);
  pnh.param("localization/confirm_path", p.confirm_path, p.confirm_path);
  pnh.param("localization/lost_after", p.lost_after, p.lost_after);
  pnh.param("localization/probation_path", p.probation_path, p.probation_path);
  pnh.param("localization/probation_misses", p.probation_misses, p.probation_misses);
  pnh.param("localization/lost_sigma", p.lost_sigma, p.lost_sigma);
  pnh.param("localization/shifted_matches", p.shifted_matches, p.shifted_matches);
  pnh.param("localization/max_scan_gap", p.max_scan_gap, p.max_scan_gap);
  pnh.param("localization/max_speed", p.max_speed, p.max_speed);
  pnh.param("localization/max_turn_deg", p.max_turn_deg, p.max_turn_deg);
  pnh.param("localization/resume_max_gap", p.resume_max_gap, p.resume_max_gap);
  pnh.param("localization/restart_gap", p.restart_gap, p.restart_gap);
  pnh.param("localization/growth_accel", p.growth.accel, p.growth.accel);
  pnh.param("localization/growth_gyro_deg", p.growth.gyro_deg, p.growth.gyro_deg);
  pnh.param("localization/growth_per_m", p.growth.drift_per_m, p.growth.drift_per_m);
  pnh.param("localization/growth_rot_deg_per_m", p.growth.drift_rot_deg_per_m, p.growth.drift_rot_deg_per_m);
  p.growth.max_sigma = p.max_search_radius;
  p.bbs.distinct_trans = p.distinct_trans;
  p.bbs.distinct_rot_deg = p.distinct_rot_deg;
  return p;
}

LocalFrameParams read_local_params(ros::NodeHandle &pnh) {
  LocalFrameParams p;
  pnh.param("local_output/level_seconds", p.level_seconds, p.level_seconds);
  std::vector<double> body, start;
  if (!pnh.getParam("local_output/body_in_imu", body) || body.size() != 6)
    throw std::runtime_error("star_slam: ~local_output/body_in_imu must be [x, y, z, roll, pitch, yaw] (m, deg)");
  if (!pnh.getParam("local_output/start", start) || start.size() != 4)
    throw std::runtime_error("star_slam: ~local_output/start must be [x, y, z, yaw] (m, deg)");
  const double deg = M_PI / 180;
  p.imu_T_body = make_pose(Eigen::AngleAxisd(body[5] * deg, Eigen::Vector3d::UnitZ()) *
                               Eigen::AngleAxisd(body[4] * deg, Eigen::Vector3d::UnitY()) *
                               Eigen::AngleAxisd(body[3] * deg, Eigen::Vector3d::UnitX()),
                           Eigen::Vector3d(body[0], body[1], body[2]));
  p.start = Eigen::Vector3d(start[0], start[1], start[2]);
  p.start_yaw = start[3] * deg;
  return p;
}

SmootherParams read_smoother_params(ros::NodeHandle &pnh) {
  SmootherParams p;
  pnh.param("localization/smooth", p.enable, p.enable);
  pnh.param("localization/smooth_speed", p.speed, p.speed);
  pnh.param("localization/smooth_rot_speed_deg", p.rot_speed_deg, p.rot_speed_deg);
  pnh.param("localization/jump_trans", p.jump_trans, p.jump_trans);
  pnh.param("localization/jump_rot_deg", p.jump_rot_deg, p.jump_rot_deg);
  return p;
}

class Node {
 public:
  Node(ros::NodeHandle &nh, ros::NodeHandle &pnh)
      : prm_(read_params(pnh)), backend_(new Backend(prm_)),
        sub_odom_(nh, pnh.param<std::string>("odom_topic", "/Odometry"), 2000),
        sub_cloud_(nh, pnh.param<std::string>("cloud_topic", "/cloud_registered_body"), 2000),
        sync_(sub_odom_, sub_cloud_, 2000) {
    pnh.param<std::string>("world_frame", world_, "world");
    pnh.param<std::string>("map_dir", map_load_dir_, "");
    pnh.param<std::string>("map_frame", map_frame_, "map");
    pnh.param<std::string>("odom_frame", odom_frame_, "odom");
    if (!map_load_dir_.empty()) {
      auto map = std::make_shared<PriorMap>();
      std::string err;
      if (!load_map(map_load_dir_, map.get(), &err) || map->keyframes.empty())
        throw std::runtime_error("star_slam: cannot load map " + map_load_dir_ + ": " + (err.empty() ? "no keyframes" : err));
      map_ = map;
      loc_prm_ = read_loc_params(pnh, prm_);
      smooth_prm_ = read_smoother_params(pnh);
      smoother_ = CorrectionSmoother(smooth_prm_);
      pub_jump_ = pnh.advertise<geometry_msgs::TransformStamped>("correction_jump", 10);
      backend_.reset();  // localization does not map
      initial_ = map_->keyframes.front().pose;
      std::vector<double> ip;
      initial_given_ = pnh.getParam("localization/init_pose", ip) && ip.size() == 7;
      if (initial_given_)
        initial_ = make_pose(Eigen::Quaterniond(ip[6], ip[3], ip[4], ip[5]), Eigen::Vector3d(ip[0], ip[1], ip[2]));
      else if (!ip.empty())
        throw std::runtime_error("star_slam: ~localization/init_pose must be [x, y, z, qx, qy, qz, qw]");
      if (map_->gravity.samples == 0)
        ROS_WARN("star_slam: the map has no gravity direction; the search keeps the guess's roll and pitch");
      if (!map_->failure.empty())
        ROS_WARN_STREAM("star_slam: this map is incomplete: the odometry failed while it was built (" << map_->failure
                        << "), it ends there");
      loc_.reset(new Localizer(loc_prm_, map_, initial_, initial_given_));
      world_ = map_frame_;
      sub_initpose_ = nh.subscribe("/initialpose", 1, &Node::onInitialPose, this);
      ROS_INFO_STREAM("star_slam: localization in " << map_load_dir_ << " (" << map_->keyframes.size()
                      << " keyframes); searching "
                      << (initial_given_ ? "around ~localization/init_pose only"
                          : loc_prm_.global_search ? "the whole map (no ~localization/init_pose given)"
                                                   : "around the map's first keyframe")
                      << "; /initialpose (in " << map_frame_ << "): around that pose only");
      double max_imu_gap = 0.3;
      pnh.param("localization/max_imu_gap", max_imu_gap, max_imu_gap);
      watch_ = InputWatch(loc_prm_.max_scan_gap, max_imu_gap, steady());
    } else {
      check_ = MappingCheck(read_check_params(pnh));
      watch_ = InputWatch(kMappingStale, kScanTime, steady());
    }
    if (pnh.hasParam("local_output")) {
      if (loc_) throw std::runtime_error("star_slam: ~local_output is for mapping, not with a ~map_dir");
      local_.reset(new LocalFrame(read_local_params(pnh)));
      pnh.param<std::string>("local_output/frame", local_frame_, "local");
      pnh.param<std::string>("local_output/body_frame", local_body_, "base");
      pub_local_odom_ = pnh.advertise<nav_msgs::Odometry>("local_odometry", 100);
      pub_local_cloud_ = pnh.advertise<sensor_msgs::PointCloud2>("local_cloud", 10);
    }
    sub_lidar_ = nh.subscribe<topic_tools::ShapeShifter>(
        pnh.param<std::string>("lidar_topic", nh.param<std::string>("common/lid_topic", "/livox/lidar")), 10,
        [this](const topic_tools::ShapeShifter::ConstPtr &) { watch_.on_lidar(steady()); });
    watch_timer_ = nh.createWallTimer(ros::WallDuration(0.1), &Node::onWatch, this);
    pnh.param<std::string>("body_frame", body_, "imu");
    pnh.param("publish_tf", publish_tf_, true);
    pnh.param<std::string>("out_dir", out_dir_, "");
    pnh.param("record_realtime", record_realtime_, false);
    pnh.param("map_voxel", map_voxel_, 0.1);
    pnh.param<std::string>("map_save_dir", map_dir_, out_dir_.empty() ? "" : out_dir_ + "/map");
    const std::string imu_topic = pnh.param<std::string>("imu_topic", nh.param<std::string>("common/imu_topic", "/livox/imu"));
    sub_imu_ = nh.subscribe(imu_topic, 4000, &Node::onImu, this);
    if (record_realtime_ && !out_dir_.empty()) {
      rt_.open(out_dir_ + "/realtime_poses.txt");
      rt_ << "# t x y z qx qy qz qw\n" << std::setprecision(15);
    }
    pub_odom_ = pnh.advertise<nav_msgs::Odometry>("odometry", 100);
    pub_cloud_ = pnh.advertise<sensor_msgs::PointCloud2>("cloud_registered", 10);
    pub_status_ = pnh.advertise<std_msgs::String>("status", 10);
    srv_ = pnh.advertiseService("finish", &Node::onFinish, this);
    srv_save_ = pnh.advertiseService("save_map", &Node::onSaveMap, this);
    timer_ = nh.createWallTimer(ros::WallDuration(1.0), &Node::onTimer, this);
    sync_.registerCallback(boost::bind(&Node::onScan, this, _1, _2));
    ROS_INFO_STREAM("star_slam: " << sub_odom_.getTopic() << " + " << sub_cloud_.getTopic() << " -> "
                    << pub_odom_.getTopic() << " (" << world_ << " -> " << body_ << "), out_dir '" << out_dir_ << "'");
  }

  // ros::spin() returned without a finish request (Ctrl-C): keep what can be kept.
  void shutdown() {
    if (!finished_ && !out_dir_.empty()) finish();
  }

 private:
  struct Recent {
    double wall, x, y, z;
  };
  static constexpr double kWindow = 2.0;  // s, for rate_hz and max_step_m
  // Mapping: `stale` after 5 scans without one; an IMU gap from the length of a scan on can leave
  // a scan without any IMU sample.
  static constexpr double kMappingStale = 0.5, kScanTime = 0.1;  // s

  static double steady() { return ros::SteadyTime::now().toSec(); }

  void onScan(const nav_msgs::OdometryConstPtr &odom, const sensor_msgs::PointCloud2ConstPtr &msg) {
    const double stamp = odom->header.stamp.toSec();
    if (loc_ && stamp < last_stamp_) {
      ROS_WARN_STREAM("star_slam: input stamp went back from " << std::fixed << last_stamp_ << " to " << stamp
                      << "; starting the localizer from scratch");
      loc_.reset();
      loc_.reset(new Localizer(loc_prm_, map_, initial_, initial_given_));
      loc_->odometry_failed(LocReason::time_jump);
      smoother_ = CorrectionSmoother(smooth_prm_);
      have_correction_ = false;
      pending_correction_ = 0;
      odometry_jumps_ = 0;
      gravity_ = GravityEstimator();
      ++resets_;
    }
    if (!loc_) {
      watch_.on_scan(steady());
      if (failed() || check_.without_imu(stamp)) return;
    }
    const double before = last_stamp_;
    last_stamp_ = stamp;
    pcl::PointCloud<pcl::PointXYZI> scan;
    pcl::fromROSMsg(*msg, scan);
    Cloud::Ptr cloud(new Cloud);
    pcl::copyPointCloud(scan, *cloud);
    const auto &o = odom->pose.pose;
    const Pose T = make_pose(Eigen::Quaterniond(o.orientation.w, o.orientation.x, o.orientation.y, o.orientation.z),
                             Eigen::Vector3d(o.position.x, o.position.y, o.position.z));
    if (loc_) return onScanLoc(odom, scan, cloud, T, stamp);
    const MapFailure why = check_.on_scan(stamp, T);
    if (why != MapFailure::none) {
      std::ostringstream m;
      m << std::fixed << std::setprecision(3);
      if (why == MapFailure::jump) m << "the pose is " << check_.deviation() << " m from where its speed leads";
      else m << "scan at " << stamp << " after the one at " << before;
      return mapping_failed(why, stamp, m.str());
    }
    gravity_.add_pose(stamp, Eigen::Quaterniond(T.linear()));
    if (local_) publish_local(odom->header.stamp, T, scan);
    const Pose W = backend_->add_scan(stamp, T, cloud);
    const Pose C = W * T.inverse();
    if (have_correction_)
      jump_ = std::max(jump_, ((C * T).translation() - (correction_ * T).translation()).norm());
    correction_ = C;
    have_correction_ = true;

    const Eigen::Quaterniond q(W.linear());
    nav_msgs::Odometry out;
    out.header.stamp = odom->header.stamp;
    out.header.frame_id = world_;
    out.child_frame_id = body_;
    out.pose.pose.position.x = W.translation().x();
    out.pose.pose.position.y = W.translation().y();
    out.pose.pose.position.z = W.translation().z();
    out.pose.pose.orientation.x = q.x();
    out.pose.pose.orientation.y = q.y();
    out.pose.pose.orientation.z = q.z();
    out.pose.pose.orientation.w = q.w();
    out.pose.covariance = odom->pose.covariance;
    pub_odom_.publish(out);
    if (publish_tf_) {
      geometry_msgs::TransformStamped t;
      t.header = out.header;
      t.child_frame_id = body_;
      t.transform.translation.x = W.translation().x();
      t.transform.translation.y = W.translation().y();
      t.transform.translation.z = W.translation().z();
      t.transform.rotation = out.pose.pose.orientation;
      br_.sendTransform(t);
    }
    if (rt_.is_open())
      rt_ << stamp << ' ' << W.translation().x() << ' ' << W.translation().y() << ' ' << W.translation().z() << ' '
          << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
    if (pub_cloud_.getNumSubscribers() > 0) {
      pcl::PointCloud<pcl::PointXYZI> world;
      pcl::transformPointCloud(scan, world, W.matrix().cast<float>());
      sensor_msgs::PointCloud2 c;
      pcl::toROSMsg(world, c);
      c.header.stamp = odom->header.stamp;
      c.header.frame_id = world_;
      pub_cloud_.publish(c);
      ++clouds_;
    }
    ++poses_;
    last_wall_ = ros::WallTime::now().toSec();
    recent_.push_back({last_wall_, W.translation().x(), W.translation().y(), W.translation().z()});
  }

  static void fill(const Pose &P, geometry_msgs::Transform *t) {
    const Eigen::Quaterniond q(P.linear());
    t->translation.x = P.translation().x();
    t->translation.y = P.translation().y();
    t->translation.z = P.translation().z();
    t->rotation.x = q.x();
    t->rotation.y = q.y();
    t->rotation.z = q.z();
    t->rotation.w = q.w();
  }

  void send_tf(const ros::Time &stamp, const std::string &parent, const std::string &child, const Pose &P) {
    geometry_msgs::TransformStamped t;
    t.header.stamp = stamp;
    t.header.frame_id = parent;
    t.child_frame_id = child;
    fill(P, &t.transform);
    br_.sendTransform(t);
  }

  void publish_local(const ros::Time &stamp, const Pose &T, const pcl::PointCloud<pcl::PointXYZI> &scan) {
    if (!local_->add_scan(stamp.toSec(), T, gravity_.result())) return;
    const Pose B = local_->body(T);
    const Eigen::Quaterniond q(B.linear());
    nav_msgs::Odometry out;
    out.header.stamp = stamp;
    out.header.frame_id = local_frame_;
    out.child_frame_id = local_body_;
    out.pose.pose.position.x = B.translation().x();
    out.pose.pose.position.y = B.translation().y();
    out.pose.pose.position.z = B.translation().z();
    out.pose.pose.orientation.x = q.x();
    out.pose.pose.orientation.y = q.y();
    out.pose.pose.orientation.z = q.z();
    out.pose.pose.orientation.w = q.w();
    pub_local_odom_.publish(out);
    if (pub_local_cloud_.getNumSubscribers() == 0) return;
    pcl::PointCloud<pcl::PointXYZI> local;
    pcl::transformPointCloud(scan, local, local_->imu(T).matrix().cast<float>());
    sensor_msgs::PointCloud2 c;
    pcl::toROSMsg(local, c);
    c.header = out.header;
    pub_local_cloud_.publish(c);
  }

  void onScanLoc(const nav_msgs::OdometryConstPtr &odom, const pcl::PointCloud<pcl::PointXYZI> &scan,
                 const Cloud::Ptr &cloud, const Pose &T, double stamp) {
    if (loc_->without_imu(stamp)) return;
    gravity_.add_pose(stamp, Eigen::Quaterniond(T.linear()));
    loc_->set_odom_gravity(gravity_.result().best());
    watch_.on_scan(steady());
    const Pose before = last_T_;
    last_T_ = T;
    have_T_ = true;
    Pose C;
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Zero();
    const bool localized = loc_->add_scan(stamp, T, cloud, &C, &cov);  // C: the pose graph's
    publish_change();
    const int odometry_jumps = loc_->stats().odometry_jumps;
    if (odometry_jumps != odometry_jumps_) {
      odometry_jumps_ = odometry_jumps;
      smoother_.odometry_jumped(before, T);
      have_correction_ = false;
    }
    const Pose G = C * T;
    if (publish_tf_) send_tf(odom->header.stamp, odom_frame_, body_, T);
    ++poses_;
    last_wall_ = ros::WallTime::now().toSec();
    if (!localized) return;
    const CorrectionSmoother::Step step = smoother_.update(stamp, C, T);
    C = step.correction;
    pending_correction_ = step.pending;
    if (step.jump) {
      ++jumps_;
      geometry_msgs::TransformStamped j;
      j.header.stamp = odom->header.stamp;
      j.header.frame_id = map_frame_;
      j.child_frame_id = map_frame_ + "_before_jump";
      fill(step.moved, &j.transform);
      pub_jump_.publish(j);
    }
    const Pose W = C * T;
    if (have_correction_)
      jump_ = std::max(jump_, ((C * T).translation() - (correction_ * T).translation()).norm());
    correction_ = C;
    have_correction_ = true;
    if (publish_tf_) send_tf(odom->header.stamp, map_frame_, odom_frame_, C);
    const Eigen::Quaterniond q(W.linear());
    nav_msgs::Odometry out;
    out.header.stamp = odom->header.stamp;
    out.header.frame_id = map_frame_;
    out.child_frame_id = body_;
    // What the smoother still holds back is an error of this pose too. ROS: translation first.
    const Eigen::AngleAxisd turn(G.linear() * W.linear().transpose());
    Eigen::Matrix<double, 6, 1> pending;
    pending << turn.angle() * turn.axis(), G.translation() - W.translation();
    cov += pending * pending.transpose();
    for (int r = 0; r < 6; r++)
      for (int c = 0; c < 6; c++) out.pose.covariance[6 * r + c] = cov((r + 3) % 6, (c + 3) % 6);
    out.pose.pose.position.x = W.translation().x();
    out.pose.pose.position.y = W.translation().y();
    out.pose.pose.position.z = W.translation().z();
    out.pose.pose.orientation.x = q.x();
    out.pose.pose.orientation.y = q.y();
    out.pose.pose.orientation.z = q.z();
    out.pose.pose.orientation.w = q.w();
    pub_odom_.publish(out);
    ++published_;
    if (rt_.is_open())
      rt_ << stamp << ' ' << W.translation().x() << ' ' << W.translation().y() << ' ' << W.translation().z() << ' '
          << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
    if (pub_cloud_.getNumSubscribers() > 0) {
      pcl::PointCloud<pcl::PointXYZI> world;
      pcl::transformPointCloud(scan, world, W.matrix().cast<float>());
      sensor_msgs::PointCloud2 c;
      pcl::toROSMsg(world, c);
      c.header.stamp = odom->header.stamp;
      c.header.frame_id = map_frame_;
      pub_cloud_.publish(c);
      ++clouds_;
    }
    recent_.push_back({last_wall_, W.translation().x(), W.translation().y(), W.translation().z()});
  }

  void onInitialPose(const geometry_msgs::PoseWithCovarianceStampedConstPtr &m) {
    if (m->header.frame_id != map_frame_ && !m->header.frame_id.empty()) {
      ROS_WARN_STREAM("star_slam: /initialpose in frame '" << m->header.frame_id << "', not " << map_frame_ << "; ignored");
      return;
    }
    if (!have_T_) {
      ROS_WARN("star_slam: /initialpose before the first scan; ignored");
      return;
    }
    const auto &o = m->pose.pose;
    // The body (here: the IMU) now. rviz's 2D Pose Estimate has z = 0: the search also tries the
    // map keyframes near it, which are at the right height.
    const Pose P = make_pose(Eigen::Quaterniond(o.orientation.w, o.orientation.x, o.orientation.y, o.orientation.z),
                             Eigen::Vector3d(o.position.x, o.position.y, o.position.z));
    if (!loc_->set_guess(normalized(P * last_T_.inverse()))) {
      ROS_WARN("star_slam: /initialpose ignored: FAST-LIO2 has to be started again first, restart the launch");
      return;
    }
    ROS_INFO_STREAM("star_slam: new guess from /initialpose at " << P.translation().transpose() << "; searching");
  }

  void onImu(const sensor_msgs::ImuConstPtr &m) {
    const double stamp = m->header.stamp.toSec();
    const InputWatch::Jump j = watch_.on_imu(stamp, steady());
    if (!loc_) {
      if (failed()) return;
      const MapFailure why = check_.on_interruption(j);
      if (why != MapFailure::none) {
        std::ostringstream m;
        m << std::fixed << std::setprecision(3) << "IMU stamp " << stamp << " after " << j.from;
        return mapping_failed(why, j.from, m.str());
      }
      if (j.why != LocReason::none)
        ROS_WARN_STREAM("star_slam: no IMU for " << j.gap << " s after " << std::fixed << j.from
                        << "; scans from this time are not used");
      gravity_.add_imu(stamp, Eigen::Vector3d(m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z));
      return;
    }
    // FAST-LIO2's frame can be tilted afterwards (by 25 deg in a fault run): measured anew.
    if (j.why != LocReason::none) gravity_ = GravityEstimator();
    gravity_.add_imu(stamp, Eigen::Vector3d(m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z));
    if (j.why == LocReason::none) return;
    ROS_WARN_STREAM("star_slam: " << to_string(j.why) << " after " << std::fixed << j.from << ", " << j.gap
                    << " s without measurements: FAST-LIO2's pose is not trusted any more");
    loc_->odometry_jumped(j.from, j.gap, j.why);
    publish_change();
  }

  void onWatch(const ros::WallTimerEvent &) {
    const LocReason why = watch_.no_input(steady());
    if (!loc_) {
      no_input_ = poses_ > 0 ? why : LocReason::none;
      if (!failure_told_) {  // unconstrained: found by the back end's worker
        const BackendStats b = backend_->stats();
        if (b.failure != MapFailure::none)
          mapping_failed(b.failure, b.failure_time, std::to_string(b.unconstrained) + " keyframes in a row that the ones "
                         "before them do not hold in one direction");
      }
      if (mapping_state() != shown_mapping_) publish_status();
      return;
    }
    if (why != LocReason::none) loc_->input_stopped(why);
    publish_change();
  }

  bool failed() const { return failure_told_ || backend_->stats().failure != MapFailure::none; }

  void mapping_failed(MapFailure why, double stamp, const std::string &what) {
    if (failure_told_) return;
    backend_->fail(why, stamp);
    failure_told_ = true;
    const BackendStats b = backend_->stats();  // the worker may have been first
    std::ostringstream m;
    m << "star_slam: FAST-LIO2's odometry has FAILED (" << to_string(b.failure) << ") at " << std::fixed
      << std::setprecision(3) << b.failure_time << ": " << what << ". The map ends here; start mapping again";
    failure_message_ = m.str();
    ROS_ERROR_STREAM(failure_message_);
    publish_status();
  }

  std::pair<std::string, std::string> mapping_state() const {
    const MapFailure f = backend_->stats().failure;
    if (f != MapFailure::none) return {"failed", to_string(f)};
    if (no_input_ != LocReason::none) return {"stale", to_string(no_input_)};
    return {"mapping", ""};
  }

  void publish_change() {
    const LocStats l = loc_->stats();
    if (l.state != shown_state_ || l.reason != shown_reason_) publish_status();
  }

  // Writes the map directory; returns a message, `ok` false on failure.
  std::string save_map(const std::string &dir, bool *ok) {
    PriorMap map = backend_->snapshot();
    map.gravity = gravity_.result();
    std::string err;
    *ok = star_slam::save_map(dir, map, &err);
    if (!*ok) return "map not saved: " + err;
    const size_t n = backend_->write_map(dir + "/map.pcd", map_voxel_);
    const double angle = std::acos(std::max(-1.0, std::min(1.0, map.gravity.down.dot(map.gravity.down_init)))) * 180 / M_PI;
    std::ostringstream m;
    m << "map with " << map.keyframes.size() << " keyframes, " << map.edges.size() << " edges, " << n
      << " points in " << dir << "; ";
    if (map.gravity.samples > 0)
      m << "gravity from " << map.gravity.samples << " IMU samples, " << angle << " deg from FAST-LIO2's initial one";
    else
      m << "no IMU message seen: gravity unknown";
    return m.str();
  }

  std::string finish() {
    if (loc_) {
      loc_->finish(out_dir_);
      if (rt_.is_open()) rt_.flush();
      finished_ = true;
      const LocStats st = loc_->stats();
      std::ostringstream m;
      m << poses_ << " scans, " << published_ << " poses in the map frame, " << st.keyframes << " keyframes, "
        << st.accepted << " / " << st.tried << " matches accepted; state "
        << to_string(st.last_state)  // the input has ended
        << (out_dir_.empty() ? "; no out_dir, nothing written" : "; files in " + out_dir_);
      ROS_INFO_STREAM("star_slam finished: " << m.str());
      return m.str();
    }
    backend_->finish(out_dir_);
    std::ostringstream m;
    const BackendStats b = backend_->stats();
    if (b.failure != MapFailure::none) m << "odometry FAILED (" << to_string(b.failure) << "); ";
    m << poses_ << " scans, " << b.in_graph << " keyframes, " << b.loops << " loops";
    if (!out_dir_.empty()) {
      const size_t n = backend_->write_map(out_dir_ + "/map.pcd", map_voxel_);
      m << "; files and map.pcd (" << n << " points) in " << out_dir_;
      if (!map_dir_.empty()) {
        bool ok;
        m << "; " << save_map(map_dir_, &ok);
      }
    } else {
      m << "; no out_dir, nothing written";
    }
    if (rt_.is_open()) rt_.flush();
    finished_ = true;
    ROS_INFO_STREAM("star_slam finished: " << m.str());
    return m.str();
  }

  bool onFinish(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &r) {
    r.message = finish();
    r.success = true;
    return true;
  }

  bool onSaveMap(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &r) {
    if (loc_) {
      r.success = false;
      r.message = "localization mode: no map is built";
    } else if (map_dir_.empty()) {
      r.success = false;
      r.message = "neither ~map_save_dir nor ~out_dir is set";
    } else {
      bool ok;
      r.message = save_map(map_dir_, &ok);
      r.success = ok;
    }
    ROS_INFO_STREAM("star_slam save_map: " << r.message);
    return true;
  }

  void onTimer(const ros::WallTimerEvent &) { publish_status(); }

  void publish_status() {
    const double now = ros::WallTime::now().toSec();
    while (!recent_.empty() && now - recent_.front().wall > kWindow) recent_.pop_front();
    double step = 0;
    for (size_t i = 1; i < recent_.size(); ++i)
      step = std::max(step, std::sqrt(std::pow(recent_[i].x - recent_[i - 1].x, 2) + std::pow(recent_[i].y - recent_[i - 1].y, 2) +
                                      std::pow(recent_[i].z - recent_[i - 1].z, 2)));
    std::ostringstream s;
    s.setf(std::ios::fixed);
    s.precision(3);
    if (loc_) {
      const LocStats l = loc_->stats();
      shown_state_ = l.state;
      shown_reason_ = l.reason;
      if (l.restart_needed)
        ROS_ERROR_STREAM_THROTTLE(10, "star_slam: lost for good (" << to_string(l.reason)
                                  << "): FAST-LIO2's odometry is not used any more, restart the launch");
      if (l.guided && l.confirm_left < 0 && l.guess_searches >= 5)
        ROS_WARN_STREAM_THROTTLE(10, "star_slam: nothing fits within " << loc_prm_.search_radius << " m of the given pose after "
                                 << l.guess_searches << " searches; give another one on /initialpose");
      s << "{\"mode\": \"star\", \"localization\": true, \"loc_state\": \"" << to_string(l.state)
        << "\", \"reason\": \"" << to_string(l.reason) << "\", \"restart_needed\": "
        << (l.restart_needed ? "true" : "false") << ", \"poses\": " << poses_ << ", \"published\": " << published_ << ", \"clouds\": " << clouds_
        << ", \"rate_hz\": " << recent_.size() / kWindow << ", \"age_s\": ";
      if (last_wall_ < 0) s << "null"; else s << now - last_wall_;
      s << ", \"max_step_m\": " << step << ", \"keyframes\": " << l.keyframes << ", \"queue\": " << l.queue
        << ", \"matches\": [" << l.accepted << ", " << l.tried << "], \"searches\": [" << l.found << ", "
        << l.searches << "], \"guided\": " << (l.guided ? "true" : "false") << ", \"confirm_left_m\": ";
      if (l.confirm_left < 0) s << "null"; else s << l.confirm_left;
      s << ", \"lost\": " << l.lost << ", \"misses\": " << l.misses << ", \"last_match_age_s\": ";
      if (l.last_match_stamp < 0) s << "null"; else s << last_stamp_ - l.last_match_stamp;
      s << ", \"dist_since_match_m\": " << l.dist_since_match << ", \"last_correction_m\": " << l.last_correction
        << ", \"pending_correction_m\": " << pending_correction_ << ", \"jumps\": " << jumps_
        << ", \"constrained\": " << l.constrained << ", \"degenerate\": " << l.degenerate
        << ", \"dist_since_full_match_m\": " << l.dist_since_full
        << ", \"sigma_m\": " << l.sigma_trans << ", \"sigma_dir\": [" << l.sigma_dir.x() << ", " << l.sigma_dir.y()
        << ", " << l.sigma_dir.z() << "], \"sigma_rot_deg\": " << l.sigma_rot * 180 / M_PI
        << ", \"lost_degenerate\": " << l.lost_degenerate
        << ", \"backend_ms\": " << l.last_ms << ", \"max_jump_m\": " << jump_ << ", \"resets\": " << resets_ << "}";
    } else {
    const BackendStats b = backend_->stats();
    shown_mapping_ = mapping_state();
    if (failure_told_) ROS_ERROR_STREAM_DELAYED_THROTTLE(10, failure_message_);
    s << "{\"mode\": \"star\", \"state\": \"" << shown_mapping_.first << "\", \"reason\": \"" << shown_mapping_.second
      << "\", \"unconstrained\": " << b.unconstrained << ", \"poses\": " << poses_ << ", \"clouds\": " << clouds_
      << ", \"rate_hz\": " << recent_.size() / kWindow << ", \"age_s\": ";
    if (last_wall_ < 0) s << "null"; else s << now - last_wall_;
    s << ", \"max_step_m\": " << step << ", \"keyframes\": " << b.keyframes << ", \"queue\": " << b.queue
      << ", \"loops\": " << b.loops << ", \"backend_ms\": " << b.last_ms << ", \"max_jump_m\": " << jump_
      << ", \"resets\": " << resets_;
    if (local_) s << ", \"local_output\": " << (local_->fixed() ? "true" : "false");
    s << "}";
    }
    jump_ = 0;
    std_msgs::String msg;
    msg.data = s.str();
    pub_status_.publish(msg);
  }

  BackendParams prm_;
  std::unique_ptr<Backend> backend_;
  LocalizerParams loc_prm_;
  SmootherParams smooth_prm_;
  CorrectionSmoother smoother_;
  ros::Publisher pub_jump_;
  double pending_correction_ = 0;
  long jumps_ = 0;
  std::shared_ptr<const PriorMap> map_;
  std::unique_ptr<Localizer> loc_;
  std::string map_load_dir_, map_frame_, odom_frame_;
  bool initial_given_ = false;
  Pose initial_ = Pose::Identity(), last_T_ = Pose::Identity();
  bool have_T_ = false;
  ros::Subscriber sub_initpose_, sub_lidar_;
  InputWatch watch_;
  ros::WallTimer watch_timer_;
  MappingCheck check_;
  std::unique_ptr<LocalFrame> local_;  // with ~local_output
  std::string local_frame_, local_body_;
  ros::Publisher pub_local_odom_, pub_local_cloud_;
  LocReason no_input_ = LocReason::none;  // mapping
  bool failure_told_ = false;
  std::string failure_message_;
  std::pair<std::string, std::string> shown_mapping_;  // state and reason in the last status
  LocState shown_state_ = LocState::searching;  // in the last status
  LocReason shown_reason_ = LocReason::none;
  int odometry_jumps_ = 0;
  long published_ = 0;
  message_filters::Subscriber<nav_msgs::Odometry> sub_odom_;
  message_filters::Subscriber<sensor_msgs::PointCloud2> sub_cloud_;
  message_filters::TimeSynchronizer<nav_msgs::Odometry, sensor_msgs::PointCloud2> sync_;
  ros::Publisher pub_odom_, pub_cloud_, pub_status_;
  ros::Subscriber sub_imu_;
  ros::ServiceServer srv_, srv_save_;
  GravityEstimator gravity_;
  ros::WallTimer timer_;
  tf2_ros::TransformBroadcaster br_;
  std::string world_, body_, out_dir_, map_dir_;
  bool publish_tf_ = true, record_realtime_ = false, finished_ = false, have_correction_ = false;
  double map_voxel_ = 0.1, last_stamp_ = -1e300, last_wall_ = -1, jump_ = 0;
  Pose correction_ = Pose::Identity();
  std::ofstream rt_;
  long poses_ = 0, clouds_ = 0;
  int resets_ = 0;
  std::deque<Recent> recent_;
};

}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "star_slam");
  ros::NodeHandle nh, pnh("~");
  std::unique_ptr<Node> node;
  try {
    node.reset(new Node(nh, pnh));
  } catch (const std::exception &e) {
    ROS_FATAL_STREAM(e.what());
    return 1;
  }
  ros::spin();
  node->shutdown();
  return 0;
}
