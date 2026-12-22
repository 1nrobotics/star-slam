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
// copied without rotating it by the correction.
//
// Files: nothing is written unless ~out_dir is set. ~record_realtime additionally writes every
// published pose to out_dir/realtime_poses.txt as it is published (the offline runs use it).
//
// When the input stamps go backwards (a bag started again, FAST-LIO2 restarted) the back end
// starts from scratch: its world frame is then that of the new input. Counted in `resets`.
#include <cmath>
#include <deque>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>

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

#include <sensor_msgs/Imu.h>

#include "star_slam/backend.h"
#include "star_slam/map_io.h"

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
  pnh.param("graph/odom_sigma_rot", prm.graph.odom_sigma_rot, prm.graph.odom_sigma_rot);
  pnh.param("graph/odom_sigma_trans", prm.graph.odom_sigma_trans, prm.graph.odom_sigma_trans);
  pnh.param("graph/loop_sigma_rot", prm.graph.loop_sigma_rot, prm.graph.loop_sigma_rot);
  pnh.param("graph/loop_sigma_trans", prm.graph.loop_sigma_trans, prm.graph.loop_sigma_trans);
  return prm;
}

class Node {
 public:
  Node(ros::NodeHandle &nh, ros::NodeHandle &pnh)
      : prm_(read_params(pnh)), backend_(new Backend(prm_)),
        sub_odom_(nh, pnh.param<std::string>("odom_topic", "/Odometry"), 2000),
        sub_cloud_(nh, pnh.param<std::string>("cloud_topic", "/cloud_registered_body"), 2000),
        sync_(sub_odom_, sub_cloud_, 2000) {
    pnh.param<std::string>("world_frame", world_, "world");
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
    pub_status_ = pnh.advertise<std_msgs::String>("status", 1);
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

  void onScan(const nav_msgs::OdometryConstPtr &odom, const sensor_msgs::PointCloud2ConstPtr &msg) {
    const double stamp = odom->header.stamp.toSec();
    if (stamp < last_stamp_) {
      ROS_WARN_STREAM("star_slam: input stamp went back from " << std::fixed << last_stamp_ << " to " << stamp
                      << "; starting the back end from scratch (its world frame changes)");
      backend_.reset();  // joins the worker before the new one starts
      backend_.reset(new Backend(prm_));
      gravity_ = GravityEstimator();
      ++resets_;
    }
    last_stamp_ = stamp;
    pcl::PointCloud<pcl::PointXYZI> scan;
    pcl::fromROSMsg(*msg, scan);
    Cloud::Ptr cloud(new Cloud);
    pcl::copyPointCloud(scan, *cloud);
    const auto &o = odom->pose.pose;
    const Pose T = make_pose(Eigen::Quaterniond(o.orientation.w, o.orientation.x, o.orientation.y, o.orientation.z),
                             Eigen::Vector3d(o.position.x, o.position.y, o.position.z));
    const Pose W = backend_->add_scan(stamp, T, cloud);
    gravity_.add_pose(stamp, Eigen::Quaterniond(T.linear()));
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

  void onImu(const sensor_msgs::ImuConstPtr &m) {
    gravity_.add_imu(m->header.stamp.toSec(),
                     Eigen::Vector3d(m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z));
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
    backend_->finish(out_dir_);
    std::ostringstream m;
    m << poses_ << " scans, " << backend_->keyframes() << " keyframes, " << backend_->loops_accepted() << " loops";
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
    if (map_dir_.empty()) {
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

  void onTimer(const ros::WallTimerEvent &) {
    const double now = ros::WallTime::now().toSec();
    while (!recent_.empty() && now - recent_.front().wall > kWindow) recent_.pop_front();
    double step = 0;
    for (size_t i = 1; i < recent_.size(); ++i)
      step = std::max(step, std::sqrt(std::pow(recent_[i].x - recent_[i - 1].x, 2) + std::pow(recent_[i].y - recent_[i - 1].y, 2) +
                                      std::pow(recent_[i].z - recent_[i - 1].z, 2)));
    const BackendStats b = backend_->stats();
    std::ostringstream s;
    s.setf(std::ios::fixed);
    s.precision(3);
    s << "{\"mode\": \"star\", \"poses\": " << poses_ << ", \"clouds\": " << clouds_
      << ", \"rate_hz\": " << recent_.size() / kWindow << ", \"age_s\": ";
    if (last_wall_ < 0) s << "null"; else s << now - last_wall_;
    s << ", \"max_step_m\": " << step << ", \"keyframes\": " << b.keyframes << ", \"queue\": " << b.queue
      << ", \"loops\": " << b.loops << ", \"backend_ms\": " << b.last_ms << ", \"max_jump_m\": " << jump_
      << ", \"resets\": " << resets_ << "}";
    jump_ = 0;
    std_msgs::String msg;
    msg.data = s.str();
    pub_status_.publish(msg);
  }

  BackendParams prm_;
  std::unique_ptr<Backend> backend_;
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
  Node node(nh, pnh);
  ros::spin();
  node.shutdown();
  return 0;
}
