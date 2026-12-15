// star_slam_interface: one output interface for both modes.
//
// Subscribes to the native outputs of the upstream node of the selected mode and republishes
// them under one set of names. It takes no part in the estimation.
//
//   mode  upstream     pose from                         scan from
//   slam  Voxel-SLAM   TF camera_init -> aft_mapped      /map_scan
//   lio   FAST-LIO2    /Odometry                         /cloud_registered
//
// out  ~odometry          nav_msgs/Odometry        IMU pose in the world frame, one per scan
//      ~cloud_registered  sensor_msgs/PointCloud2  the scan in the world frame
//      ~status            std_msgs/String (JSON)   1 Hz
//      TF ~world_frame -> ~body_frame
//      ~finish (std_srvs/Trigger)  slam: start Voxel-SLAM's final global optimisation
//
// Stamps are the upstream's: scan end in lio mode, time of publication in slam mode
// (Voxel-SLAM stamps its outputs with ros::Time::now()). Twist is not filled.
#include <cmath>
#include <deque>
#include <sstream>

#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <tf2_msgs/TFMessage.h>
#include <tf2_ros/transform_broadcaster.h>

namespace {

std::string bare(const std::string &frame) {
  return !frame.empty() && frame[0] == '/' ? frame.substr(1) : frame;
}

class Interface {
 public:
  Interface(ros::NodeHandle &nh, ros::NodeHandle &pnh, const std::string &mode) : mode_(mode) {
    pnh.param<std::string>("world_frame", world_, "world");
    pnh.param<std::string>("body_frame", body_, "imu");
    pnh.param("publish_tf", publish_tf_, true);
    pub_odom_ = pnh.advertise<nav_msgs::Odometry>("odometry", 100);
    pub_cloud_ = pnh.advertise<sensor_msgs::PointCloud2>("cloud_registered", 10);
    pub_status_ = pnh.advertise<std_msgs::String>("status", 1, true);
    if (mode_ == "slam") {
      sub_pose_ = nh.subscribe("/tf", 1000, &Interface::onTf, this);
      sub_cloud_ = nh.subscribe("/map_scan", 100, &Interface::onCloud, this);
    } else {
      sub_pose_ = nh.subscribe("/Odometry", 1000, &Interface::onOdometry, this);
      sub_cloud_ = nh.subscribe("/cloud_registered", 100, &Interface::onCloud, this);
    }
    srv_ = pnh.advertiseService("finish", &Interface::onFinish, this);
    timer_ = nh.createWallTimer(ros::WallDuration(1.0), &Interface::onTimer, this);
  }

 private:
  struct Sample { double wall, x, y, z; };

  void publishPose(nav_msgs::Odometry &o) {
    o.header.frame_id = world_;
    o.child_frame_id = body_;
    pub_odom_.publish(o);
    if (publish_tf_) {
      geometry_msgs::TransformStamped t;
      t.header = o.header;
      t.child_frame_id = body_;
      t.transform.translation.x = o.pose.pose.position.x;
      t.transform.translation.y = o.pose.pose.position.y;
      t.transform.translation.z = o.pose.pose.position.z;
      t.transform.rotation = o.pose.pose.orientation;
      br_.sendTransform(t);
    }
    ++poses_;
    const auto &p = o.pose.pose.position;
    last_wall_ = ros::WallTime::now().toSec();
    recent_.push_back({last_wall_, p.x, p.y, p.z});
  }

  void onTf(const tf2_msgs::TFMessage::ConstPtr &m) {
    for (const auto &t : m->transforms) {
      if (bare(t.child_frame_id) != "aft_mapped") continue;
      nav_msgs::Odometry o;
      o.header.stamp = t.header.stamp;
      o.pose.pose.position.x = t.transform.translation.x;
      o.pose.pose.position.y = t.transform.translation.y;
      o.pose.pose.position.z = t.transform.translation.z;
      o.pose.pose.orientation = t.transform.rotation;
      publishPose(o);
    }
  }

  void onOdometry(const nav_msgs::Odometry::ConstPtr &m) {
    nav_msgs::Odometry o;
    o.header.stamp = m->header.stamp;
    o.pose = m->pose;  // pose and FAST-LIO2's filter covariance; twist stays zero
    publishPose(o);
  }

  void onCloud(const sensor_msgs::PointCloud2::ConstPtr &m) {
    if (pub_cloud_.getNumSubscribers() > 0) {
      sensor_msgs::PointCloud2 c = *m;
      c.header.frame_id = world_;
      pub_cloud_.publish(c);
    }
    ++clouds_;
  }

  bool onFinish(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &r) {
    r.success = true;
    if (mode_ == "slam") {
      // Upstream's own switch (voxelslam.cpp: n.param<bool>("finish", ...)).
      ros::param::set("/finish", true);
      std::string path, name;
      ros::param::param<std::string>("/General/save_path", path, "");
      ros::param::param<std::string>("/General/bagname", name, "");
      r.message = "final optimisation requested; poses will be written to " + path + name + "/alidarState.txt";
    } else {
      r.message = "lio mode: nothing to finish";
    }
    return true;
  }

  void onTimer(const ros::WallTimerEvent &) {
    const double now = ros::WallTime::now().toSec();
    while (!recent_.empty() && now - recent_.front().wall > kWindow) recent_.pop_front();
    double step = 0;
    for (size_t i = 1; i < recent_.size(); ++i)
      step = std::max(step, std::sqrt(std::pow(recent_[i].x - recent_[i - 1].x, 2) + std::pow(recent_[i].y - recent_[i - 1].y, 2) +
                                      std::pow(recent_[i].z - recent_[i - 1].z, 2)));
    std::ostringstream s;
    s.setf(std::ios::fixed);
    s.precision(3);
    s << "{\"mode\": \"" << mode_ << "\", \"poses\": " << poses_ << ", \"clouds\": " << clouds_
      << ", \"rate_hz\": " << recent_.size() / kWindow << ", \"age_s\": ";
    if (last_wall_ < 0) s << "null"; else s << now - last_wall_;
    s << ", \"max_step_m\": " << step << "}";
    std_msgs::String msg;
    msg.data = s.str();
    pub_status_.publish(msg);
  }

  static constexpr double kWindow = 2.0;  // s of poses behind rate_hz and max_step_m
  std::string mode_, world_, body_;
  bool publish_tf_ = true;
  ros::Publisher pub_odom_, pub_cloud_, pub_status_;
  ros::Subscriber sub_pose_, sub_cloud_;
  ros::ServiceServer srv_;
  ros::WallTimer timer_;
  tf2_ros::TransformBroadcaster br_;
  std::deque<Sample> recent_;
  double last_wall_ = -1;  // wall time of the newest pose
  unsigned long poses_ = 0, clouds_ = 0;
};

constexpr double Interface::kWindow;

}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "star_slam");
  ros::NodeHandle nh, pnh("~");
  std::string mode;
  pnh.param<std::string>("mode", mode, "");
  if (mode != "slam" && mode != "lio") {
    ROS_FATAL("star_slam_interface: ~mode must be 'slam' or 'lio', got '%s'", mode.c_str());
    return 2;
  }
  Interface iface(nh, pnh, mode);
  ROS_INFO("star_slam_interface: mode %s", mode.c_str());
  ros::spin();
  return 0;
}
