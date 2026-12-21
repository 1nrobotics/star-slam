// star_slam node: back end behind an unmodified FAST-LIO2.
//
// in   ~odom_topic   nav_msgs/Odometry       FAST-LIO2 pose of the IMU at scan end
//      ~cloud_topic  sensor_msgs/PointCloud2 the same scan, undistorted, in the IMU frame
// out  /star_slam/odometry  nav_msgs/Odometry  corrected pose, one per scan
//      ~finish (std_srvs/Trigger)  finish pending work and write the result files to ~out_dir
#include <fstream>
#include <iomanip>

#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <nav_msgs/Odometry.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_srvs/Trigger.h>

#include "star_slam/backend.h"

using namespace star_slam;

int main(int argc, char **argv) {
  ros::init(argc, argv, "star_slam");
  ros::NodeHandle nh, pnh("~");

  BackendParams prm;
  std::string out_dir, odom_topic, cloud_topic;
  pnh.param<std::string>("out_dir", out_dir, "/tmp");
  pnh.param<std::string>("odom_topic", odom_topic, "/Odometry");
  pnh.param<std::string>("cloud_topic", cloud_topic, "/cloud_registered_body");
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

  Backend backend(prm);
  // Real-time output, written as it is published: what a consumer of the topic would have got.
  std::ofstream rt(out_dir + "/realtime_poses.txt");
  rt << "# t x y z qx qy qz qw\n" << std::setprecision(15);
  ros::Publisher pub = nh.advertise<nav_msgs::Odometry>("/star_slam/odometry", 100);
  size_t scans = 0;

  message_filters::Subscriber<nav_msgs::Odometry> sub_odom(nh, odom_topic, 2000);
  message_filters::Subscriber<sensor_msgs::PointCloud2> sub_cloud(nh, cloud_topic, 2000);
  message_filters::TimeSynchronizer<nav_msgs::Odometry, sensor_msgs::PointCloud2> sync(sub_odom, sub_cloud, 2000);
  auto on_scan = [&](const nav_msgs::OdometryConstPtr &odom, const sensor_msgs::PointCloud2ConstPtr &msg) {
        Cloud::Ptr cloud(new Cloud);
        pcl::fromROSMsg(*msg, *cloud);
        const auto &o = odom->pose.pose;
        const Pose T = make_pose(Eigen::Quaterniond(o.orientation.w, o.orientation.x, o.orientation.y, o.orientation.z),
                                 Eigen::Vector3d(o.position.x, o.position.y, o.position.z));
        const Pose W = backend.add_scan(odom->header.stamp.toSec(), T, cloud);
        const Eigen::Quaterniond q(W.linear());
        nav_msgs::Odometry out;
        out.header = odom->header;
        out.header.frame_id = "star_slam_world";
        out.child_frame_id = odom->child_frame_id;
        out.pose.pose.position.x = W.translation().x();
        out.pose.pose.position.y = W.translation().y();
        out.pose.pose.position.z = W.translation().z();
        out.pose.pose.orientation.x = q.x();
        out.pose.pose.orientation.y = q.y();
        out.pose.pose.orientation.z = q.z();
        out.pose.pose.orientation.w = q.w();
        pub.publish(out);
        rt << odom->header.stamp.toSec() << ' ' << W.translation().x() << ' ' << W.translation().y() << ' '
           << W.translation().z() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
        scans++;
      };
  sync.registerCallback(boost::bind<void>(on_scan, _1, _2));

  bool finished = false;
  ros::ServiceServer srv = pnh.advertiseService<std_srvs::Trigger::Request, std_srvs::Trigger::Response>(
      "finish", [&](std_srvs::Trigger::Request &, std_srvs::Trigger::Response &r) {
        backend.finish(out_dir);
        rt.flush();
        finished = true;
        r.success = true;
        r.message = std::to_string(scans) + " scans, " + std::to_string(backend.keyframes()) + " keyframes, " +
                    std::to_string(backend.loops_accepted()) + " loops";
        ROS_INFO_STREAM("star_slam finished: " << r.message);
        return true;
      });

  ROS_INFO_STREAM("star_slam: " << odom_topic << " + " << cloud_topic << " -> /star_slam/odometry, out_dir " << out_dir);
  ros::spin();
  if (!finished) backend.finish(out_dir);
  return 0;
}
