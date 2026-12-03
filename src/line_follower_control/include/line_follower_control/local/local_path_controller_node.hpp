#pragma once

#include <chrono>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>

#include "line_follower_control/local/tracker.hpp"
#include "line_follower_interfaces/msg/lf_pose.hpp"
#include "line_follower_interfaces/msg/line_path.hpp"
#include "line_follower_interfaces/msg/local_path.hpp"

namespace line_follower_control::local
{
// /odom + /imu + /lf/pose + /lf/local_path + /lf/path -> /cmd_vel
// (docs/superpowers/specs/2026-12-02-local-path-control-design.md)
class LocalPathControllerNode : public rclcpp::Node
{
public:
  explicit LocalPathControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  void publish_stop();
  State state() const {return tracker_.state();}
  // false: heading from /odom (before the first /imu, or while /imu is stale)
  bool imu_heading() const {return dr_.imu_seen() && !dr_.imu_stale();}

private:
  double seconds(const builtin_interfaces::msg::Time & t);
  bool dropping(double now) const;
  void on_odom(const nav_msgs::msg::Odometry & m);
  void on_imu(const sensor_msgs::msg::Imu & m);
  void on_pose(const line_follower_interfaces::msg::LfPose & m);
  void on_local(const line_follower_interfaces::msg::LocalPath & m);
  void on_line(const line_follower_interfaces::msg::LinePath & m);
  void on_tick();
  void report_timing();

  TrackerParams params_;
  Tracker tracker_;
  DeadReckoner dr_;
  PoseHistory hist_;
  PathBuffer buf_;
  double pitch_f_{0.0};
  bool rocking_{false};
  double travel_{0.0};                                  // /lf/pose travel (finish log)
  bool warned_no_imu_{false};
  bool warned_imu_stale_{false};
  double drop_period_{0.0};
  double drop_len_{0.0};
  double t_first_{-1.0};
  State last_state_{State::Wait};
  double last_status_{-1.0};
  std::vector<double> periods_ms_;
  std::chrono::steady_clock::time_point last_tick_{};
  std::chrono::steady_clock::time_point last_report_{};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<line_follower_interfaces::msg::LfPose>::SharedPtr pose_sub_;
  rclcpp::Subscription<line_follower_interfaces::msg::LocalPath>::SharedPtr local_sub_;
  rclcpp::Subscription<line_follower_interfaces::msg::LinePath>::SharedPtr line_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace line_follower_control::local
