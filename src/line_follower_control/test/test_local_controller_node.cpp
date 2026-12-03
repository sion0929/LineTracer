#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <thread>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "line_follower_control/local/local_path_controller_node.hpp"
#include "line_follower_interfaces/msg/line_path.hpp"
#include "line_follower_interfaces/msg/local_path.hpp"
#include "line_follower_interfaces/msg/path_point.hpp"

using line_follower_control::local::LocalPathControllerNode;
using line_follower_control::local::State;
using line_follower_interfaces::msg::LinePath;
using line_follower_interfaces::msg::LocalPath;
using line_follower_interfaces::msg::PathPoint;

TEST(LocalPathControllerNode, DrivesOnALocalPathAndStopsWhenItStops)
{
  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({{"t_stale", 0.1}, {"t_lost", 0.3}});
  auto ctrl = std::make_shared<LocalPathControllerNode>(opts);
  auto io = std::make_shared<rclcpp::Node>("local_controller_test_io");
  auto odom = io->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
  auto imu = io->create_publisher<sensor_msgs::msg::Imu>("/imu", 10);
  auto local = io->create_publisher<LocalPath>("/lf/local_path", rclcpp::QoS(10).reliable());
  auto line = io->create_publisher<LinePath>("/lf/path", rclcpp::QoS(10).reliable());
  double v = -1.0;
  auto sub = io->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel", 10, [&v](geometry_msgs::msg::Twist::ConstSharedPtr m) {v = m->linear.x;});
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(ctrl);
  ex.add_node(io);
  auto run = [&](double seconds, bool feed) {
      const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
      while (std::chrono::steady_clock::now() < end) {
        sensor_msgs::msg::Imu u;                 // heading source of frame O (spec 3.1)
        u.header.stamp = io->now();
        u.orientation.w = 1.0;
        imu->publish(u);
        nav_msgs::msg::Odometry o;
        o.header.stamp = io->now();
        o.pose.pose.orientation.w = 1.0;
        odom->publish(o);
        if (feed) {
          LocalPath lp;
          lp.header.stamp = io->now();
          for (int i = 1; i <= 23; ++i) {
            PathPoint q;
            q.x = 0.02 * i;
            q.confidence = 1.0f;
            q.source = PathPoint::SOURCE_OBSERVED;
            lp.points.push_back(q);
          }
          lp.speed_limit = 0.25f;
          local->publish(lp);
        }
        ex.spin_some(std::chrono::milliseconds(10));
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    };
  // a /lf/path before any /lf/pose has no anchor (frame P unknown): it must be dropped, not driven
  LinePath early;
  early.header.stamp = io->now();
  for (int i = 1; i <= 23; ++i) {
    geometry_msgs::msg::Point q;
    q.x = 0.02 * i;
    early.points.push_back(q);
  }
  line->publish(early);
  run(0.5, false);
  EXPECT_EQ(ctrl->state(), State::Wait);
  EXPECT_NEAR(v, 0.0, 1e-9);
  run(1.5, true);
  EXPECT_GT(v, 0.05);
  EXPECT_LE(v, 0.25 + 1e-6);                     // judge's speed_limit is respected
  EXPECT_EQ(ctrl->state(), State::Track);
  EXPECT_TRUE(ctrl->imu_heading());              // heading from /imu, not the /odom fallback
  run(1.5, false);
  EXPECT_NEAR(v, 0.0, 1e-9);                     // LOST: braked to a stop, now turning to search
  EXPECT_EQ(ctrl->state(), State::Lost);
  rclcpp::shutdown();
}
