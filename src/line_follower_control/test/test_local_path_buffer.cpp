#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "line_follower_control/local/path_buffer.hpp"

using namespace line_follower_control::local;

TEST(DeadReckoner, HeadingFromTheImuPositionFromOdomSpeed)
{
  DeadReckoner d;
  d.on_imu(10.0, M_PI / 2, 0.0);
  Pose2 p = d.on_odom(10.0, 1.0, 2.0, 0.0, 0.2, 0.0);      // the first message sets the origin
  EXPECT_NEAR(p.x, 1.0, 1e-12);
  EXPECT_NEAR(p.y, 2.0, 1e-12);
  EXPECT_NEAR(p.yaw, M_PI / 2, 1e-12);
  for (int i = 1; i <= 10; ++i) {
    d.on_imu(10.0 + 0.1 * i, M_PI / 2, 0.0);
    p = d.on_odom(10.0 + 0.1 * i, 5.0, 5.0, 0.3 * i, 0.2, 1.0);   // slipping odom pose / yaw: unused
  }
  EXPECT_NEAR(p.x, 1.0, 1e-9);
  EXPECT_NEAR(p.y, 2.2, 1e-9);                             // 0.2 m/s for 1 s along the IMU heading
  EXPECT_NEAR(p.yaw, M_PI / 2, 1e-12);
  EXPECT_NEAR(d.yaw_rate(), 0.0, 1e-12);                   // IMU angular_velocity.z, not odom's 1.0
}

TEST(DeadReckoner, OdomYawUntilTheFirstImuThenNoJump)
{
  DeadReckoner d;
  Pose2 p = d.on_odom(0.0, 0.0, 0.0, 0.5, 0.0, 0.0);
  EXPECT_FALSE(d.imu_seen());
  EXPECT_NEAR(p.yaw, 0.5, 1e-12);                          // no IMU yet: /odom yaw
  p = d.on_odom(0.5, 0.0, 0.0, 0.5, 0.2, 0.4);
  EXPECT_NEAR(p.x, 0.1 * std::cos(0.5), 1e-12);
  EXPECT_NEAR(d.yaw_rate(), 0.4, 1e-12);                   // odom angular.z until the IMU
  d.on_imu(0.9, 2.0, 0.1);                                 // IMU yaw differs from the O yaw
  p = d.on_odom(1.0, 0.0, 0.0, 0.5, 0.0, 0.0);
  EXPECT_TRUE(d.imu_seen());
  EXPECT_NEAR(p.yaw, 0.5, 1e-12);                          // O stays continuous
  d.on_imu(1.4, 2.3, 0.1);
  p = d.on_odom(1.5, 0.0, 0.0, 0.5, 0.0, 0.0);
  EXPECT_NEAR(p.yaw, 0.8, 1e-12);                          // then O turns with the IMU
  EXPECT_NEAR(d.yaw_rate(), 0.1, 1e-12);
}

TEST(DeadReckoner, RestartsWhenTheClockGoesBack)
{
  DeadReckoner d;
  d.on_odom(5.0, 0.0, 0.0, 0.0, 0.2, 0.0);
  d.on_odom(6.0, 0.0, 0.0, 0.0, 0.2, 0.0);
  EXPECT_NEAR(d.pose().x, 0.2, 1e-12);
  const Pose2 p = d.on_odom(1.0, 3.0, 4.0, 0.0, 0.2, 0.0);   // simulator reset
  EXPECT_NEAR(p.x, 3.0, 1e-12);
  EXPECT_NEAR(p.y, 4.0, 1e-12);
}

TEST(DeadReckoner, ImuStaleThenOdomHeadingThenResume)
{
  DeadReckoner d;                                          // IMU timeout 0.5 s
  d.on_imu(0.0, 1.0, 0.0);
  Pose2 p = d.on_odom(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  p = d.on_odom(0.4, 0.0, 0.0, 3.0, 0.0, 0.5);             // newest IMU 0.4 s old: still the heading
  EXPECT_FALSE(d.imu_stale());
  EXPECT_NEAR(p.yaw, 1.0, 1e-12);
  p = d.on_odom(0.6, 0.0, 0.0, 3.0, 0.2, 0.5);             // 0.6 s old: stale, odom angular.z
  EXPECT_TRUE(d.imu_stale());
  EXPECT_NEAR(p.yaw, 1.1, 1e-12);                          // 1.0 + 0.5 rad/s * 0.2 s
  EXPECT_NEAR(p.x, 0.2 * 0.2 * std::cos(1.05), 1e-12);     // mid-step heading, odom yaw 3.0 unused
  EXPECT_NEAR(d.yaw_rate(), 0.5, 1e-12);                   // extrapolation with odom angular.z
  p = d.on_odom(1.0, 0.0, 0.0, 3.0, 0.0, 0.5);
  EXPECT_NEAR(p.yaw, 1.3, 1e-12);
  d.on_imu(1.05, 2.0, 0.1);                                // /imu returns at another yaw
  EXPECT_FALSE(d.imu_stale());
  p = d.on_odom(1.1, 0.0, 0.0, 3.0, 0.0, 9.0);
  EXPECT_NEAR(p.yaw, 1.3, 1e-12);                          // O stays continuous (new offset)
  d.on_imu(1.15, 2.2, 0.1);
  p = d.on_odom(1.2, 0.0, 0.0, 3.0, 0.0, 9.0);
  EXPECT_NEAR(p.yaw, 1.5, 1e-12);                          // then O turns with the IMU again
  EXPECT_NEAR(d.yaw_rate(), 0.1, 1e-12);
}

TEST(PoseHistory, InterpolatesAndExtrapolates)
{
  PoseHistory h;
  h.add(0.0, {0.0, 0.0, 3.0}, 0.2, 0.0);
  h.add(1.0, {0.2, 0.0, -3.0}, 0.2, 0.0);
  const Pose2 m = h.at(0.5);
  EXPECT_NEAR(m.x, 0.1, 1e-12);
  EXPECT_NEAR(std::abs(m.yaw), M_PI, 1e-9);           // 3.0 -> -3.0 the short way, through pi
  const Pose2 e = h.at(5.0);                           // extrapolation capped at 0.1 s
  EXPECT_NEAR(e.x, 0.2 + 0.2 * 0.1 * std::cos(-3.0), 1e-9);
  EXPECT_NEAR(h.at(-1.0).x, 0.0, 1e-12);
}

TEST(PathBuffer, LocalPathIsFixedAtItsStampPose)
{
  PoseHistory h;
  for (int i = 0; i <= 50; ++i) {h.add(i * 0.02, {0.2 * i * 0.02, 0.0, 0.0}, 0.2, 0.0);}
  PathBuffer b;
  b.set_local(0.5, h.at(0.5), {{{0.3, 0.0}, 1.0}, {{0.32, 0.0}, 0.6}}, 0.25);
  ASSERT_EQ(b.points().size(), 2u);
  EXPECT_NEAR(b.points()[0].p.x, 0.4, 1e-9);           // robot was at x = 0.1 at the stamp
  EXPECT_NEAR(b.points()[1].conf, 0.6, 1e-12);
  EXPECT_NEAR(b.stamp(), 0.5, 1e-12);
  EXPECT_NEAR(b.speed_limit(), 0.25, 1e-12);
  EXPECT_TRUE(b.local_seen());
}

TEST(PathBuffer, AnchorMapsThePythonFrameToOdom)
{
  PathBuffer b;
  b.set_anchor({1.0, 2.0, M_PI / 2}, {0.0, 0.0, 0.0});    // robot: P (1, 2, 90 deg) == O origin
  b.set_line_path(0.0, {{1.0, 2.0}, {1.0, 2.5}}, EndState::T, Pt{1.0, 2.5});
  ASSERT_TRUE(b.t_point().has_value());
  EXPECT_NEAR(b.t_point()->x, 0.5, 1e-9);
  EXPECT_NEAR(b.t_point()->y, 0.0, 1e-9);
  EXPECT_NEAR(b.points()[1].p.x, 0.5, 1e-9);
  EXPECT_EQ(b.end(), EndState::T);
}

TEST(PathBuffer, LinePathPointsOnlyUntilALocalPathCame)
{
  PathBuffer b;
  b.set_line_path(1.0, {{0.1, 0.0}, {0.2, 0.0}}, EndState::Open, std::nullopt);
  EXPECT_TRUE(b.has_path());
  EXPECT_FALSE(b.local_seen());
  EXPECT_EQ(b.points().size(), 2u);
  b.set_local(2.0, Pose2{}, {{{0.5, 0.0}, 1.0}, {{0.52, 0.0}, 1.0}, {{0.54, 0.0}, 1.0}}, 0.0);
  b.set_line_path(3.0, {{0.1, 0.0}}, EndState::T, Pt{0.6, 0.0});
  EXPECT_EQ(b.points().size(), 3u);                    // still the local path
  EXPECT_NEAR(b.stamp(), 2.0, 1e-12);
  EXPECT_EQ(b.end(), EndState::T);
  EXPECT_TRUE(std::isinf(b.speed_limit()));            // 0 in a LocalPath = no limit
  b.set_line_path(4.0, {}, EndState::Open, Pt{9.0, 9.0});
  EXPECT_NEAR(b.t_point()->x, 0.6, 1e-12);             // the finish T latches
}

TEST(PathBuffer, PruneDropsPassedPointsAtMost30PerCall)
{
  std::vector<PathPoint> pts;
  for (int i = 0; i <= 60; ++i) {pts.push_back({{i * 0.02, 0.0}, 1.0});}
  PathBuffer b;
  b.set_local(0.0, Pose2{}, pts, 0.0);
  b.prune({0.115, 0.0});
  EXPECT_NEAR(b.points().front().p.x, 0.12, 1e-9);
  b.prune({1.0, 0.0});
  EXPECT_NEAR(b.points().front().p.x, 0.72, 1e-9);     // 30 more dropped
}

TEST(PathBuffer, EndStateFromString)
{
  EXPECT_EQ(end_state_from("t"), EndState::T);
  EXPECT_EQ(end_state_from("len"), EndState::Len);
  EXPECT_EQ(end_state_from("open"), EndState::Open);
  EXPECT_EQ(end_state_from("?"), EndState::Open);
}
