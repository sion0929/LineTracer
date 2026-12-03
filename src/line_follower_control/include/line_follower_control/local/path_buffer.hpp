#pragma once

#include <deque>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "line_follower_control/local/geometry.hpp"

namespace line_follower_control::local
{
enum class EndState {Open, T, Len};
EndState end_state_from(const std::string & s);      // 'open' | 't' | 'len' (anything else: Open)

struct PathPoint
{
  Pt p;
  double conf{1.0};
};

// Internal frame O (spec 3.1): heading from the IMU, position integrated from the /odom forward
// speed along that heading (Gazebo: the wheels slip, /odom yaw read 0.0 deg while the body had
// turned 79.8 deg). The first /odom message sets the origin at the odom position. Until the first
// IMU sample the /odom yaw is used; when the IMU starts later, a constant offset keeps O continuous
// (offset 0 when the IMU comes first, the normal case). When the newest IMU sample is older than
// imu_timeout_s at an /odom update, the heading is integrated from the /odom angular.z from the
// last heading; the next IMU sample takes over again with a new constant offset (O continuous).
class DeadReckoner
{
public:
  explicit DeadReckoner(double imu_timeout_s = 0.5)
  : imu_timeout_(imu_timeout_s) {}
  // /imu: header stamp, yaw of orientation (as node_core.on_imu) and angular_velocity.z
  void on_imu(double t, double yaw, double w);
  // /odom: stamp, position, yaw of orientation, twist linear.x and angular.z. Returns the new O pose.
  Pose2 on_odom(double t, double x, double y, double odom_yaw, double v, double odom_w);
  bool started() const {return started_;}
  bool imu_seen() const {return imu_seen_;}
  bool imu_stale() const {return imu_stale_;}       // heading from odom angular.z until the next IMU
  Pose2 pose() const {return pose_;}
  // yaw rate for PoseHistory extrapolation: IMU angular_velocity.z (odom angular.z before the IMU
  // and while it is stale)
  double yaw_rate() const {return imu_seen_ && !imu_stale_ ? imu_w_ : odom_w_;}

private:
  double imu_timeout_;
  bool started_{false};
  bool imu_seen_{false};
  bool imu_stale_{false};
  double t_{0.0};
  double imu_t_{0.0};
  double imu_yaw_{0.0};
  double imu_w_{0.0};
  double odom_w_{0.0};
  double yaw_off_{0.0};
  Pose2 pose_{};
};

// O poses (DeadReckoner) with stamps. at(t) interpolates; past the newest sample it
// extrapolates with that sample's (v, w) = (odom linear speed, IMU yaw rate) for at most
// max_extra seconds; before the oldest it returns the oldest.
class PoseHistory
{
public:
  explicit PoseHistory(double keep_s = 2.0)
  : keep_(keep_s) {}
  void add(double t, const Pose2 & pose, double v, double w);
  bool empty() const {return s_.empty();}
  Pose2 latest() const;
  Pose2 at(double t, double max_extra = 0.1) const;

private:
  struct Sample
  {
    double t;
    Pose2 pose;
    double v;
    double w;
  };
  std::deque<Sample> s_;
  double keep_;
};

// The path control drives, fixed in frame O when it arrives (spec 3.1).
class PathBuffer
{
public:
  // /lf/pose: Python pose P(t) and the O pose O(t) at the same time -> T_PO = P o O^-1.
  void set_anchor(const Pose2 & p_pose, const Pose2 & o_pose);
  bool has_anchor() const {return anchored_;}
  Pt p_to_o(const Pt & p) const;
  // /lf/local_path: points in the robot frame at `stamp`; o_at_stamp = O pose then.
  void set_local(
    double stamp, const Pose2 & o_at_stamp, const std::vector<PathPoint> & robot_pts,
    double speed_limit);
  // /lf/path: end state and finish T always; its points only while no local path has come.
  void set_line_path(
    double stamp, const std::vector<Pt> & p_pts, EndState end, std::optional<Pt> t_point_p);
  // Drop points the axle has passed (planning/rule.py RulePlanner.prune), at most 30 per call.
  void prune(const Pt & robot);

  bool has_path() const {return has_path_;}
  bool local_seen() const {return local_seen_;}
  double stamp() const {return stamp_;}
  double speed_limit() const {return speed_limit_;}
  EndState end() const {return end_;}
  std::optional<Pt> t_point() const;                                // frame O
  const std::vector<PathPoint> & points() const {return pts_;}     // frame O, nearest first

private:
  std::vector<PathPoint> pts_;
  bool has_path_{false};
  bool local_seen_{false};
  bool anchored_{false};
  double stamp_{-std::numeric_limits<double>::infinity()};
  double speed_limit_{std::numeric_limits<double>::infinity()};
  EndState end_{EndState::Open};
  std::optional<Pt> t_point_p_;
  Pose2 t_po_{};
};
}  // namespace line_follower_control::local
