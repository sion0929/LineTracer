#include "line_follower_control/local/path_buffer.hpp"

#include <algorithm>
#include <cmath>

namespace line_follower_control::local
{
EndState end_state_from(const std::string & s)
{
  if (s == "t") {return EndState::T;}
  if (s == "len") {return EndState::Len;}
  return EndState::Open;
}

void DeadReckoner::on_imu(double t, double yaw, double w)
{
  // the first IMU sample, or the first after a stale gap: keep O continuous
  if ((!imu_seen_ || imu_stale_) && started_) {yaw_off_ = wrap(pose_.yaw - yaw);}
  imu_seen_ = true;
  imu_stale_ = false;
  imu_t_ = t;
  imu_yaw_ = yaw;
  imu_w_ = w;
}

Pose2 DeadReckoner::on_odom(double t, double x, double y, double odom_yaw, double v, double odom_w)
{
  odom_w_ = odom_w;
  const bool restart = !started_ || t < t_;   // first message, or the clock went back (simulator reset)
  const double dt = restart ? 0.0 : t - t_;
  if (imu_seen_ && !imu_stale_ && t - imu_t_ > imu_timeout_) {imu_stale_ = true;}
  double yaw = odom_yaw;                                          // no IMU yet (or stale at a restart)
  if (imu_seen_ && !imu_stale_) {
    yaw = wrap(imu_yaw_ + yaw_off_);
  } else if (imu_stale_ && !restart) {
    yaw = wrap(pose_.yaw + odom_w * dt);                          // IMU stale: odom angular.z
  }
  if (restart) {
    pose_ = {x, y, yaw};
    started_ = true;
  } else {
    const double ym = pose_.yaw + 0.5 * wrap(yaw - pose_.yaw);   // mid-step heading (node_core.on_odom)
    pose_ = {pose_.x + v * dt * std::cos(ym), pose_.y + v * dt * std::sin(ym), yaw};
  }
  t_ = t;
  return pose_;
}

void PoseHistory::add(double t, const Pose2 & pose, double v, double w)
{
  if (!s_.empty() && t < s_.back().t) {s_.clear();}      // the clock went back (simulator reset)
  s_.push_back({t, pose, v, w});
  while (s_.size() > 2 && s_.front().t < t - keep_) {s_.pop_front();}
}

Pose2 PoseHistory::latest() const {return s_.empty() ? Pose2{} : s_.back().pose;}

Pose2 PoseHistory::at(double t, double max_extra) const
{
  if (s_.empty()) {return Pose2{};}
  const Sample & last = s_.back();
  if (t >= last.t) {
    const double dt = std::min(max_extra, t - last.t);
    const double th = last.pose.yaw + 0.5 * last.w * dt;
    return {last.pose.x + last.v * dt * std::cos(th), last.pose.y + last.v * dt * std::sin(th),
      wrap(last.pose.yaw + last.w * dt)};
  }
  if (t <= s_.front().t) {return s_.front().pose;}
  const auto it = std::upper_bound(
    s_.begin(), s_.end(), t, [](double v, const Sample & a) {return v < a.t;});
  const Sample & b = *it;
  const Sample & a = *(it - 1);
  const double u = (t - a.t) / std::max(1e-9, b.t - a.t);
  return {a.pose.x + u * (b.pose.x - a.pose.x), a.pose.y + u * (b.pose.y - a.pose.y),
    wrap(a.pose.yaw + u * wrap(b.pose.yaw - a.pose.yaw))};
}

void PathBuffer::set_anchor(const Pose2 & p_pose, const Pose2 & o_pose)
{
  t_po_ = compose(p_pose, inverse(o_pose));
  anchored_ = true;
}

Pt PathBuffer::p_to_o(const Pt & p) const
{
  return anchored_ ? to_world(inverse(t_po_), p) : p;
}

void PathBuffer::set_local(
  double stamp, const Pose2 & o_at_stamp, const std::vector<PathPoint> & robot_pts, double speed_limit)
{
  pts_.clear();
  pts_.reserve(robot_pts.size());
  for (const auto & q : robot_pts) {pts_.push_back({to_world(o_at_stamp, q.p), q.conf});}
  stamp_ = stamp;
  speed_limit_ = speed_limit > 0.0 ? speed_limit : std::numeric_limits<double>::infinity();
  has_path_ = true;
  local_seen_ = true;
}

void PathBuffer::set_line_path(
  double stamp, const std::vector<Pt> & p_pts, EndState end, std::optional<Pt> t_point_p)
{
  end_ = end;
  if (t_point_p && !t_point_p_) {t_point_p_ = t_point_p;}   // the finish T latches (as control_node)
  if (local_seen_) {return;}
  pts_.clear();
  for (const auto & p : p_pts) {pts_.push_back({p_to_o(p), 1.0});}
  stamp_ = stamp;
  speed_limit_ = std::numeric_limits<double>::infinity();
  has_path_ = true;
}

void PathBuffer::prune(const Pt & r)
{
  std::size_t n = 0;
  while (n + 1 < pts_.size() && n < 30) {
    const Pt & a = pts_[n].p;
    const Pt & b = pts_[n + 1].p;
    const double ux = b.x - a.x, uy = b.y - a.y;
    if ((r.x - a.x) * ux + (r.y - a.y) * uy <= 0.5 * (ux * ux + uy * uy)) {break;}
    ++n;
  }
  pts_.erase(pts_.begin(), pts_.begin() + static_cast<std::ptrdiff_t>(n));
}

std::optional<Pt> PathBuffer::t_point() const
{
  if (!t_point_p_) {return std::nullopt;}
  return p_to_o(*t_point_p_);
}
}  // namespace line_follower_control::local
