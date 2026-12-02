#include "line_follower_control/local/local_path_controller_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <string>

namespace line_follower_control::local
{
namespace
{
TrackerParams declare_params(rclcpp::Node & n)
{
  TrackerParams p;
  auto d = [&n](const std::string & name, double v) {return n.declare_parameter(name, v);};
  SpeedParams & s = p.speed;
  s.v_straight = d("v_straight", s.v_straight);
  s.v_min = d("v_min", s.v_min);
  s.a_dec = d("a_dec", s.a_dec);
  s.a_lat = d("a_lat", s.a_lat);
  s.brake_margin = d("brake_margin", s.brake_margin);
  s.corner_turn_deg = d("corner_turn_deg", s.corner_turn_deg);
  s.corner_win = d("corner_win", s.corner_win);
  s.corner_brake_reach = d("corner_brake_reach", s.corner_brake_reach);
  s.corner_approach_v = d("corner_approach_v", s.corner_approach_v);
  s.corner_slow_dist = d("corner_slow_dist", s.corner_slow_dist);
  s.v_memory = d("v_memory", s.v_memory);
  p.a_acc = d("a_acc", p.a_acc);
  p.a_brake = d("a_brake", p.a_brake);
  p.omega_max = d("omega_max", p.omega_max);
  p.yaw_acc_max = d("yaw_acc_max", p.yaw_acc_max);
  p.lookahead_min = d("lookahead_min", p.lookahead_min);
  p.lookahead_gain = d("lookahead_gain", p.lookahead_gain);
  p.corner_ld_min = d("corner_ld_min", p.corner_ld_min);
  p.corner_ld_shrink = n.declare_parameter("corner_ld_shrink", p.corner_ld_shrink);
  p.spin_alpha_deg = d("spin_alpha_deg", p.spin_alpha_deg);
  p.corner_align_deg = d("corner_align_deg", p.corner_align_deg);
  p.spin_gain = d("spin_gain", p.spin_gain);
  p.corner_pivot_w = d("corner_pivot_w", p.corner_pivot_w);
  p.corner_pivot_v = d("corner_pivot_v", p.corner_pivot_v);
  p.conf_usable = d("conf_usable", p.conf_usable);
  p.v_predict = d("v_predict", p.v_predict);
  p.predict_max_dist = d("predict_max_dist", p.predict_max_dist);
  p.t_stale = d("t_stale", p.t_stale);
  p.t_lost = d("t_lost", p.t_lost);
  p.min_usable_len = d("min_usable_len", p.min_usable_len);
  p.use_planner_limit = n.declare_parameter("use_planner_limit", p.use_planner_limit);
  p.v_hill = d("v_hill", p.v_hill);
  p.rock_v_cap = d("rock_v_cap", p.rock_v_cap);
  p.start_hold_s = d("start_hold_s", p.start_hold_s);
  p.finish_radius = d("finish_radius", p.finish_radius);
  p.search_w = d("search_w", p.search_w);
  p.search_creep = d("search_creep", p.search_creep);
  p.stab_gate = n.declare_parameter("stab_gate", p.stab_gate);
  p.stab_a_ref = d("stab_a_ref", p.stab_a_ref);
  p.stab_alpha_ref_deg = d("stab_alpha_ref_deg", p.stab_alpha_ref_deg);
  p.stab_lo = d("stab_lo", p.stab_lo);
  p.stab_hi = d("stab_hi", p.stab_hi);
  p.stab_tau_low = d("stab_tau_low", p.stab_tau_low);
  p.stab_tau_high = d("stab_tau_high", p.stab_tau_high);
  p.stab_dec = d("stab_dec", p.stab_dec);
  p.stab_heading_v_ref = d("stab_heading_v_ref", p.stab_heading_v_ref);
  p.stab_v_free = d("stab_v_free", p.stab_v_free);
  p.len_speed = n.declare_parameter("len_speed", p.len_speed);
  p.len_L0 = d("len_L0", p.len_L0);
  p.len_T = d("len_T", p.len_T);
  p.len_acc_full = d("len_acc_full", p.len_acc_full);
  p.len_acc_min_frac = d("len_acc_min_frac", p.len_acc_min_frac);
  return p;
}

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

LocalPathControllerNode::LocalPathControllerNode(const rclcpp::NodeOptions & options)
: Node("local_path_controller", options), params_(declare_params(*this)), tracker_(params_)
{
  const double rate = declare_parameter("control_rate_hz", 100.0);
  drop_period_ = declare_parameter("test_drop_period_s", 0.0);
  drop_len_ = declare_parameter("test_drop_len_s", 0.0);
  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  status_pub_ = create_publisher<std_msgs::msg::String>("/lf/control/status", 10);
  const auto reliable = rclcpp::QoS(10).reliable();
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odom", rclcpp::SensorDataQoS(),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(*m);});
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "/imu", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {on_imu(*m);});
  pose_sub_ = create_subscription<line_follower_interfaces::msg::LfPose>(
    "/lf/pose", reliable,
    [this](line_follower_interfaces::msg::LfPose::ConstSharedPtr m) {on_pose(*m);});
  local_sub_ = create_subscription<line_follower_interfaces::msg::LocalPath>(
    "/lf/local_path", reliable,
    [this](line_follower_interfaces::msg::LocalPath::ConstSharedPtr m) {on_local(*m);});
  line_sub_ = create_subscription<line_follower_interfaces::msg::LinePath>(
    "/lf/path", reliable,
    [this](line_follower_interfaces::msg::LinePath::ConstSharedPtr m) {on_line(*m);});
  timer_ = create_timer(
    std::chrono::duration<double>(1.0 / std::max(1.0, rate)), [this]() {on_tick();});
  RCLCPP_INFO(
    get_logger(), "local_path_controller up (%.0f Hz, v_straight %.2f, a_dec %.2f, t_stale %.2f, "
    "t_lost %.2f, yaw_acc_max %.2f, corner_ld_shrink %d, stab_gate %s, stab_v_free %.2f, "
    "stab_heading_v_ref %.2f, len_speed %s)%s", rate,
    params_.speed.v_straight, params_.speed.a_dec, params_.t_stale, params_.t_lost, params_.yaw_acc_max,
    params_.corner_ld_shrink ? 1 : 0, params_.stab_gate ? "true" : "false", params_.stab_v_free,
    params_.stab_heading_v_ref,
    params_.len_speed ? "true" : "false", drop_period_ > 0.0 ? " STALL INJECTION ON" : "");
}

void LocalPathControllerNode::publish_stop() {cmd_pub_->publish(geometry_msgs::msg::Twist());}

double LocalPathControllerNode::seconds(const builtin_interfaces::msg::Time & t)
{
  const double s = t.sec + t.nanosec * 1e-9;
  return s > 0.0 ? s : now().seconds();
}

bool LocalPathControllerNode::dropping(double now) const
{
  if (drop_period_ <= 0.0 || drop_len_ <= 0.0 || t_first_ < 0.0) {return false;}
  return std::fmod(now - t_first_, drop_period_) >= drop_period_ - drop_len_;
}

void LocalPathControllerNode::on_odom(const nav_msgs::msg::Odometry & m)
{
  // frame O (spec 3.1): IMU heading, position from the odom forward speed (DeadReckoner)
  const double t = seconds(m.header.stamp);
  if (t_first_ < 0.0) {t_first_ = t;}
  if (!dr_.imu_seen() && !warned_no_imu_) {
    warned_no_imu_ = true;
    RCLCPP_WARN(get_logger(), "no /imu yet: heading from /odom until it arrives");
  }
  const double v = m.twist.twist.linear.x;
  const Pose2 o = dr_.on_odom(
    t, m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation), v,
    m.twist.twist.angular.z);
  if (dr_.imu_stale() && !warned_imu_stale_) {
    warned_imu_stale_ = true;
    RCLCPP_WARN(get_logger(), "imu stale, heading from odom");
  }
  hist_.add(t, o, v, dr_.yaw_rate());
}

void LocalPathControllerNode::on_imu(const sensor_msgs::msg::Imu & m)
{
  dr_.on_imu(seconds(m.header.stamp), yaw_of(m.orientation), m.angular_velocity.z);
}

void LocalPathControllerNode::on_pose(const line_follower_interfaces::msg::LfPose & m)
{
  const double t = seconds(m.header.stamp);
  if (dropping(t) || hist_.empty()) {return;}
  buf_.set_anchor({m.x, m.y, m.yaw}, hist_.at(t));
  pitch_f_ = m.pitch_f;
  rocking_ = m.rocking;
  travel_ = m.travel;
}

void LocalPathControllerNode::on_local(const line_follower_interfaces::msg::LocalPath & m)
{
  const double t = seconds(m.header.stamp);
  if (dropping(t) || hist_.empty()) {return;}
  std::vector<PathPoint> pts;
  pts.reserve(m.points.size());
  for (const auto & q : m.points) {pts.push_back({{q.x, q.y}, q.confidence});}
  buf_.set_local(t, hist_.at(t), pts, m.speed_limit);
}

void LocalPathControllerNode::on_line(const line_follower_interfaces::msg::LinePath & m)
{
  const double t = seconds(m.header.stamp);
  // points and the T point are in frame P: without the /lf/pose anchor they cannot be placed in O
  if (dropping(t) || !buf_.has_anchor()) {return;}
  std::vector<Pt> pts;
  pts.reserve(m.points.size());
  for (const auto & q : m.points) {pts.push_back({q.x, q.y});}
  std::optional<Pt> tp;
  if (m.has_t_point) {tp = Pt{m.t_point.x, m.t_point.y};}
  buf_.set_line_path(t, pts, end_state_from(m.end_state), tp);
}

void LocalPathControllerNode::on_tick()
{
  const auto wall = std::chrono::steady_clock::now();
  if (last_tick_.time_since_epoch().count() != 0) {
    periods_ms_.push_back(std::chrono::duration<double, std::milli>(wall - last_tick_).count());
  }
  last_tick_ = wall;
  if (hist_.empty()) {return;}
  const double t = now().seconds();
  const Command c = tracker_.tick({t, hist_.at(t), pitch_f_, rocking_}, buf_);
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = c.v;
  cmd.angular.z = c.w;
  cmd_pub_->publish(cmd);
  if (c.state != last_state_) {
    RCLCPP_INFO(
      get_logger(), "state %s -> %s (age %.2f s, usable %.2f m)", state_name(last_state_),
      state_name(c.state), c.age, c.usable_len);
    last_state_ = c.state;
  }
  if (c.finished_now) {
    RCLCPP_INFO(get_logger(), "reached finish, stopping (driven %.2f m)", travel_);
  }
  if (t - last_status_ >= 0.1 || t < last_status_) {
    last_status_ = t;
    char text[256];
    std::snprintf(
      text, sizeof(text),
      "state=%s v=%.3f w=%.3f env=%.3f vertex=%.3f plan=%.3f age=%.3f usable=%.2f conf=%.2f spin=%d "
      "stab=%.2f(%s)",
      state_name(c.state), c.v, c.w, c.v_env, c.v_vertex, c.planner_limit, c.age, c.usable_len,
      c.conf_target, c.spinning ? 1 : 0, c.stability, stab_state_name(c.stab_state));
    std_msgs::msg::String s;
    s.data = text;
    status_pub_->publish(s);
  }
  report_timing();
}

void LocalPathControllerNode::report_timing()
{
  const auto wall = std::chrono::steady_clock::now();
  if (last_report_.time_since_epoch().count() == 0) {
    last_report_ = wall;
    return;
  }
  if (wall - last_report_ < std::chrono::seconds(10) || periods_ms_.empty()) {return;}
  std::sort(periods_ms_.begin(), periods_ms_.end());
  const auto pct = [this](double q) {
      const auto i = static_cast<std::size_t>(q * static_cast<double>(periods_ms_.size()));
      return periods_ms_[std::min(periods_ms_.size() - 1, i)];
    };
  RCLCPP_INFO(
    get_logger(), "tick period p50 %.2f ms p95 %.2f ms max %.2f ms (n %zu)", pct(0.5), pct(0.95),
    periods_ms_.back(), periods_ms_.size());
  periods_ms_.clear();
  last_report_ = wall;
}
}  // namespace line_follower_control::local
