#include "line_follower_control/local/speed_planner.hpp"

#include <algorithm>
#include <cmath>

namespace line_follower_control::local
{
namespace
{
double brake(double v_target, double dist, double a_dec, double margin)
{
  return std::sqrt(v_target * v_target + 2.0 * a_dec * std::max(0.0, dist - margin));
}
}  // namespace

SpeedResult plan_speed(const SpeedInput & in, const SpeedParams & p)
{
  const double inf = std::numeric_limits<double>::infinity();
  SpeedResult r;
  r.v_env = p.v_straight;
  const std::size_t n = std::min(in.n_usable, in.rp.size());
  if (n >= 2) {
    const std::vector<Pt> u(in.rp.begin(), in.rp.begin() + static_cast<std::ptrdiff_t>(n));
    const auto su = arc_lengths(u);
    const double s0 = norm(u.front());
    const auto q = resample(u, p.step);
    const auto kap = curvature(q, p.step);
    std::size_t j = 0;                                  // segment of u holding q[i], for its confidence
    for (std::size_t i = 0; i < q.size(); ++i) {
      const double t = static_cast<double>(i) * p.step;
      while (j + 2 < n && su[j + 1] < t) {++j;}
      const double c = std::min(in.conf[j], in.conf[j + 1]);
      double vc = kap[i] > 1e-6 ? std::sqrt(p.a_lat / kap[i]) : inf;
      if (c < p.memory_conf) {vc = std::min(vc, p.v_memory);}
      vc = std::clamp(vc, p.v_min, p.v_straight);
      r.v_env = std::min(r.v_env, brake(vc, s0 + t + 0.5 * p.step, p.a_dec, p.brake_margin));
    }
    const double s_end = s0 + su.back();
    const bool open = in.end == EndState::Open || n < in.rp.size();
    if (in.end == EndState::T && in.t_point) {
      // as control/rule.py: reach the finish radius instead of stopping short of it
      const double d = norm(*in.t_point);
      r.v_env = std::min(r.v_env, std::sqrt(2.0 * p.a_dec * std::max(0.0, d - 0.01)) + 0.04);
    } else if (open) {
      r.v_env = std::min(r.v_env, brake(p.v_min, s_end, p.a_dec, p.brake_margin));
    }
  } else {
    r.v_env = p.v_min;
  }
  r.vertex = find_vertex(in.rp, p.corner_brake_reach, p.corner_win, p.corner_turn_deg);
  if (r.vertex) {
    r.v_vertex = brake(p.corner_approach_v, norm(r.vertex->p), p.a_dec, p.corner_slow_dist);
  }
  r.v = std::min({r.v_env, r.v_vertex, in.planner_limit, p.v_straight});
  return r;
}
}  // namespace line_follower_control::local
