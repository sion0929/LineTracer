#include "line_follower_control/local/geometry.hpp"

#include <algorithm>

namespace line_follower_control::local
{
double wrap(double a) {return std::remainder(a, 2.0 * M_PI);}

Pt to_world(const Pose2 & pose, const Pt & p)
{
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  return {pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y};
}

Pt to_local(const Pose2 & pose, const Pt & p)
{
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  const double dx = p.x - pose.x, dy = p.y - pose.y;
  return {c * dx + s * dy, -s * dx + c * dy};
}

Pose2 compose(const Pose2 & a, const Pose2 & b)
{
  const Pt p = to_world(a, {b.x, b.y});
  return {p.x, p.y, wrap(a.yaw + b.yaw)};
}

Pose2 inverse(const Pose2 & a)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {-(c * a.x + s * a.y), -(-s * a.x + c * a.y), wrap(-a.yaw)};
}

double norm(const Pt & p) {return std::hypot(p.x, p.y);}

std::vector<double> arc_lengths(const std::vector<Pt> & p)
{
  std::vector<double> s(p.size(), 0.0);
  for (std::size_t i = 1; i < p.size(); ++i) {
    s[i] = s[i - 1] + std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y);
  }
  return s;
}

std::vector<Pt> resample(const std::vector<Pt> & p, double step)
{
  if (p.size() < 2 || step <= 0.0) {return p;}
  const auto s = arc_lengths(p);
  const auto n = static_cast<std::size_t>(std::floor(s.back() / step + 1e-9));
  std::vector<Pt> q;
  q.reserve(n + 1);
  std::size_t k = 0;
  for (std::size_t i = 0; i <= n; ++i) {
    const double t = static_cast<double>(i) * step;
    while (k + 2 < p.size() && s[k + 1] < t) {++k;}
    const double seg = s[k + 1] - s[k];
    const double u = seg > 1e-12 ? std::clamp((t - s[k]) / seg, 0.0, 1.0) : 0.0;
    q.push_back({p[k].x + u * (p[k + 1].x - p[k].x), p[k].y + u * (p[k + 1].y - p[k].y)});
  }
  return q;
}

std::vector<double> curvature(const std::vector<Pt> & q, double step, int half)
{
  std::vector<double> k(q.size(), 0.0);
  if (q.size() < 2 || half < 1) {return k;}
  std::vector<double> h(q.size() - 1);
  for (std::size_t i = 0; i + 1 < q.size(); ++i) {
    h[i] = std::atan2(q[i + 1].y - q[i].y, q[i + 1].x - q[i].x);
  }
  const auto hh = static_cast<std::size_t>(half);
  for (std::size_t i = hh; i + hh < h.size(); ++i) {
    k[i] = std::abs(wrap(h[i + hh] - h[i - hh])) / (2.0 * half * step);
  }
  return k;
}

std::optional<Vertex> find_vertex(const std::vector<Pt> & rp, double reach, double win, double turn_deg)
{
  if (rp.size() < 3) {return std::nullopt;}
  std::vector<double> s{0.0}, h;
  std::vector<std::size_t> idx;
  for (std::size_t k = 1; k < rp.size(); ++k) {
    const double dx = rp[k].x - rp[k - 1].x, dy = rp[k].y - rp[k - 1].y;
    const double seg = std::hypot(dx, dy);
    if (seg < 1e-4) {continue;}
    s.push_back(s.back() + seg);
    h.push_back(std::atan2(dy, dx));
    idx.push_back(k);
  }
  const double thr = turn_deg * M_PI / 180.0;
  for (std::size_t a = 0; a < h.size(); ++a) {
    if (s[a] > reach) {break;}
    std::size_t b = a;
    while (b + 1 < h.size() && s[b + 1] - s[a] <= win) {++b;}
    if (b > a && std::abs(wrap(h[b] - h[a])) >= thr) {
      std::size_t best = a + 1;           // the point with the largest single heading step
      for (std::size_t j = a + 1; j <= b; ++j) {
        if (std::abs(wrap(h[j] - h[j - 1])) > std::abs(wrap(h[best] - h[best - 1]))) {best = j;}
      }
      const std::size_t i = idx[best - 1];
      if (rp[i].x > 0.0) {return Vertex{i, rp[i], wrap(h[b] - h[a])};}
    }
  }
  return std::nullopt;
}
}  // namespace line_follower_control::local
