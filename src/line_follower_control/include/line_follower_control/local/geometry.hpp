#pragma once

#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

namespace line_follower_control::local
{
struct Pt
{
  double x{0.0};
  double y{0.0};
};

struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

double wrap(double a);
Pt to_world(const Pose2 & pose, const Pt & p);      // p in the frame of `pose` -> world
Pt to_local(const Pose2 & pose, const Pt & p);      // world -> the frame of `pose`
Pose2 compose(const Pose2 & a, const Pose2 & b);    // a o b (b given in a's frame)
Pose2 inverse(const Pose2 & a);
double norm(const Pt & p);

// Cumulative arc length along p (same size as p, starts at 0).
std::vector<double> arc_lengths(const std::vector<Pt> & p);
// Points every `step` metres of arc length along p, from p[0] (included) to its end.
std::vector<Pt> resample(const std::vector<Pt> & p, double step);
// |curvature| at each resampled point (spacing `step`): heading change between segments
// i - half and i + half over 2 * half * step, as planning/local_path.max_curvature. 0 near the ends.
std::vector<double> curvature(const std::vector<Pt> & q, double step, int half = 2);

struct Vertex
{
  std::size_t index;
  Pt p;
  double turn;      // + = left [rad]
};
// Nearest sharp corner ahead (robot frame): the heading turns >= turn_deg within win metres;
// only points with x > 0 within path length `reach` count (control/rule.py find_vertex).
std::optional<Vertex> find_vertex(const std::vector<Pt> & rp, double reach, double win, double turn_deg);
}  // namespace line_follower_control::local
