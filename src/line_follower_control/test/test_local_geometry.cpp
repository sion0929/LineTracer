#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "line_follower_control/local/geometry.hpp"

using namespace line_follower_control::local;

namespace
{
std::vector<Pt> straight(double x0, double len, double step = 0.02)
{
  std::vector<Pt> p;
  const int n = static_cast<int>(std::round(len / step));
  for (int i = 0; i <= n; ++i) {p.push_back({x0 + i * step, 0.0});}
  return p;
}
// straight a metres, a vertex turning deg, then straight b metres (2 cm points)
std::vector<Pt> corner(double a, double deg, double b, double step = 0.02)
{
  std::vector<Pt> p = straight(0.0, a, step);
  const double h = deg * M_PI / 180.0;
  const int n = static_cast<int>(std::round(b / step));
  for (int i = 1; i <= n; ++i) {p.push_back({a + i * step * std::cos(h), i * step * std::sin(h)});}
  return p;
}
std::vector<Pt> arc(double r, double len, double step = 0.02)
{
  std::vector<Pt> p;
  const int n = static_cast<int>(std::round(len / step));
  for (int i = 0; i <= n; ++i) {
    const double th = i * step / r;
    p.push_back({r * std::sin(th), r * (1.0 - std::cos(th))});
  }
  return p;
}
double max_of(const std::vector<double> & v)
{
  double m = 0.0;
  for (double x : v) {m = std::max(m, x);}
  return m;
}
}  // namespace

TEST(LocalGeometry, FramesRoundTrip)
{
  const Pose2 pose{1.0, 2.0, M_PI / 2};
  const Pt w = to_world(pose, {0.5, 0.0});
  EXPECT_NEAR(w.x, 1.0, 1e-12);
  EXPECT_NEAR(w.y, 2.5, 1e-12);
  const Pt l = to_local(pose, w);
  EXPECT_NEAR(l.x, 0.5, 1e-12);
  EXPECT_NEAR(l.y, 0.0, 1e-12);
  const Pose2 id = compose(pose, inverse(pose));
  EXPECT_NEAR(id.x, 0.0, 1e-12);
  EXPECT_NEAR(id.y, 0.0, 1e-12);
  EXPECT_NEAR(id.yaw, 0.0, 1e-12);
}

TEST(LocalGeometry, WrapKeepsAnglesWithinPi)
{
  EXPECT_NEAR(wrap(3.0 * M_PI / 2), -M_PI / 2, 1e-12);
  EXPECT_NEAR(wrap(-3.0 * M_PI / 2), M_PI / 2, 1e-12);
}

TEST(LocalGeometry, ResampleKeepsSpacing)
{
  const auto q = resample(straight(0.0, 0.44), 0.03);
  ASSERT_EQ(q.size(), 15u);          // 0, 0.03, ..., 0.42
  EXPECT_NEAR(q[1].x, 0.03, 1e-9);
  EXPECT_NEAR(q.back().x, 0.42, 1e-9);
}

TEST(LocalGeometry, CurvatureOfArcCornerAndStraight)
{
  EXPECT_NEAR(max_of(curvature(resample(arc(0.22, 0.45), 0.03), 0.03)), 1.0 / 0.22, 0.1);
  // a right angle reads 13.09 1/m, the same as planning/local_path.max_curvature
  EXPECT_NEAR(max_of(curvature(resample(corner(0.30, 90.0, 0.30), 0.03), 0.03)), (M_PI / 2) / 0.12, 0.1);
  EXPECT_NEAR(max_of(curvature(resample(straight(0.0, 0.45), 0.03), 0.03)), 0.0, 1e-9);
}

TEST(LocalGeometry, FindVertexOnSharpCornersOnly)
{
  const auto v = find_vertex(corner(0.30, 90.0, 0.30), 0.6, 0.06, 50.0);
  ASSERT_TRUE(v.has_value());
  EXPECT_NEAR(v->p.x, 0.30, 0.021);
  EXPECT_NEAR(v->p.y, 0.0, 0.021);
  EXPECT_NEAR(v->turn, M_PI / 2, 0.05);
  EXPECT_FALSE(find_vertex(arc(0.22, 0.45), 0.6, 0.06, 50.0).has_value());
  EXPECT_FALSE(find_vertex(corner(0.30, 90.0, 0.30), 0.2, 0.06, 50.0).has_value());   // beyond reach
}
