#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "line_follower_control/local/speed_planner.hpp"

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
// conf `low` for points at x >= conf_from (memory points), 1.0 elsewhere; all usable
SpeedInput input(const std::vector<Pt> & rp, EndState end, double conf_from = 1e9, double low = 1.0)
{
  SpeedInput in;
  in.rp = rp;
  in.end = end;
  for (const auto & p : rp) {in.conf.push_back(p.x >= conf_from ? low : 1.0);}
  in.n_usable = rp.size();
  return in;
}
double brake(double v, double d, double a = 0.3, double m = 0.10)
{
  return std::sqrt(v * v + 2.0 * a * std::max(0.0, d - m));
}
}  // namespace

TEST(LocalSpeed, OpenStraightBrakesForTheEndOfWhatIsSeen)
{
  const auto r = plan_speed(input(straight(0.0, 0.44), EndState::Open), SpeedParams{});
  EXPECT_NEAR(r.v, brake(0.06, 0.44), 1e-3);            // 0.456 m/s, as judge's speed_limit at v_max 0.6
  EXPECT_FALSE(r.vertex.has_value());
}

TEST(LocalSpeed, LongKnownStraightReachesVStraight)
{
  EXPECT_NEAR(plan_speed(input(straight(0.0, 0.80), EndState::Len), SpeedParams{}).v, 0.6, 1e-9);
}

TEST(LocalSpeed, ArcIsLimitedByLateralAcceleration)
{
  EXPECT_NEAR(plan_speed(input(arc(0.22, 0.45), EndState::Len), SpeedParams{}).v, std::sqrt(0.25 * 0.22), 0.01);
}

TEST(LocalSpeed, SharpCornerApproachSpeed)
{
  const auto far = plan_speed(input(corner(0.30, 90.0, 0.30), EndState::Len), SpeedParams{});
  ASSERT_TRUE(far.vertex.has_value());
  EXPECT_NEAR(far.v_vertex, brake(0.06, 0.30, 0.3, 0.12), 0.01);   // 0.334 m/s
  EXPECT_LE(far.v, far.v_vertex + 1e-9);
  EXPECT_NEAR(far.v, 0.334, 0.01);
  const auto near = plan_speed(input(corner(0.10, 90.0, 0.30), EndState::Len), SpeedParams{});
  EXPECT_NEAR(near.v, 0.06, 1e-9);                                 // inside corner_slow_dist
}

TEST(LocalSpeed, MemoryPointsCapTheSpeedAhead)
{
  const auto r = plan_speed(input(straight(0.0, 0.44), EndState::Len, 0.20, 0.6), SpeedParams{});
  EXPECT_LE(r.v_env, brake(0.18, 0.23) + 1e-9);
  EXPECT_GE(r.v_env, brake(0.18, 0.17) - 1e-9);
}

TEST(LocalSpeed, PlannerLimitAndFinish)
{
  auto in = input(straight(0.0, 0.80), EndState::Len);
  in.planner_limit = 0.2;
  EXPECT_NEAR(plan_speed(in, SpeedParams{}).v, 0.2, 1e-12);
  auto fin = input(straight(0.0, 0.40), EndState::T);
  fin.t_point = Pt{0.30, 0.0};
  EXPECT_NEAR(plan_speed(fin, SpeedParams{}).v, std::sqrt(2 * 0.3 * 0.29) + 0.04, 1e-9);
}

TEST(LocalSpeed, TooFewUsablePointsGiveVMin)
{
  auto in = input(straight(0.0, 0.40), EndState::Open);
  in.n_usable = 1;
  EXPECT_NEAR(plan_speed(in, SpeedParams{}).v_env, 0.06, 1e-12);
}
