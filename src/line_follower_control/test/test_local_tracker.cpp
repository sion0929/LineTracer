#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "line_follower_control/local/tracker.hpp"

using namespace line_follower_control::local;

namespace
{
std::vector<PathPoint> line_ahead()        // 0.02 .. 0.46 m straight ahead, all seen
{
  std::vector<PathPoint> v;
  for (int i = 0; i <= 22; ++i) {v.push_back({{0.02 + 0.02 * i, 0.0}, 1.0});}
  return v;
}
std::vector<PathPoint> ray(double deg)     // 0.02 .. 0.40 m along a direction
{
  std::vector<PathPoint> v;
  const double h = deg * M_PI / 180.0;
  for (int i = 1; i <= 20; ++i) {v.push_back({{0.02 * i * std::cos(h), 0.02 * i * std::sin(h)}, 1.0});}
  return v;
}
std::vector<PathPoint> left_corner()       // 0.02 .. 0.08 m ahead, then 90 deg left (2.5 cm points)
{
  std::vector<PathPoint> v;
  for (int i = 1; i <= 4; ++i) {v.push_back({{0.02 * i, 0.0}, 1.0});}
  for (int k = 1; k <= 8; ++k) {v.push_back({{0.08, 0.025 * k}, 1.0});}
  return v;
}
struct Rig
{
  TrackerParams p;
  Tracker t;
  PathBuffer b;
  double now{0.0};
  explicit Rig(TrackerParams params = TrackerParams{})
  : p(params), t(params) {}
  Command step(const std::vector<PathPoint> * feed)     // nullptr: no new path this tick (10 ms)
  {
    now += 0.01;
    if (feed) {b.set_local(now, Pose2{}, *feed, 0.0);}
    return t.tick({now, Pose2{}, 0.0, false}, b);
  }
};
}  // namespace

TEST(LocalTracker, WaitsForAPathAndTheStartHold)
{
  TrackerParams p;
  p.start_hold_s = 0.5;
  Rig r(p);
  EXPECT_EQ(r.step(nullptr).state, State::Wait);
  const auto line = line_ahead();
  for (int i = 0; i < 40; ++i) {EXPECT_EQ(r.step(&line).state, State::Wait);}
  Command c;
  for (int i = 0; i < 20; ++i) {c = r.step(&line);}
  EXPECT_EQ(c.state, State::Track);
  EXPECT_GT(c.v, 0.0);
}

TEST(LocalTracker, StaysInWaitUntilTheFirstTrackablePath)
{
  TrackerParams p;
  p.start_hold_s = 0.2;
  p.search_creep = 0.05;
  Rig r(p);
  const std::vector<PathPoint> stub{{{0.05, 0.0}, 1.0}};          // a path, but one point: not trackable
  Command c;
  for (int i = 0; i < 60; ++i) {                                  // past the start hold
    c = r.step(&stub);
    EXPECT_EQ(c.state, State::Wait);
    EXPECT_EQ(c.v, 0.0);
    EXPECT_EQ(c.w, 0.0);
  }
  const auto line = line_ahead();
  c = r.step(&line);
  EXPECT_EQ(c.state, State::Track);
  EXPECT_GT(c.v, 0.0);
  for (int i = 0; i < 150; ++i) {c = r.step(nullptr);}            // path older than t_lost, once tracked
  EXPECT_EQ(c.state, State::Lost);
}

TEST(LocalTracker, AcceleratesToTheEnvelopeOnAFreshStraight)
{
  Rig r;
  const auto line = line_ahead();
  Command c = r.step(&line);
  EXPECT_EQ(c.state, State::Track);
  EXPECT_NEAR(c.v, 0.06, 1e-9);                                  // first tick: straight to v_min
  for (int i = 0; i < 200; ++i) {c = r.step(&line);}
  EXPECT_NEAR(c.v, std::sqrt(0.06 * 0.06 + 2 * 0.3 * 0.36), 2e-3);   // open end 0.46 m ahead
  EXPECT_NEAR(c.w, 0.0, 1e-9);
}

TEST(LocalTracker, HoldsThenStopsAndSearchesWhenInputsStop)
{
  Rig r;
  const auto line = line_ahead();
  Command c;
  for (int i = 0; i < 200; ++i) {c = r.step(&line);}
  const double v_track = c.v;
  for (int i = 0; i < 20; ++i) {c = r.step(nullptr);}           // 0.2 s without a path
  EXPECT_EQ(c.state, State::Hold);
  EXPECT_LT(c.v, v_track);
  EXPECT_GE(c.v, v_track - 0.8 * 0.2 - 1e-9);                    // braking limited by a_brake
  for (int i = 0; i < 30; ++i) {c = r.step(nullptr);}           // age 0.5 s
  EXPECT_NEAR(c.v, v_track * (1.0 - 0.5 / 1.0), 0.01);           // HOLD cap v_track (1 - age / t_lost)
  for (int i = 0; i < 300; ++i) {c = r.step(nullptr);}          // past t_lost, braked to 0
  EXPECT_EQ(c.state, State::Lost);
  EXPECT_NEAR(c.v, 0.0, 1e-12);
  EXPECT_NEAR(c.w, 0.8, 1e-12);                                  // no turn yet: search to the left
}

TEST(LocalTracker, PredictsSlowlyGivesUpAndRecovers)
{
  TrackerParams p;
  p.predict_max_dist = 0.01;
  Rig r(p);
  std::vector<PathPoint> path{{{0.02, 0.0}, 1.0}, {{0.04, 0.0}, 1.0}};   // 4 cm seen, then predicted
  for (int i = 0; i < 10; ++i) {path.push_back({{0.06 + 0.02 * i, 0.0}, 0.4 - 0.03 * i});}
  Command c = r.step(&path);
  EXPECT_EQ(c.state, State::Predict);
  EXPECT_LE(c.v, 0.10 + 1e-12);
  for (int i = 0; i < 50; ++i) {c = r.step(&path);}
  EXPECT_EQ(c.state, State::Lost);
  const auto line = line_ahead();
  c = r.step(&line);
  EXPECT_EQ(c.state, State::Track);
}

TEST(LocalTracker, PivotsOnTargetsBesideTheRobotWithHysteresis)
{
  TrackerParams p;
  p.yaw_acc_max = 0.0;                                           // the unlimited (old) outputs
  Rig r(p);
  const auto left90 = ray(90.0), left40 = ray(40.0), left10 = ray(10.0);
  Command c = r.step(&left90);
  EXPECT_TRUE(c.spinning);
  EXPECT_NEAR(c.v, 0.0, 1e-12);
  EXPECT_NEAR(c.w, 1.0, 1e-12);                                  // 2.5 * 90 deg capped at corner_pivot_w
  c = r.step(&left40);
  EXPECT_TRUE(c.spinning);                                       // still above corner_align_deg
  c = r.step(&left10);
  EXPECT_FALSE(c.spinning);
  EXPECT_GT(c.w, 0.0);
}

TEST(LocalTracker, StopsForGoodAtTheFinish)
{
  Rig r;
  r.b.set_line_path(0.0, {{0.02, 0.0}, {0.04, 0.0}, {0.06, 0.0}}, EndState::T, Pt{0.0, 0.05});
  Command c = r.step(nullptr);
  EXPECT_EQ(c.state, State::Done);
  EXPECT_TRUE(c.finished_now);
  c = r.step(nullptr);
  EXPECT_EQ(c.state, State::Done);
  EXPECT_FALSE(c.finished_now);
  EXPECT_NEAR(c.v, 0.0, 1e-12);
}

TEST(LocalTracker, SearchesTowardTheLastTurn)
{
  Rig r;
  const auto right = ray(-40.0);
  Command c;
  for (int i = 0; i < 5; ++i) {c = r.step(&right);}
  EXPECT_LT(c.w, -0.05);
  for (int i = 0; i < 400; ++i) {c = r.step(nullptr);}
  EXPECT_EQ(c.state, State::Lost);
  EXPECT_NEAR(c.w, -0.8, 1e-12);
}

TEST(LocalTracker, YawRateSlewBoundsAStepOfTheTarget)
{
  Rig r;                                                         // yaw_acc_max 1.5 (default)
  const auto line = line_ahead(), left = ray(40.0);
  Command c;
  for (int i = 0; i < 50; ++i) {c = r.step(&line);}
  EXPECT_NEAR(c.w, 0.0, 1e-9);
  double w_prev = c.w;
  for (int i = 0; i < 30; ++i) {
    c = r.step(&left);
    EXPECT_LE(std::abs(c.w - w_prev), 1.5 * 0.01 + 1e-12);       // |w - w_prev| <= yaw_acc_max * dt
    w_prev = c.w;
  }
  EXPECT_NEAR(c.w, 30 * 1.5 * 0.01, 1e-9);                       // still ramping up after 0.3 s
  TrackerParams p;
  p.yaw_acc_max = 0.0;
  Rig old(p);
  for (int i = 0; i < 50; ++i) {old.step(&line);}
  EXPECT_GT(old.step(&left).w, 1.0);                             // unlimited: jumps at once
}

TEST(LocalTracker, YawRateBrakingCapAtTheTargetBearing)
{
  TrackerParams p;
  p.yaw_acc_max = 0.3;
  Rig r(p);
  const auto left70 = ray(70.0);
  Command c;
  for (int i = 0; i < 400; ++i) {c = r.step(&left70);}           // the slew alone would allow 1.2
  EXPECT_TRUE(c.spinning);
  EXPECT_NEAR(c.v, 0.0, 1e-12);
  EXPECT_NEAR(c.w, std::sqrt(2.0 * 0.3 * 70.0 * M_PI / 180.0), 1e-9);   // 0.856 < corner_pivot_w 1.0
}

TEST(LocalTracker, StopOutputsAreImmediateZeroAndRestartTheSlew)
{
  Rig r;
  const auto left = ray(40.0);
  Command c;
  for (int i = 0; i < 100; ++i) {c = r.step(&left);}
  EXPECT_GT(c.w, 0.5);
  bool zeroed = false;
  double w_prev = c.w;
  for (int i = 0; i < 400; ++i) {
    c = r.step(nullptr);
    if (c.state == State::Lost && !zeroed) {
      EXPECT_NEAR(c.w, 0.0, 1e-12);                              // input lost: zero at once
      zeroed = true;
    } else if (zeroed) {
      EXPECT_LE(std::abs(c.w - w_prev), 1.5 * 0.01 + 1e-12);     // search turn: slew from 0
    }
    w_prev = c.w;
  }
  EXPECT_TRUE(zeroed);
  EXPECT_NEAR(c.w, 0.8, 1e-12);
  r.b.set_line_path(r.now, {}, EndState::T, Pt{0.0, 0.05});
  c = r.step(nullptr);
  EXPECT_EQ(c.state, State::Done);
  EXPECT_NEAR(c.w, 0.0, 1e-12);                                  // finish: zero at once
}

TEST(LocalTracker, YawAccMaxZeroGivesTheUnlimitedPursuit)
{
  TrackerParams p;
  p.yaw_acc_max = 0.0;
  Rig r(p);
  const auto left = ray(40.0);
  const Command c = r.step(&left);
  const double d2 = c.target.x * c.target.x + c.target.y * c.target.y;
  EXPECT_NEAR(c.w, 2.0 * c.v * c.target.y / d2, 1e-12);          // w = 2 v y / d^2, no limit
  EXPECT_GT(c.w, 0.5);
  Rig lim;
  EXPECT_NEAR(lim.step(&left).w, 1.5 * 0.01, 1e-12);             // default: one slew step
}

TEST(LocalTracker, CornerLookaheadShrinkIsOptional)
{
  const auto path = left_corner();
  TrackerParams off_p;
  off_p.corner_ld_shrink = false;                                // explicitly off (the default is on)
  Rig off(off_p);
  Command c = off.step(&path);
  EXPECT_EQ(c.state, State::Track);
  EXPECT_GE(norm(c.target), 0.10 - 1e-12);                       // ld = lookahead_min: not shrunk
  EXPECT_NEAR(c.target.x, 0.08, 1e-12);
  EXPECT_NEAR(c.target.y, 0.075, 1e-12);                         // past the vertex, on the new leg
  TrackerParams p;
  EXPECT_TRUE(p.corner_ld_shrink);                               // on by default
  Rig on(p);
  c = on.step(&path);
  EXPECT_NEAR(c.target.x, 0.08, 1e-12);                          // ld = max(corner_ld_min, d_v) = 0.08:
  EXPECT_NEAR(c.target.y, 0.0, 1e-12);                           // the vertex itself
}

namespace
{
TrackerParams gated()
{
  TrackerParams p;
  p.stab_gate = true;
  p.yaw_acc_max = 0.0;          // steering step reaches the output at once: S terms are predictable
  p.stab_v_free = 0.0;          // Task 10 rules: no free-speed band,
  p.stab_heading_v_ref = 1e-6;  // heading term not weighted by speed
  return p;
}
TrackerParams banded()          // Task 11 rules (defaults) with predictable steering
{
  TrackerParams p;
  p.stab_gate = true;
  p.yaw_acc_max = 0.0;
  p.speed.a_lat = 100.0;        // no curve cap on vt
  return p;
}
Command run(Rig & r, const std::vector<PathPoint> & path, int n)
{
  Command c;
  for (int i = 0; i < n; ++i) {c = r.step(&path);}
  return c;
}
std::vector<PathPoint> line_len(double len)    // straight 0.02 .. len m, all seen
{
  std::vector<PathPoint> v;
  for (double x = 0.02; x <= len - 0.02 + 1e-9; x += 0.02) {v.push_back({{x, 0.0}, 1.0});}
  v.push_back({{len, 0.0}, 1.0});
  return v;
}
}  // namespace

TEST(LocalTrackerStability, GateAndLengthRulesAreOffByDefault)
{
  const TrackerParams p;
  EXPECT_FALSE(p.stab_gate);
  EXPECT_FALSE(p.len_speed);
  TrackerParams off;
  off.stab_heading_v_ref = 1e-6;                  // heading term at full weight even at crawl speed
  Rig r(off);                                     // off: a heading error does not stop the speed-up
  const auto ray25 = ray(25.0);
  Command c = r.step(&ray25);
  const double v1 = c.v;
  c = run(r, ray25, 20);
  EXPECT_GT(c.v, v1);
  EXPECT_GT(c.stability, 1.0);                    // reported even when the gate is off
}

TEST(LocalTrackerStability, SettlingBlocksAcceleration)
{
  const auto line = line_ahead();
  const auto ray12 = ray(12.0);                   // |alpha|/20 deg = 0.6: settling
  auto drive = [&](bool gate, int * settled, int * held) {
      TrackerParams p = gated();
      p.stab_gate = gate;
      Rig r(p);
      Command c = run(r, line, 10);               // v ~ 0.12, far below the envelope
      EXPECT_EQ(c.stab_state, StabState::Stable);
      const double v0 = c.v;
      double prev = v0;
      for (int i = 0; i < 15; ++i) {
        c = r.step(&ray12);
        if (gate && c.stability >= 0.5 && c.stability < 1.0) {
          EXPECT_EQ(c.stab_state, StabState::Settling);
          EXPECT_LE(c.v, prev + 1e-12);
          ++*settled;
        }
        if (gate && c.stability >= 0.5) {
          EXPECT_LE(c.v, prev + 1e-12);
          ++*held;
        }
        prev = c.v;
      }
      return c.v - v0;
    };
  int settled = 0;
  int held = 0;
  int unused = 0;
  const double dv_on = drive(true, &settled, &held);
  const double dv_off = drive(false, &unused, &unused);
  EXPECT_GE(settled, 1);
  EXPECT_GT(held, 3);
  EXPECT_LE(dv_on, 0.0);
  EXPECT_GT(dv_off, 0.02);                        // without the gate the same sequence speeds up
}

TEST(LocalTrackerStability, UnstableDeceleratesByStabDecPerTick)
{
  Rig r(gated());
  const auto line = line_ahead();
  const auto ray22 = ray(22.0);                   // 1.1: unstable
  Command c = run(r, line, 100);
  double prev = c.v;
  ASSERT_GT(prev, 0.2);
  for (int i = 0; i < 10; ++i) {
    c = r.step(&ray22);
    EXPECT_EQ(c.stab_state, StabState::Unstable);
    EXPECT_LE(c.v, prev - 0.3 * 0.01 + 1e-9);
    EXPECT_GE(c.v, prev - 0.8 * 0.01 - 1e-9);     // a_brake clamp still holds
    EXPECT_GE(c.v, 0.06 - 1e-12);                 // not below min(v_min, vt)
    prev = c.v;
  }
  for (int i = 0; i < 200; ++i) {c = r.step(&ray22);}
  EXPECT_NEAR(c.v, 0.06, 1e-9);                   // settles at the floor
}

TEST(LocalTrackerStability, ReleaseIsFasterAtLowSpeed)
{
  struct Result
  {
    int ticks;          // ticks from the reference tick until S < stab_lo
    double expected;    // tau * ln(S_ref / stab_lo) / dt, tau from the brief's formula at the held v
  };
  // v is held during the decay: no a_lat cap, no unstable deceleration
  auto release = [](bool fast) {
      TrackerParams p = gated();
      p.stab_dec = 0.0;
      p.speed.a_lat = 100.0;
      Rig r(p);
      const auto line = line_ahead();
      const auto ray25 = ray(25.0);
      if (fast) {run(r, line, 60);}
      r.step(&ray25);                              // (v_prev = 0 weighs the heading term to 0)
      r.step(&ray25);
      r.step(&line);                               // first straight tick: w_prev term may show
      Command c = r.step(&line);                   // w_prev = 0 now: pure decay from here
      const double v = c.v;
      const double s_ref = c.stability;
      const double tau = p.stab_tau_low +
        (p.stab_tau_high - p.stab_tau_low) * std::clamp(v / p.speed.v_straight, 0.0, 1.0);
      Result res{0, tau * std::log(s_ref / p.stab_lo) / 0.01};
      while (c.stability >= p.stab_lo && res.ticks < 5000) {
        c = r.step(&line);
        if (c.stability >= p.stab_lo) {EXPECT_NEAR(c.v, v, 1e-12);}   // held until released
        ++res.ticks;
      }
      return res;
    };
  const Result lo = release(false);
  const Result hi = release(true);
  EXPECT_LT(lo.ticks, hi.ticks);
  EXPECT_LE(std::abs(lo.ticks - std::ceil(lo.expected)), 1.0);
  EXPECT_LE(std::abs(hi.ticks - std::ceil(hi.expected)), 1.0);
  EXPECT_NEAR(
    static_cast<double>(hi.ticks) / lo.ticks, hi.expected / lo.expected,
    0.1 * hi.expected / lo.expected);
}

TEST(LocalTrackerStability, HeadingErrorBelowThePivotThresholdBlocksAcceleration)
{
  const auto line = line_ahead();
  const auto ray25 = ray(25.0);
  auto drive = [&](bool gate) {
      TrackerParams p = gated();
      p.stab_gate = gate;
      Rig r(p);
      Command c = run(r, line, 10);
      const double v0 = c.v;
      for (int i = 0; i < 5; ++i) {
        c = r.step(&ray25);
        EXPECT_FALSE(c.spinning);
        EXPECT_GE(c.stability, 25.0 / 20.0 - 1e-6);
        if (gate) {EXPECT_LE(c.v, v0 + 1e-12);}
      }
      return c.v - v0;
    };
  EXPECT_LE(drive(true), 0.0);
  EXPECT_GT(drive(false), 0.01);                  // contrast: no gate, it speeds up
}

TEST(LocalTrackerStability, CurveTermAloneSettlesAndBlocksAcceleration)
{
  const auto line = line_ahead();
  const auto ray8 = ray(8.0);                     // heading term 0.4 < stab_lo
  auto drive = [&](bool gate) {
      TrackerParams p = gated();
      p.stab_gate = gate;
      Rig r(p);
      Command prev = run(r, line, 60);            // v ~ 0.4
      for (int i = 0; i < 3; ++i) {
        prev = r.step(&ray8);
        EXPECT_LT(std::atan2(prev.target.y, prev.target.x) / (20.0 * M_PI / 180.0), 0.5);
      }
      const double raw = prev.v * std::abs(prev.w) / 0.25;    // v_prev*|w_prev|/stab_a_ref
      EXPECT_GE(raw, 0.5);
      EXPECT_LT(raw, 1.0);
      Command c = r.step(&line);                  // straight: the new w is 0, S must still use w_prev
      EXPECT_NEAR(c.w, 0.0, 1e-12);
      EXPECT_GE(c.stability, raw - 1e-9);
      if (gate) {
        EXPECT_GE(c.stability, 0.5);
        EXPECT_LT(c.stability, 1.0);
        EXPECT_EQ(c.stab_state, StabState::Settling);
        EXPECT_LE(c.v, prev.v + 1e-12);
      }
      return c.v - prev.v;
    };
  EXPECT_LE(drive(true), 0.0);
  EXPECT_GT(drive(false), 0.0);
}

TEST(LocalTrackerStability, HaltResetsTheState)
{
  Rig r(gated());
  const auto ray25 = ray(25.0);
  const auto line = line_ahead();
  Command c = run(r, ray25, 5);
  EXPECT_GT(c.stability, 1.0);
  r.b = PathBuffer{};                              // path gone: WAIT is a stop output through halt()
  c = r.step(nullptr);
  EXPECT_EQ(c.state, State::Wait);
  EXPECT_EQ(c.stability, 0.0);
  c = r.step(&line);                               // resumed: the first S is the raw value, not a decayed copy
  EXPECT_EQ(c.state, State::Track);
  EXPECT_NEAR(c.stability, 0.0, 1e-12);
  EXPECT_EQ(c.stab_state, StabState::Stable);
}

TEST(LocalTrackerStability, StabilityDoesNotTouchPivoting)
{
  Rig r(gated());
  const auto ray80 = ray(80.0);
  const Command c = run(r, ray80, 3);
  EXPECT_TRUE(c.spinning);
  EXPECT_NEAR(c.v, 0.0, 1e-12);                   // corner_pivot_v
}

TEST(LocalTrackerLength, CapsTheSpeedByTheUsableLengthOnlyWhenOn)
{
  const auto path = line_len(0.45);
  TrackerParams on;
  on.len_speed = true;
  Rig a(on);
  Rig b;                                          // off
  Command ca = run(a, path, 300);
  Command cb = run(b, path, 300);
  EXPECT_NEAR(ca.v, 0.30, 5e-3);                  // (0.45 - 0.15) / 1.0
  EXPECT_GT(cb.v, 0.35);                          // envelope sqrt(v_min^2 + 2 a_dec 0.35)
}

TEST(LocalTrackerLength, ScalesTheAccelerationByTheUsableLength)
{
  TrackerParams on;
  on.len_speed = true;
  on.speed.v_straight = 0.3;                      // keep the caps out of the way
  on.len_L0 = -10.0;
  auto accel = [&](const std::vector<PathPoint> & path, bool enabled) {
      TrackerParams p = on;
      p.len_speed = enabled;
      Rig r(p);
      Command c = run(r, path, 20);               // past the v_min floor, still far below the cap
      const double v0 = c.v;
      c = r.step(&path);
      return (c.v - v0) / 0.01;
    };
  EXPECT_NEAR(accel(line_len(1.0), true), 0.6, 1e-6);                   // L = 1.0 >= len_acc_full
  EXPECT_NEAR(accel(line_len(0.4), false), 0.6, 1e-6);
  EXPECT_NEAR(accel(line_len(0.4), true), 0.6 * 0.4 / 0.8, 1e-6);         // L / len_acc_full
  on.len_acc_full = 2.0;                                            // L / full = 0.2 < min fraction
  EXPECT_NEAR(accel(line_len(0.4), true), 0.6 * 0.25, 1e-6);        // clamped at len_acc_min_frac
}

TEST(LocalTrackerStability, HeadingTermScalesWithSpeed)
{
  const auto line = line_ahead();
  const auto ray25 = ray(25.0);
  Rig slow(banded());
  slow.step(&ray25);                               // v_prev = 0: factor 0
  Command c = slow.step(&ray25);                   // v_prev = v_min = 0.06
  EXPECT_NEAR(c.stability, 1.25 * 0.06 / 0.3, 0.01);
  EXPECT_EQ(c.stab_state, StabState::Stable);
  Rig fast(banded());
  run(fast, line, 60);                             // v >= 0.3
  c = fast.step(&ray25);
  EXPECT_GE(c.stability, 1.25 - 1e-6);
}

TEST(LocalTrackerStability, FreeBandLetsItAccelerateUpToStabVFreeWhileUnstable)
{
  TrackerParams p = banded();
  p.stab_heading_v_ref = 1e-6;                     // S = 1.25 as soon as it moves
  Rig r(p);
  const auto ray25 = ray(25.0);
  r.step(&ray25);
  Command c = r.step(&ray25);
  double prev = c.v;
  int rises = 0;
  for (int i = 0; i < 60; ++i) {
    c = r.step(&ray25);
    EXPECT_GE(c.stability, 1.0);
    EXPECT_EQ(c.stab_state, StabState::Unstable);
    EXPECT_LE(c.v, 0.15 + 1e-12);
    if (prev < 0.15 - 0.006) {
      EXPECT_NEAR(c.v - prev, 0.6 * 0.01, 1e-9);
      ++rises;
    }
    prev = c.v;
  }
  EXPECT_GT(rises, 10);
  EXPECT_NEAR(c.v, 0.15, 1e-9);
}

TEST(LocalTrackerStability, UnstableFromAboveDeceleratesDownToStabVFree)
{
  TrackerParams p = banded();
  p.stab_heading_v_ref = 1e-6;
  Rig r(p);
  const auto line = line_ahead();
  const auto ray25 = ray(25.0);
  Command c = run(r, line, 30);
  double prev = c.v;
  ASSERT_GT(prev, 0.2);
  for (int i = 0; i < 200; ++i) {
    c = r.step(&ray25);
    if (prev > 0.15 + 0.003 + 1e-9) {EXPECT_NEAR(prev - c.v, 0.3 * 0.01, 1e-9);}
    EXPECT_GE(c.v, 0.15 - 1e-9);
    prev = c.v;
  }
  EXPECT_NEAR(c.v, 0.15, 1e-9);
}

TEST(LocalTrackerStability, ZeroStabVFreeRestoresTheUnweightedFloorBehaviour)
{
  TrackerParams p = gated();                       // stab_v_free 0
  Rig r(p);
  const auto line = line_ahead();
  const auto ray25 = ray(25.0);
  run(r, line, 30);
  Command c;
  for (int i = 0; i < 200; ++i) {c = r.step(&ray25);}
  EXPECT_NEAR(c.v, 0.06, 1e-9);                    // down to v_min, not stopped at a free band
}

TEST(LocalTrackerTopSpeed, NeverExceedsTheHardwareTopSpeed)
{
  const auto straight = line_len(3.0);
  for (const bool gate : {false, true}) {
    for (const bool len : {false, true}) {
      TrackerParams p;
      p.speed.v_straight = 0.26;
      p.use_planner_limit = false;
      p.stab_gate = gate;
      p.len_speed = len;
      p.stab_heading_v_ref = 0.2;
      p.stab_v_free = 0.10;
      SCOPED_TRACE(::testing::Message() << "gate " << gate << " len_speed " << len);
      {
        Rig r(p);                                  // (a) long straight for 5 s
        double vmax = 0.0;
        for (int i = 0; i < 500; ++i) {
          const Command c = r.step(&straight);
          EXPECT_LE(c.v, 0.26 + 1e-12);
          vmax = std::max(vmax, c.v);
        }
        EXPECT_NEAR(vmax, 0.26, 1e-3);               // the cap is reached, not just undershot
      }
      {
        Rig r(p);                                  // (b) corner, then straight out of it
        const auto corner = left_corner();
        for (int i = 0; i < 100; ++i) {EXPECT_LE(r.step(&straight).v, 0.26 + 1e-12);}
        for (int i = 0; i < 100; ++i) {EXPECT_LE(r.step(&corner).v, 0.26 + 1e-12);}
        for (int i = 0; i < 300; ++i) {EXPECT_LE(r.step(&straight).v, 0.26 + 1e-12);}
      }
    }
  }
}
