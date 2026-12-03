#pragma once

#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

#include "line_follower_control/local/geometry.hpp"
#include "line_follower_control/local/path_buffer.hpp"

namespace line_follower_control::local
{
struct SpeedParams
{
  double v_straight{0.6};
  double v_min{0.06};
  double a_dec{0.3};              // envelope deceleration [m/s^2]
  double a_lat{0.25};
  double brake_margin{0.10};
  double corner_turn_deg{50.0};
  double corner_win{0.06};
  double corner_brake_reach{0.6};
  double corner_approach_v{0.06};
  double corner_slow_dist{0.12};
  double v_memory{0.18};
  double memory_conf{0.99};       // points below this confidence are remembered / bridged
  double step{0.03};              // resampling for the curvature [m]
};

struct SpeedInput
{
  std::vector<Pt> rp;             // path ahead, robot frame, nearest first
  std::vector<double> conf;       // same size as rp
  std::size_t n_usable{0};        // leading points with conf >= conf_usable
  EndState end{EndState::Open};
  std::optional<Pt> t_point;      // finish T, robot frame
  double planner_limit{std::numeric_limits<double>::infinity()};
};

struct SpeedResult
{
  double v{0.0};                  // min of all limits below and v_straight
  double v_env{0.0};              // braking envelope: curvature, memory points, end of the known path
  double v_vertex{std::numeric_limits<double>::infinity()};
  std::optional<Vertex> vertex;
};

SpeedResult plan_speed(const SpeedInput & in, const SpeedParams & p);
}  // namespace line_follower_control::local
