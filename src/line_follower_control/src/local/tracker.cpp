#include "line_follower_control/local/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace line_follower_control::local
{
namespace
{
constexpr double kDeg = M_PI / 180.0;

double length_from_robot(const std::vector<Pt> & rp, std::size_t n)
{
  if (n == 0) {return 0.0;}
  double s = norm(rp[0]);
  for (std::size_t i = 1; i < n; ++i) {s += std::hypot(rp[i].x - rp[i - 1].x, rp[i].y - rp[i - 1].y);}
  return s;
}
}  // namespace

const char * state_name(State s)
{
  switch (s) {
    case State::Wait: return "WAIT";
    case State::Track: return "TRACK";
    case State::Hold: return "HOLD";
    case State::Predict: return "PREDICT";
    case State::Lost: return "LOST";
    case State::Done: return "DONE";
  }
  return "?";
}

const char * stab_state_name(StabState s)
{
  switch (s) {
    case StabState::Stable: return "stable";
    case StabState::Settling: return "settling";
    case StabState::Unstable: return "unstable";
  }
  return "?";
}

Command Tracker::halt(State s)
{
  v_prev_ = w_prev_ = stab_ = 0.0;
  pivoting_ = false;
  state_ = s;
  Command c;
  c.state = s;
  return c;
}

double Tracker::search_turn() const
{
  if (turned_) {return last_turn_;}
  return end_turn_ != 0.0 ? end_turn_ : 1.0;
}

double Tracker::slew(double w, double dt) const
{
  if (p_.yaw_acc_max <= 0.0) {return w;}
  const double dw = p_.yaw_acc_max * dt;           // |w - w_prev| <= yaw_acc_max * dt
  return std::clamp(w, w_prev_ - dw, w_prev_ + dw);
}

Command Tracker::tick(const TickInput & in, PathBuffer & buf)
{
  const double dt = last_now_ ? std::clamp(in.now - *last_now_, 0.0, 0.05) : 0.01;
  last_now_ = in.now;
  if (!t0_) {t0_ = in.now;}
  if (done_) {return halt(State::Done);}
  if (in.now - *t0_ < p_.start_hold_s || !buf.has_path()) {return halt(State::Wait);}
  if (const auto t = buf.t_point()) {
    const Pt tr = to_local(in.robot, *t);
    if (tr.x < 0.01 && norm(tr) < p_.finish_radius) {
      done_ = true;
      Command c = halt(State::Done);
      c.finished_now = true;
      return c;
    }
  }
  buf.prune({in.robot.x, in.robot.y});

  std::vector<Pt> rp;
  std::vector<double> conf;
  rp.reserve(buf.points().size());
  conf.reserve(buf.points().size());
  for (const auto & q : buf.points()) {
    rp.push_back(to_local(in.robot, q.p));
    conf.push_back(q.conf);
  }
  std::size_t n_usable = 0;
  while (n_usable < rp.size() && conf[n_usable] >= p_.conf_usable) {++n_usable;}
  const double usable_len = length_from_robot(rp, n_usable);
  const double total_len = length_from_robot(rp, rp.size());
  const double age = in.now - buf.stamp();
  const bool fresh = age <= p_.t_stale;
  const bool usable = usable_len >= p_.min_usable_len;

  State next;
  if (rp.size() < 2 || total_len < 0.02 || age > p_.t_lost) {
    next = State::Lost;
  } else if (usable) {
    next = fresh ? State::Track : State::Hold;
  } else {
    next = State::Predict;
  }
  if (next == State::Predict && predict_dist_ > p_.predict_max_dist) {next = State::Lost;}
  if (state_ == State::Lost && !(fresh && usable)) {next = State::Lost;}   // leave LOST only on a fresh path
  if (next == State::Track || next == State::Hold) {predict_dist_ = 0.0;}

  if (next == State::Lost && !started_) {return halt(State::Wait);}   // no search before the first path
  if (next != State::Lost) {started_ = true;}

  Command c;
  c.age = age;
  c.usable_len = usable_len;
  if (next == State::Lost) {
    if (state_ != State::Lost) {
      braking_ = true;
      blind_ = 0.0;
    }
    state_ = State::Lost;
    pivoting_ = false;
    c.state = State::Lost;
    if (braking_) {
      c.v = std::max(0.0, v_prev_ - p_.a_brake * dt);
      braking_ = c.v > 0.0;
    } else if (blind_ < p_.search_creep) {
      c.v = p_.speed.v_min;
      blind_ += c.v * dt;
    } else {
      c.w = slew(p_.search_w * search_turn(), dt);   // search turn: slew limit only
    }
    v_prev_ = c.v;
    w_prev_ = c.w;
    return c;
  }

  // speed
  const double inf = std::numeric_limits<double>::infinity();
  SpeedInput si;
  si.rp = rp;
  si.conf = conf;
  si.n_usable = n_usable;
  si.end = buf.end();
  if (const auto t = buf.t_point()) {si.t_point = to_local(in.robot, *t);}
  si.planner_limit = p_.use_planner_limit ? buf.speed_limit() : inf;
  const SpeedResult sr = plan_speed(si, p_.speed);

  // pure pursuit target (look-ahead from the last command: one tick of lag at 100 Hz)
  double ld = p_.lookahead_min + p_.lookahead_gain * v_prev_;
  if (p_.corner_ld_shrink && sr.vertex) {          // on by default (spec 7)
    ld = std::max(p_.corner_ld_min, std::min(ld, norm(sr.vertex->p)));
  }
  std::size_t ti = rp.size() - 1;
  for (std::size_t i = 0; i < rp.size(); ++i) {
    if (norm(rp[i]) >= ld) {
      ti = i;
      break;
    }
  }
  const Pt tgt = rp[ti];

  double vt = next == State::Predict ? std::min({p_.v_predict, sr.v_vertex, si.planner_limit}) : sr.v;
  if (!fresh) {vt = std::min(vt, std::max(p_.speed.v_min, v_prev_track_ * (1.0 - age / p_.t_lost)));}
  if (next == State::Predict) {
    vt = std::min(vt, std::clamp(p_.v_predict * conf[ti] / 0.4, p_.speed.v_min, p_.v_predict));
  }
  if (std::abs(in.pitch_f) > p_.hill_pitch_deg * kDeg) {vt = std::min(vt, p_.v_hill);}
  if (in.rocking && p_.rock_v_cap > 0.0) {vt = std::min(vt, p_.rock_v_cap);}
  if (std::abs(w_prev_) > 0.1) {
    vt = std::min(vt, std::max(p_.speed.v_min, p_.speed.a_lat / std::abs(w_prev_)));
  }
  if (p_.len_speed) {
    vt = std::min(vt, std::max(p_.speed.v_min, (usable_len - p_.len_L0) / std::max(1e-6, p_.len_T)));
  }

  // stability S: rises at once, decays with a speed-dependent time constant (spec 7)
  const double alpha = std::atan2(tgt.y, tgt.x);
  const double s_raw = std::max(
    v_prev_ * std::abs(w_prev_) / std::max(1e-6, p_.stab_a_ref),
    std::abs(alpha) / std::max(1e-6, p_.stab_alpha_ref_deg * kDeg) *
    std::min(1.0, v_prev_ / std::max(1e-6, p_.stab_heading_v_ref)));
  const double tau = std::max(
    1e-6, p_.stab_tau_low + (p_.stab_tau_high - p_.stab_tau_low) *
    std::clamp(v_prev_ / std::max(1e-6, p_.speed.v_straight), 0.0, 1.0));
  stab_ = std::max(s_raw, stab_ * std::exp(-dt / tau));
  const StabState ss = stab_ >= p_.stab_hi ? StabState::Unstable :
    stab_ >= p_.stab_lo ? StabState::Settling : StabState::Stable;

  const double floor_v = std::min(p_.speed.v_min, vt);
  const double a_eff = p_.len_speed ?
    p_.a_acc * std::clamp(usable_len / std::max(1e-6, p_.len_acc_full), p_.len_acc_min_frac, 1.0) : p_.a_acc;
  double v;
  if (p_.stab_gate && ss == StabState::Unstable) {
    v = std::max(floor_v, std::min(vt, v_prev_ - p_.stab_dec * dt));
  } else if (p_.stab_gate && ss == StabState::Settling) {
    v = std::max(floor_v, std::min(vt, v_prev_));
  } else {
    v = std::max(floor_v, std::min(vt, v_prev_ + a_eff * dt));
  }
  if (p_.stab_gate) {                              // free-speed band: slow motion is never gated
    v = std::max(v, std::min({vt, v_prev_ + a_eff * dt, p_.stab_v_free}));
  }
  v = std::max(v, v_prev_ - p_.a_brake * dt);

  // steering: pivot on the spot when the target is far off the heading (hysteresis)
  if (std::abs(alpha) > p_.spin_alpha_deg * kDeg) {
    pivoting_ = true;
  } else if (std::abs(alpha) < p_.corner_align_deg * kDeg) {
    pivoting_ = false;
  }
  double w;
  if (pivoting_) {
    v = std::min(v, p_.corner_pivot_v);
    w = std::clamp(p_.spin_gain * alpha, -p_.corner_pivot_w, p_.corner_pivot_w);
  } else {
    const double d2 = std::max(1e-4, tgt.x * tgt.x + tgt.y * tgt.y);
    w = 2.0 * v * tgt.y / d2;
  }
  w = std::clamp(w, -p_.omega_max, p_.omega_max);
  if (p_.yaw_acc_max > 0.0) {
    // yaw-rate limit (spec 7): the body follows a yaw-rate step at only ~2.2 rad/s^2 (Gazebo), so
    // an unlimited command overshoots the heading. Braking cap: it can still stop turning when it
    // faces the target. Then the slew limit from the last output.
    const double cap = std::sqrt(2.0 * p_.yaw_acc_max * std::abs(alpha));
    w = slew(std::clamp(w, -cap, cap), dt);
  }

  if (std::abs(w) > 0.05) {
    last_turn_ = w > 0.0 ? 1.0 : -1.0;
    turned_ = true;
  }
  if (rp.size() >= 3) {            // turn at the far end of the path: search side before any turn
    const Pt & a = rp[rp.size() - 3];
    const Pt & b = rp[rp.size() - 2];
    const Pt & e = rp.back();
    const double dh = wrap(std::atan2(e.y - b.y, e.x - b.x) - std::atan2(b.y - a.y, b.x - a.x));
    if (std::abs(dh) > 0.3) {end_turn_ = dh > 0.0 ? 1.0 : -1.0;}
  }
  if (next == State::Predict) {predict_dist_ += v * dt;}
  if (next == State::Track) {v_prev_track_ = v;}
  v_prev_ = v;
  w_prev_ = w;
  state_ = next;

  c.v = v;
  c.w = w;
  c.state = next;
  c.v_env = sr.v_env;
  c.v_vertex = sr.v_vertex;
  c.planner_limit = si.planner_limit;
  c.conf_target = conf[ti];
  c.stability = stab_;
  c.stab_state = ss;
  c.spinning = pivoting_;
  c.target = tgt;
  return c;
}
}  // namespace line_follower_control::local
