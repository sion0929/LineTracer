#pragma once

#include <optional>

#include "line_follower_control/local/path_buffer.hpp"
#include "line_follower_control/local/speed_planner.hpp"

namespace line_follower_control::local
{
enum class State {Wait, Track, Hold, Predict, Lost, Done};
const char * state_name(State s);

enum class StabState {Stable, Settling, Unstable};
const char * stab_state_name(StabState s);

struct TrackerParams
{
  SpeedParams speed;
  double a_acc{0.6};
  double a_brake{0.8};            // largest speed drop per second the ramp allows [m/s^2]
  double omega_max{3.0};
  double yaw_acc_max{1.5};        // yaw-rate limit [rad/s^2]: braking cap + slew (spec 7), 0 = off
  double lookahead_min{0.10};
  double lookahead_gain{0.30};
  double corner_ld_min{0.03};
  bool corner_ld_shrink{true};    // shrink the look-ahead to the vertex distance (spec 7), on by default
  double spin_alpha_deg{60.0};
  double corner_align_deg{20.0};
  double spin_gain{2.5};
  double corner_pivot_w{1.0};
  double corner_pivot_v{0.0};
  double conf_usable{0.5};
  double v_predict{0.10};
  double predict_max_dist{0.45};
  double t_stale{0.15};
  double t_lost{1.0};
  double min_usable_len{0.05};
  bool use_planner_limit{true};
  double v_hill{0.30};
  double hill_pitch_deg{3.0};
  double rock_v_cap{0.0};
  double start_hold_s{0.0};
  double finish_radius{0.15};
  double search_w{0.8};
  double search_creep{0.0};
  // stability state gate (spec 7): no acceleration while the robot is still swinging / not aligned
  bool stab_gate{false};
  double stab_a_ref{0.25};          // v*|w| scale for S = 1 [m/s^2]
  double stab_alpha_ref_deg{20.0};  // target bearing for S = 1
  double stab_lo{0.5};              // S below: STABLE
  double stab_hi{1.0};              // S from: UNSTABLE (decelerate)
  double stab_tau_low{0.2};         // decay time constant at standstill [s]
  double stab_tau_high{1.0};        // ... at v_straight [s]
  double stab_dec{0.3};             // deceleration while UNSTABLE [m/s^2]
  double stab_heading_v_ref{0.3};   // heading term is weighted by min(1, v_prev / this) [m/s]
  double stab_v_free{0.15};         // below this speed the gate never stops acceleration [m/s], 0 = off
  // path-length speed rules (comparison arm, off by default)
  bool len_speed{false};
  double len_L0{0.15};              // v <= (L - len_L0) / len_T
  double len_T{1.0};
  double len_acc_full{0.8};         // a_eff = a_acc * clamp(L / len_acc_full, len_acc_min_frac, 1)
  double len_acc_min_frac{0.25};
};

struct TickInput
{
  double now{0.0};
  Pose2 robot;                    // frame O
  double pitch_f{0.0};
  bool rocking{false};
};

struct Command
{
  double v{0.0};
  double w{0.0};
  State state{State::Wait};
  double age{0.0};
  double v_env{0.0};
  double v_vertex{0.0};
  double planner_limit{0.0};
  double conf_target{0.0};
  double usable_len{0.0};
  double stability{0.0};          // S (always computed; only used for the speed when stab_gate is on)
  StabState stab_state{StabState::Stable};
  bool spinning{false};
  bool finished_now{false};       // true only on the tick DONE starts
  Pt target;                      // pure pursuit target, robot frame
};

class Tracker
{
public:
  explicit Tracker(TrackerParams p)
  : p_(p) {}
  Command tick(const TickInput & in, PathBuffer & buf);
  State state() const {return state_;}

private:
  Command halt(State s);
  double search_turn() const;
  double slew(double w, double dt) const;

  TrackerParams p_;
  State state_{State::Wait};
  std::optional<double> t0_;
  std::optional<double> last_now_;
  double v_prev_{0.0};
  double w_prev_{0.0};
  double stab_{0.0};
  double v_prev_track_{0.0};
  double predict_dist_{0.0};
  double blind_{0.0};
  double last_turn_{1.0};
  double end_turn_{0.0};
  bool turned_{false};
  bool pivoting_{false};
  bool braking_{false};
  bool done_{false};
  bool started_{false};           // has been in TRACK/HOLD/PREDICT once: only then may it be LOST
};
}  // namespace line_follower_control::local
