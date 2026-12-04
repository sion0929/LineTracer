"""Shared pieces of the line follower nodes (single follower_node and the split nodes).

Used by follower_node.py (everything in one process) and by line_follower/split/ (perception,
map, planning and control as separate ROS nodes, docs/architecture/NODE_SPLIT.md), so both
modes run the same code:

    declare_follower_parameters(node)  every follower_node parameter, on any node
    Frames                             to_odom / to_robot
    PoseEstimator                      dead reckoning from /odom + /imu (on_odom, on_imu, pose_at, ...)
    ControlLoop                        the 50 Hz control tick (finish, prune, creep / search, controller)
    CallbackTiming                     callback processing time p50 / p95 logged every 10 s
    spin(node, finalize)               executor loop that survives an undecodable message

No ROS import is needed for the math (pure-python tests import this module without rclpy).
"""
import math
import time

try:
    from geometry_msgs.msg import Twist
    from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor
except ImportError:          # pure-python tests: only the math below is used
    Twist = FloatingPointRange = ParameterDescriptor = None

from . import vision
from .perception.stage import REST_PITCH


def rng(lo, hi, desc=''):
    return ParameterDescriptor(
        description=desc,
        floating_point_range=[FloatingPointRange(from_value=lo, to_value=hi, step=0.0)])


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def path_len(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:]))


def declare_follower_parameters(node):
    """Declare every follower_node parameter on `node` (same names, defaults, ranges)."""
    node.declare_parameter('v_max', 0.25, rng(0.05, 1.5, 'max linear speed [m/s]'))
    node.declare_parameter('v_min', 0.06, rng(0.02, 0.5, 'min linear speed [m/s]'))
    node.declare_parameter('a_lat', 0.25, rng(0.05, 3.0, 'allowed lateral acceleration in curves [m/s^2]'))
    node.declare_parameter('a_dec', 0.3, rng(0.1, 1.0, 'braking deceleration before curves [m/s^2]'))
    node.declare_parameter('a_acc', 0.6, rng(0.1, 1.0, 'acceleration [m/s^2]'))
    node.declare_parameter('v_hill', 0.25, rng(0.05, 1.5, 'max linear speed on the hill [m/s]'))
    node.declare_parameter('omega_max', 3.0, rng(0.5, 8.0, 'max angular speed [rad/s]'))
    node.declare_parameter('lookahead_min', 0.10, rng(0.04, 0.5, 'pure pursuit lookahead at zero speed [m]'))
    node.declare_parameter('lookahead_gain', 0.30, rng(0.0, 2.0, 'lookahead growth per m/s [s]'))
    node.declare_parameter('finish_min_dist', 10.0, rng(0.0, 30.0, 'travel before the finish T is accepted [m]'))
    node.declare_parameter('steady_rock', 0.08, rng(0.0, 1.0, 'max body rocking for the full camera range'))
    node.declare_parameter('steady_pitch_deg', 3.0, rng(0.0, 20.0, 'max |pitch| for the full camera range [deg]'))
    node.declare_parameter('x_far_unsteady', 0.50, rng(0.3, 1.0, 'camera range while rocking / on a hill [m]'))
    node.declare_parameter('image_delay', 0.0, rng(0.0, 0.3, 'image stamp minus the actual capture time [s] (real camera latency), 0 in Isaac / Gazebo'))
    node.declare_parameter('search_creep', 0.35, rng(0.0, 1.0, 'no path: drive straight this far before turning on the spot to search [m] (0 = turn at once: lost the first right-angle corner in 5-8 of 10 laps)'))
    node.declare_parameter('search_follow_turn', False)   # search turns toward the last turn direction (False: always left, as before)
    node.declare_parameter('sharp_turn_v', 0.06, rng(0.0, 0.3, 'forward speed while turning toward a target more than 60 deg off the heading [m/s] (0 = on the spot: left the line at the first right-angle corner in 4/5 laps)'))
    node.declare_parameter('map_near_priority', False)   # a frame rewrites a cell only from about as near or nearer
    node.declare_parameter('map_near_erase', 0)          # near priority: a miss erases a line only from this much nearer (confidence 0-255), 0 = off
    node.declare_parameter('map_near_margin', 20)        # confidence slack (0-255) for the near-priority test
    node.declare_parameter('map_far_confirm', 0)         # near priority: a line seen only from far (confidence < map_far_conf) enters after this many sightings in a row, 0 = off
    node.declare_parameter('map_deck_far_confirm', 0)    # deck-only far hit confirmation cap; far misses are ignored when enabled
    node.declare_parameter('map_far_conf', 180)
    node.declare_parameter('map_miss_confirm', 0)        # near priority: a line cell is erased after this many misses in a row, 0 = off
    node.declare_parameter('map_edge_guard', 0)          # near priority: misses within this many cells of the view edge keep the line, 0 = off
    node.declare_parameter('map_far_miss_keep', 0)       # near priority: misses seen with confidence below this keep the line, 0 = off
    node.declare_parameter('map_path_map', False)        # also keep path_map: the raw map cleaned and gap-bridged (path_map.py), per-cell state + confidence
    node.declare_parameter('map_path_every', 1)          # rebuild changed path_map tiles every N-th map update (1 = every frame)
    node.declare_parameter('map_path_tiles', 0)          # at most this many path_map tiles per update, nearest the view first (0 = all)
    node.declare_parameter('map_hill_elev', False)       # IMU slope/elev hill-line protection & ramp-side cleanup
    node.declare_parameter('map_obs_layers', False)      # optional raw observation provenance and recency
    node.declare_parameter('map_obs_pending_max_age', 0) # 0 uses map_far_confirm
    node.declare_parameter('map_p_line', False)          # optional calibrated per-cell line probability layer (p_line, perception/p_line_lut.py)
    node.declare_parameter('map_noline', False)          # optional no-line confidence + three-state accessors (perception/noline_lut.py)
    node.declare_parameter('map_noline_weak_keep', False) # needs map_noline: flag (not restore) far/deck weak line erasures as uncertain
    node.declare_parameter('local_endpoint_every', 0)    # perception hands planning the whole map path ahead + where/why it ends (LineMap.local_endpoint) every N frames; 0 = off
    node.declare_parameter('map_planning_layer', 'raw')  # 'raw' | 'path': which layer LineMap.hit / snap / trace / confidence read (path needs map_path_map)
    node.declare_parameter('use_path_map_node', False)   # split mode: map_node keeps raw only, path_map_node refines, planning reads the refined map
    node.declare_parameter('rule.method', 'threshold')   # threshold (0.62 x median) | blackhat (local contrast)
    node.declare_parameter('rule.bh_kernel', 9)           # black-hat ground disc [BEV cells] (line = 4 cells)
    node.declare_parameter('rule.bh_min', 30.0, rng(0.0, 255.0, 'black-hat: darker than the local ground by more than this [grey levels]'))
    node.declare_parameter('rule.bh_rel', 0.25, rng(0.0, 1.0, 'black-hat: and by more than this fraction of the local ground'))
    node.declare_parameter('pose_sync_odom', True)      # with pose_sync_imu: also the dead-reckoned pose (what control gets); False = image pose only
    node.declare_parameter('elev_deadband_deg', 0.0)    # pitch differences below this do not change the elevation (real robot), 0 = off
    node.declare_parameter('elev_reset_after_m', 0.0)   # after a descent, this much level driving zeroes the elevation (real robot), 0 = off
    node.declare_parameter('start_hold_s', 0.0)         # stand still this long before moving (start wait inside the node), 0 = off
    node.declare_parameter('rest_pitch_track_m', 0.0)  # follow the level-ground pitch while driving (baseline), time constant [m], 0 = off
    node.declare_parameter('camera_pitch_source', 'imu')   # flat-ground camera pitch: imu | lowpass | hybrid | rest (baseline)
    node.declare_parameter('rest_pitch_auto', False)    # rest body pitch from the IMU before the first move (real robot)
    node.declare_parameter('pose_sync_imu', False)      # heading at the image / odom stamp from the IMU history (not the latest sample)
    node.declare_parameter('rise_cut_ds', 0.0, rng(0.0, 0.5, 'flat ground: cut the camera range at a bend where the ground ahead rises by more than this slope change, 0 = off'))
    node.declare_parameter('rise_cut_s0', 0.05, rng(0.0, 0.3, 'rise cut only when the near ground is level within this slope'))
    node.declare_parameter('rise_cut_margin', 0.0, rng(-0.2, 0.3, 'range kept beyond the bend [m]'))
    node.declare_parameter('hill_memory', False)        # remember climbed hills; flat-ground frames write no line there
    node.declare_parameter('slope_y_half', 0.0, rng(0.0, 0.6, 'on a climb / descent keep line cells only within this lateral distance [m], 0 = off'))
    node.declare_parameter('x_far_slope', 0.0, rng(0.0, 1.0, 'camera range on a slope only (|pitch| >= steady_pitch_deg) [m], 0 = use x_far_unsteady'))
    node.declare_parameter('rock_v_cap', 0.0, rng(0.0, 1.0, 'speed cap while the body rocks on flat ground [m/s], 0 = off'))
    node.declare_parameter('restore_model', '')            # ONNX of the line-restoration net ('' = off)
    node.declare_parameter('restore_replace', False)
    node.declare_parameter('restore_gate', 0.0, rng(0.0, 1.0, 'replace mode: keep the map path while the net agrees with it (mean route prob along it >= gate); 0 = always replace'))       # follow the learned route every frame (not only when the path runs out)
    node.declare_parameter('restore_trigger', 0.45, rng(0.0, 2.0, 'restore when the open path is shorter than this [m]'))
    node.declare_parameter('restore_len', 0.4, rng(0.0, 1.5, 'longest restored stretch [m]'))
    node.declare_parameter('restore_thresh', 0.6, rng(0.0, 1.0, 'follow the predicted route only where its probability exceeds this'))
    node.declare_parameter('trace_wide', False)           # follow acute corners (100-150 deg) when nothing else continues
    node.declare_parameter('imu_slip', False)             # fuse encoder and IMU speed; use the IMU while the wheels slip
    node.declare_parameter('imu_slip_thresh', 0.04, rng(0.0, 0.5, 'encoder speed above the IMU speed that counts as wheel slip [m/s]'))
    node.declare_parameter('imu_slip_rate', 0.0, rng(0.0, 5.0, 'apply the slip fix only while |pitch rate| exceeds this (tipping over a crest) [rad/s], 0 = always'))
    node.declare_parameter('imu_slip_k', 1.5, rng(0.0, 20.0, 'pull of the IMU speed toward the encoder speed [1/s]'))
    node.declare_parameter('imu_slip_max_s', 0.0)         # a slip longer than this [s] is IMU drift: trust the wheels again, 0 = off
    node.declare_parameter('imu_floor', False)            # on/near ramps project onto the floor tracked with the IMU
    node.declare_parameter('imu_floor_min_h', 0.008, rng(0.0, 0.1, 'elevation above which the floor model is used [m]'))
    node.declare_parameter('map_skip_pitch_deg', 0.0, rng(0.0, 30.0, 'do not write the map while |pitch| exceeds this (tipping over a ramp edge) [deg], 0 = off'))
    node.declare_parameter('crest_guard', False)         # a frame whose own IMU pitch is past steady_pitch_deg while the filtered pitch is level: ramp view (x_far_slope), no deck model
    node.declare_parameter('deck_crest_deg', 1.0, rng(0.0, 5.0, 'tighter crest_guard pitch threshold while on the raised hill deck [deg], 0 = steady_pitch_deg'))
    node.declare_parameter('view_switch', '')            # '' = legacy view steps; 'direct' = ramp/tipping -> ramp view at once, settled flat -> full view at once (no 0.5 m step)
    node.declare_parameter('x_far_flat', 1.3, rng(0.3, 3.0, 'camera range on level ground [m] (the BEV may reach further, LF_X_FAR, for the raised deck)'))
    node.declare_parameter('hill_far_equiv', 1.3, rng(0.3, 3.0, 'hill_far_height: level-ground range whose resolution is accepted from the deck [m]; deck range = this * sqrt((cam_h + elev) / cam_h)'))
    node.declare_parameter('hill_far_height', False)     # on the raised deck see as far as the elevated camera resolves like flat ground at x_far_flat: x_far_flat * sqrt((cam_h + elev) / cam_h)
    node.declare_parameter('obstacle_detect', False)     # camera box detection (perception/obstacle.py): footprint -> node.obstacles / map.obstacle layer, covered cells left out of the map update
    node.declare_parameter('obstacle.delta_e', 28.0, rng(5.0, 100.0, 'Lab colour distance from the mat that counts as not mat'))
    node.declare_parameter('obstacle.min_radial_m', 0.15, rng(0.0, 1.0, 'a blob must stretch this far along the view ray (a box stands up) [m]'))
    node.declare_parameter('x_far_climb', 0.0, rng(0.0, 1.5, 'camera range climbing a ramp with the IMU ramp/crest/deck ground model [m], 0 = off (x_far_slope)'))
    node.declare_parameter('climb_up_len', 0.44, rng(0.1, 2.0, 'ramp length for the climb ground model [m] (official track: 2 tiles)'))
    node.declare_parameter('x_far_descent', 0.0, rng(0.0, 1.5, 'camera range going down a ramp [m], 0 = x_far_slope'))
    node.declare_parameter('descent_exit_guard', False)  # opt-in: disable extra range while the chassis levels off
    node.declare_parameter('deck_xfar', 0.0, rng(0.0, 1.0, 'camera range while standing on a raised deck (climbed, not yet descended) [m], 0 = off'))
    node.declare_parameter('deck_model', '')              # '' = off, 'symmetric' = model the deck edge from the climb
    node.declare_parameter('deck_edge_offset', 0.0, rng(-0.5, 0.5, 'deck edge distance correction for the symmetric model [m]'))
    node.declare_parameter('deck_ramp_len_prior', 0.0, rng(0.0, 2.0, 'known common rise and deck length [m], 0 = estimate both'))
    node.declare_parameter('crest_up_view', 0.0, rng(0.0, 0.8, 'add-only ascent crest view [m], 0 = off'))
    node.declare_parameter('deck_prior_near', 0.0, rng(0.0, 1.3, 'limit deck length prior to this near range [m], 0 = full view'))
    node.declare_parameter('deck_far_crossline', False)      # fill short gaps along far BEV rows on the deck
    node.declare_parameter('deck_far_connected', False)      # only keep far ink connected to near ink
    node.declare_parameter('climb_slip', 0.0, rng(0.0, 0.3, 'fraction of /odom distance lost to wheel slip while climbing'))
    node.declare_parameter('scan_match', False)          # nudge the pose so fresh line pixels sit on the map (scanmatch.py)
    node.declare_parameter('scan_gain', 0.5, rng(0.0, 1.0, 'fraction of the matched correction applied per frame'))
    node.declare_parameter('relink_radius', 0.0, rng(0.0, 0.2, 'look this far for the line when the remembered path no longer matches the map [m], 0 = off'))
    node.declare_parameter('terrain_calib', False)      # rescale widths so the near ground is z = 0 (helps blurred renders / Isaac, hurts Gazebo)
    node.declare_parameter('terrain_hill', False)
    node.declare_parameter('terrain_down_only', False)
    node.declare_parameter('terrain_bend_z', 0.0, rng(0.0, 0.1, 'on flat ground too, use the profile when it bends this much within the view [m], 0 = off'))  # use the profile only while going downhill (nose down)       # on a slope, project with the line-width height profile (terrain.py)
    node.declare_parameter('x_far_terrain', 0.50, rng(0.3, 1.5, 'camera range on a slope when terrain_hill is on [m]'))
    # dual resolution (2026-11-25): near ground from a low-resolution image, the far band
    # (far_split..BEV end, set LF_X_FAR) from the full 640x480 rows near the horizon,
    # written add-only (never erases, overwritten once seen from close by). Off by default.
    node.declare_parameter('far_band', False)
    node.declare_parameter('far_split', 0.85)
    node.declare_parameter('near_scale', 1.0)
    node.declare_parameter('freeze_passed', False)  # keep the map of the road already driven (no rewrites)
    node.declare_parameter('freeze_radius', 0.15)    # [m] around the axle, marked as driven
    node.declare_parameter('map_mode', 'legacy')
    node.declare_parameter('perception_log', '')   # dir for the per-frame perception log ('' = env LF_PERCEPTION_LOG or off)
    node.declare_parameter('map_l_hit', 0.85)
    node.declare_parameter('map_l_miss', -0.4)
    node.declare_parameter('map_l_min', -2.0)
    node.declare_parameter('map_l_max', 3.5)
    node.declare_parameter('map_l_thresh', 0.6)
    node.declare_parameter('far_add_only', True)   # far band only fills unseen line (False: overwrite like near)
    node.declare_parameter('far_thin', 0.0)       # [m] far band: cut across-runs up to this long to their centre
    node.declare_parameter('far_model', '')      # far-band U-Net ONNX (far_band.py); '' = threshold
    node.declare_parameter('far_add_unsteady', False)   # rocking on flat ground: far range add-only (fills unseen line, never erases)
    # Track-specific speed plan: [s_from, s_to, v_max, ...] with s = distance driven [m].
    # Outside these windows v_max applies. Tuned for the provided line_track world.
    node.declare_parameter('speed_profile', [0.0], ParameterDescriptor(
        description='flat list of (s_from, s_to, v) triples, s = distance driven [m]'))
    node.declare_parameter('debug_image', False)
    # plugins: who sees the line, who drives (see TEAM_GUIDE.md)
    node.declare_parameter('perception', 'rule')    # rule | hybrid | depth | dl
    # rule.max_width_m: remove rule-mask components thicker than this [m] (0 = off)
    node.declare_parameter('rule.max_width_m', 0.0, rng(0.0, 0.5,
                                                          'rule mask: drop components thicker than this [m], 0 = off'))
    node.declare_parameter('rule.thick_cut_m', 0.0)    # cut BEV line parts wider than this [m] (shadow bands), 0 = off
    node.declare_parameter('rule.shade_ratio', 0.0)    # drop line cells more saturated than this x the ground (shadows on a coloured mat), 0 = off
    node.declare_parameter('rule.bh_edge_fill', 0)     # black-hat outside the view: 0 median ground, 1 nearest seen pixel
    node.declare_parameter('rule.thin_open', 0)        # drop BEV line marks thinner than this disc [cells] (tile seams), 0 = off
    # real-board filters (perception/board.py), off by default
    node.declare_parameter('rule.comp_filter', False)  # drop short / round / thick BEV fragments
    node.declare_parameter('rule.board_mask', False)   # keep only components mostly on the wood board
    node.declare_parameter('rule.board_margin_cm', 2.5, rng(0.0, 10.0, 'board rim removed before the board test [cm]'))
    node.declare_parameter('rule.board_min_inside', 0.25, rng(0.0, 1.0, 'share of a component that must lie on the board'))
    node.declare_parameter('rule.roi_crop', False)     # run thin / fragment / board filters only on the seen view (+16 cells)
    node.declare_parameter('rule.board_every', 1)      # board area recomputed every N frames (N > 1: lighter, reuses it)
    # perf_log_every: log the per-frame perception time (mean / p95 / max) every N frames, 0 = off
    node.declare_parameter('perf_log_every', 0)
    node.declare_parameter('rule.bh_kernel2', 0)       # second, larger black-hat disc [cells] for wider tape, 0 = off
    node.declare_parameter('hill_blackhat', False)     # hill / deck terrain projections use the black-hat test too (rule.method blackhat)
    node.declare_parameter('hybrid.mode', 'rule_gated')  # 'and' | 'rule_gated'
    node.declare_parameter('hybrid.gate_px', 2)          # cells from the depth line that gate a rule component
    node.declare_parameter('controller', 'rule')    # rule | learned
    node.declare_parameter('planner', 'rule')       # rule
    node.declare_parameter('control_external', False)   # True: the C++ local_path_controller drives; this node publishes /lf/pose + /lf/path and no /cmd_vel
    # control (role 3): pure pursuit + PID trim on the cross-track error (0 = plain PP)
    node.declare_parameter('pid_kp', 0.0, rng(0.0, 50.0, 'steering per metre of cross-track error [rad/s/m]'))
    node.declare_parameter('pid_ki', 0.0, rng(0.0, 50.0, 'integral gain [rad/s/(m s)]'))
    node.declare_parameter('pid_kd', 0.0, rng(0.0, 10.0, 'derivative gain [rad/s/(m/s)]'))
    # line restoration: 'path' = extend the planned path when it runs out (legacy),
    # 'map' = perception writes the restored route into the map it hands to planning
    node.declare_parameter('restore_mode', 'path')
    node.declare_parameter('restore_min_x', 0.2, rng(0.0, 2.0, "map mode: restore only from frontier points at least this far ahead [m]"))
    node.declare_parameter('restore_period', 0.2, rng(0.0, 2.0, "map mode: run the restoration net at most this often [s]"))


IMU_DT0 = 1.0 / 30.0      # IMU period assumed for the first sample or after a gap (Isaac rate)

class Frames:
    """odom <-> robot frame with self.pose = (x, y, yaw)."""

    def to_odom(self, x, y, pose=None):
        px, py, th = pose or self.pose
        return (px + x * math.cos(th) - y * math.sin(th), py + x * math.sin(th) + y * math.cos(th))

    def to_robot(self, X, Y, pose=None):
        px, py, th = pose or self.pose
        dx, dy = X - px, Y - py
        return (dx * math.cos(th) + dy * math.sin(th), -dx * math.sin(th) + dy * math.cos(th))


class PoseEstimator(Frames):
    """Dead reckoning (wheel distance, IMU heading) and the IMU pitch history.

    Pose state lives on the node; pose_at extrapolates with the last command (v_cmd, w_cmd)."""

    def init_pose_state(self):
        self.pose = None            # latest (x, y, yaw) in odom
        self.hist = []              # (stamp, pose) to look up the pose at image time
        self.imu_yaw = None
        self.yaw_off = None
        self.odom_xy, self.odom_yaw = None, 0.0
        self.imu = []               # (stamp, nose-up pitch [rad])
        self.yaw_hist = []          # (stamp, unwrapped IMU yaw [rad], yaw rate [rad/s])
        self.rock = 0.0             # filtered |pitch rate| [rad/s]
        self.pitch_f = 0.0          # lightly filtered pitch, used to notice the hill
        self.travel = 0.0
        self.rocking = False        # body rocking on flat ground (camera range is cut)
        self.v_cmd = 0.0
        self.w_cmd = 0.0
        # body pitch standing on flat ground: REST_PITCH (Isaac) until rest_pitch_auto measures it
        self.rest_pitch = REST_PITCH
        self.rest_samples = []      # IMU pitch while the robot has not moved yet (rest_pitch_auto)
        self.rest_done = False

    def pose_at(self, ts):
        """Odometry pose interpolated at time ts."""
        h = self.hist
        if not h:
            return self.pose
        pose = self._pose_from_odom(ts)
        if (self.get_parameter('pose_sync_imu').value and self.yaw_hist
                and self.yaw_off is not None):
            # heading straight from the IMU at the image time (200 Hz, interpolated / briefly
            # extrapolated with the gyro): the image may be handled before the IMU and odometry
            # of the same instant, which left the heading one frame behind while turning
            pose = (pose[0], pose[1], wrap(self.imu_yaw_at(ts) + self.yaw_off))
        return pose

    def _pose_from_odom(self, ts):
        h = self.hist
        if ts >= h[-1][0]:
            # image newer than the last odometry message: extrapolate with the command
            dt = min(0.1, ts - h[-1][0])
            x, y, th = h[-1][1]
            th2 = th + self.w_cmd * dt
            return (x + self.v_cmd * dt * math.cos(th + 0.5 * self.w_cmd * dt),
                    y + self.v_cmd * dt * math.sin(th + 0.5 * self.w_cmd * dt), wrap(th2))
        for (t0, p0), (t1, p1) in zip(reversed(h[:-1]), reversed(h[1:])):
            if t0 <= ts <= t1:
                u = (ts - t0) / max(1e-6, t1 - t0)
                return (p0[0] + u * (p1[0] - p0[0]), p0[1] + u * (p1[1] - p0[1]),
                        wrap(p0[2] + u * wrap(p1[2] - p0[2])))
        return h[0][1]

    def imu_yaw_at(self, ts):
        """Raw IMU yaw at time ts: interpolated between samples, extrapolated with the gyro for
        at most 0.1 s past the newest sample."""
        hy = self.yaw_hist
        t1, y1, w1 = hy[-1]
        if ts >= t1:
            return y1 + w1 * min(0.1, ts - t1)
        for (ta, ya, _), (tb, yb, _) in zip(reversed(hy[:-1]), reversed(hy[1:])):
            if ta <= ts <= tb:
                return ya + (ts - ta) / max(1e-9, tb - ta) * (yb - ya)
        return hy[0][1]

    def on_odom(self, msg):
        """Dead reckoning: distance from the wheel odometry, heading from the IMU.

        The wheels slip on the hill, which corrupts the heading of /odom; the IMU does not.
        """
        p = msg.pose.pose
        q = p.orientation
        oyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.pose is None:
            self.pose = (p.position.x, p.position.y, oyaw)
            self.yaw_off = None
        else:
            dx, dy = p.position.x - self.odom_xy[0], p.position.y - self.odom_xy[1]
            ds = math.hypot(dx, dy)
            if dx * math.cos(oyaw) + dy * math.sin(oyaw) < 0.0:
                ds = -ds
            t_od = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            dt_od = t_od - getattr(self, 't_odom', t_od)
            self.t_odom = t_od
            if self.get_parameter('imu_slip').value and 0.0 < dt_od < 0.2:
                self.v_enc = ds / dt_od
                v_imu = getattr(self, 'v_imu', self.v_enc)
                self.slipping = self.v_enc - v_imu > self.get_parameter('imu_slip_thresh').value
                max_s = self.get_parameter('imu_slip_max_s').value
                if self.slipping and max_s > 0.0:
                    # real wheel spin over a crest lasts a fraction of a second; a longer 'slip' is the
                    # IMU speed drifting: trust the wheels again and re-seed the IMU speed
                    self.slip_since = getattr(self, 'slip_since', None) or t_od
                    if t_od - self.slip_since > max_s:
                        self.slipping = False
                        self.v_imu = self.v_enc
                        self.slip_since = None
                elif not self.slipping:
                    self.slip_since = None
                rate = self.get_parameter('imu_slip_rate').value
                if rate > 0.0 and getattr(self, 'gyro_peak', 0.0) < rate:
                    self.slipping = False          # steady slope: trust the wheels
                if self.slipping and ds > 0.0:
                    # wheels turn faster than the body moves: trust the IMU speed
                    ds = max(0.0, min(ds, v_imu * dt_od))
                    self.slip_events = getattr(self, 'slip_events', 0) + 1
            slip = self.get_parameter('climb_slip').value
            if slip > 0.0 and (self.pitch_f - (getattr(self, 'rest_pitch', REST_PITCH) - REST_PITCH)) > math.radians(2.0) and ds > 0.0:
                # climbing: the wheels spin a little, /odom overstates the distance (~6-7 %
                # measured against ground truth on 4-9 deg ramps). Left uncorrected it shifts
                # the map along the track, which becomes a sideways offset after a turn.
                ds *= 1.0 - slip
            if self.imu_yaw is not None:
                imu_yaw = self.imu_yaw
                if (self.get_parameter('pose_sync_imu').value and self.get_parameter('pose_sync_odom').value
                        and self.yaw_hist):
                    imu_yaw = self.imu_yaw_at(t_od)      # heading at the odom stamp, not the latest
                if self.yaw_off is None:
                    self.yaw_off = wrap(self.pose[2] - imu_yaw)
                yaw = wrap(imu_yaw + self.yaw_off)
            else:
                yaw = wrap(self.pose[2] + wrap(oyaw - self.odom_yaw))
            ym = self.pose[2] + 0.5 * wrap(yaw - self.pose[2])
            self.pose = (self.pose[0] + ds * math.cos(ym), self.pose[1] + ds * math.sin(ym), yaw)
            self.travel += abs(ds)
            # height of the wheels above the floor, from the IMU pitch along the way
            pitch_now = self.imu[-1][1] if self.imu else 0.0
            track = self.get_parameter('rest_pitch_track_m').value
            if track > 0.0 and ds > 0.0 and self.imu:
                # the baseline is the pitch on level ground: while driving steadily on the floor or the
                # deck (pitch within 1 deg of the baseline, body not rocking) follow it slowly, so an IMU
                # bias (or its drift) never builds height and no start wait is needed
                err = pitch_now - self.rest_pitch
                if abs(err) < math.radians(1.0) and getattr(self, 'rock', 0.0) < 0.05:
                    self.rest_pitch += min(1.0, ds / track) * err
            dp = pitch_now - self.rest_pitch
            if abs(dp) < math.radians(self.get_parameter('elev_deadband_deg').value):
                dp = 0.0                 # flat-ground rocking / IMU bias: no height change
            self.elev = max(0.0, getattr(self, 'elev', 0.0) + ds * math.sin(dp))
        self.odom_xy, self.odom_yaw = (p.position.x, p.position.y), oyaw
        self.hist.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, self.pose))
        if len(self.hist) > 100:
            del self.hist[:50]

    def on_imu(self, msg):
        q = msg.orientation
        self.imu_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        pitch = -math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
        t_imu = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # filters by time, not per sample: the real IMU rate is not known yet (turtlebot3_node may
        # publish at 20 Hz, Isaac at 30 Hz). Time constants equal the old per-sample constants at
        # 30 Hz (0.1 / 0.05 / 0.97), so the simulator results stay as they were.
        last_f = getattr(self, 't_imu_f', None)
        self.t_imu_f = t_imu
        dt_f = t_imu - last_f if last_f is not None else IMU_DT0
        if not 0.0 < dt_f < 0.2:
            dt_f = IMU_DT0
        self.pitch_f += (1.0 - math.exp(-dt_f / 0.316)) * (pitch - self.pitch_f)
        self.rock += (1.0 - math.exp(-dt_f / 0.650)) * (abs(msg.angular_velocity.y) - self.rock)
        # fast rocking measure (view_switch direct): settles ~0.12 s after the body stops pitching
        self.rock_fast = getattr(self, 'rock_fast', 0.0)
        self.rock_fast += (1.0 - math.exp(-dt_f / 0.120)) * (abs(msg.angular_velocity.y) - self.rock_fast)
        self.gyro_y = abs(msg.angular_velocity.y)
        self.gyro_peak = max(self.gyro_y, math.exp(-dt_f / 1.094) * getattr(self, 'gyro_peak', 0.0))
        if self.get_parameter('imu_slip').value:
            # forward speed from the IMU: specific force minus the gravity share along the body
            # x axis (nose up -> +g sin(pitch)), pulled slowly toward the encoder speed
            last = getattr(self, 't_imu', None)
            self.t_imu = t_imu
            if last is not None and 0.0 < t_imu - last < 0.2:      # 20 Hz IMU: dt 50 ms
                dt = t_imu - last
                a = msg.linear_acceleration.x - 9.81 * math.sin(pitch) - getattr(self, 'acc_bias', 0.0)
                v = getattr(self, 'v_imu', 0.0) + a * dt
                if not getattr(self, 'slipping', False):
                    v += self.get_parameter('imu_slip_k').value * (getattr(self, 'v_enc', 0.0) - v) * dt
                self.v_imu = v
        self.imu.append((t_imu, pitch))
        if not self.rest_done and self.get_parameter('rest_pitch_auto').value:
            # the robot stands still for 20 s before the start (rule R3): the IMU pitch there is the
            # rest pitch of this robot / mount / IMU bias. Fixed when the robot first moves.
            # 'moved': the dead-reckoned travel or the wheel speed (the travel itself can be held at 0
            # by a slip verdict made with the not-yet-corrected IMU speed)
            if self.travel < 0.005 and getattr(self, 'v_enc', 0.0) < 0.02:
                self.rest_samples.append(pitch)
                # gravity residual of the accelerometer standing still (an IMU pitch bias of 0.5 deg
                # leaves 0.086 m/s^2: integrated, the 'IMU speed' falls behind the wheels and every
                # crest looks like wheel spin, which froze the odometry on the ramp in noisy Isaac runs)
                self.rest_acc = getattr(self, 'rest_acc', [])
                self.rest_acc.append(msg.linear_acceleration.x - 9.81 * math.sin(pitch))
            else:
                self.rest_done = True
                if len(self.rest_samples) >= 50:
                    tail = self.rest_samples[len(self.rest_samples) // 5:]   # skip settling at power-up
                    self.rest_pitch = float(sum(tail) / len(tail))
                    acc = getattr(self, 'rest_acc', [])
                    acc = acc[len(acc) // 5:]
                    if acc:
                        self.acc_bias = float(sum(acc) / len(acc))
                    self.v_imu = getattr(self, 'v_enc', 0.0)            # drop the speed drift of the wait
                    self.slipping = False
                    sd = math.sqrt(sum((v - self.rest_pitch) ** 2 for v in tail) / len(tail))
                    self.get_logger().info(f'rest pitch {math.degrees(self.rest_pitch):.3f} deg '
                                           f'(std {math.degrees(sd):.3f}), accelerometer residual '
                                           f'{getattr(self, "acc_bias", 0.0):+.3f} m/s2 from '
                                           f'{len(tail)} IMU samples (default {math.degrees(REST_PITCH):.2f})')
                else:
                    self.get_logger().warning(f'rest pitch: only {len(self.rest_samples)} IMU samples before '
                                              f'moving, keeping {math.degrees(REST_PITCH):.2f} deg')
                self.rest_samples = []
        prev = self.yaw_hist[-1][1] if self.yaw_hist else self.imu_yaw
        self.yaw_hist.append((t_imu, prev + wrap(self.imu_yaw - prev), msg.angular_velocity.z))
        if len(self.yaw_hist) > 400:
            del self.yaw_hist[:200]
        if len(self.imu) > 400:
            del self.imu[:200]

    def body_pitch_at(self, ts):
        """Raw IMU body pitch nearest to time ts (nose up > 0), without the camera mount offset."""
        if not self.imu:
            return getattr(self, 'rest_pitch', REST_PITCH)
        k = min(range(len(self.imu) - 1, max(-1, len(self.imu) - 80), -1), key=lambda i: abs(self.imu[i][0] - ts))
        return self.imu[k][1]

    def imu_pitch_at(self, ts):
        """IMU body pitch nearest to time ts plus the camera mount pitch (nose up > 0)."""
        return self.body_pitch_at(ts) + vision.MOUNT_PITCH

    def pitch_at(self, ts):
        """Camera pitch relative to the ground at time ts.

        On flat ground this is the IMU pitch plus the camera mount pitch (the body rocks
        when accelerating / braking). On the hill the ground itself is tilted, so the IMU
        says nothing about the angle between camera and ground: the rest value is used there.
        """
        if not self.imu or abs(self.pitch_f - (getattr(self, 'rest_pitch', REST_PITCH) - REST_PITCH)) > math.radians(3.0):
            return getattr(self, 'rest_pitch', REST_PITCH) + vision.MOUNT_PITCH
        # camera_pitch_source: 'hybrid' (lowpass, raw across fast changes), 'imu' (the raw sample at ts; follows braking / accelerating tilt but
        # also every IMU jitter), 'lowpass' (the filtered body pitch), 'rest' (the level-ground
        # baseline: no jitter, no body rocking)
        src = self.get_parameter('camera_pitch_source').value
        if src == 'rest':
            return getattr(self, 'rest_pitch', REST_PITCH) + vision.MOUNT_PITCH
        if src == 'lowpass':
            return self.pitch_f + vision.MOUNT_PITCH
        raw = self.body_pitch_at(ts)
        if src == 'hybrid':
            # lowpass against IMU angle jitter on steady ground, but exactly 'imu' while the body is
            # really pitching (ramp edges: the gyro sees it, recent peak > 0.05 rad/s ~ 3 deg/s).
            # 'lowpass' alone lagged at the ramp edges (clean Isaac lateral 0.62 -> 0.72 cm, all of
            # it at the corner right after the ramp)
            if getattr(self, 'gyro_peak', 0.0) < 0.05:
                return self.pitch_f + vision.MOUNT_PITCH
        return raw + vision.MOUNT_PITCH


class ControlLoop:
    """The control tick (role 3 host): finish check, prune, creep / search, controller plugin.

    Needs on the node: pose, path, path_end, t_point, travel, rocking, v_cmd / w_cmd,
    controller, cmd_pub, prune(), to_robot(), get_parameter / get_clock / get_logger."""

    def init_control_state(self):
        self.done = False
        self.blind = 0.0            # distance driven without any path
        self.last_t = None

    def stop(self):
        self.v_cmd = self.w_cmd = 0.0
        self.cmd_pub.publish(Twist())

    def control(self):
        if self.get_parameter('control_external').value:
            # the C++ local_path_controller drives (external_control.py): keep the path pruned
            # for planning, publish nothing on /cmd_vel
            if self.pose is not None and self.path:
                self.prune()
            return
        if self.pose is None:
            return
        if self.done:
            self.cmd_pub.publish(Twist())
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        hold = self.get_parameter('start_hold_s').value
        if hold > 0.0:
            # stand still for start_hold_s after the first pose (rule R3 start wait done inside the
            # node, so the IMU rest pitch / accelerometer residual can be measured meanwhile)
            self.hold_t0 = getattr(self, 'hold_t0', None) or now
            if now - self.hold_t0 < hold:
                self.cmd_pub.publish(Twist())
                return
        dt = 0.02 if self.last_t is None else min(0.05, max(0.0, now - self.last_t))
        self.last_t = now

        v_min = self.get_parameter('v_min').value

        if self.t_point is not None:
            tx, ty = self.to_robot(*self.t_point)
            if tx < 0.01 and math.hypot(tx, ty) < 0.15:
                self.get_logger().info(f'reached finish, stopping (driven {self.travel:.2f} m)')
                self.done = True
                self.stop()
                return

        self.prune()
        rp = [self.to_robot(*p) for p in self.path]
        cmd = Twist()
        if len(rp) < 2:
            # nothing known ahead: (optionally creep straight search_creep metres, then) turn on the spot to search
            self.controller.reset()
            self.blind += self.v_cmd * dt
            creep = self.blind < self.get_parameter('search_creep').value
            self.v_cmd = v_min if creep else 0.0
            # turn toward the side the robot was last turning to: losing the path in a corner
            # means the line went that way (always turning left lost right-hand corners)
            turn = getattr(self, 'last_turn', 1.0) if self.get_parameter('search_follow_turn').value else 1.0
            self.w_cmd = 0.0 if creep else 0.8 * turn
            cmd.linear.x, cmd.angular.z = self.v_cmd, self.w_cmd
            self.cmd_pub.publish(cmd)
            return
        self.blind = 0.0

        # drive: the controller plugin turns the path ahead into (v, w)
        v, w = self.controller.compute(rp, dt)
        if abs(w) > 0.05:
            self.last_turn = 1.0 if w > 0 else -1.0
        cap = self.get_parameter('rock_v_cap').value
        if cap > 0.0 and self.rocking and v > cap:
            # perception is degraded (near range only): slow down until the body settles,
            # gently, so the braking itself does not keep the body rocking
            v = max(cap, self.v_cmd - 0.4 * dt)
        self.v_cmd, self.w_cmd = v, w
        cmd.linear.x, cmd.angular.z = v, w
        self.cmd_pub.publish(cmd)


class CallbackTiming:
    """Wall time spent in each callback; logs p50 / p95 per callback every `period` s
    (one line per node)."""

    def __init__(self, node, period=10.0):
        self.node = node
        self.samples = {}
        node.create_timer(period, self.report)

    def wrap(self, name, fn):
        samples = self.samples.setdefault(name, [])

        def timed(*args):
            t0 = time.perf_counter()
            try:
                return fn(*args)
            finally:
                samples.append(time.perf_counter() - t0)
        return timed

    def report(self):
        parts = []
        for name, s in self.samples.items():
            if not s:
                continue
            q = sorted(s)
            parts.append(f'{name} n={len(q)} p50={1e3 * q[len(q) // 2]:.2f} '
                         f'p95={1e3 * q[min(len(q) - 1, int(0.95 * len(q)))]:.2f}')
            s.clear()
        if parts:
            self.node.get_logger().info('callback ms: ' + ' | '.join(parts))


def spin(node, finalize=()):
    """Spin until shutdown. rclpy occasionally fails to deserialise one incoming message under
    heavy load ("Unable to convert call argument '0' to Python object"). Losing that single
    message is harmless; letting it kill the node ends the run. Drop it and keep spinning.
    finalize: callables run (errors ignored) before the node is destroyed."""
    import rclpy
    import rclpy.executors
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    dropped = 0
    try:
        while rclpy.ok():
            try:
                executor.spin_once(timeout_sec=0.1)
            except RuntimeError as error:
                if 'Unable to convert' not in str(error) or dropped > 1000:
                    raise
                dropped += 1
                node.get_logger().warning(f'dropped one undecodable message ({dropped})')
    except KeyboardInterrupt:
        pass
    finally:
        for fn in finalize:
            try:
                fn()
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


SETTING_KEYS = ('perception', 'finish_min_dist', 'map_mode', 'map_near_priority', 'map_near_margin', 'map_far_confirm', 'map_deck_far_confirm', 'map_far_conf', 'map_miss_confirm', 'map_edge_guard', 'map_far_miss_keep', 'map_path_map', 'map_path_every', 'map_path_tiles', 'map_hill_elev', 'map_obs_layers', 'map_obs_pending_max_age', 'map_p_line', 'map_noline', 'map_noline_weak_keep', 'map_planning_layer', 'local_endpoint_every', 'use_path_map_node', 'rule.method', 'rule.max_width_m', 'rule.thick_cut_m', 'rule.shade_ratio', 'rule.bh_kernel2', 'rule.bh_edge_fill', 'rule.thin_open', 'rule.comp_filter', 'rule.board_mask', 'rule.roi_crop', 'rule.board_every', 'perf_log_every', 'hill_blackhat', 'crest_guard', 'deck_crest_deg', 'obstacle_detect', 'view_switch', 'x_far_flat', 'hill_far_height', 'hill_far_equiv', 'x_far_descent', 'x_far_climb', 'climb_up_len', 'x_far_slope', 'x_far_unsteady',
                'deck_model', 'deck_xfar', 'deck_ramp_len_prior', 'deck_prior_near', 'deck_far_crossline', 'deck_far_connected', 'crest_up_view', 'descent_exit_guard', 'hill_memory', 'rise_cut_ds', 'camera_pitch_source', 'rest_pitch_auto', 'rest_pitch_track_m', 'elev_deadband_deg', 'elev_reset_after_m', 'pose_sync_imu', 'pose_sync_odom', 'image_delay',
                'imu_floor', 'imu_slip', 'imu_slip_max_s', 'start_hold_s', 'restore_model', 'use_sim_time')


def code_version():
    """Commit hash of the source tree this node runs from (reads .git directly), or 'unknown'."""
    from pathlib import Path
    for root in Path(__file__).resolve().parents:
        git = root / '.git'
        if git.is_dir():
            try:
                head = (git / 'HEAD').read_text().strip()
                if head.startswith('ref:'):
                    ref = git / head[5:]
                    head = ref.read_text().strip() if ref.exists() else head
                return head[:7]
            except OSError:
                return 'unknown'
    return 'unknown'


def log_settings(node):
    """One startup line with the settings that decide what perception does, and the code version,
    so a result folder always says what ran (rule.yaml values can't be seen in the command line)."""
    vals = []
    for k in SETTING_KEYS:
        try:
            vals.append(f'{k}={node.get_parameter(k).value}')
        except Exception:
            pass
    # camera model (LF_CAMERA_CALIB) and view (LF_X_FAR / LF_Y_HALF) come from the environment
    dist = ','.join(f'{v:.4f}' for v in vision._DIST) or 'none'
    vals.append(f'calib={vision.CALIB_FILE or "none"} mount_pitch={vision.MOUNT_PITCH:.4f} '
                f'mount_roll={vision.MOUNT_ROLL:.4f} cam_h={vision.CAM_H:.4f} fx={vision.FX:.1f} dist={dist} '
                f'x_far={vision.X_FAR} y_half={vision.Y_HALF} x_near={vision.X_NEAR} '
                f'view_erode={vision.VIEW_ERODE}')
    node.get_logger().info(f'settings: {" ".join(vals)} code={code_version()}')
