"""Perception stage (team role 1): camera frame -> line map handed to planning.

Owns everything that turns pixels into the lane map: BEV projection (near range from a
plugin, optional full-resolution far band), slope handling (IMU floor / terrain profile),
pose-consistent map writing, and line restoration. Planning reads node.map only
(grid = seen line, seen = looked-at area, restored = learned guess where unseen).
State stays on the node (shared with planning / control / dev tools).

Map sink: process() writes the map only through node.map.freeze(x, y, radius) and
node.map.update(line, valid, pose, add_only, far_mask=...). In follower_node node.map is the
LineMap; in the split perception_node it is split.codec.FrameSink, which records those calls
and sends them to the map node as one PerceptionFrame (docs/architecture/NODE_SPLIT.md).
"""
import math

import cv2
import numpy as np

from .. import terrain, vision
from ..line_map import LineMap
from ..scanmatch import ScanMatcher
from .base import PerceptionOutput
from .log import PerceptionLog
from .slope import HillMemory, SlopeTracker, middle_band

REST_PITCH = math.radians(0.33)   # nose-up tilt of the robot standing on flat ground
CAM_REST = REST_PITCH + vision.MOUNT_PITCH   # camera resting pitch (body tilt + mount); the stage uses
# node.rest_pitch (rest_pitch_auto) + MOUNT_PITCH when the node has it


def tipped(body_pitch, rest_pitch, pitch_f, level_deg):
    """crest_guard: this frame's own IMU body pitch is past level_deg from rest while the filtered
    pitch (hill state, view range) still says level - the body is tipping over a ramp edge."""
    level = math.radians(level_deg)
    return abs(body_pitch - rest_pitch) >= level and abs(pitch_f) < level


class PerceptionStage:
    @staticmethod
    def make_map(node):
        parameters = ('map_mode', 'map_l_hit', 'map_l_miss', 'map_l_min', 'map_l_max', 'map_l_thresh',
                      'map_near_priority', 'map_near_margin', 'map_near_erase', 'map_far_confirm', 'map_far_conf',
                      'map_miss_confirm', 'map_edge_guard', 'map_far_miss_keep', 'map_path_map', 'map_planning_layer')
        return LineMap(**{name: node.get_parameter(name).value for name in parameters})

    def __init__(self, node):
        self.node = node
        self.n_local = 0                       # frames since start (local_endpoint_every)
        path = node.get_parameter('perception_log').value if node.has_parameter('perception_log') else ''
        self.log = PerceptionLog(node, path)   # off unless perception_log / LF_PERCEPTION_LOG is set
        reset = node.get_parameter('elev_reset_after_m').value if node.has_parameter('elev_reset_after_m') else 0.0
        self.slope = SlopeTracker(level_reset=reset)
        self.hill_memory = HillMemory()
        xs = vision.X_FAR - (np.arange(vision.BH) + 0.5) * vision.RES
        ys = vision.Y_HALF - (np.arange(vision.BW) + 0.5) * vision.RES
        self.bev_x, self.bev_y = np.meshgrid(xs, ys, indexing='ij')   # forward / left of each BEV cell
        self.prev_travel = None

    def process(self, msg):
        """One camera frame -> map update. Returns False when the frame was skipped."""
        node = self.node
        if node.pose is None or node.done:
            return False
        cam_rest = getattr(node, 'rest_pitch', REST_PITCH) + vision.MOUNT_PITCH   # camera pitch at rest
        gp0 = node.get_parameter
        bh = None
        if (node.has_parameter('hill_blackhat') and gp0('hill_blackhat').value
                and gp0('rule.method').value == 'blackhat'):
            # the hill / deck projections use the same black-hat test as the plane
            bh = dict(kernel=gp0('rule.bh_kernel').value, min_diff=gp0('rule.bh_min').value,
                      rel=gp0('rule.bh_rel').value, kernel2=gp0('rule.bh_kernel2').value,
                      edge_fill=gp0('rule.bh_edge_fill').value)
        travel = getattr(node, 'travel', 0.0)
        if self.prev_travel is None:
            self.prev_travel = travel
        ds = max(0.0, travel - self.prev_travel)
        self.prev_travel = travel
        node.slope_state = self.slope.update(ds, node.pitch_f, getattr(node, 'elev', 0.0))
        if self.slope.elev_reset:
            # level again after the descent: the floor is z = 0 whatever the IMU integration says
            node.elev = 0.0
            self.slope.elev_reset = False
        self.hill_memory.update(node.slope_state, node.pose, self.slope.up_len)
        if msg.encoding in ('rgb8', 'bgr8'):
            img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
            bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        elif msg.encoding == 'mono8':
            gray = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width)
            bgr = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        else:
            return False
        if gray.shape != (vision.H, vision.W):
            gray = cv2.resize(gray, (vision.W, vision.H))
            bgr = cv2.resize(bgr, (vision.W, vision.H))
        bgr = vision.undistort(bgr)
        gray = vision.undistort(gray)
        ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # real cameras stamp the frame when it is published, after exposure and transfer: the
        # ground was seen image_delay seconds earlier (Isaac stamps the capture instant: 0)
        ts -= node.get_parameter('image_delay').value
        # while the body rocks or the robot is on the hill, only trust the near ground
        gp = node.get_parameter
        steady = (node.rock < gp('steady_rock').value
                  and abs(node.pitch_f) < math.radians(gp('steady_pitch_deg').value))
        node.rocking = (not steady) and abs(node.pitch_f) < math.radians(gp('steady_pitch_deg').value)
        # crest guard: the body at this frame's time is already tipped (over a ramp edge) while the
        # filtered pitch and the hill state still say level. Isaac tile maps: the 2-3 frames over the
        # deck -> descent crest drew the line straight on to the end of the full view (wrong ground
        # model), a false straight line past the arc after the ramp: 5 of 11 maps left the line there
        tip = bool(gp('crest_guard').value) and tipped(
            node.body_pitch_at(ts), getattr(node, 'rest_pitch', REST_PITCH), node.pitch_f,
            gp('steady_pitch_deg').value)
        steady = steady and not tip
        x_far = vision.X_FAR if steady else min(vision.X_FAR, gp('x_far_unsteady').value)
        slope_xfar = gp('x_far_slope').value
        if slope_xfar > 0.0 and (tip or abs(node.pitch_f) >= math.radians(gp('steady_pitch_deg').value)):
            x_far = min(vision.X_FAR, slope_xfar)    # on the ramp itself: only the ground right ahead
        descent = gp('x_far_descent').value
        if descent > 0.0 and not tip and node.pitch_f <= -math.radians(gp('steady_pitch_deg').value):
            # going down the ramp the IMU floor model holds further (descent_view_offline.py: precision
            # >= 0.97 to 0.7 m with height +-0.5 cm / pitch +-0.25 deg errors): see the turn after it
            x_far = min(vision.X_FAR, descent)
        # raised deck: after a climb and before the matching descent the ground beyond the
        # edge lies below the plane the robot stands on, so far lines project too close
        # (3 cm lower at 0.8 m -> ~18 cm short). Trust only the near ground up there.
        if node.pitch_f > math.radians(3.0):
            node.on_deck = True
        elif node.pitch_f < -math.radians(3.0):
            node.on_deck = False
        deck = gp('deck_xfar').value
        deck_model = gp('deck_model').value
        symmetric = deck_model == 'symmetric' and node.slope_state == 'deck' and not tip
        if (deck > 0.0 and not symmetric
                and (getattr(node, 'on_deck', False) or getattr(node, 'elev', 0.0) > 0.01)):
            x_far = min(x_far, deck)
        rise = gp('rise_cut_ds').value
        node.rise_cut = None
        if rise > 0.0 and getattr(node, 'slope_state', 'flat') == 'flat':
            # standing on flat ground but the ground ahead rises (the foot of a ramp, seen by the
            # line getting wider than a flat floor would make it): only trust the view up to the
            # bend. A wrong guess only shortens the view; it never projects anything wrongly.
            prof_r, _ = terrain.estimate(gray, cam_rest, gp('terrain_calib').value)
            if (prof_r is not None and prof_r.b is not None and prof_r.ds > rise
                    and abs(prof_r.s0) < gp('rise_cut_s0').value and prof_r.b < x_far):
                x_far = min(x_far, max(vision.X_NEAR + 0.05, prof_r.b + gp('rise_cut_margin').value))
                node.rise_cut = x_far
        add_only = None
        if (not steady and not tip and gp('far_add_unsteady').value and x_far < vision.X_FAR
                and abs(node.pitch_f) < math.radians(gp('steady_pitch_deg').value)):
            # rocking on flat ground: the far part is projected well but the pose used to
            # write it is less certain -> let it only fill line the map has not seen yet
            add_only = np.zeros((vision.BH, vision.BW), np.uint8)
            add_only[:max(0, int(round((vision.X_FAR - x_far) / vision.RES)))] = 255
            x_far = vision.X_FAR
        out = None
        on_hill = abs(node.pitch_f) >= math.radians(gp('steady_pitch_deg').value)
        if on_hill and gp('terrain_down_only').value and node.pitch_f > 0.0:
            on_hill = False                                  # climbing: keep the original projection
        bend_z = gp('terrain_bend_z').value
        if not on_hill and bend_z > 0.0:
            # standing level (ramp deck, foot of a ramp) but the ground ahead drops or rises
            prof_b, _ = terrain.estimate(gray, cam_rest, gp('terrain_calib').value)
            if (prof_b is not None and prof_b.b is not None
                    and abs(prof_b.ds) * max(0.0, vision.X_FAR - prof_b.b) > bend_z):
                line, valid = terrain.line_mask_profile(gray, cam_rest, prof_b, x_far, blackhat=bh)
                out = PerceptionOutput(line=line, valid=valid, obstacle=None)
                add_only = None
        if on_hill and gp('terrain_hill').value:
            # the ground ahead is not the plane the robot stands on (crest / foot of a ramp):
            # measure its height profile from the line width instead of assuming a plane
            prof, _ = terrain.estimate(gray, cam_rest, gp('terrain_calib').value)
            if prof is not None:
                node.terrain_prof, node.terrain_t = prof, ts
            elif ts - getattr(node, 'terrain_t', -9.0) < 0.4:
                prof = node.terrain_prof
            if prof is not None:
                xt = min(vision.X_FAR, gp('x_far_terrain').value)
                line, valid = terrain.line_mask_profile(gray, cam_rest, prof, xt, blackhat=bh)
                out = PerceptionOutput(line=line, valid=valid, obstacle=None)
                add_only = None
        elev = getattr(node, 'elev', 0.0)
        if out is None and symmetric:
            # on the deck the far view already looks down the matching descent: model the
            # deck edge from the climb instead of shortening the view
            edge_offset = gp('deck_edge_offset').value
            ground = lambda xs: self.slope.deck_ground(xs, elev, edge_offset)
            line, valid = terrain.line_mask_profile(gray, cam_rest, ground, vision.X_FAR, blackhat=bh)
            out = PerceptionOutput(line=line, valid=valid, obstacle=None)
        if out is None and gp('imu_floor').value and (on_hill or elev > gp('imu_floor_min_h').value):
            # the floor ahead is level in the world: in the body frame it lies at
            # z = -(h + x sin b) / cos b (h: wheel height above the floor, b: IMU body pitch).
            # The ground ahead is the higher of the plane under the wheels and that floor.
            b = node.body_pitch_at(ts) - getattr(node, 'rest_pitch', REST_PITCH)
            cb, sb = math.cos(b), math.sin(b)

            def ground(xs, h=elev, cb=cb, sb=sb):
                return np.maximum(0.0, (-h - xs * sb) / cb)
            line, valid = terrain.line_mask_profile(gray, cam_rest, ground, min(x_far, vision.X_FAR), blackhat=bh)
            out = PerceptionOutput(line=line, valid=valid, obstacle=None)
        far = None
        node.far_stats = getattr(node, 'far_stats', [0, 0])
        node.far_stats[1] += 1
        if out is None and gp('far_band').value and steady and x_far > gp('far_split').value \
                and add_only is None:
            node.far_stats[0] += 1
            # dual resolution: near part from the plugin (low res), far band from full res
            split = gp('far_split').value
            if not hasattr(node, 'far_net'):
                from .. import far_band
                node.far_net = far_band.load(gp('far_model').value) if gp('far_model').value else None
            th = node.pitch_at(ts)
            limg = node.far_net.mask(bgr, th) if node.far_net is not None else None
            far = vision.far_band_mask(gray, th, split, x_far, line_img=limg, thin=gp('far_thin').value)
            x_far = split
        if out is None:
            out = node.perception.process(bgr, gray, node.pitch_at(ts), x_far)
        if far is not None:
            line = np.maximum(out.line, far[0])
            valid = np.maximum(out.valid, far[1])
            out = PerceptionOutput(line=line, valid=valid, obstacle=out.obstacle)
            add_only = far[1] if gp('far_add_only').value else None
        half = gp('slope_y_half').value
        if half > 0.0 and getattr(node, 'slope_state', 'flat') in ('climb', 'descent'):
            # on the ramp the route runs straight up/down its middle; the ramp's side edges and
            # its shadow (about 0.33 m to each side) look like lines -> keep only the middle band
            out = PerceptionOutput(line=middle_band(out.line, half), valid=out.valid, obstacle=out.obstacle)
        if (gp('hill_memory').value and node.slope_state == 'flat' and self.hill_memory.hills
                and node.pose is not None):
            # seen from flat ground, a hill already climbed shows its edges / shadow as lines
            hide = self.hill_memory.mask(node.pose_at(ts) or node.pose, self.bev_x, self.bev_y)
            if hide.any():
                line = out.line.copy()
                line[hide] = 0
                out = PerceptionOutput(line=line, valid=out.valid, obstacle=out.obstacle)
        node.last_obstacle = out.obstacle
        out.pitch = node.pitch_at(ts)
        node.last_observation = out
        pose_ts = node.pose_at(ts)
        if gp('scan_match').value and not on_hill and pose_ts is not None:
            if not hasattr(node, 'scanmatch'):
                node.scanmatch = ScanMatcher(gain=gp('scan_gain').value)
            if node.scanmatch.correct(node, out.line, out.valid, pose_ts):
                pose_ts = node.pose_at(ts)
        if gp('freeze_passed').value and pose_ts is not None and node.travel > 0.05:
            node.map.freeze(pose_ts[0], pose_ts[1], gp('freeze_radius').value)
        skip = gp('map_skip_pitch_deg').value
        used = not (skip > 0.0 and abs(node.pitch_f) > math.radians(skip))
        if used:
            # (while the body tips over a ramp edge the camera-to-ground angle is unknown:
            # such frames drew corners 13-19 cm off. Keep the map from the good frames.)
            node.map.update(out.line, out.valid, pose_ts, add_only,
                            far_mask=far[1] if far is not None else None)
        self.log.record(ts, pose_ts, out.pitch, node.travel, used and pose_ts is not None, out.line, out.valid,
                        far[1] if far is not None else None, imu_pitch=node.pitch_f, elev=elev,
                        slope=node.slope_state)
        return True


    def update_local_endpoint(self):
        """Every local_endpoint_every frames: node.local_path / local_end / local_kind from the map."""
        node = self.node
        every = node.get_parameter('local_endpoint_every').value
        if every <= 0 or node.pose is None:
            return
        self.n_local += 1
        if self.n_local % every:
            return
        r = node.map.local_endpoint(*node.pose)
        node.local_path, node.local_end, node.local_kind = r['points'], r['end'], r['kind']

    def complete_map(self):
        """Line restoration into the map ('map' mode): the learned route where the camera has not
        looked is written to node.map.restored, so planning traces through it like seen line."""
        node = self.node
        if node.restorer is None or node.pose is None or node.travel < 0.3:
            return
        gp = node.get_parameter
        now = node.get_clock().now().nanoseconds * 1e-9
        if now - getattr(self, 't_restore', -1e9) < gp('restore_period').value:
            return                                   # the net costs ~10-70 ms: run it a few times a second
        self.t_restore = now
        node.map.write_restored(node.restorer, node.pose, gp('restore_thresh').value, gp('restore_len').value,
                                min_x=gp('restore_min_x').value)
