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
from . import obstacle as obstacle_mod
from .slope import (
    HillMemory, SlopeTracker, crest_corridor, crest_ground, deck_far_connected, deck_near_rows,
    descent_recovering, middle_band,
)

REST_PITCH = math.radians(0.33)   # nose-up tilt of the robot standing on flat ground
CAM_REST = REST_PITCH + vision.MOUNT_PITCH   # camera resting pitch (body tilt + mount); the stage uses
# node.rest_pitch (rest_pitch_auto) + MOUNT_PITCH when the node has it


def deck_far_crossline(line, valid, slope, enabled):
    """Recover gaps of up to three cells along a far BEV row (1.0 m and beyond)."""
    if not enabled or slope != 'deck':
        return line
    rows = int(np.clip(math.floor((vision.X_FAR - 1.0) / vision.RES + 1e-6) + 1,
                       0, line.shape[0]))
    visible = valid[:rows] > 0
    hits = (line[:rows] > 100) & visible   # same threshold as LineMap.update
    result = line.copy()
    width = line.shape[1]
    for gap in range(1, min(3, width - 2) + 1):
        span = width - gap - 1
        bracketed = hits[:, :span] & hits[:, gap + 1:]
        for offset in range(1, gap + 1):
            bracketed &= visible[:, offset:offset + span]
        for offset in range(1, gap + 1):
            result[:rows, offset:offset + span][bracketed] = 255
    return result


def _shape_filters(node, line):
    """Apply the plane's line shape filters to a terrain-profile line mask, if the node has them."""
    if node.has_parameter('rule.max_width_m'):
        val = float(node.get_parameter('rule.max_width_m').value)
        if val > 0.0:
            line = vision.remove_wide(line, val)
    if node.has_parameter('rule.thick_cut_m'):
        val = float(node.get_parameter('rule.thick_cut_m').value)
        if val > 0.0:
            line = vision.cut_thick(line, val)
    if node.has_parameter('rule.thin_open'):
        val = int(node.get_parameter('rule.thin_open').value)
        if val > 1:
            line = vision.remove_thin(line, val)
    return line


def tipped(body_pitch, rest_pitch, pitch_f, level_deg, deck_deg=0.0, on_deck=False):
    """crest_guard: this frame's own IMU body pitch is past the tipping threshold while the filtered
    pitch still says level - the body is tipping over a ramp edge. Uses `deck_deg` when on_deck."""
    level = math.radians(level_deg)
    trig = math.radians(deck_deg) if (on_deck and deck_deg > 0.0) else level
    return abs(body_pitch - rest_pitch) >= trig and abs(pitch_f) < level


def level_pitch(node):
    """Filtered body pitch on the Isaac scale: node.pitch_f minus how far this robot's level-ground
    pitch (rest_pitch: measured at the start / tracked) is from REST_PITCH. Equals node.pitch_f
    exactly while rest_pitch == REST_PITCH (simulator), so sim results are unchanged."""
    return node.pitch_f - (getattr(node, 'rest_pitch', REST_PITCH) - REST_PITCH)


class PerceptionStage:
    @staticmethod
    def make_map(node):
        parameters = ('map_mode', 'map_l_hit', 'map_l_miss', 'map_l_min', 'map_l_max', 'map_l_thresh',
                      'map_near_priority', 'map_near_margin', 'map_near_erase', 'map_far_confirm', 'map_far_conf',
                      'map_miss_confirm', 'map_edge_guard', 'map_far_miss_keep', 'map_path_map', 'map_planning_layer')
        kw = {name: node.get_parameter(name).value for name in parameters}
        if hasattr(node, 'has_parameter') and node.has_parameter('map_hill_elev'):
            kw['map_hill_elev'] = node.get_parameter('map_hill_elev').value
        if hasattr(node, 'has_parameter') and node.has_parameter('map_deck_far_confirm'):
            kw['map_deck_far_confirm'] = node.get_parameter('map_deck_far_confirm').value
        if hasattr(node, 'has_parameter') and node.has_parameter('map_path_every'):
            kw['map_path_every'] = node.get_parameter('map_path_every').value
            kw['map_path_tiles'] = node.get_parameter('map_path_tiles').value
        # hill_off: no hill state ever reaches the map, so do not allocate / run the hill layers
        if (hasattr(node, 'has_parameter') and node.has_parameter('hill_off')
                and node.get_parameter('hill_off').value):
            kw['map_hill_elev'] = False
            kw['map_deck_far_confirm'] = 0
        use_pm_node = (bool(node.get_parameter('use_path_map_node').value)
                       if (hasattr(node, 'has_parameter') and node.has_parameter('use_path_map_node')) else False)
        node_name = node.get_name() if hasattr(node, 'get_name') else ''
        # The split patch carries geometry only, so allocate metadata on the writer.
        if (node_name not in ('planning_node', 'path_map_node')
                and hasattr(node, 'has_parameter') and node.has_parameter('map_obs_layers')):
            kw['map_obs_layers'] = node.get_parameter('map_obs_layers').value
            if node.has_parameter('map_obs_pending_max_age'):
                kw['map_obs_pending_max_age'] = node.get_parameter('map_obs_pending_max_age').value
        # p_line is built on the writer too: the split patch has no field for it (see REPORT.md)
        if (node_name not in ('planning_node', 'path_map_node')
                and hasattr(node, 'has_parameter') and node.has_parameter('map_p_line')):
            kw['map_p_line'] = node.get_parameter('map_p_line').value
        # map_noline layers are writer-only as well; the split mirror keeps no such fields and its
        # accessors return NaN (the patch message is unchanged).
        if (node_name not in ('planning_node', 'path_map_node')
                and hasattr(node, 'has_parameter') and node.has_parameter('map_noline')):
            kw['map_noline'] = node.get_parameter('map_noline').value
            if node.has_parameter('map_noline_weak_keep'):
                kw['map_noline_weak_keep'] = node.get_parameter('map_noline_weak_keep').value
        if use_pm_node and node_name in ('map_node', 'planning_node'):
            kw['map_path_map'] = False
            kw['map_planning_layer'] = 'raw'
        if use_pm_node and node_name == 'path_map_node':
            kw['map_path_map'] = True
            kw['map_planning_layer'] = 'path'
        return LineMap(**kw)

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
        hill_off = bool(gp0('hill_off').value) if node.has_parameter('hill_off') else False
        imu_proj = True
        if hill_off and node.has_parameter('hill_off_imu_proj'):
            imu_proj = bool(gp0('hill_off_imu_proj').value)
        def blackhat_args():
            return dict(kernel=gp0('rule.bh_kernel').value, min_diff=gp0('rule.bh_min').value,
                        rel=gp0('rule.bh_rel').value, kernel2=gp0('rule.bh_kernel2').value,
                        edge_fill=gp0('rule.bh_edge_fill').value)
        bh = (blackhat_args() if (not hill_off and node.has_parameter('hill_blackhat')
                                  and gp0('hill_blackhat').value
                                  and gp0('rule.method').value == 'blackhat') else None)
        travel = getattr(node, 'travel', 0.0)
        if self.prev_travel is None:
            self.prev_travel = travel
        ds = max(0.0, travel - self.prev_travel)
        self.prev_travel = travel
        pf = level_pitch(node)
        if hill_off:
            # no hills: never run the hill state machine, always the flat ground
            node.slope_state = 'flat'
            node.elev = 0.0
            node.on_deck = False
        else:
            node.slope_state = self.slope.update(ds, pf, getattr(node, 'elev', 0.0))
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
        p_mode = gp0('perception').value if node.has_parameter('perception') else 'rule'
        shade = float(gp0('rule.shade_ratio').value) if node.has_parameter('rule.shade_ratio') else 0.0
        fband = bool(gp0('far_band').value and gp0('far_model').value) if (
            node.has_parameter('far_band') and node.has_parameter('far_model')) else False
        if p_mode != 'rule' or shade > 0.0 or fband:
            bgr = vision.undistort(bgr)
        gray = vision.undistort(gray)
        ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # real cameras stamp the frame when it is published, after exposure and transfer: the
        # ground was seen image_delay seconds earlier (Isaac stamps the capture instant: 0)
        ts -= node.get_parameter('image_delay').value
        # camera pitch used for the BEV. hill_off_imu_proj False uses the fixed mount pitch only.
        pitch_cam = (REST_PITCH + vision.MOUNT_PITCH
                     if (hill_off and not imu_proj) else node.pitch_at(ts))
        # while the body rocks or the robot is on the hill, only trust the near ground
        gp = node.get_parameter
        steady = (node.rock < gp('steady_rock').value
                  and abs(pf) < math.radians(gp('steady_pitch_deg').value))
        node.rocking = (not steady) and abs(pf) < math.radians(gp('steady_pitch_deg').value)
        hp = node.has_parameter
        x_flat = min(vision.X_FAR, gp('x_far_flat').value) if hp('x_far_flat') else vision.X_FAR
        steady_rad = math.radians(gp('steady_pitch_deg').value)
        node.rise_cut = None
        if hill_off:
            # no hills on the track: always the full flat view; no crest / ramp / deck logic
            tip = False
            steady = True
            x_far = x_flat
            slope_xfar = 0.0
            descent = 0.0
            symmetric = False
            climb_on = False
            direct_deck = False
            slope_state = 'flat'
        else:
            # crest guard: the body at this frame's time is already tipped (over a ramp edge) while the
            # filtered pitch and the hill state still say level. Isaac tile maps: the 2-3 frames over the
            # deck -> descent crest drew the line straight on to the end of the full view (wrong ground
            # model), a false straight line past the arc after the ramp: 5 of 11 maps left the line there
            deck_crest = float(gp('deck_crest_deg').value) if node.has_parameter('deck_crest_deg') else 0.0
            tip = bool(gp('crest_guard').value) and tipped(
                node.body_pitch_at(ts), getattr(node, 'rest_pitch', REST_PITCH), pf,
                gp('steady_pitch_deg').value, deck_deg=deck_crest,
                on_deck=(getattr(node, 'slope_state', 'flat') == 'deck'))
            steady = steady and not tip
            x_far = x_flat if steady else min(x_flat, gp('x_far_unsteady').value)
            slope_xfar = gp('x_far_slope').value
            if slope_xfar > 0.0 and (tip or abs(pf) >= steady_rad):
                x_far = min(vision.X_FAR, slope_xfar)    # on the ramp itself: only the ground right ahead
            descent = gp('x_far_descent').value
            if descent > 0.0 and pf < 0.0 and hp('descent_exit_guard') and gp('descent_exit_guard').value:
                body = node.body_pitch_at(ts) - getattr(node, 'rest_pitch', REST_PITCH)
                if descent_recovering(body, pf, getattr(node, 'elev', 0.0), steady_rad):
                    descent = 0.0
            if descent > 0.0 and not tip and pf <= -steady_rad:
                # going down the ramp the IMU floor model holds further (descent_view_offline.py: precision
                # >= 0.97 to 0.7 m with height +-0.5 cm / pitch +-0.25 deg errors): see the turn after it
                x_far = min(vision.X_FAR, descent)
            # raised deck: after a climb and before the matching descent the ground beyond the
            # edge lies below the plane the robot stands on, so far lines project too close
            # (3 cm lower at 0.8 m -> ~18 cm short). Trust only the near ground up there.
            if pf > math.radians(3.0):
                node.on_deck = True
            elif pf < -math.radians(3.0):
                node.on_deck = False
            deck = gp('deck_xfar').value
            deck_model = gp('deck_model').value
            symmetric = deck_model == 'symmetric' and node.slope_state == 'deck' and not tip
            if (deck > 0.0 and not symmetric
                    and (getattr(node, 'on_deck', False) or getattr(node, 'elev', 0.0) > 0.01)):
                x_far = min(x_far, deck)
            rise = gp('rise_cut_ds').value
            if rise > 0.0 and getattr(node, 'slope_state', 'flat') == 'flat':
                # standing on flat ground but the ground ahead rises (the foot of a ramp, seen by the
                # line getting wider than a flat floor would make it): only trust the view up to the
                # bend. A wrong guess only shortens the view; it never projects anything wrongly.
                prof_r, _ = terrain.estimate(gray, cam_rest, gp('terrain_calib').value)
                if (prof_r is not None and prof_r.b is not None and prof_r.ds > rise
                        and abs(prof_r.s0) < gp('rise_cut_s0').value and prof_r.b < x_far):
                    x_far = min(x_far, max(vision.X_NEAR + 0.05, prof_r.b + gp('rise_cut_margin').value))
                    node.rise_cut = x_far
            # climbing a ramp: the ground ahead is the ramp up to its crest, then the level deck. The
            # crest distance comes from the IMU (height gained / sin(pitch) = ramp already climbed) and
            # the ramp length (climb_up_len, 0.44 m = 2 tiles on the official track). climb_view_oracle.py:
            # precision >= 0.95 to 0.5 m with height +-0.5 cm / pitch +-0.25 deg / length +-9 cm errors
            climb_xf = gp('x_far_climb').value if node.has_parameter('x_far_climb') else 0.0
            climb_on = (climb_xf > 0.0 and not tip and getattr(node, 'slope_state', 'flat') == 'climb'
                        and pf >= steady_rad)
            if climb_on:
                x_far = min(vision.X_FAR, max(x_far, climb_xf))
            slope_state = getattr(node, 'slope_state', 'flat')
            direct_deck = False
            if hp('view_switch') and gp('view_switch').value == 'direct':
                # one step each way: on a ramp (or tipping onto / off one) the ramp view at once; on level
                # ground the full view as soon as the body stops pitching (fast rocking filter, 0.12 s);
                # on the raised deck the elevated camera resolves further (hill_far_height)
                body = node.body_pitch_at(ts) - getattr(node, 'rest_pitch', REST_PITCH)
                ramp = (tip or abs(pf) >= steady_rad or slope_state in ('climb', 'descent')
                        or (slope_state != 'deck' and abs(body) >= steady_rad))
                settled = getattr(node, 'rock_fast', node.rock) < gp('steady_rock').value
                if ramp:
                    x_far = min(vision.X_FAR, max(slope_xfar, climb_xf if climb_on else 0.0,
                                                  descent if (descent > 0.0 and pf < 0.0) else 0.0))
                elif slope_state == 'deck' and symmetric:
                    direct_deck = True
                    x_far = x_flat
                    if hp('hill_far_height') and gp('hill_far_height').value:
                        h = max(0.0, getattr(node, 'elev', 0.0))
                        # the camera stands h higher: a floor row at distance d is resolved like one at
                        # d * sqrt(cam_h / (cam_h + h)) on level ground. hill_far_equiv: the level-ground
                        # distance whose resolution is still accepted up there (lower confidence, and
                        # near-priority lets every nearer view override it later)
                        equiv = gp('hill_far_equiv').value if hp('hill_far_equiv') else x_flat
                        x_far = min(vision.X_FAR, equiv * math.sqrt((vision.CAM_H + h) / vision.CAM_H))
                else:
                    x_far = x_flat
                steady = (not ramp) and settled
                node.rocking = (not ramp) and not settled
        add_only = None
        if (not steady and not tip and gp('far_add_unsteady').value and x_far < x_flat
                and abs(pf) < math.radians(gp('steady_pitch_deg').value)):
            # rocking on flat ground: the far part is projected well but the pose used to
            # write it is less certain -> let it only fill line the map has not seen yet
            add_only = np.zeros((vision.BH, vision.BW), np.uint8)
            add_only[:max(0, int(round((vision.X_FAR - x_far) / vision.RES)))] = 255
            x_far = x_flat
        out = None
        on_hill = (not hill_off) and abs(pf) >= steady_rad
        if on_hill and gp('terrain_down_only').value and pf > 0.0:
            on_hill = False                                  # climbing: keep the original projection
        bend_z = gp('terrain_bend_z').value
        if not hill_off and not on_hill and bend_z > 0.0:
            # standing level (ramp deck, foot of a ramp) but the ground ahead drops or rises
            prof_b, _ = terrain.estimate(gray, cam_rest, gp('terrain_calib').value)
            if (prof_b is not None and prof_b.b is not None
                    and abs(prof_b.ds) * max(0.0, vision.X_FAR - prof_b.b) > bend_z):
                line, valid = terrain.line_mask_profile(gray, cam_rest, prof_b, x_far, blackhat=bh)
                line = _shape_filters(node, line)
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
                line = _shape_filters(node, line)
                out = PerceptionOutput(line=line, valid=valid, obstacle=None)
                add_only = None
        elev = getattr(node, 'elev', 0.0)
        if out is None and symmetric:
            # on the deck the far view already looks down the matching descent: model the
            # deck edge from the climb instead of shortening the view
            edge_offset = gp('deck_edge_offset').value
            ramp_len_prior = gp('deck_ramp_len_prior').value if hp('deck_ramp_len_prior') else 0.0
            limit = gp('deck_prior_near').value if hp('deck_prior_near') else 0.0
            view = x_far if direct_deck else vision.X_FAR
            xrow = vision.X_FAR - np.arange(vision.BH) * vision.RES
            ground = lambda xs: self.slope.deck_ground(xs, elev, edge_offset, ramp_len_prior=ramp_len_prior)
            if ramp_len_prior > 0 and 0.0 < limit < view:
                legacy = lambda xs: self.slope.deck_ground(xs, elev, edge_offset)
                (line, valid), (mid_line, mid_valid) = terrain.line_mask_profile_pair(
                    gray, cam_rest, ground, legacy, view, blackhat=bh)
                line = _shape_filters(node, line)
                middle = ~deck_near_rows(xrow, limit)
                line[middle] = _shape_filters(node, mid_line)[middle]
                valid[middle] = mid_valid[middle]
            else:
                line, valid = terrain.line_mask_profile(gray, cam_rest, ground, view, blackhat=bh)
                line = _shape_filters(node, line)
            if x_far > 1.30 and hp('deck_far_connected') and gp('deck_far_connected').value:
                line = deck_far_connected(line, xrow, vision.RES)
                valid[xrow > 1.30 + 1e-6] &= line[xrow > 1.30 + 1e-6]
            out = PerceptionOutput(line=line, valid=valid, obstacle=None)
        if out is None and climb_on:
            b = node.body_pitch_at(ts) - getattr(node, 'rest_pitch', REST_PITCH)
            cb, sb = math.cos(b), math.sin(b)
            if sb > math.sin(math.radians(1.0)):
                up = gp('climb_up_len').value
                xc = max(0.0, up - max(0.0, elev - self.slope._elev0) / sb)     # crest ahead [m]
                tb = sb / cb

                def ground(xs, xc=xc, up=up, tb=tb, h=elev, cb=cb, sb=sb):
                    xs = np.asarray(xs, float)
                    z = -np.maximum(0.0, xs - xc) * tb - np.maximum(0.0, xs - xc - up) * tb
                    return np.maximum(z, (-h - xs * sb) / cb)          # never below the floor
                line, valid = terrain.line_mask_profile(gray, cam_rest, ground, x_far, blackhat=bh)
                line = _shape_filters(node, line)
                out = PerceptionOutput(line=line, valid=valid, obstacle=None)
        if out is None and not hill_off and gp('imu_floor').value and (on_hill or elev > gp('imu_floor_min_h').value):
            # the floor ahead is level in the world: in the body frame it lies at
            # z = -(h + x sin b) / cos b (h: wheel height above the floor, b: IMU body pitch).
            # The ground ahead is the higher of the plane under the wheels and that floor.
            b = node.body_pitch_at(ts) - getattr(node, 'rest_pitch', REST_PITCH)
            cb, sb = math.cos(b), math.sin(b)

            def ground(xs, h=elev, cb=cb, sb=sb):
                return np.maximum(0.0, (-h - xs * sb) / cb)
            line, valid = terrain.line_mask_profile(gray, cam_rest, ground, min(x_far, vision.X_FAR), blackhat=bh)
            line = _shape_filters(node, line)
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
            th = pitch_cam
            limg = node.far_net.mask(bgr, th) if node.far_net is not None else None
            far = vision.far_band_mask(gray, th, split, x_far, line_img=limg, thin=gp('far_thin').value)
            x_far = split
        if out is None:
            out = node.perception.process(bgr, gray, pitch_cam, x_far)
        crest_view = gp('crest_up_view').value if hp('crest_up_view') else 0.0
        if not hill_off and crest_view > slope_xfar > 0.0 and far is None and add_only is None:
            length = gp('climb_up_len').value
            estimate = self.slope.ascent_crest(length)
            body = node.body_pitch_at(ts) - getattr(node, 'rest_pitch', REST_PITCH)
            if estimate is not None and abs(estimate[0]) <= .08 and body >= math.radians(-1):
                corridor = crest_corridor(out.line, self.bev_x[:, 0], self.bev_y[0], slope_xfar)
            else:
                corridor = None
            if corridor is not None:
                edge, grade = estimate
                ground = lambda xs: crest_ground(xs, edge, grade, length)
                extra, valid = terrain.line_mask_profile(
                    gray, cam_rest, ground, min(crest_view, vision.X_FAR),
                    blackhat=bh, body_pitch=body)
                # Only extend the route on the ramp, away from side faces and shadows.
                new = ((self.bev_x > slope_xfar) & corridor
                       & (out.valid == 0) & (valid > 0))
                if new.any():
                    line = out.line.copy()
                    line[new] = _shape_filters(node, extra)[new]
                    merged_valid = np.where(new, valid, out.valid).astype(np.uint8)
                    out = PerceptionOutput(line=line, valid=merged_valid, obstacle=out.obstacle)
                    add_only = np.uint8(new) * 255
        if far is not None:
            line = np.maximum(out.line, far[0])
            valid = np.maximum(out.valid, far[1])
            out = PerceptionOutput(line=line, valid=valid, obstacle=out.obstacle)
            add_only = far[1] if gp('far_add_only').value else None
        half = gp('slope_y_half').value
        if not hill_off and half > 0.0 and getattr(node, 'slope_state', 'flat') in ('climb', 'descent'):
            # on the ramp the route runs straight up/down its middle; the ramp's side edges and
            # its shadow (about 0.33 m to each side) look like lines -> keep only the middle band
            out = PerceptionOutput(line=middle_band(out.line, half), valid=out.valid, obstacle=out.obstacle)
        if (not hill_off and gp('hill_memory').value and node.slope_state == 'flat'
                and self.hill_memory.hills and node.pose is not None):
            # seen from flat ground, a hill already climbed shows its edges / shadow as lines
            hide = self.hill_memory.mask(node.pose_at(ts) or node.pose, self.bev_x, self.bev_y)
            if hide.any():
                line = out.line.copy()
                line[hide] = 0
                out = PerceptionOutput(line=line, valid=out.valid, obstacle=out.obstacle)
        node.obstacles = []
        if (node.has_parameter('obstacle_detect') and gp('obstacle_detect').value
                and not on_hill and not tip and elev < 0.01):
            # boxes on the mat (perception/obstacle.py): their footprint goes to planning; the cells
            # they cover or hide are left out of this frame's map update (no false line from a box
            # face, no 'no line' written over a line hidden behind it)
            obst, occl, boxes = obstacle_mod.detect(
                bgr, out.valid, pitch_cam, x_far, delta_e=gp('obstacle.delta_e').value,
                min_radial_m=gp('obstacle.min_radial_m').value)
            if boxes:
                hidden = occl > 0
                line, valid = out.line.copy(), out.valid.copy()
                line[hidden] = 0
                valid[hidden] = 0
                out = PerceptionOutput(line=line, valid=valid, obstacle=obst)
                if add_only is not None:
                    add_only = add_only.copy()
                    add_only[hidden] = 0
            else:
                out = PerceptionOutput(line=out.line, valid=out.valid, obstacle=obst)
            node.obstacles = boxes
            pose_o = node.pose_at(ts)
            if pose_o is not None:
                node.map.update_obstacles(out.obstacle, out.valid, pose_o)
        if node.slope_state == 'deck' and hp('deck_far_crossline') and gp('deck_far_crossline').value:
            out.line = deck_far_crossline(out.line, out.valid, node.slope_state, True)
        node.last_obstacle = out.obstacle
        out.pitch = pitch_cam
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
        used = hill_off or not (skip > 0.0 and abs(pf) > math.radians(skip))
        if used:
            # (while the body tips over a ramp edge the camera-to-ground angle is unknown:
            # such frames drew corners 13-19 cm off. Keep the map from the good frames.)
            node.map.update(out.line, out.valid, pose_ts, add_only,
                            far_mask=far[1] if far is not None else None,
                            slope=node.slope_state, elev=elev)
        self.log.record(ts, pose_ts, out.pitch, node.travel, used and pose_ts is not None, out.line, out.valid,
                        far[1] if far is not None else None, imu_pitch=node.pitch_f, elev=elev,
                        slope=node.slope_state, add_only=add_only,
                        body_pitch=node.body_pitch_at(ts) if self.log.ok else np.nan)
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
