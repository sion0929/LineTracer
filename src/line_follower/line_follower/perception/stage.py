"""Perception stage (team role 1): camera frame -> line map handed to planning.

Owns everything that turns pixels into the lane map: BEV projection (near range from a
plugin, optional full-resolution far band), pose-consistent map writing, and line
restoration. Planning reads node.map only (grid = seen line, seen = looked-at area,
restored = learned guess where unseen). State stays on the node (shared with planning /
control / dev tools).

Map sink: process() writes the map only through node.map.freeze(x, y, radius) and
node.map.update(line, valid, pose, add_only, far_mask=...). In follower_node node.map is the
LineMap; in the split perception_node it is split.codec.FrameSink, which records those calls
and sends them to the map node as one PerceptionFrame (docs/architecture/NODE_SPLIT.md).
"""
import math
import time

import cv2
import numpy as np

from .. import vision
from ..line_map import LineMap
from ..scanmatch import ScanMatcher
from .base import PerceptionOutput
from .rule import RulePerception
from .log import PerceptionLog
from . import obstacle as obstacle_mod

REST_PITCH = math.radians(0.33)   # nose-up tilt of the robot standing on flat ground


class PerceptionStage:
    @staticmethod
    def make_map(node):
        parameters = ('map_mode', 'map_l_hit', 'map_l_miss', 'map_l_min', 'map_l_max', 'map_l_thresh',
                      'map_near_priority', 'map_near_margin', 'map_near_erase', 'map_far_confirm', 'map_far_conf',
                      'map_miss_confirm', 'map_edge_guard', 'map_far_miss_keep', 'map_path_map', 'map_planning_layer')
        kw = {name: node.get_parameter(name).value for name in parameters}
        if hasattr(node, 'has_parameter') and node.has_parameter('map_path_every'):
            kw['map_path_every'] = node.get_parameter('map_path_every').value
            kw['map_path_tiles'] = node.get_parameter('map_path_tiles').value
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

    def process(self, msg):
        """One camera frame -> map update. Returns False when the frame was skipped."""
        every = (int(self.node.get_parameter('perf_log_every').value)
                 if self.node.has_parameter('perf_log_every') else 0)
        if every <= 0:
            return self._process(msg)
        t0 = time.perf_counter()
        ok = self._process(msg)
        if ok:
            times = self.node.perf_ms = getattr(self.node, 'perf_ms', [])
            times.append((time.perf_counter() - t0) * 1000.0)
            if len(times) >= every:
                a = np.asarray(times)
                self.node.get_logger().info(
                    f'perception_ms n={a.size} mean={a.mean():.2f} p95={np.percentile(a, 95):.2f} max={a.max():.2f}')
                times.clear()
        return ok

    def _process(self, msg):
        node = self.node
        if node.pose is None or node.done:
            return False
        gp0 = node.get_parameter
        if msg.encoding in ('rgb8', 'bgr8'):
            img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
            bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img
            gray = None       # converted below: rule.fast roi_only converts only the rows the ROI reads
        elif msg.encoding == 'mono8':
            gray = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width)
            bgr = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        else:
            return False
        if bgr.shape[:2] != (vision.H, vision.W):
            if gray is None:
                gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            gray = cv2.resize(gray, (vision.W, vision.H))
            bgr = cv2.resize(bgr, (vision.W, vision.H))
        p_mode = gp0('perception').value if node.has_parameter('perception') else 'rule'
        shade = float(gp0('rule.shade_ratio').value) if node.has_parameter('rule.shade_ratio') else 0.0
        fband = bool(gp0('far_band').value and gp0('far_model').value) if (
            node.has_parameter('far_band') and node.has_parameter('far_model')) else False
        board_on = bool(gp0('rule.board_mask').value) if node.has_parameter('rule.board_mask') else False
        ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # real cameras stamp the frame when it is published, after exposure and transfer: the
        # ground was seen image_delay seconds earlier (Isaac stamps the capture instant: 0)
        ts -= node.get_parameter('image_delay').value
        # camera pitch used for the BEV: the IMU pitch plus the camera mount pitch (flat body
        # tilt / rocking is corrected here too).
        pitch_cam = node.pitch_at(ts)
        gp = node.get_parameter
        hp = node.has_parameter
        # body rocking: node.rocking is still published for the control speed cap, but it no longer
        # limits the view. The camera range is always the fixed x_far_flat (one view, no hill states).
        node.rocking = node.rock >= gp('steady_rock').value
        x_far = min(vision.X_FAR, gp('x_far_flat').value) if hp('x_far_flat') else vision.X_FAR
        # rule.fast: undistort only the image box the ground ROI uses when nothing else reads the image
        # (rule plugin at full resolution, no far band / obstacle detector); same pixels there. The shade
        # test (rule.shade_ratio) reads roi_view at scale 1 = the same box, so it keeps the fast path
        # (2026-12-09 mat bags: 14,511 frame x pitch outputs bit-identical to the full-frame path)
        # the plugin object is built once at start (follower_node / perception_node): a runtime
        # `perception` parameter change does not swap it, so check the object, not only the parameter
        roi_only = (hp('rule.fast') and bool(gp('rule.fast').value) and p_mode == 'rule'
                    and isinstance(getattr(node, 'perception', None), RulePerception)
                    and not fband and not (hp('obstacle_detect') and gp('obstacle_detect').value)
                    and (not hp('near_scale') or float(gp('near_scale').value) == 1.0)
                    and not (hp('far_band') and gp('far_band').value and x_far > gp('far_split').value))
        und = (lambda im: vision.undistort_roi(im, pitch_cam, x_far)) if roi_only else vision.undistort
        if gray is None:      # from the camera image, before it is undistorted
            gray = vision.gray_roi(bgr, pitch_cam, x_far) if roi_only else cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        if p_mode != 'rule' or shade > 0.0 or fband or board_on:
            bgr = und(bgr)
        gray = und(gray)
        far = None
        node.far_stats = getattr(node, 'far_stats', [0, 0])
        node.far_stats[1] += 1
        if hp('far_band') and gp('far_band').value and x_far > gp('far_split').value:
            node.far_stats[0] += 1
            # dual resolution: near part from the plugin (low res), far band from full res
            split = gp('far_split').value
            if not hasattr(node, 'far_net'):
                from .. import far_band
                node.far_net = far_band.load(gp('far_model').value) if gp('far_model').value else None
            limg = node.far_net.mask(bgr, pitch_cam) if node.far_net is not None else None
            far = vision.far_band_mask(gray, pitch_cam, split, x_far, line_img=limg,
                                       thin=gp('far_thin').value)
            x_far = split
        add_only = None
        out = node.perception.process(bgr, gray, pitch_cam, x_far)
        if far is not None:
            line = np.maximum(out.line, far[0])
            valid = np.maximum(out.valid, far[1])
            out = PerceptionOutput(line=line, valid=valid, obstacle=out.obstacle)
            add_only = far[1] if gp('far_add_only').value else None
        node.obstacles = []
        if node.has_parameter('obstacle_detect') and gp('obstacle_detect').value:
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
        node.last_obstacle = out.obstacle
        out.pitch = pitch_cam
        node.last_observation = out
        pose_ts = node.pose_at(ts)
        if gp('scan_match').value and pose_ts is not None:
            if not hasattr(node, 'scanmatch'):
                node.scanmatch = ScanMatcher(gain=gp('scan_gain').value)
            if node.scanmatch.correct(node, out.line, out.valid, pose_ts):
                pose_ts = node.pose_at(ts)
        if gp('freeze_passed').value and pose_ts is not None and node.travel > 0.05:
            node.map.freeze(pose_ts[0], pose_ts[1], gp('freeze_radius').value)
        # shake gate: while the body jolts (fast |pitch rate| over map_skip_rock) the camera-to-ground
        # angle is unreliable, so this frame does not touch the map (real runs: >= 0.08 for 0-0.4 % of
        # driving time on p5_pp7_01/03/06)
        skip_rock = gp('map_skip_rock').value if hp('map_skip_rock') else 0.0
        shaking = skip_rock > 0.0 and getattr(node, 'rock_fast', 0.0) >= skip_rock
        node.map_skipped = getattr(node, 'map_skipped', 0) + (1 if shaking and pose_ts is not None else 0)
        if pose_ts is not None and not shaking:
            node.map.update(out.line, out.valid, pose_ts, add_only,
                            far_mask=far[1] if far is not None else None,
                            slope='flat', elev=0.0)
        self.log.record(ts, pose_ts, out.pitch, node.travel, pose_ts is not None, out.line, out.valid,
                        far[1] if far is not None else None, imu_pitch=node.pitch_f, elev=0.0,
                        slope='flat', add_only=add_only,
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
