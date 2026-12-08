"""Judge planner (planning team): RulePlanner path logic + a geometric finish-T check.

Starts from RulePlanner (planning/rule.py, the dummy) and replaces what the planning team
improves. Change log:
  1. finish T (2026-11-30): RulePlanner accepts trace()'s 't' only after travel >
     finish_min_dist (14 m in config/*.yaml, tuned to the 15.6 m official lap). Without that
     gate trace's T fires falsely on 38/100 decoy maps (crossing bar at the edge of the seen
     area, corner + decoy stub); with it every track shorter than 14 m misses the finish
     (73/100). The judge accepts a T only when its shape is a finish bar (below), seen near,
     on JUDGE_T_FRAMES consecutive replans; the travel gate drops to JUDGE_T_MIN_TRAVEL.

Finish bar (official PDF, gen_tiles/gen_world markings): 20 cm across the line, ±10 cm. Crossings
and decoy arms are >= 22 cm, so arm length separates them.

Tuning knobs are class attributes; a node parameter 'judge.<name>' overrides one when declared
(the offline grader sets them with --set judge.t_arm_max=0.18).
"""
import math

import numpy as np

from .. import vision
from ..line_map import C0, RES, SIZE
from .base import path_len
from . import local_path as lp
from .rule import RulePlanner


class JudgePlanner(RulePlanner):
    # P-08 (proposal, default off): when the path is newly re-acquired (acquire after a lost
    # path, or MEMORY_CHECK's retrace) and its first REACQ_CHECK_LEN runs more than this many
    # degrees away from the last normal travel heading, drop it. The robot had turned around
    # and the line it picked is the one it came along (AUDIT P-08). None = fc4063af behaviour.
    REACQ_MAX_TURN_DEG = None
    REACQ_CHECK_LEN = 0.25      # compare the heading over the first this much of the path [m]
    REACQ_MIN_SEG = 0.08        # need at least this much path to measure a heading [m]
    MEMORY_CHECK = True
    MEMORY_EMPTY = 0.06     # remembered path over this much seen-empty ground is dropped
    MEMORY_AHEAD = 0.25     # only path points this far along are checked (the fresh near map;
                            # far remembered points 7-12 cm off after official loop-corner slip)
    MEMORY_TOL = 0.10       # ... 'empty' = no line within this (a few cm of odometry slip is not
                            # a contradiction: official loop exit, 1.5 cm dropped a good path)
    CORNER_LINK = True
    LINK_TURN = math.radians(50)  # line found ahead runs this much across the heading
    LINK_MAX = 0.45         # corner vertex at most this far ahead
    LINK_R = 0.05           # rounding of the corner link
    ROUND_ON = True         # sharp corners rounded (official 28/30 vs 25/30, decoy 20/40 vs 13/40,
                            # 70 pairs McNemar p = 0.03; 2 cm sections 12.96 vs 13.16); off: 'judge:noround'
    ROUND_MIN = math.radians(45)
    ROUND_T = 0.06          # tangent length of the rounding before / after the vertex [m]
    ROUND_AHEAD = 0.6
    PREFER_RIGHT = False    # 'judge:right': 3-way junctions take the right branch (line_map.trace)
    CROSS_ON = True
    CROSS_AHEAD = 0.5       # look for a committed turn this far along the path
    CROSS_TURN = math.radians(45)
    CROSS_GAP = 0.12        # the straight arm resumes within this (gap bridging limit, PERCEPTION_HANDOFF)
    CROSS_LAT = (-0.04, -0.02, 0.0, 0.02, 0.04)     # ... this far aside (map drawn a few cm off)
    CROSS_STRAIGHT_LEN = 0.08     # straight approach before a crossing turn ...
    CROSS_STRAIGHT = math.radians(15)   # ... within this heading change
    CROSS_HEADING = math.radians(60)    # approach within this of the robot's heading
    CROSS_THICK_MAX = 0.04  # the straight arm is a painted line, not a shadow blob
    CROSS_AT_ROBOT = False  # also a turn in the first points, incoming heading = robot yaw: off, it
                            # misfired while the robot was turning across the path at a corner (official 6.1 m)
    LOCAL_PATH_ON = True    # also publish the local path for control (planning/local_path.py)
    LOCAL_PATH_TOPIC = '/lf/local_path'        # line_follower_interfaces/LocalPath, robot frame
    LOCAL_TARGET = 0.25     # target_point this far along the local path [m]
    PREDICT_LEN = 0.25      # predicted continuation past an 'open' path end [m]
    PREDICT_SEEN_CUT = False   # True: the prediction stops on ground seen empty ('judge:seencut');
                            # off: interpolate through seen ground too (stopping made the path end
                            # short and the robot hesitate where the map was not decided yet)
    LOCAL_VALID = 0.3       # LocalPath.valid_until = stamp + this [s] (replanned every frame, 30 Hz)
    # P-10 + P-28 (proposal, default off): when the path has < 2 points, re-send the last local
    # path for at most this long, keeping its ORIGINAL header stamp (never re-stamped: its age
    # keeps growing, so control can see it is old). After that publish an explicit empty
    # LocalPath (zero points, fresh header) instead of going silent. None = fc4063af behaviour.
    HOLD_LAST_PATH_S = None
    BRIDGE_ON = False       # rejected: offline V3 0.39 -> 0.51 %, V0 0.09 -> 0.22 %, finish 96/98 -> 95/97
                            # (joins other parts of the track); 'judge:bridge' to try
    BRIDGE_SHORT = 0.25
    BRIDGE_MIN_TRACE = 0.20
    COAST_ON = False        # experimental: 'judge:coast' (open-loop grader counts it as wrong at corners)
    COAST_MIN = 0.15        # path shorter than this, ending in unseen ground ...
    COAST_LEN = 0.15        # ... is extended straight this far
    LINK_UNSEEN = True      # the path stops at ground never seen (blind zone, hill crest, outside the
                            # view) and a mapped line resumes beyond it along the same direction:
                            # join them ('judge:nolink' to switch off)
    LINK_REACH = 0.50       # look this far past the path end [m]
    LINK_FAN = math.radians(30)     # within +-this of the path end heading
    LINK_SEEN_MAX = 0.03    # seen-but-empty ground allowed on the way (a real gap is seen empty) [m]
    LINK_ALIGN = math.radians(35)   # the line found runs on roughly the same way
    LINK_MIN_TRACE = 0.15   # and goes on at least this far (or ends in a T)
    # A ray whose first line cell is the tail of the stub the path ends on (3-4 cm out) used to be
    # dropped as 'too close', so a path ending in the blind zone right after a corner was never
    # joined to the line the camera already mapped beyond it (path 0.10 m, open: control braked to
    # ~0.06 m/s). Such a ray now looks past the stub, but only for the blind-zone case: the path
    # ends inside the blind zone (robot x < vision.X_NEAR) and the line resumes within
    # LINK_STUB_RESUME past the near edge of the view. V3 logs, 183 such joins: blind-zone ends
    # 114 good / 1 bad (that one resumed at 0.54 m; good ones <= 0.39 m), ends in view 57 / 11.
    LINK_STUB_BLIND = True  # False: never look past the stub (= 19f6f7f8 behaviour)
    LINK_STUB_RESUME = 0.12  # [m] past vision.X_NEAR
    BLIND_ON = True
    DEAD_MAX_LEN = 1.0      # only short dead-end paths are doubted
    DEAD_BEND = math.radians(45)    # ... that turn off the robot's heading (side branch)
    BLIND_ALIGN = math.radians(25)  # the line taken instead runs along the heading
    BLIND_MIN = 0.15        # the line straight ahead resumes 0.15-0.60 m ahead (blind zone 0.31 m)
    BLIND_GAP = 0.08        # seen-but-empty stretch allowed on the way (paint gap / missed line)
    BLIND_REACH = 0.60
    BLIND_MIN_TRACE = 0.25  # and continues at least this far
    T_NEAR = 0.6            # T this close to the axle only: far crossbars look broken / short
                            # (31 % recall past 1 m; false T's at 0.81 m in logs 0014, 0062)
    T_STRAIGHT = math.radians(25)   # the two bar arms in line within this
    T_STEM_ON = 0.7         # share of the last 12 cm on the map line
    T_ARM_DIFF = 0.075      # |left arm - right arm| at most
    T_CONE = True           # reject a bar whose arm curves on (loop-corner arc)
    T_STEM_BEND = math.radians(20)  # the last 12 cm before the T bend less than this
    T_PATH_MAX = 1.0        # path length to the T
    T_MIN_TRAVEL = 1.0      # never at the start bar
    T_FRAMES = 3            # consecutive replans with the same T (within T_SAME)
    T_SAME = 0.04
    T_ARM_MIN = 0.05        # each side of the bar [m]
    T_ARM_MAX = 0.16        # finish bar half = 0.10; crossings / decoys >= 0.22
    T_ARM_GAP = 0.04        # paint gaps jumped while measuring an arm
    T_CLOSE_SEEN = 1        # of the 4 points past an arm end, this many must be seen (3: 96+96, 1: 96+98 finishes, 0 false T either way)
    T_THICK_MAX = 0.035     # bar thickness along the heading (line 2 cm; shadows are blobs)
    T_NEUTRAL = ('far', 'arm end unseen', 'beyond unseen')
    T_BESIDE_LAT = 0.08     # past an arm end, a line this close across means the arm is part of it
                            # (0.05 -> 0.08 2026-12-05: real robot, a corner drawn twice 7 cm apart
                            # gave a 9 + 13 cm 'bar' accepted as the finish after 2.74 m)
    T_BEYOND = (0.06, 0.16)  # past the bar along the heading: no line
    T_BEYOND_SEEN = False   # also require it seen: a T right after a corner is never seen past
                            # the bar (it enters the 0.31 m blind zone during the turn); the
                            # short closed arms already reject crossings at the edge of view
    # ---- calibrated confidence (judge_use_conf, INTERFACE.md section 3) ------------------
    # Off by default. Every map read goes through getattr(map, name, None); when the function or
    # layer is missing, or it returns NaN, that behaviour is skipped and the planner is the
    # original one (bit-identical). Sub-switches let the replay evaluate one behaviour at a time.
    USE_CONF = False        # node parameter judge_use_conf
    CONF_FREEZE = True      # (라) never leave the path frozen / starting behind the robot
    CONF_CONE = True        # (가) link a line just off the path-end heading
    CONF_BRANCH = True      # (다) choose the better-observed crossing branch
    CONF_BRIDGE = True      # (나) cross a hole / unseen ground between two line ends
    CONF_LOCAL = True       # local-path point confidence from p_line / line_state / seen
    # 2.6 seam guard: drop a sideways / backward seam a cone or bridge link leaves at the path
    # end, and a leading kink left before the path is stored. Only while USE_CONF (OFF untouched).
    KINK_GUARD = True
    KINK_AHEAD = 0.12       # only the first this much of the path is cleaned [m]
    KINK_DUP = 0.015        # near-duplicate points closer than this are dropped [m]
    JOIN_DUP = 0.015        # a link / trace point closer than this to the joint is dropped [m]
    # (라) freeze guard. The 2.5 replay kept a bridged path ~50 s: prune() only drops points
    # the axle has passed ALONG the path, so a robot that does not follow the bridge never
    # moves the lock; replan then re-traces the same lock to the same end every frame. Drop a
    # path that has not moved while the robot drove, and a start left behind the axle.
    FREEZE_BEHIND = -0.03   # first point this far behind the axle (robot frame x) is stale [m]
    FREEZE_SAME = 0.01      # paths whose points all move less than this are 'the same path' [m]
    FREEZE_MAX_T = 1.5      # ... unchanged this long while driving -> drop it and re-acquire [s]
    FREEZE_MAX_TRAVEL = 0.50  # fallback when the node has no clock: same path after this travel [m]
    FREEZE_DT = 1.0 / 30.0  # replan period assumed without a clock (camera callback 30 Hz)
    FREEZE_MIN_TRAVEL = 0.03  # do not call it frozen while standing still [m]
    # (가) cone search. The painted line is 2 cm wide; a line 0.16 m ahead and <=0.08 m aside is
    # atan(0.08/0.16)=27 deg off the heading. The Waffle Pi's minimum turn radius (~0.16 m at
    # the speed limit) makes a +-30 deg cone the reachable continuation, while a crossing side
    # branch (>=50 deg) stays out. Range stops at 0.24 m: past that acquire/trace reach already.
    CONE_SHORT = 0.35       # only a short open path is searched [m]
    CONE_HALF = math.radians(30)
    CONE_MIN = 0.05         # do not snap back onto our own last cells [m]
    CONE_MAX = 0.24
    CONE_STEP_D = 0.02
    CONE_STEP_A = math.radians(7.5)
    CONE_ALIGN = math.radians(50)   # the found line must run roughly with the path end
    CONE_MIN_TRACE = 0.10
    CONE_OWN = 0.04         # 'our own path' radius [m]
    CONE_SEEN_EMPTY = 0.03  # seen-but-empty allowed on the way (same as LINK_SEEN_MAX) [m]
    # (다) crossing branch choice: compare the first BRANCH_LEN of each branch. A p_line margin
    # and a seen-empty count margin decide 'clearly better'; a small difference keeps the
    # current straight-through decision.
    BRANCH_LEN = 0.30
    BRANCH_MARGIN = 0.05
    BRANCH_EMPTY = 2
    # (나) hole / unseen ground bridge. Directions must match, the gap is capped, and with the
    # line_state layer only uncertain (0) / unseen (NaN) cells are crossed; without it only
    # unseen (seen == 0) cells are crossed, never seen-empty ones.
    CONF_BRIDGE_MAX = 0.30
    CONF_BRIDGE_HALF = math.radians(20)
    CONF_BRIDGE_ALIGN = math.radians(35)
    CONF_BRIDGE_MIN_TRACE = 0.12
    CONF_BRIDGE_STEP = 0.01
    CONF_BRIDGE_OWN = 0.04
    # ---- link sanitizer (proposal, default off; planner flag 'judge:conf,fixlinks') ------
    # Diagnosis (integration_021/fix_links): the confidence planner reduces short and behind
    # frames, but adds wrong-join frames (a path point > 1.5 cm off the map line and > 2 cm
    # from the GT ink).  Two GT-free shapes cover them:
    #   * a long confidence bridge (hill0016 0.30 m, official r1 0.14 m) that leaps over
    #     unseen ground onto a line that is itself a few cm off, and
    #   * short off-line excursions left where the trace re-anchors or an acquire chord
    #     crosses ground with no map line (official r3 corner).
    # Both use only map.hit/snap/trace through _near_line; off is bit-identical.
    FIX_LINKS = False
    # A paint / crossing gap seen by perception is at most 6 cm (CROSS_GAP, PERCEPTION_HANDOFF
    # gap-bridging limit 12 cm); the 0.31 m blind zone is continued by link_unseen's tangent
    # curve with a 35 deg heading check, not by a straight confidence bridge.  So a confidence
    # bridge longer than 12 cm is rejected.
    FIX_BRIDGE_MAX = 0.12
    # A trace / acquire seam is short: <= 10 points (20 cm) in the middle of the path and
    # <= 12 points (24 cm) at its head.  Both are below one blind-zone length (0.31 m); a
    # longer off-line stretch is the bridge / trace along a real (if displaced) line itself,
    # which the bridge cap and the cone's own checks own, so it is kept here.
    FIX_OFF_RUN = 10
    FIX_OFF_LEAD = 12
    # Never drop a run that would leave almost no path; 0.12 m still lets control see the line.
    FIX_OFF_KEEP = 0.12
    # Same 1.5 cm tolerance as the offline wrong-join metric (half the painted line's width).
    FIX_SNAP_R = 0.015
    # ---- output shaping (phase 5, planning/SHAPE.md; planning/shape.py) ---------------------
    # Control reads the speed from >= 5 cm chord headings, so 1-2 mm path wobble on a straight already
    # caps v (kappa ~1 1/m -> 0.22 m/s at a_lat 0.05). Output only: the planner keeps its raw path for
    # every decision and control gets a shaped copy. Off by default: 'judge:straight', 'judge:vertex'.
    SHAPE_STRAIGHT = False  # straight runs projected on one line
    SHAPE_VERTEX = False    # two straights meeting at 90 +- SHAPE_VTOL deg -> corner through their vertex
    SHAPE_EPS = 0.006       # Douglas-Peucker split tolerance [m]
    SHAPE_MIN_LEN = 0.12    # a straight run is at least this long (loop r 0.1 m arcs are shorter at 6 mm) [m]
    SHAPE_TOL = 0.008       # max |residual| of a straight run to its line [m]
    SHAPE_TOL_MEAN = 0.004  # mean |residual| [m]
    SHAPE_HEAD = 0.02       # path head before the first straight joins it within this [m] (0 = off)
    SHAPE_JOG = 0.0         # > 0: merge two parallel straights a step apart if all points stay within this [m]
    SHAPE_VTOL = 12.0       # corner angle tolerance around 90 [deg] (20 put vertices on the teardrop exit
                            # and the C11 S-bend, real bags 12-05: 816 -> 57 curve points at 12, SHAPE.md 3)
    SHAPE_TRIM = 0.003      # straight run ends moved in until within this of the line (no step at a junction) [m]
    SHAPE_VGAP = 0.16       # rounded stretch between the two straights at most this long [m]
    SHAPE_VREACH = 0.12     # vertex at most this far past the end of either straight [m]
    # ---- straight gap link (phase 5 / 4, proposal, default off: 'judge:gaplink') -------------------
    # Real bags 12-05: right after a 90 deg corner the new leg often has a 9-15 cm seen-empty gap (line
    # missed while turning); trace's bridge reaches 9 cm, link_unseen allows 3 cm seen-empty, so the path
    # ends there and control creeps (2-4 s, 0.2-0.3 m per corner). Join the line that resumes beyond a
    # short gap exactly in line with a straight path end. Never across a junction (side arms at the gap)
    # and never at an angle (C2 mechanism B joined a corner stub to the other leg at ~45 deg over unseen).
    GAP_LINK = False
    GAP_BASE = 0.08         # straight path end used for the heading [m]
    GAP_STRAIGHT = 0.005    # ... its max residual [m]
    GAP_MIN = 0.03          # line resumes this far beyond the end at the earliest [m]
    GAP_MAX = 0.15          # ... at the latest [m]
    GAP_LAT = 0.02          # ... within this of the end line [m]
    GAP_ALIGN = math.radians(10)    # the resumed line runs within this of the end heading
    GAP_MIN_TRACE = 0.15    # ... at least this far (or ends in a T)
    GAP_SIDE = (0.05, 0.08, 0.12)   # no line this far beside the gap on either side (junction) [m]
    GAP_NEAR = 0.35         # join only while the path ahead is at most this long [m]: the short-path stall
                            # it is for; a far join (0.9 m ahead, closed-loop sim nm2 s13) traced on through
                            # the far, noisy map and took the wrong branch at the crossing X

    def __init__(self, node, off=''):
        super().__init__(node)
        opts = [o.strip() for o in off.split(',') if o.strip()]
        # 'name=value' sets a tuning attribute (e.g. 'judge:round_t=0.08' for paired experiments)
        for o in [o for o in opts if '=' in o]:
            key, val = o.split('=', 1)
            key = key.strip().upper()
            if not hasattr(type(self), key):
                raise ValueError(f'judge: unknown setting {key}')
            cur = getattr(type(self), key)
            # None-valued proposals (P-08 / P-10) take a plain float when switched on
            setattr(self, key, float(val) if cur is None else type(cur)(float(val)))
        off = {o for o in opts if '=' not in o}
        # 2.6 (judge_use_conf) sub-options, switched through the same planner flag string so the
        # real node (which does not declare judge.conf_*) is not silently ignored:
        #   conf                      read p_line / line_state (all sub-options below stay on)
        #   cone / bridge / branch / freeze / local   positive: only the named behaviours on
        #   nocone / nobridge / nobranch / nofreeze / nolocal   negative: all-on minus the named
        #   mixed                           positives on first, then the negatives off
        #   kink / nokink             leading-seam cleanup (on by default with conf)
        # 'bridge' alone keeps its old meaning (whole-path bridge); with 'conf' it is (나).
        conf_on = {'conf', 'cone', 'branch', 'freeze', 'local'}
        conf_off = {'noconf', 'nocone', 'nobranch', 'nofreeze', 'nolocal'}
        conf_ctx = bool(off & (conf_on | conf_off | {'kink', 'nokink', 'fixlinks'}))
        legacy = {'straight', 'vertex', 'gaplink',
                  'noblind', 'nomem', 'nofinish', 'nocross', 'nocorner', 'coast', 'round', 'noround',
                  'bridge', 'nobridge', 'nolink', 'seencut', 'right'}
        unknown = off - (legacy | conf_on | conf_off | {'kink', 'nokink', 'fixlinks'})
        if unknown:
            raise ValueError(f'judge: unknown options {sorted(unknown)}')
        self.BLIND_ON = 'noblind' not in off and self.BLIND_ON
        self.MEMORY_CHECK = 'nomem' not in off and self.MEMORY_CHECK
        self.CROSS_ON = 'nocross' not in off and self.CROSS_ON
        self.CORNER_LINK = 'nocorner' not in off and self.CORNER_LINK
        self.COAST_ON = 'coast' in off or self.COAST_ON          # (an option that switches on)
        # 'right' (planner: 'judge:right'): at a 3-way junction trace() takes the right branch
        # instead of the straightest one (crossings stay straight). Real field 2026-12-05: the
        # straightest branch led off the field at the 3-way where the track turns right.
        self.PREFER_RIGHT = 'right' in off or self.PREFER_RIGHT
        if getattr(node, 'map', None) is not None:
            node.map.prefer_right = self.PREFER_RIGHT
        self.ROUND_ON = ('round' in off or self.ROUND_ON) and 'noround' not in off
        if not conf_ctx:
            self.BRIDGE_ON = ('bridge' in off or self.BRIDGE_ON) and 'nobridge' not in off
        if conf_ctx:
            self.USE_CONF = 'noconf' not in off and bool(off & conf_on)
            pos = off & {'cone', 'bridge', 'branch', 'freeze', 'local'}
            neg = off & {'nocone', 'nobridge', 'nobranch', 'nofreeze', 'nolocal'}
            if pos:
                # positive tokens present: only the named behaviours on
                self.CONF_FREEZE = self.CONF_CONE = self.CONF_BRANCH = self.CONF_BRIDGE = self.CONF_LOCAL = False
            elif neg:
                # negatives alone: start from all-on and turn the named ones off
                self.CONF_FREEZE = self.CONF_CONE = self.CONF_BRANCH = self.CONF_BRIDGE = self.CONF_LOCAL = True
            for tok, attr in (('freeze', 'CONF_FREEZE'), ('cone', 'CONF_CONE'),
                              ('branch', 'CONF_BRANCH'), ('bridge', 'CONF_BRIDGE'),
                              ('local', 'CONF_LOCAL')):
                if tok in pos:
                    setattr(self, attr, True)
                if 'no' + tok in neg:
                    setattr(self, attr, False)
            self.KINK_GUARD = 'nokink' not in off
        self.FIX_LINKS = 'fixlinks' in off
        self.SHAPE_STRAIGHT = 'straight' in off or self.SHAPE_STRAIGHT
        self.SHAPE_VERTEX = 'vertex' in off or self.SHAPE_VERTEX
        self.GAP_LINK = 'gaplink' in off or self.GAP_LINK
        self.n_gaplink = 0
        self.LINK_UNSEEN = 'nolink' not in off and self.LINK_UNSEEN
        self.PREDICT_SEEN_CUT = 'seencut' in off or self.PREDICT_SEEN_CUT
        self.FINISH_SHAPE = 'nofinish' not in off       # False: RulePlanner's travel-gated finish
        for name in ('PREDICT_SEEN_CUT', 'LINK_UNSEEN', 'LINK_REACH', 'LINK_FAN', 'LINK_SEEN_MAX', 'LINK_ALIGN', 'LINK_MIN_TRACE', 'BRIDGE_ON', 'BRIDGE_SHORT', 'BRIDGE_MIN_TRACE', 'ROUND_ON', 'ROUND_MIN', 'ROUND_T', 'ROUND_AHEAD', 'COAST_ON', 'COAST_MIN', 'COAST_LEN', 'CORNER_LINK', 'LINK_TURN', 'LINK_MAX', 'LINK_R', 'CROSS_ON', 'CROSS_AHEAD', 'CROSS_TURN', 'CROSS_GAP', 'CROSS_LAT', 'CROSS_AT_ROBOT', 'CROSS_STRAIGHT_LEN', 'CROSS_STRAIGHT', 'CROSS_HEADING', 'MEMORY_CHECK', 'MEMORY_EMPTY', 'MEMORY_TOL', 'MEMORY_AHEAD', 'BLIND_ON', 'DEAD_MAX_LEN', 'DEAD_BEND', 'BLIND_ALIGN', 'BLIND_MIN', 'BLIND_GAP', 'BLIND_REACH', 'BLIND_MIN_TRACE', 'T_NEAR', 'T_STEM_ON', 'T_ARM_DIFF', 'T_CONE', 'T_STEM_BEND', 'T_STRAIGHT', 'T_PATH_MAX', 'T_MIN_TRAVEL', 'T_FRAMES', 'T_SAME', 'T_ARM_MIN', 'T_ARM_MAX', 'T_ARM_GAP', 'T_CLOSE_SEEN', 'T_THICK_MAX', 'T_BEYOND_SEEN',
                     'CONF_FREEZE', 'CONF_CONE', 'CONF_BRANCH', 'CONF_BRIDGE', 'CONF_LOCAL',
                     'FREEZE_BEHIND', 'FREEZE_SAME', 'FREEZE_MAX_T', 'FREEZE_MAX_TRAVEL',
                     'CONE_SHORT', 'CONE_HALF', 'CONE_MIN', 'CONE_MAX', 'CONE_ALIGN',
                     'CONE_MIN_TRACE', 'CONE_OWN', 'CONE_SEEN_EMPTY', 'BRANCH_LEN',
                     'BRANCH_MARGIN', 'BRANCH_EMPTY', 'CONF_BRIDGE_MAX', 'CONF_BRIDGE_HALF',
                     'CONF_BRIDGE_ALIGN', 'CONF_BRIDGE_MIN_TRACE', 'FIX_BRIDGE_MAX',
                     'FIX_OFF_RUN', 'FIX_OFF_LEAD', 'FIX_OFF_KEEP'):
            key = 'judge.' + name.lower()
            if node.has_parameter(key):
                setattr(self, name, type(getattr(self, name))(node.get_parameter(key).value))
        if node.has_parameter('judge_use_conf'):
            self.USE_CONF = bool(node.get_parameter('judge_use_conf').value)
        self._lp_pub = self._make_local_path_publisher()
        self.last_local = None      # last local path (dict from local_path.build), also offline
        self.n_blind = 0
        self.n_link = 0
        self.n_coast = 0
        self.n_bridge = 0
        self.n_corner = 0
        self.n_cross = 0
        self.n_retrace = 0
        self.n_conf_cone = 0        # (가) cone links
        self.n_conf_branch = 0      # (다) a crossing turn kept instead of the straight switch
        self.n_conf_bridge = 0      # (나) hole / unseen bridges
        self.n_conf_freeze = 0      # (라) frozen / behind starts dropped
        self.n_conf_look = 0        # confidence reads for the local path
        self._fz_snapshot = None    # previous finished path (freeze guard)
        self._fz_t = None           # clock time when that path appeared
        self._fz_frames = 0         # replans it has stayed the same (no-clock fallback)
        self._fz_travel = 0.0       # travel when that path appeared
        self.t_streak = 0
        self.t_last = None
        self.t_reason = ''          # last rejection (debug)
        self.last_travel_heading = None     # P-08: heading of the last normal tracked path
        self._reacquiring = False           # this replan came from acquire / retrace
        self.reacq_last = None              # (was_reacquire, deviation_deg) of the last replan
        self.reacq_angles = []              # (travel_m, deviation_deg), offline histogram input
        self.n_reacq_check = 0
        self.n_reacq_drop = 0
        # P-10/P-28: last local path kept while the map has none, with its original stamp
        self._hold = None
        self.local_pub_kind = 'off'         # normal | hold | empty | off (offline replay input)
        self.local_pub_stamp = None         # message header stamp [s]
        self.local_pub_age = 0.0            # now - message stamp [s]
        self.local_pub_n = 0                # published point count
        self._sh_raw = None                 # output shaping: the planner's own path (decisions)
        self._sh_out = None                 # ... the shaped copy handed out as node.path
        self._sh_mem = None                 # ... last corner vertex (kept while driving up to it)
        self.n_shape_vertex = 0

    # ---- calibrated confidence reads (judge_use_conf) ------------------------------------
    def _p_conf(self, X, Y, decision=True):
        """line_probability at a cell, or None when the option / layer / value is unavailable."""
        if not self.USE_CONF:
            return None
        fn = getattr(self.node.map, 'line_probability', None)
        if not callable(fn):
            return None
        try:
            v = float(fn(X, Y))
        except (AttributeError, KeyError, TypeError, ValueError):
            return None
        if not math.isfinite(v):
            return None
        if decision:
            self.n_conf_look += 1
        return v

    def _line_state_at(self, X, Y):
        """line_state at a cell: -1 / 0 / 1 / nan. None when the map has no such function."""
        fn = getattr(self.node.map, 'line_state', None)
        if not callable(fn):
            return None
        try:
            return float(fn(X, Y))
        except (AttributeError, KeyError, TypeError, ValueError):
            return None

    def _has_noline_layer(self, X, Y):
        """True when line_state / empty_probability are present (not just the p_line layer)."""
        if not callable(getattr(self.node.map, 'line_state', None)):
            return False
        fn = getattr(self.node.map, 'empty_probability', None)
        if not callable(fn):
            return False
        try:
            return math.isfinite(float(fn(X, Y)))
        except (AttributeError, KeyError, TypeError, ValueError):
            return False

    # ---- (라) freeze guard ---------------------------------------------------------------
    def _paths_same(self, a, b):
        if len(a) != len(b):
            return False
        if not a:
            return True
        A, B = np.asarray(a, float), np.asarray(b, float)
        return bool(np.hypot(*(A - B).T).max() <= self.FREEZE_SAME)

    def _clock_s(self):
        try:
            return float(self.node.get_clock().now().nanoseconds) * 1e-9
        except Exception:
            return None

    def _freeze_guard_pre(self):
        """Run just before RulePlanner.replan_map: drop a start left behind the axle, and a path
        that has not moved while the robot drove (2.5's PP_official_r3 freeze)."""
        if not (self.USE_CONF and self.CONF_FREEZE) or self.node.t_point is not None:
            return
        node = self.node
        path = node.path
        travel = float(node.travel)
        dropped = 0
        while len(path) > 2:
            rx, _ = node.to_robot(*path[0])
            if rx >= self.FREEZE_BEHIND:
                break
            path.pop(0)
            dropped += 1
        if path and node.to_robot(*path[0])[0] < self.FREEZE_BEHIND:
            # even the two points the loop leaves are still behind the axle: drop the path
            node.path = []
            node.path_end = 'open'
            dropped = max(dropped, 1)
        if dropped:
            self.n_conf_freeze += 1
        if self._fz_snapshot is None or not self._paths_same(path, self._fz_snapshot):
            self._fz_frames = 0
            return
        t = self._clock_s()
        if t is not None and self._fz_t is not None:
            dt = t - self._fz_t
        else:
            self._fz_frames += 1
            dt = self._fz_frames * self.FREEZE_DT
        dtrav = travel - self._fz_travel
        if ((dt >= self.FREEZE_MAX_T and dtrav >= self.FREEZE_MIN_TRAVEL)
                or dtrav >= self.FREEZE_MAX_TRAVEL):
            # the lock/memory the brige left behind is not the robot's way: forget it and
            # let RulePlanner acquire the line from the robot again this frame
            node.path = []
            node.path_end = 'open'
            self._fz_snapshot = None
            self._fz_t = None
            self._fz_frames = 0
            self._fz_travel = travel
            self.n_conf_freeze += 1

    def _freeze_track(self):
        """Run after a finished replan: remember the path and when it first appeared."""
        if not (self.USE_CONF and self.CONF_FREEZE):
            return
        path = list(self.node.path)
        if self._fz_snapshot is None or not self._paths_same(path, self._fz_snapshot):
            self._fz_snapshot = path
            self._fz_t = self._clock_s()
            self._fz_frames = 0
            self._fz_travel = float(self.node.travel)

    # ---- 2.6 seam guard ------------------------------------------------------------------
    def _clean_join(self, pts, appended, h):
        """Drop link / trace points that would join the path end sideways or backwards.

        Walking the appended sequence from the joint, a point closer than JOIN_DUP to the last
        kept point is dropped (near duplicate) and so is one whose direction from it deviates
        more than 90 deg from the direction used so far (which starts at the path-end heading h).
        This removes the (2.978, 0.713) -> (2.986, 0.707) sideways seam a cone/bridge link left
        in PP_official_r3. Returns the filtered list (possibly empty)."""
        if not (self.USE_CONF and self.KINK_GUARD):
            return list(appended)
        ex, ey = pts[-1]
        cur = (ex, ey)
        ux, uy = math.cos(h), math.sin(h)
        out = []
        for q in appended:
            dx, dy = q[0] - cur[0], q[1] - cur[1]
            d = math.hypot(dx, dy)
            if d < self.JOIN_DUP:
                continue
            nx, ny = dx / d, dy / d
            if nx * ux + ny * uy < 0.0:
                continue
            out.append(q)
            cur, ux, uy = q, nx, ny
        return out

    def _clean_leading_kink(self, pts):
        """Remove a near-duplicate or a backward/sideways kink at the head of a stored path.

        RulePlanner's replan re-anchors the path at snap(lock[-1], 3 cm); when the lock end
        falls in a small map gap the snap jumps aside and the trace starts there, leaving a
        seam such as (2.978, 0.713) -> (2.986, 0.707) -> (2.974, 0.812). Because prune()
        measures the axle along the path, that seam stops the path head from ever passing the
        robot and the whole path freezes. Only the first KINK_AHEAD metres are touched, so a
        real sharp corner further on is kept for round_corners."""
        if not (self.USE_CONF and self.KINK_GUARD) or len(pts) < 3:
            return list(pts)
        p = [(float(q[0]), float(q[1])) for q in pts]
        out = [p[0]]
        acc = 0.0
        i = 1
        guard = 0
        while i < len(p) and guard <= 4 * len(p) + 8:
            guard += 1
            c, b = p[i], out[-1]
            d = math.hypot(c[0] - b[0], c[1] - b[1])
            if acc < self.KINK_AHEAD and i < len(p) - 1 and d < self.KINK_DUP:
                i += 1
                continue
            if len(out) >= 2 and acc < self.KINK_AHEAD:
                a = out[-2]
                v1x, v1y = b[0] - a[0], b[1] - a[1]
                v2x, v2y = c[0] - b[0], c[1] - b[1]
                if v1x * v2x + v1y * v2y < 0.0:
                    out.pop()               # b turns > 90 deg: drop the kink, retry from a
                    continue
            out.append(c)
            acc += d
            i += 1
        return out

    # ---- (가) cone search from the path end ----------------------------------------------
    def _conf_cone(self):
        """The path stops short while a line is just off its end heading (34 % of short paths).
        Walk a +-CONE_HALF cone 5-24 cm past the end, crossing at most CONE_SEEN_EMPTY of
        seen-but-empty ground, and link the best line (highest p_line, then closest angle)."""
        node = self.node
        pts = node.path
        if not (self.USE_CONF and self.CONF_CONE and node.path_end == 'open' and len(pts) >= 3):
            return False
        if path_len(pts) >= self.CONE_SHORT:
            return False
        ex, ey = pts[-1]
        k = max(0, len(pts) - 4)
        h = math.atan2(ey - pts[k][1], ex - pts[k][0])
        own = np.asarray(pts, float)
        best = None
        das = sorted(np.radians(np.arange(-30, 31, 7.5)), key=abs)
        for da in das:
            if abs(da) > self.CONE_HALF + 1e-9:
                continue
            c, s = math.cos(h + da), math.sin(h + da)
            seen_empty = 0.0
            d = self.CONE_MIN
            while d <= self.CONE_MAX + 1e-9:
                X, Y = ex + d * c, ey + d * s
                if node.map.hit(X, Y):
                    if np.min(np.hypot(own[:, 0] - X, own[:, 1] - Y)) < self.CONE_OWN:
                        d += self.CONE_STEP_D             # our own line (the path end itself)
                        continue
                    v = self._p_conf(X, Y)
                    if v is None:
                        break
                    a = node.map.snap(X, Y, 0.02)
                    if a is None:
                        break
                    ext, end = node.map.trace(a[0], a[1], h + da)
                    if path_len(ext) < self.CONE_MIN_TRACE and end != 't':
                        break
                    k2 = min(len(ext) - 1, 5)
                    h2 = math.atan2(ext[k2][1] - ext[0][1], ext[k2][0] - ext[0][0])
                    if abs(_wrap(h2 - h)) > self.CONE_ALIGN:
                        break
                    key = (v, -abs(da))
                    if best is None or key > best[0]:
                        best = (key, a, ext, end)
                    break
                if self._seen(X, Y):
                    seen_empty += self.CONE_STEP_D
                    if seen_empty > self.CONE_SEEN_EMPTY:
                        break
                d += self.CONE_STEP_D
        if best is None:
            return False
        _, a, ext, end = best
        dist = math.hypot(a[0] - ex, a[1] - ey)
        m = max(2, int(dist / 0.02))
        link = [(ex + (a[0] - ex) * t / m, ey + (a[1] - ey) * t / m) for t in range(1, m)]
        joined = self._clean_join(pts, link + list(ext), h)
        if not joined:
            return False                        # nothing forward: leave the path as it was
        node.path = list(pts) + joined
        node.path_end = end
        self.n_conf_cone += 1
        return True

    # ---- (다) crossing branch choice -----------------------------------------------------
    def _branch_score(self, pts, length):
        """(mean p_line, seen-empty cells) over the first `length` m, or None without p_line."""
        p = np.asarray(pts, float)
        if len(p) < 2:
            return None
        acc, vals, empty, n = 0.0, [], 0, 0
        for k in range(len(p)):
            if k:
                acc += math.hypot(p[k, 0] - p[k - 1, 0], p[k, 1] - p[k - 1, 1])
                if acc > length:
                    break
            v = self._p_conf(p[k, 0], p[k, 1])
            if v is None:
                return None
            vals.append(v)
            if self._seen(p[k, 0], p[k, 1]) and not self.node.map.hit(p[k, 0], p[k, 1]):
                empty += 1
            n += 1
        return (float(np.mean(vals)), empty) if vals else None

    def _branch_keep_current(self, straight, current):
        """True when the committed (current) branch is clearly better observed than straight."""
        sb = self._branch_score(straight, self.BRANCH_LEN)
        cb = self._branch_score(current, self.BRANCH_LEN)
        if sb is None or cb is None:
            return False
        if cb[0] >= sb[0] + self.BRANCH_MARGIN and cb[1] <= sb[1]:
            return True
        return cb[0] >= sb[0] and cb[1] + self.BRANCH_EMPTY <= sb[1]

    # ---- (나) hole / unseen ground bridge ------------------------------------------------
    def _conf_bridge(self):
        """Two line ends separated by a hole. Cross only line_state 0 (uncertain) or unseen
        (NaN) cells, never -1 (sure empty); directions must match; length capped. Without the
        no-line layer, only unseen (seen == 0) cells are crossed, never seen-empty ones."""
        node = self.node
        pts = node.path
        if not (self.USE_CONF and self.CONF_BRIDGE and node.path_end == 'open' and len(pts) >= 3):
            return False
        ex, ey = pts[-1]
        k = max(0, len(pts) - 5)
        h = math.atan2(ey - pts[k][1], ex - pts[k][0])
        own = np.asarray(pts, float)
        has_state = self._has_noline_layer(ex, ey)
        for da in sorted(np.radians(np.arange(-20, 21, 5)), key=abs):
            if abs(da) > self.CONF_BRIDGE_HALF + 1e-9:
                continue
            c, s = math.cos(h + da), math.sin(h + da)
            d = self.CONF_BRIDGE_STEP
            while d <= self.CONF_BRIDGE_MAX + 1e-9:
                X, Y = ex + d * c, ey + d * s
                if node.map.hit(X, Y):
                    if np.min(np.hypot(own[:, 0] - X, own[:, 1] - Y)) < self.CONF_BRIDGE_OWN:
                        d += self.CONF_BRIDGE_STEP         # our own line (the path end itself)
                        continue
                    if d < 0.04:
                        break
                    a = node.map.snap(X, Y, 0.02)
                    if a is None:
                        break
                    ext, end = node.map.trace(a[0], a[1], h + da)
                    if path_len(ext) < self.CONF_BRIDGE_MIN_TRACE and end != 't':
                        break
                    k2 = min(len(ext) - 1, 5)
                    h2 = math.atan2(ext[k2][1] - ext[0][1], ext[k2][0] - ext[0][0])
                    if abs(_wrap(h2 - h)) > self.CONF_BRIDGE_ALIGN:
                        break
                    dist = math.hypot(a[0] - ex, a[1] - ey)
                    if self.FIX_LINKS and dist > self.FIX_BRIDGE_MAX:
                        break                       # long leap, not a paint / map hole
                    m = max(2, int(dist / 0.02))
                    link = [(ex + (a[0] - ex) * t / m, ey + (a[1] - ey) * t / m) for t in range(1, m)]
                    joined = self._clean_join(pts, link + list(ext), h)
                    if not joined:
                        break                       # sideways seam: do not join here
                    node.path = list(pts) + joined
                    node.path_end = end
                    self.n_conf_bridge += 1
                    return True
                if has_state:
                    st = self._line_state_at(X, Y)
                    if st is not None and math.isfinite(st) and st < 0:
                        break                       # sure empty: never cross
                    if st is not None and not math.isfinite(st) and self._seen(X, Y):
                        break                       # NaN on seen ground: not a contract state
                elif self._seen(X, Y):
                    break                           # fallback: unseen only, never seen-empty
                d += self.CONF_BRIDGE_STEP
        return False

    # ---- local-path point confidence (p_line / line_state / seen) ------------------------
    def _conf_point(self, x, y, src):
        v = self._p_conf(x, y, decision=False)
        if v is None:
            return None
        self.n_conf_look += 1
        if src == lp.OBSERVED:
            return float(v) if v > 0.0 else 0.1     # restored / uncalibrated line cell
        st = self._line_state_at(x, y)
        if st is not None and math.isfinite(st):
            if st < 0:
                return 0.0                          # sure empty
            return 0.2 if st == 0 else 0.7
        if self._seen(x, y):
            return 0.0 if not self.node.map.hit(x, y) else float(v)
        return 0.1                                  # unseen guess

    # ---- local path for control ----------------------------------------------------------
    def _make_local_path_publisher(self):
        node = self.node
        if not self.LOCAL_PATH_ON or not hasattr(node, 'create_publisher'):
            return None
        try:
            from line_follower_interfaces.msg import LocalPath
        except ImportError:
            return None
        return node.create_publisher(LocalPath, self.LOCAL_PATH_TOPIC, 10)

    def replan(self):
        shaping = self.SHAPE_STRAIGHT or self.SHAPE_VERTEX
        if shaping:
            self._shape_restore()
        super().replan()
        if shaping:
            self._shape_apply()
        self.publish_local_path()

    # ---- straight gap link ('judge:gaplink') ---------------------------------------------------
    def _gap_link(self):
        """The open path ends on a straight and the line resumes GAP_MIN-GAP_MAX further, in line with
        it: join them (fill every 2 cm, then the trace from the resumed line). Only on a short path
        (<= GAP_NEAR ahead)."""
        node = self.node
        p = node.path
        if path_len(p) > self.GAP_NEAR:
            return False
        acc, k = 0.0, len(p) - 1
        while k > 0 and acc < self.GAP_BASE:
            acc += math.hypot(p[k][0] - p[k - 1][0], p[k][1] - p[k - 1][1])
            k -= 1
        if acc < self.GAP_BASE or len(p) - k < 4:
            return False
        seg = np.asarray(p[k:], float)
        c = seg.mean(axis=0)
        X = seg - c
        th = 0.5 * math.atan2(2.0 * float((X[:, 0] * X[:, 1]).sum()), float((X[:, 0] ** 2).sum() - (X[:, 1] ** 2).sum()))
        d = np.array([math.cos(th), math.sin(th)])
        if float(np.dot(seg[-1] - seg[0], d)) < 0.0:
            d = -d
        nrm = np.array([-d[1], d[0]])
        if float(np.abs(X @ nrm).max()) > self.GAP_STRAIGHT:
            return False
        E = np.asarray(p[-1], float)
        hit = None
        for dist in np.arange(self.GAP_MIN, self.GAP_MAX + 1e-9, 0.01):
            for lat in (0.0, -0.005, 0.005, -0.01, 0.01, -0.015, 0.015, -0.02, 0.02):
                q = E + dist * d + lat * nrm
                if abs(lat) <= self.GAP_LAT and node.map.hit(q[0], q[1]):
                    hit = (dist, q)
                    break
            if hit is not None:
                break
        if hit is None:
            return False
        for dist in np.arange(0.0, hit[0] + 0.031, 0.02):
            for lat in self.GAP_SIDE:
                for sg in (1.0, -1.0):
                    q = E + dist * d + sg * lat * nrm
                    if node.map.hit(q[0], q[1]):
                        return False            # a side arm at the gap: a junction, not a paint gap
        st = node.map.snap(hit[1][0], hit[1][1], 0.015) or (float(hit[1][0]), float(hit[1][1]))
        pts2, end2 = node.map.trace(st[0], st[1], math.atan2(d[1], d[0]))
        if path_len(pts2) < self.GAP_MIN_TRACE and end2 != 't':
            return False
        q2 = np.asarray(pts2, float)
        L = np.r_[0.0, np.cumsum(np.hypot(*np.diff(q2, axis=0).T))]
        first = q2[L <= 0.10]
        if len(first) < 3:
            return False
        c2 = first.mean(axis=0)
        Y = first - c2
        th2 = 0.5 * math.atan2(2.0 * float((Y[:, 0] * Y[:, 1]).sum()), float((Y[:, 0] ** 2).sum() - (Y[:, 1] ** 2).sum()))
        d2 = np.array([math.cos(th2), math.sin(th2)])
        if abs(float(np.dot(d2, nrm))) > math.sin(self.GAP_ALIGN):
            return False
        if abs(float(np.dot(q2[0] - c, nrm))) > self.GAP_LAT:
            return False
        gap = float(np.hypot(*(q2[0] - E)))
        m = int(gap / 0.02 + 0.5)
        fill = [(float(E[0] + (q2[0][0] - E[0]) * i / m), float(E[1] + (q2[0][1] - E[1]) * i / m)) for i in range(1, m)]
        node.path = list(p) + fill + [(float(x), float(y)) for x, y in pts2]
        node.path_end = end2
        return True

    # ---- output shaping ('judge:straight' / 'judge:vertex', planning/shape.py) -------------------
    def prune(self):
        node = self.node
        if self._sh_out is not None and node.path is self._sh_out and self._sh_raw is not None:
            # between replans (in-process control): prune the raw path at the same pose too
            out, node.path = node.path, self._sh_raw
            super().prune()
            self._sh_raw, node.path = node.path, out
        super().prune()

    def _shape_restore(self):
        """Before a replan: give the planner back its raw path (unless someone replaced node.path)."""
        node = self.node
        if self._sh_out is not None and node.path is self._sh_out:
            node.path = self._sh_raw if self._sh_raw is not None else []
        else:
            self._sh_mem = None
        self._sh_raw = self._sh_out = None

    def _shape_apply(self):
        """After a replan: keep the raw path, hand out the shaped copy as node.path."""
        from .shape import shape_path
        node = self.node
        raw = node.path
        cfg = dict(straight=self.SHAPE_STRAIGHT, vertex=self.SHAPE_VERTEX, eps=self.SHAPE_EPS,
                   min_len=self.SHAPE_MIN_LEN, tol=self.SHAPE_TOL, tol_mean=self.SHAPE_TOL_MEAN,
                   jog=self.SHAPE_JOG, head=self.SHAPE_HEAD, vtol=math.radians(self.SHAPE_VTOL), vgap=self.SHAPE_VGAP,
                   vreach=self.SHAPE_VREACH, trim=self.SHAPE_TRIM, step=0.02)
        out, self._sh_mem = shape_path(raw, cfg, node.pose, self._sh_mem)
        if self._sh_mem:
            self.n_shape_vertex += 1
        self._sh_raw = raw
        self._sh_out = list(out)
        node.path = self._sh_out

    def publish_local_path(self):
        """Local path for control (planning/local_path.py) on LOCAL_PATH_TOPIC, robot frame."""
        node = self.node
        self.local_pub_kind = 'off'
        self.local_pub_stamp = None
        self.local_pub_age = 0.0
        self.local_pub_n = 0
        if not self.LOCAL_PATH_ON or node.pose is None:
            self.last_local = None
            return

        def par(name, default):
            try:
                return float(node.get_parameter(name).value)
            except Exception:
                return default

        now_obj, now_s = self._clock_now()
        if len(node.path) >= 2:
            pc = None
            if (self.USE_CONF and self.CONF_LOCAL
                    and self._p_conf(node.path[0][0], node.path[0][1], decision=False) is not None):
                pc = self._conf_point
            self.last_local = lp.build(node.path, node.path_end, self._near_line(node.path, 0.015),
                                       predict_len=self.PREDICT_LEN, v_max=par('v_max', 0.25),
                                       v_min=par('v_min', 0.06), a_lat=par('a_lat', 0.25),
                                       a_dec=par('a_dec', 0.3),
                                       seen_empty=self._empty_seen if self.PREDICT_SEEN_CUT else None,
                                       point_conf=pc,
                                       pred_conf=(lambda x, y: 0.1) if pc is not None else None)
            fields = self._local_fields(self.last_local)
            stamp_msg, valid_msg = self._message_times(now_obj)
            self._hold = {'stamp': now_s, 'fields': fields, 'local': self.last_local,
                          'stamp_msg': stamp_msg, 'valid_msg': valid_msg}
            self._publish_fields(fields, stamp_msg, valid_msg)
            self._pub_record('normal', now_s, 0.0, len(fields['points']))
            return

        # ---- fewer than 2 path points -----------------------------------------------------
        if self.HOLD_LAST_PATH_S is None:
            # fc4063af: publish nothing at all
            self.last_local = None
            self._hold = None
            return
        h = self._hold
        if h is not None and h['stamp'] is not None and now_s is not None \
                and now_s - h['stamp'] <= self.HOLD_LAST_PATH_S:
            # re-send the last path with its ORIGINAL stamp: age keeps growing, no fake freshness
            self.last_local = h['local']
            self._publish_fields(h['fields'], h['stamp_msg'], h['valid_msg'])
            self._pub_record('hold', h['stamp'], now_s - h['stamp'], len(h['fields']['points']))
            return
        # held long enough (or never had a path): explicit "no path", same message type
        self.last_local = None
        self._hold = None
        stamp_msg, valid_msg = self._message_times(now_obj)
        # speed belongs to control (owner, 2026-12-04): the empty path carries no stop request of
        # ours, only the neutral value an unrestricted path gets (v_max); control decides what to do
        self._publish_fields({'points': [], 'target': (0.0, 0.0, 0.0),
                              'speed_limit': par('v_max', 0.25),
                              'mode': lp.MEMORY_TRACKING}, stamp_msg, valid_msg)
        self._pub_record('empty', now_s, 0.0, 0)

    def _clock_now(self):
        """(rclpy Time-like object, seconds) from the node clock, or (None, None) offline."""
        try:
            t = self.node.get_clock().now()
            return t, t.nanoseconds * 1e-9
        except Exception:
            return None, None

    def _message_times(self, now_obj):
        """(header stamp, valid_until) ROS messages for now_obj; (None, None) without rclpy.

        self.LOCAL_VALID (not the class constant) so 'judge:local_valid=...' overrides the
        valid_until horizon as well as the nominal replan period."""
        if now_obj is None:
            return None, None
        try:
            from rclpy.duration import Duration
            return now_obj.to_msg(), (now_obj + Duration(seconds=self.LOCAL_VALID)).to_msg()
        except Exception:
            return None, None

    def _local_fields(self, local):
        """LocalPath fields in the robot frame, built once so a hold can resend them unchanged."""
        node = self.node
        points, acc, target, prev = [], 0.0, None, None
        for x, y, src, conf in local['points']:
            rx, ry = node.to_robot(x, y)
            points.append((float(rx), float(ry), int(src), float(conf)))
            if prev is not None:
                acc += math.hypot(rx - prev[0], ry - prev[1])
                if target is None and acc >= self.LOCAL_TARGET:
                    target = (rx, ry, math.atan2(ry - prev[1], rx - prev[0]))
            prev = (rx, ry)
        if target is None:
            target = (prev[0], prev[1], 0.0) if prev is not None else (0.0, 0.0, 0.0)
        return {'points': points, 'target': target,
                'speed_limit': float(local['speed_limit']), 'mode': int(lp.mode(local))}

    def _publish_fields(self, fields, stamp_msg=None, valid_msg=None):
        if self._lp_pub is None:
            return
        from line_follower_interfaces.msg import LocalPath, PathPoint
        msg = LocalPath()
        if stamp_msg is not None:
            msg.header.stamp = stamp_msg
        if valid_msg is not None:
            msg.valid_until = valid_msg
        msg.header.frame_id = 'base_link'
        for rx, ry, src, conf in fields['points']:
            q = PathPoint()
            q.x, q.y, q.source = float(rx), float(ry), int(src)
            q.confidence, q.uncertainty = float(conf), float(1.0 - conf)
            msg.points.append(q)
        msg.target_point.x, msg.target_point.y = float(fields['target'][0]), float(fields['target'][1])
        msg.target_heading = float(fields['target'][2])
        msg.speed_limit = float(fields['speed_limit'])
        msg.mode.value = int(fields['mode'])
        self._lp_pub.publish(msg)

    def _pub_record(self, kind, stamp, age, n):
        self.local_pub_kind = kind
        self.local_pub_stamp = stamp
        self.local_pub_age = age
        self.local_pub_n = n

    def _near_line(self, pts, radius):
        """Per point: a map line cell within `radius` (one array lookup for the whole path)."""
        m = self.node.map
        p = np.asarray(pts, float)
        r = max(1, int(round(radius / RES)))
        i = np.rint(p[:, 1] / RES).astype(np.int64) + C0
        j = np.rint(p[:, 0] / RES).astype(np.int64) + C0
        ok = (i >= r) & (j >= r) & (i < SIZE - r) & (j < SIZE - r)
        off = np.arange(-r, r + 1)
        ii = np.clip(i, r, SIZE - r - 1)[:, None, None] + off[None, :, None]
        jj = np.clip(j, r, SIZE - r - 1)[:, None, None] + off[None, None, :]
        layer = m._plan if getattr(m, '_plan', None) is not None else m.grid
        near = (layer[ii, jj] > 0).any(axis=(1, 2))
        if m.restored is not None:
            near |= (m.restored[ii, jj] > 0).any(axis=(1, 2))
        return (near & ok).tolist()

    # ---- map reads (read only) ----------------------------------------------------------
    def _cell(self, X, Y):
        i = int(round(Y / RES)) + C0
        j = int(round(X / RES)) + C0
        return (i, j) if 0 <= i < SIZE and 0 <= j < SIZE else None

    def _hits(self, xs, ys):
        """map.hit() for many points in one array lookup (same layer and restored layer)."""
        m = self.node.map
        i = np.rint(np.asarray(ys, float) / RES).astype(np.int64) + C0
        j = np.rint(np.asarray(xs, float) / RES).astype(np.int64) + C0
        ok = (i >= 0) & (i < SIZE) & (j >= 0) & (j < SIZE)
        ic, jc = np.where(ok, i, 0), np.where(ok, j, 0)
        layer = m._plan if getattr(m, '_plan', None) is not None else m.grid
        out = layer[ic, jc] > 0
        if m.restored is not None:
            out |= m.restored[ic, jc] > 0
        return out & ok

    def _seen(self, X, Y):
        c = self._cell(X, Y)
        return c is not None and self.node.map.seen[c] > 0

    def _empty_seen(self, X, Y):
        """Observed ground with no line (the camera looked here and saw nothing)."""
        return self._seen(X, Y) and not self.node.map.hit(X, Y)

    def _arm(self, X, Y, a):
        """Length of the line from (X, Y) in direction a, jumping paint gaps up to T_ARM_GAP,
        and whether its end was observed (3-9 cm past the end: no line, mostly seen)."""
        hit = self.node.map.hit
        last, miss, d = 0.0, 0, 0.0
        c, s = math.cos(a), math.sin(a)
        while d < 0.40:
            d += 0.01
            if hit(X + d * c, Y + d * s):
                last, miss = d, 0
            else:
                miss += 1
                if miss * 0.01 > self.T_ARM_GAP:
                    break
        seen = 0
        for e in (0.03, 0.05, 0.07, 0.09):
            Xe, Ye = X + (last + e) * c, Y + (last + e) * s
            if hit(Xe, Ye):
                return last, False
            seen += self._seen(Xe, Ye)
        return last, seen >= self.T_CLOSE_SEEN

    def _continues_beside(self, X, Y, a, length):
        """Line found (within ±T_BESIDE_LAT across) on most steps 3-25 cm past an arm end."""
        hit = self.node.map.hit
        c, s = math.cos(a), math.sin(a)
        steps = np.arange(length + 0.03, length + 0.25 + 1e-9, 0.02)
        lat = np.arange(-self.T_BESIDE_LAT, self.T_BESIDE_LAT + 1e-9, 0.01)
        found = 0
        for d in steps:
            px, py = X + d * c, Y + d * s
            if any(hit(px - o * s, py + o * c) for o in lat):
                found += 1
        return found >= 0.5 * len(steps)

    def _continues_cone(self, X, Y, a, length):
        """Line found in a +-45 deg cone 4-20 cm past an arm end at >= 3 distances: the 'arm'
        is the start of a curve (a loop corner's arc ending the path looked like a short bar)."""
        ds = np.arange(length + 0.04, length + 0.20 + 1e-9, 0.02)
        angs = a + np.radians(np.arange(-45, 46, 15))
        ex, ey = X + length * math.cos(a), Y + length * math.sin(a)
        r = ds - length
        h = self._hits(ex + r[:, None] * np.cos(angs)[None, :], ey + r[:, None] * np.sin(angs)[None, :])
        return int(h.any(axis=1).sum()) >= 3

    def _thickness(self, X, Y, h):
        """Longest run of line cells through (X, Y) along h, within ±6 cm [m]."""
        hit = self.node.map.hit
        c, s = math.cos(h), math.sin(h)
        run = best = 0
        for k in range(-12, 13):
            d = 0.005 * k
            if hit(X + d * c, Y + d * s):
                run += 1
                best = max(best, run)
            else:
                run = 0
        return best * 0.005

    # ---- remembered path the map now contradicts -------------------------------------------
    def contradicted(self, pts):
        """Index where the path runs >= MEMORY_EMPTY over ground the camera has seen with no
        line within 1.5 cm (e.g. a shadow blob drawn once, erased since), skipping the first
        10 cm; or None. Vectorised: one lookup for the whole path."""
        m = self.node.map
        p = np.asarray(pts, float)
        seg = np.hypot(*np.diff(p, axis=0).T)
        acc = np.concatenate(([0.0], np.cumsum(seg)))
        i = np.rint(p[:, 1] / RES).astype(np.int64) + C0
        j = np.rint(p[:, 0] / RES).astype(np.int64) + C0
        r = int(round(self.MEMORY_TOL / RES))          # line within MEMORY_TOL: still that line
        ok = (i >= r) & (j >= r) & (i < SIZE - r) & (j < SIZE - r)
        layer = m._plan if getattr(m, '_plan', None) is not None else m.grid
        off = np.arange(-r, r + 1)
        ii = np.clip(i, r, SIZE - r - 1)[:, None, None] + off[None, :, None]
        jj = np.clip(j, r, SIZE - r - 1)[:, None, None] + off[None, None, :]
        near = (layer[ii, jj] > 0).any(axis=(1, 2))
        if m.restored is not None:
            near |= (m.restored[ii, jj] > 0).any(axis=(1, 2))
        bad = ok & (m.seen[np.clip(i, 0, SIZE - 1), np.clip(j, 0, SIZE - 1)] > 0) & ~near & (acc >= 0.10) \
            & (acc <= self.MEMORY_AHEAD)
        need = max(1, int(round(self.MEMORY_EMPTY / 0.02)))
        run = 0
        for k in np.nonzero(bad)[0] if bad.any() else ():
            run = run + 1 if run and bad[k - 1] else 1
            if run >= need:
                return int(k - run + 1)
        return None

    def retrace(self, k):
        """Drop the path from index k and trace the map again from the last good point."""
        self._reacquiring = True
        node = self.node
        good = node.path[:k]
        if len(good) >= 3:
            a = node.map.snap(*good[-1], 0.03)
            if a is not None:
                h = math.atan2(good[-1][1] - good[-3][1], good[-1][0] - good[-3][0])
                pts, end = node.map.trace(a[0], a[1], h)
                node.path, node.path_end = good[:-1] + pts, end
                return
        node.path, node.path_end = good, 'open'

    # ---- re-acquire the line: corner-shaped link -------------------------------------------
    def _has_committed_path(self):
        """True when node.path still holds the ~8 cm lock RulePlanner anchors from.

        Same test as rule.py:106-112, so it is exactly the condition under which replan_map
        takes the anchor branch instead of acquire() and can only call acquire() from its
        short-open fallback (rule.py:132-135)."""
        pts = self.node.path
        acc = 0.0
        for i, p in enumerate(pts):
            if i:
                acc += math.hypot(p[0] - pts[i - 1][0], p[1] - pts[i - 1][1])
            if acc >= 0.08:
                break
        return len(pts) >= 3 and acc >= 0.04

    def acquire(self, x0=0.0):
        """RulePlanner.acquire links the robot to the line found ahead with a straight chord. When
        that line runs across the robot's heading (a corner whose vertex is still in the blind
        zone), the chord cuts the corner; link along the heading to the corner, then along the
        line, rounded with radius LINK_R."""
        # A genuine re-acquire is one made with no committed path to anchor from (path lost /
        # too short). RulePlanner.replan_map also calls acquire(X_NEAR) while a committed path
        # exists (its short-open fallback, rule.py:132-135); that is normal tracking, not a
        # re-acquire, so it must not arm the P-08 guard.
        if not self._has_committed_path():
            self._reacquiring = True
        link, anchor = super().acquire(x0)
        if anchor is None or not self.CORNER_LINK:
            return link, anchor
        node = self.node
        ax, ay = node.to_robot(*anchor)
        if ax < 0.03:
            return link, anchor
        # direction of the line at the anchor, away from the robot
        pts, _ = node.map.trace(anchor[0], anchor[1], node.pose[2] + math.atan2(ay, ax), 0.12)
        if len(pts) < 4:
            return link, anchor
        q = [node.to_robot(*p) for p in pts]
        h1 = math.atan2(q[-1][1] - q[0][1], q[-1][0] - q[0][0])       # robot frame
        if abs(_wrap(h1)) < self.LINK_TURN or abs(_wrap(h1)) > math.radians(135):
            return link, anchor
        # corner = where the heading ray (y = 0) meets the line through the anchor along h1
        if abs(math.sin(h1)) < 1e-3:
            return link, anchor
        t = -ay / math.sin(h1)                       # anchor + t * dir(h1) has y = 0
        cx = ax + t * math.cos(h1)
        if not (0.02 <= cx <= self.LINK_MAX) or t > 0.02:
            return link, anchor                       # the corner must lie behind the anchor
        r = min(self.LINK_R, 0.5 * cx, 0.5 * -t)
        # straight to the start of the rounding, arc, then along the line to the anchor
        turn = _wrap(h1)
        seg = []
        n1 = max(1, int((cx - r) / 0.02))
        seg += [((cx - r) * i / n1, 0.0) for i in range(1, n1 + 1)]
        k = max(2, int(abs(turn) * r / 0.02))
        sgn = 1.0 if turn > 0 else -1.0
        for i in range(1, k + 1):
            a = turn * i / k
            seg.append((cx - r + r * math.sin(abs(a)), sgn * r * (1 - math.cos(a))))
        ex, ey = seg[-1]
        dist = math.hypot(ax - ex, ay - ey)
        n2 = max(1, int(dist / 0.02))
        seg += [(ex + (ax - ex) * i / n2, ey + (ay - ey) * i / n2) for i in range(1, n2)]
        self.n_corner += 1
        return [node.to_odom(x, y) for x, y in seg], anchor

    # ---- crossings: straight through ------------------------------------------------------
    def straight_through(self, pts):
        """The path turns sharply at a crossing whose straight arm the map now shows: trace
        again from the turn going straight (track rule: crossings are passed straight). A path
        committed to the side arm before the straight arm was seen stays there otherwise.
        The straight arm may have a paint / map gap right after the crossing bar."""
        node = self.node
        hit = node.map.hit
        p = np.asarray(pts, float)
        seg = np.hypot(*np.diff(p, axis=0).T)
        acc = np.concatenate(([0.0], np.cumsum(seg)))
        n = len(p) - 1
        for i in range(1 if self.CROSS_AT_ROBOT else 3, n - 3):
            if acc[i] > self.CROSS_AHEAD:
                break
            # incoming heading from well before the turn (the last points already bend);
            # right at the robot the robot's own heading
            j = max(0, i - 6)
            if i - 2 > j:
                a_pt, b_pt = p[j], p[i - 2]
            elif i >= 3:
                a_pt, b_pt = p[j], p[i]
            else:
                a_pt = b_pt = None
            if a_pt is None:
                h_in = node.pose[2]
            else:
                # repeated points (the kept lock can hold copies) give no heading: reach further
                # back for a point >= 4 cm away; none -> no approach to judge
                jj = j
                while jj > 0 and math.hypot(b_pt[0] - p[jj][0], b_pt[1] - p[jj][1]) < 0.04:
                    jj -= 1
                a_pt = p[jj]
                if math.hypot(b_pt[0] - a_pt[0], b_pt[1] - a_pt[1]) < 0.04:
                    continue
                h_in = math.atan2(b_pt[1] - a_pt[1], b_pt[0] - a_pt[0])
            if math.hypot(p[i + 3][0] - p[i][0], p[i + 3][1] - p[i][1]) < 0.01:
                continue                            # repeated points: no outgoing heading
            h_out = math.atan2(p[i + 3][1] - p[i][1], p[i + 3][0] - p[i][0])
            if abs(_wrap(h_out - h_in)) < self.CROSS_TURN:
                continue
            # a crossing turn is a sharp bend off a straight approach; on a small circle (loop
            # corner, r 8-12 cm) the path bends all the time and the 'straight on' is elsewhere
            if not self._straight_before(p, i, h_in):
                continue
            # ... and the approach is where the robot is going (leftover points of a loop exit
            # pointing back made a 'reversal' that sent the path into the loop again)
            if abs(_wrap(h_in - node.pose[2])) > self.CROSS_HEADING:
                continue
            # the turn: does the line also go on straight, beyond the crossing bar?
            X, Y = p[i]
            c, s_ = math.cos(h_in), math.sin(h_in)
            # a crossing (+) has the cross line on BOTH sides of the turn; a fork / loop-corner
            # entry (the line leaves to one side, tangentially) does not
            # (a path folding back on itself, > 135 deg, is never right: no cross line needed)
            turn = _wrap(h_out - h_in)
            if abs(turn) < math.radians(135) and not self._cross_both_sides(X, Y, c, s_, 1 if turn > 0 else -1):
                continue
            # 'judge:right': a right turn at a 3-way junction stays; only a real crossing (a square
            # line on the left of the turn as well) is passed straight
            if self.PREFER_RIGHT and turn < 0 and not self._cross_both_sides(X, Y, c, s_, 1):
                continue
            # the straight arm starts again within CROSS_GAP (paint / map gap at the bar) and then
            # runs on solid: >= 80 % of the next 14 cm (a collinear line further away is another
            # part of the track, not the far side of this crossing)
            ds = np.arange(0.04, self.CROSS_GAP + 0.14 + 1e-9, 0.02)
            lat = np.asarray(self.CROSS_LAT, float)
            on = self._hits(X + ds[:, None] * c - lat[None, :] * s_,
                            Y + ds[:, None] * s_ + lat[None, :] * c).any(axis=1).tolist()
            k = next((k for k, v in enumerate(on) if v and 0.06 <= ds[k] <= self.CROSS_GAP), None)
            if k is None:
                continue
            rest = on[k:k + 8]
            if len(rest) < 8 or sum(rest) < 0.8 * len(rest):
                continue
            a = node.map.snap(X + ds[k] * c, Y + ds[k] * s_, 0.045)
            if a is not None and self._thickness(a[0], a[1], h_in + math.pi / 2) > self.CROSS_THICK_MAX:
                continue                            # a blob (shadow), not a painted line
            if a is None:
                continue
            ext, end = node.map.trace(a[0], a[1], h_in)
            if path_len(ext) < 0.15 and end != 't':
                continue
            if self.USE_CONF and self.CONF_BRANCH and self._branch_keep_current(ext, pts[i:]):
                # the committed turn is clearly better observed than the straight arm
                self.n_conf_branch += 1
                continue
            gap = math.hypot(a[0] - X, a[1] - Y)
            m = max(1, int(gap / 0.02))
            link = [(X + (a[0] - X) * t / m, Y + (a[1] - Y) * t / m) for t in range(1, m)]
            node.path = [tuple(q) for q in pts[:i + 1]] + link + ext
            node.path_end = end
            return True
        return False

    def _straight_before(self, p, i, h_in):
        """The CROSS_STRAIGHT_LEN of path before index i runs straight (within CROSS_STRAIGHT);
        right at the robot the robot's heading stands in for it."""
        need = int(round(self.CROSS_STRAIGHT_LEN / 0.02))
        if i - 1 < need:
            return abs(_wrap(self.node.pose[2] - h_in)) < self.CROSS_STRAIGHT if i < 3 else \
                abs(_wrap(math.atan2(p[i - 1][1] - p[0][1], p[i - 1][0] - p[0][0]) - self.node.pose[2])) \
                < self.CROSS_STRAIGHT
        j = i - 1 - need
        h_a = math.atan2(p[j + 2][1] - p[j][1], p[j + 2][0] - p[j][0])
        h_b = math.atan2(p[i - 1][1] - p[i - 3][1], p[i - 1][0] - p[i - 3][0])
        return abs(_wrap(h_b - h_a)) < self.CROSS_STRAIGHT

    def _cross_both_sides(self, X, Y, c, s_, side):
        """The path turned (side +1 left / -1 right) onto a STRAIGHT line square across the
        heading at the turn: >= 6 of 7 samples 4-16 cm to that side within ±1 cm of one line
        (offset up to ±3 cm along the heading). A crossing or square side branch. A loop-corner
        entry leaves on a small arc (r 8-12 cm), which bends away from any such line."""
        nx, ny = -s_ * side, c * side
        ds = np.arange(0.04, 0.16 + 1e-9, 0.02)                 # along the side normal
        os_ = np.array([-0.03, -0.02, -0.01, 0.0, 0.01, 0.02, 0.03])  # line offset along heading
        es = np.array([-0.01, 0.0, 0.01])                        # tolerance across that line
        o = (os_[:, None, None] + es[None, None, :])             # (O, 1, E)
        d = ds[None, :, None]                                    # (1, D, 1)
        h = self._hits(X + d * nx + o * c, Y + d * ny + o * s_)  # (O, D, E)
        n = h.any(axis=2).sum(axis=1)                            # samples on the line, per offset
        return bool((n >= len(ds) - 1).any())

    # ---- short open path: bridge to a mapped line just past a blind corner -----------------
    def bridge_open(self):
        """The path stops (< BRIDGE_SHORT) at a corner whose vertex is in the blind zone while
        the line after the corner was mapped earlier from afar: find that line in a +-100 deg
        fan 6-25 cm past the path end and join it with a curve tangent to both."""
        node = self.node
        pts = node.path
        if path_len(pts) >= self.BRIDGE_SHORT:
            return
        ex, ey = pts[-1]
        k = max(0, len(pts) - 4)
        h = math.atan2(ey - pts[k][1], ex - pts[k][0])
        own = np.asarray(pts, float)
        best = None
        for da in sorted(np.radians(np.arange(-100, 101, 10)), key=abs):
            for d in np.arange(0.06, 0.25 + 1e-9, 0.02):
                X, Y = ex + d * math.cos(h + da), ey + d * math.sin(h + da)
                if not node.map.hit(X, Y):
                    continue
                if np.min(np.hypot(own[:, 0] - X, own[:, 1] - Y)) < 0.04:
                    break                           # our own line, not a new one
                a = node.map.snap(X, Y, 0.02)
                if a is None:
                    break
                ext, end = node.map.trace(a[0], a[1], h + da)
                if path_len(ext) >= self.BRIDGE_MIN_TRACE or end == 't':
                    best = (a, ext, end)
                break
            if best is not None:
                break
        if best is None:
            return
        a, ext, end = best
        # quadratic curve: from the path end along its heading, into the found line
        k2 = min(len(ext) - 1, 4)
        h2 = math.atan2(ext[k2][1] - ext[0][1], ext[k2][0] - ext[0][0])
        dist = math.hypot(a[0] - ex, a[1] - ey)
        c1 = (ex + 0.5 * dist * math.cos(h), ey + 0.5 * dist * math.sin(h))
        c2 = (a[0] - 0.5 * dist * math.cos(h2), a[1] - 0.5 * dist * math.sin(h2))
        ctrl = ((c1[0] + c2[0]) / 2, (c1[1] + c2[1]) / 2)
        m = max(2, int(dist / 0.02))
        link = []
        for i in range(1, m):
            u = i / m
            link.append(((1 - u) ** 2 * ex + 2 * u * (1 - u) * ctrl[0] + u * u * a[0],
                         (1 - u) ** 2 * ey + 2 * u * (1 - u) * ctrl[1] + u * u * a[1]))
        node.path = list(pts) + link + list(ext)
        node.path_end = end
        self.n_bridge += 1

    # ---- path stops at ground never seen, the line resumes beyond: join -----------------------
    def link_unseen(self):
        """The path ends ('open') where the camera has not looked (map seen = 0: the blind zone,
        past a hill crest, outside the view) and a mapped line resumes beyond that ground in the
        same direction. Walk a +-LINK_FAN fan from the path end: every step must be unseen
        ground (at most LINK_SEEN_MAX seen-but-empty, which would be a real gap or end) until a
        line cell; that line must run on the same way (LINK_ALIGN) for LINK_MIN_TRACE, and not
        be our own path. Join with a curve tangent to both. Returns True when it joined."""
        node = self.node
        pts = node.path
        ex, ey = pts[-1]
        k = max(0, len(pts) - 5)
        h = math.atan2(ey - pts[k][1], ex - pts[k][0])
        own = np.asarray(pts, float)
        # all rays at once: angle-major grid of points 3 .. LINK_REACH m past the end
        das = np.array(sorted(np.radians(np.arange(-30, 31, 6)), key=abs))
        das = das[np.abs(das) <= self.LINK_FAN + 1e-9]
        ds = np.arange(0.03, self.LINK_REACH + 1e-9, 0.01)
        X = ex + ds[None, :] * np.cos(h + das)[:, None]
        Y = ey + ds[None, :] * np.sin(h + das)[:, None]
        near = np.asarray(self._near_line(np.column_stack((X.ravel(), Y.ravel())), 0.015)).reshape(X.shape)
        i = np.rint(Y / RES).astype(np.int64) + C0
        j = np.rint(X / RES).astype(np.int64) + C0
        ok = (i >= 0) & (i < SIZE) & (j >= 0) & (j < SIZE)
        seen = np.zeros(X.shape, bool)
        seen[ok] = node.map.seen[i[ok], j[ok]] > 0
        seen_empty = np.cumsum(seen & ~near, axis=1) * 0.01      # seen-but-empty so far along the ray
        # looking past the stub is for a path end inside the blind zone only (LINK_STUB_BLIND)
        stub_ok = self.LINK_STUB_BLIND and node.to_robot(ex, ey)[0] < vision.X_NEAR
        for r in range(len(das)):
            # leading run of line cells = the tail of the stub the path ends on (within the 1.5 cm
            # near radius of the end). Without stub_ok the ray is dropped as before (first line
            # cell too close); with it the search goes on past the stub.
            lead = int(np.argmin(near[r])) if not near[r].all() else len(ds)
            if lead and not stub_ok:
                continue
            first = np.nonzero(near[r, lead:])[0]
            if not len(first):
                continue
            q = lead + int(first[0])
            if ds[q] < 0.05 or (q > 0 and seen_empty[r, q - 1] > self.LINK_SEEN_MAX):
                continue                            # too close, or looked there and saw no line
            found = node.map.snap(X[r, q], Y[r, q], 0.02) or (X[r, q], Y[r, q])
            if np.min(np.hypot(own[:, 0] - found[0], own[:, 1] - found[1])) < 0.05:
                continue                            # our own path again
            a = node.map.snap(found[0], found[1], 0.02)
            if a is None:
                continue
            if lead and node.to_robot(*a)[0] > vision.X_NEAR + self.LINK_STUB_RESUME:
                continue                            # resumes well inside the view: not the blind zone
            ext, end = node.map.trace(a[0], a[1], h)
            if len(ext) < 3 or (end != 't' and path_len(ext) < self.LINK_MIN_TRACE):
                continue
            k2 = min(len(ext) - 1, 5)
            h2 = math.atan2(ext[k2][1] - ext[0][1], ext[k2][0] - ext[0][0])
            if abs(_wrap(h2 - h)) > self.LINK_ALIGN:
                continue                            # a side line, not the continuation
            dist = math.hypot(a[0] - ex, a[1] - ey)
            c1 = (ex + 0.5 * dist * math.cos(h), ey + 0.5 * dist * math.sin(h))
            c2 = (a[0] - 0.5 * dist * math.cos(h2), a[1] - 0.5 * dist * math.sin(h2))
            ctrl = ((c1[0] + c2[0]) / 2, (c1[1] + c2[1]) / 2)
            m = max(2, int(dist / 0.02))
            link = [((1 - u) ** 2 * ex + 2 * u * (1 - u) * ctrl[0] + u * u * a[0],
                     (1 - u) ** 2 * ey + 2 * u * (1 - u) * ctrl[1] + u * u * a[1])
                    for u in (i / m for i in range(1, m))]
            node.path = list(pts) + link + list(ext)
            node.path_end = end
            return True
        return False

    # ---- path runs out into ground not seen yet: keep going -------------------------------
    def coast(self):
        """The path ends after < COAST_MIN where the camera has not looked yet (map state 0,
        e.g. the blind zone right after a corner): extend it COAST_LEN along its last heading,
        so the robot drives on into view instead of stopping at the path end."""
        node = self.node
        pts = node.path
        if path_len(pts) >= self.COAST_MIN:
            return
        ex, ey = pts[-1]
        k = max(0, len(pts) - 4)
        h = math.atan2(ey - pts[k][1], ex - pts[k][0])
        c, s = math.cos(h), math.sin(h)
        ahead = [(ex + d * c, ey + d * s) for d in np.arange(0.02, self.COAST_LEN + 1e-9, 0.02)]
        if sum(self._seen(x, y) for x, y in ahead[:4]) >= 2:
            return                                  # looked there and saw no line: a real end
        node.path = list(pts) + ahead
        node.n_restored = len(ahead)     # a fresh guess every frame: RulePlanner.replan drops it next time
        self.n_coast += 1

    # ---- dead end -> straight on through the blind hole ------------------------------------
    def dead_end(self, pts):
        """The path stops where the camera looked and saw no line (path_state 1, a real end),
        not where it has not looked yet (state 0, keep going)."""
        ex, ey = pts[-1]
        k = max(0, len(pts) - 4)
        h = math.atan2(ey - pts[k][1], ex - pts[k][0])
        if path_len(pts) > self.DEAD_MAX_LEN:
            return False
        # only a side branch: the path bends away from the robot's heading soon after the robot
        # (going straight or around a corner the robot is already turning with, it is not)
        node = self.node
        acc, k = 0.0, 0
        while k + 1 < len(pts) and acc < 0.15:
            acc += math.hypot(pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1])
            k += 1
        hb = math.atan2(pts[k][1] - pts[0][1], pts[k][0] - pts[0][0])
        if abs(_wrap(hb - node.pose[2])) < self.DEAD_BEND:
            return False
        for d in (0.04, 0.08, 0.12):
            for da in (-0.5, 0.0, 0.5):
                if not self._empty_seen(ex + d * math.cos(h + da), ey + d * math.sin(h + da)):
                    return False
        return True

    def through_blind(self):
        """Line straight ahead of the robot beyond ground not yet seen (the blind zone after a
        corner): (path, end) following it, or None."""
        node = self.node
        hit, to_odom = node.map.hit, node.to_odom
        old = node.path
        for dy in (0.0, 0.03, -0.03, 0.06, -0.06):
            x, empty = 0.06, 0
            while x <= self.BLIND_REACH:
                X, Y = to_odom(x, dy)
                if hit(X, Y):
                    break
                empty = empty + 1 if self._seen(X, Y) else 0
                if empty * 0.01 > self.BLIND_GAP:
                    x = None                    # long seen-and-empty stretch: no line goes on here
                    break
                x += 0.01
            if x is None or x > self.BLIND_REACH or x < self.BLIND_MIN:
                continue
            a = node.map.snap(*to_odom(x, dy), 0.03)
            if a is None or min(math.hypot(a[0] - p[0], a[1] - p[1]) for p in old) < 0.05:
                continue                        # that is the path we already have
            pts, end = node.map.trace(a[0], a[1], node.pose[2])
            if end != 't' and path_len(pts) < self.BLIND_MIN_TRACE:
                continue
            k = min(len(pts) - 1, 5)                # first ~10 cm runs along the robot's heading
            hs = math.atan2(pts[k][1] - pts[0][1], pts[k][0] - pts[0][0])
            if k < 2 or abs(_wrap(hs - node.pose[2])) > self.BLIND_ALIGN:
                continue
            ax, ay = node.to_robot(*a)
            n = max(1, int(math.hypot(ax, ay) / 0.02))
            link = [to_odom(ax * i / n, ay * i / n) for i in range(1, n)]
            return link + pts, end
        return None

    # ---- finish check -------------------------------------------------------------------
    def finish_shape(self, pts):
        """Is trace()'s T end (pts[-1]) a finish bar? -> (ok, reason)."""
        node = self.node
        tx, ty = pts[-1]
        rx, ry = node.to_robot(tx, ty)
        if math.hypot(rx, ry) > self.T_NEAR:
            return False, 'far'
        # the path to a finish is about as long as the distance to it (a path around a loop corner
        # can end next to the robot: 1.21 m of path, < 0.6 m away). No bearing limit: a finish right
        # after a corner lies 75 deg aside (log 0035)
        if path_len(pts) > self.T_PATH_MAX:
            return False, 'path long'
        if node.travel < self.T_MIN_TRAVEL:
            return False, 'start'
        # approach heading from ~12 cm back (the last points bend into the bar)
        k, acc = len(pts) - 1, 0.0
        while k > 0 and acc < 0.12:
            acc += math.hypot(pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1])
            k -= 1
        h = math.atan2(ty - pts[k][1], tx - pts[k][0])
        c, s = math.cos(h), math.sin(h)
        # 0. a straight stem: the last 12 cm do not bend (a path along a loop corner's circle,
        #    drawn bent by heading error, ended on the circle's own arc: 30 deg; real finishes,
        #    even right after a corner, <= 10 deg in the logs)
        m = (k + len(pts) - 1) // 2
        if m > k:
            h1 = math.atan2(pts[m][1] - pts[k][1], pts[m][0] - pts[k][0])
            h2 = math.atan2(ty - pts[m][1], tx - pts[m][0])
            if abs(_wrap(h2 - h1)) > self.T_STEM_BEND:
                return False, 'stem bent'
        # 0b. the stem is painted line, not a link drawn across ground not seen (acquire's chord
        #     from the robot ended on a corner and looked like a T, official 2.96 m)
        stem = np.asarray(pts[k:], float)
        if len(stem) >= 3:
            on = sum(node.map.snap(q[0], q[1], 0.015) is not None for q in stem)
            if on < self.T_STEM_ON * len(stem):
                return False, 'stem not on line'
        # 1. nothing continues past the bar (where the camera looked)
        for d in np.arange(self.T_BEYOND[0], self.T_BEYOND[1] + 1e-9, 0.02):
            for off in (-0.03, 0.0, 0.03):
                X, Y = tx + d * c - off * s, ty + d * s + off * c
                if self.T_BEYOND_SEEN and not self._seen(X, Y):
                    return False, 'beyond unseen'
                if node.map.hit(X, Y):
                    return False, 'line beyond'
        # 2. bar centre: the bar may sit up to ~4 cm past the trace end
        bx, by = tx, ty
        for d in (0.0, 0.01, 0.02, 0.03, 0.04):
            X, Y = tx + d * c, ty + d * s
            if node.map.hit(X + 0.04 * -s, Y + 0.04 * c) and node.map.hit(X - 0.04 * -s, Y - 0.04 * c):
                bx, by = X, Y
                break
        # 3. a painted 2 cm bar, not a shadow blob
        # measured 5 cm to each side of the stem (the stem itself runs along h)
        if max(self._thickness(bx + side * 0.05 * -s, by + side * 0.05 * c, h) for side in (1, -1)) \
                > self.T_THICK_MAX:
            return False, 'thick'
        # 4. both arms short (finish bar ±10 cm), ends observed; bar may be skewed ±15 deg
        arm_dirs, arm_lens = [], []
        for side in (1, -1):
            best, best_a = (0.0, False), h + side * math.pi / 2
            for da in (-0.26, -0.13, 0.0, 0.13, 0.26):
                a = h + side * (math.pi / 2 + da)
                arm = self._arm(bx, by, a)
                if arm[0] > best[0]:
                    best, best_a = arm, a
            length, closed = best
            if length < self.T_ARM_MIN:
                return False, 'arm short'
            if length > self.T_ARM_MAX:
                return False, f'arm long {length:.2f}'
            if not closed:
                return False, 'arm end unseen'
            # 5. the line does not go on a few cm aside past the arm end: a corner or crossing
            #    drawn twice a few cm apart (odometry slip) leaves a short T-like stub there
            if self._continues_beside(bx, by, best_a, length):
                return False, 'line beside'
            if self.T_CONE and self._continues_cone(bx, by, best_a, length):
                return False, 'line curves on'
            arm_dirs.append(best_a)
            arm_lens.append(length)
        # 5b. the path meets the bar near its middle (finish bar ±10 cm: arms within 6 cm of each
        #     other in all logs; a loop-corner arc ending the path gave 6 / 15 cm)
        if abs(arm_lens[0] - arm_lens[1]) > self.T_ARM_DIFF:
            return False, 'arms uneven'
        # 6. the bar is straight: both arms on one line (an arc of a loop corner drawn bent by
        #    heading error looked like a short bar on the official track)
        if abs(_wrap(arm_dirs[0] - arm_dirs[1] - math.pi)) > self.T_STRAIGHT:
            return False, 'bar bent'
        return True, 'ok'

    def _drop_offline(self, pts):
        """Drop short path excursions that no mapped line cell supports.

        The wrong-join metric calls a path point wrong when it is > 1.5 cm from every map line
        cell and > 2 cm from the GT ink.  Without GT, such points are points no mapped line
        supports: a snap/anchor jump or an acquire chord across unpainted ground.  A short run
        of them bracketed by supported points (<= FIX_OFF_RUN points) or at the path head
        (<= FIX_OFF_LEAD) is dropped; the neighbouring supported points remain, so the driven
        chord and the path length change only by the removed samples.  A long off-line run
        (a bridge / trace along a real line) and the path tail are kept.  Uses only the map.
        """
        if not self.FIX_LINKS or len(pts) < 4:
            return list(pts)
        p = [(float(q[0]), float(q[1])) for q in pts]
        n = len(p)
        near = self._near_line(p, self.FIX_SNAP_R)
        if len(near) != n:
            return p
        return self._drop_runs(p, [not v for v in near], n, self.FIX_OFF_RUN,
                               self.FIX_OFF_LEAD, 1)

    def _drop_runs(self, p, off, n, run_max, lead_max, min_mid):
        """Drop runs of off[i] points bracketed by supported ones (see _drop_offline)."""
        runs, i = [], 0
        while i < n:
            if not off[i]:
                i += 1
                continue
            j = i
            while j < n and off[j]:
                j += 1
            runs.append((i, j))
            i = j
        if not runs:
            return p
        total = path_len(p)
        drop = []
        for a, b in runs:
            if b >= n:
                continue                            # tail: dropping would shorten the known path
            lead = (a == 0)
            size = b - a
            if lead:
                if size > lead_max:
                    continue
            elif size > run_max or size < min_mid:
                continue
            cand = p[b:] if lead else p[:a] + p[b:]
            if len(cand) < 2:
                continue
            if total >= self.FIX_OFF_KEEP and path_len(cand) < self.FIX_OFF_KEEP:
                continue                            # would create a new short path
            drop.append((a, b))
        if not drop:
            return p
        out, k = [], 0
        for a, b in drop:
            out += p[k:a]
            k = b
        out += p[k:]
        return out if len(out) >= 2 else p

    def replan_map(self):
        self._reacquiring = False
        self._replan_map_core()
        if len(self.node.path) >= 3:
            self.node.path = self._clean_leading_kink(self.node.path)
        if self.ROUND_ON and self.node.t_point is None and len(self.node.path) >= 7:
            self.node.path = self.round_corners(self.node.path)
        if self.FIX_LINKS and self.t_streak == 0 and len(self.node.path) >= 4:
            self.node.path = self._drop_offline(self.node.path)
        self._reacq_guard()
        self._freeze_track()

    def _reacq_guard(self):
        """P-08 (proposal): drop a path re-acquired backwards.

        The heading of the first REACQ_CHECK_LEN of the new path is compared with the last
        normal travel heading. On a re-acquire (acquire after a lost path, or a MEMORY_CHECK
        retrace) more than REACQ_MAX_TURN_DEG away, the path is dropped (node.path = []), so the
        control goes to search instead of driving back the way it came. With the constant None
        (default) only the deviation is recorded (reacq_last / reacq_angles) and nothing changes.
        A normal tracked path, including a tight corner or a U-turn the robot follows without
        losing the line, is never dropped: the guard runs only on a re-acquire.
        """
        node = self.node
        self.reacq_last = (self._reacquiring, None)
        pts = node.path
        if len(pts) < 3:
            return
        h_new = _first_heading(pts, self.REACQ_CHECK_LEN, self.REACQ_MIN_SEG)
        if h_new is None:
            return
        if self._reacquiring and self.last_travel_heading is not None:
            dev = abs(_wrap(h_new - self.last_travel_heading))
            self.n_reacq_check += 1
            self.reacq_last = (True, math.degrees(dev))
            self.reacq_angles.append((float(node.travel), math.degrees(dev)))
            if self.REACQ_MAX_TURN_DEG is not None \
                    and dev > math.radians(self.REACQ_MAX_TURN_DEG):
                self.n_reacq_drop += 1
                node.path = []
                node.path_end = 'open'
                # RulePlanner sets t_point in this same replan only when the re-acquired path
                # ended in T (rule.py:142-150). Once it is set, replan_map returns immediately
                # (rule.py:102), so leaving it here would freeze the planner with an empty path.
                node.t_point = None
                self.t_streak, self.t_last = 0, None
                return
        self.last_travel_heading = h_new

    # ---- sharp corners rounded ('judge:noround' to switch off) -------------------------------
    def round_corners(self, pts):
        """Replace each sharp bend (>= ROUND_MIN over +-6 cm) in the first ROUND_AHEAD of the path
        by a quadratic curve tangent ROUND_T before and after the vertex, so the controller starts
        turning earlier (a corner drawn a few cm late by odometry slip is overshot otherwise)."""
        p = [tuple(q) for q in pts]
        seg = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(p, p[1:])]
        acc = [0.0]
        for d in seg:
            acc.append(acc[-1] + d)
        out, i, n = [], 0, len(p)
        while i < n:
            if 3 <= i < n - 3 and acc[i] <= self.ROUND_AHEAD:
                h1 = math.atan2(p[i][1] - p[i - 3][1], p[i][0] - p[i - 3][0])
                h2 = math.atan2(p[i + 3][1] - p[i][1], p[i + 3][0] - p[i][0])
                th = abs(_wrap(h2 - h1))
                if self.ROUND_MIN <= th <= math.radians(135):
                    t = min(self.ROUND_T, acc[i] - 0.04)
                    if t >= 0.02:
                        a_i = max(k for k in range(i + 1) if acc[i] - acc[k] >= t)
                        b_i = min([k for k in range(i, n) if acc[k] - acc[i] >= t] or [n - 1])
                        A, V, B = p[a_i], p[i], p[b_i]
                        while out and out[-1] is not None and len(out) > a_i:
                            out.pop()
                        out = out[:a_i]
                        m = max(2, int((acc[b_i] - acc[a_i]) / 0.02))
                        for k in range(m + 1):
                            u = k / m
                            out.append(((1 - u) ** 2 * A[0] + 2 * u * (1 - u) * V[0] + u * u * B[0],
                                        (1 - u) ** 2 * A[1] + 2 * u * (1 - u) * V[1] + u * u * B[1]))
                        i = b_i + 1
                        continue
            out.append(p[i])
            i += 1
        return out

    def _replan_map_core(self):
        node = self.node
        self._freeze_guard_pre()
        had_t = node.t_point is not None
        if not self.FINISH_SHAPE:
            super().replan_map()
        else:
            # run RulePlanner's path logic with its own finish acceptance disabled
            node_controller = node.controller
            node.controller = _NeverFinish()
            try:
                super().replan_map()
            finally:
                node.controller = node_controller
        if had_t or node.t_point is not None:
            return
        if self.MEMORY_CHECK and len(node.path) >= 5:
            k = self.contradicted(node.path)
            if k is not None:
                self.retrace(k)
                self.n_retrace += 1
        if self.CROSS_ON and len(node.path) >= 5:
            if self.straight_through(node.path):
                self.n_cross += 1
        if self.BLIND_ON and node.path_end == 'open' and len(node.path) >= 3 and self.dead_end(node.path):
            alt = self.through_blind()
            if alt is not None:
                node.path, node.path_end = alt
                self.n_blind += 1
        if self.LINK_UNSEEN and node.path_end == 'open' and len(node.path) >= 3:
            if self.link_unseen():
                self.n_link += 1
        if self.GAP_LINK and node.path_end == 'open' and len(node.path) >= 4:
            if self._gap_link():
                self.n_gaplink += 1
        if node.path_end == 'open' and len(node.path) >= 3:
            if self.USE_CONF and self.CONF_CONE:
                self._conf_cone()
            if self.USE_CONF and self.CONF_BRIDGE:
                self._conf_bridge()
        if not self.FINISH_SHAPE:
            return
        if self.BRIDGE_ON and node.path_end == 'open' and len(node.path) >= 3:
            self.bridge_open()
        if self.COAST_ON and node.path_end == 'open' and len(node.path) >= 3:
            self.coast()
        if node.path_end != 't' or len(node.path) < 3:
            self.t_streak, self.t_last = 0, None
            return
        ok, why = self.finish_shape(node.path)
        self.t_reason = why
        tp = node.path[-1]
        if not ok:
            # 'far' / 'unseen' frames carry no evidence either way: keep the streak, a real
            # rejection (line beyond, long arm, thick blob) resets it
            if why not in self.T_NEUTRAL:
                self.t_streak, self.t_last = 0, None
            return
        if self.t_last is not None and math.hypot(tp[0] - self.t_last[0], tp[1] - self.t_last[1]) <= self.T_SAME:
            self.t_streak += 1
        else:
            self.t_streak = 1
        self.t_last = tp
        if self.t_streak >= self.T_FRAMES:
            node.get_logger().info(f'finish T accepted (driven {node.travel:.2f} m, '
                                   f'{path_len(node.path):.2f} m ahead)')
            node.t_point = tp


class _NeverFinish:
    """Stands in for the controller while RulePlanner runs: its finish rule never fires."""

    def confirm_finish(self, path, observation):
        return False


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _first_heading(pts, length, min_seg):
    """Heading of the chord from the first path point to the first point >= `length` along the
    path. None when the path is shorter than `min_seg` (no direction to judge)."""
    x0, y0 = pts[0]
    acc, last = 0.0, None
    for a, b in zip(pts, pts[1:]):
        acc += math.hypot(b[0] - a[0], b[1] - a[1])
        last = b
        if acc >= length:
            break
    if last is None or acc < min_seg:
        return None
    return math.atan2(last[1] - y0, last[0] - x0)
