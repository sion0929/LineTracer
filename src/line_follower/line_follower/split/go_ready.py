"""Readiness check of the start gate (split/go_gate.py), kept free of ROS so it can be unit-tested.

GateState is filled by the gate's subscriptions; not_ready() lists what still blocks GO, in the order
the operator should fix it. An empty list means READY.
"""
from dataclasses import dataclass, field

FRESH_S = 1.0          # a sensor / node topic older than this counts as missing
SENSORS = ('/camera/image_raw', '/odom', '/imu', '/lf/pose')
NAMES = {'/camera/image_raw': '카메라', '/odom': 'odom', '/imu': 'IMU', '/lf/pose': '인지(/lf/pose)'}


@dataclass
class GateConfig:
    min_ready: float = 2.0       # [s] since the gate came up
    rest_imu_min: int = 60       # IMU samples standing still (rest_pitch_auto); the IMU runs ~20 Hz
    rest_pitch_auto: bool = False
    min_path_m: float = 0.15     # planned path ahead at least this long


@dataclass
class GateState:
    t_up: float = 0.0
    seen: dict = field(default_factory=dict)     # topic -> monotonic time of the last message
    still_imu: int = 0           # IMU samples while standing still, counted once /lf/pose is up
    path_m: float = 0.0          # length of the last /lf/path
    control_up: bool = False     # control_node subscribes /lf/drive
    went: bool = False           # GO was given once (the IMU rest pitch is fixed from then on)


def not_ready(st, cfg, now):
    """What still blocks GO (Korean, for the operator); [] = READY."""
    out = []
    wait = cfg.min_ready - (now - st.t_up)
    if wait > 0.0:
        out.append(f'시작 대기 {wait:.0f}초')
    stale = [NAMES[k] for k in SENSORS if now - st.seen.get(k, -1e9) > FRESH_S]
    if stale:
        out.append('안 들어옴: ' + ', '.join(stale))
    if not st.control_up:
        out.append('control_node 아직 안 뜸')
    if now - st.seen.get('/lf/path', -1e9) > FRESH_S or st.path_m < cfg.min_path_m:
        out.append(f'앞에 선이 안 보임 (경로 {st.path_m:.2f} m < {cfg.min_path_m:.2f} m)')
    if cfg.rest_pitch_auto and not st.went and st.still_imu < cfg.rest_imu_min:
        out.append(f'IMU 정지 자세 측정 중 {st.still_imu}/{cfg.rest_imu_min} (로봇을 건드리지 마세요)')
    return out


def path_length(points):
    """Polyline length of [(x, y), ...] [m]."""
    return sum(((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5 for (x0, y0), (x1, y1) in zip(points, points[1:]))
