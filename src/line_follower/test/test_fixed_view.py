"""The camera range is one fixed view now (2026-12-05).

The hill view switches were removed together with their parameters. These tests keep the removed
keys from creeping back into the shipped configs and keep every shipped key declared, because an
undeclared key in a node parameter file is silently ignored (the node then keeps its default).
"""
from pathlib import Path

import yaml

import line_follower.node_core as node_core

CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'
CONFIGS = ('rule.yaml', 'robot.yaml', 'real_board_a.yaml', 'real_board_a_x08.yaml', 'competition.yaml')

REMOVED_HILL_KEYS = {
    'climb_slip', 'climb_up_len', 'crest_guard', 'crest_up_view', 'deck_crest_deg', 'deck_edge_offset',
    'deck_far_connected', 'deck_far_crossline', 'deck_model', 'deck_prior_near', 'deck_ramp_len_prior',
    'deck_xfar', 'descent_exit_guard', 'elev_deadband_deg', 'elev_reset_after_m', 'far_add_unsteady',
    'hill_blackhat', 'hill_far_equiv', 'hill_far_height', 'hill_memory', 'imu_floor', 'imu_floor_min_h',
    'imu_slip', 'imu_slip_k', 'imu_slip_max_s', 'imu_slip_rate', 'imu_slip_thresh', 'map_deck_far_confirm',
    'map_hill_elev', 'map_skip_pitch_deg', 'rise_cut_ds', 'rise_cut_margin', 'rise_cut_s0', 'slope_y_half',
    'steady_pitch_deg', 'terrain_bend_z', 'terrain_calib', 'terrain_down_only', 'terrain_hill',
    'view_switch', 'x_far_climb', 'x_far_descent', 'x_far_slope', 'x_far_terrain', 'x_far_unsteady',
}


def _follower_keys(name):
    data = yaml.safe_load((CONFIG_DIR / name).read_text(encoding='utf-8')) or {}
    keys = set()
    for section in data.values():
        if isinstance(section, dict):
            keys.update((section.get('ros__parameters') or {}).keys())
    return keys


def _declared_keys():
    values = {}

    class _Decl:
        def declare_parameter(self, name, default=None, *args):
            values[name] = default

    node_core.ParameterDescriptor = lambda *a, **k: None
    node_core.FloatingPointRange = lambda *a, **k: None
    node_core.declare_follower_parameters(_Decl())
    return set(values)


def test_shipped_configs_have_no_removed_hill_keys():
    for name in CONFIGS:
        assert not (_follower_keys(name) & REMOVED_HILL_KEYS), name


def test_node_declares_no_removed_hill_keys():
    assert not (_declared_keys() & REMOVED_HILL_KEYS)


def test_every_shipped_config_key_is_declared():
    # An unknown key in a parameter file is ignored by rclpy, so it cannot raise at startup, but it
    # silently does nothing. Catch a typo / stale key here instead.
    declared = _declared_keys() | {'use_sim_time'}
    for name in CONFIGS:
        extra = _follower_keys(name) - declared
        assert not extra, f'{name}: {sorted(extra)}'
