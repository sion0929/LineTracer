"""Tests for the opt-in real-board Black-hat tuned YAML overlays."""
from pathlib import Path
import numpy as np
import yaml

from line_follower import vision

CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'
OVERLAYS = ('overlay_blackhat_tuned.yaml', 'overlay_blackhat_strict.yaml')

INT_KEYS = ('rule.bh_kernel', 'rule.bh_kernel2', 'rule.bh_edge_fill', 'rule.thin_open')
FLOAT_KEYS = ('rule.bh_min', 'rule.bh_rel', 'rule.board_margin_cm', 'rule.board_min_inside')
BOOL_KEYS = ('rule.comp_filter', 'rule.board_mask')


def test_blackhat_overlays_exist_and_types_match_ros_schema():
    for name in OVERLAYS:
        path = CONFIG_DIR / name
        assert path.exists(), f'missing overlay {name}'
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
        params = data['follower_node']['ros__parameters']
        assert params['rule.method'] == 'blackhat'
        for k in INT_KEYS:
            assert type(params[k]) is int, f'{name}: {k} must be int, got {type(params[k])}'
        for k in FLOAT_KEYS:
            assert type(params[k]) is float, f'{name}: {k} must be float for ROS 2 double, got {type(params[k])}'
        for k in BOOL_KEYS:
            assert type(params[k]) is bool, f'{name}: {k} must be bool, got {type(params[k])}'
        assert params['rule.bh_kernel'] >= 3 and params['rule.bh_kernel'] % 2 == 1
        assert 0.0 < params['rule.bh_min'] < 255.0
        assert 0.0 < params['rule.bh_rel'] < 1.0


def test_blackhat_overlays_detect_synthetic_line():
    # Synthetic bright wood board (200) with a 2 cm (4-cell) low-contrast far/glare tape (155 -> diff=45, rel=0.225)
    bev = np.full((120, 160), 200, dtype=np.uint8)
    valid = np.full((120, 160), 255, dtype=np.uint8)
    bev[:, 78:82] = 155  # diff = 45, rel = 0.225: baseline (rel=0.25) misses it; tuned (36, 0.18) catches it!

    base = vision.blackhat_bev(bev, valid, kernel=9, min_diff=30.0, rel=0.25, kernel2=0, edge_fill=0)
    assert int((base[:, 78:82] > 0).sum()) == 0

    for name in OVERLAYS:
        params = yaml.safe_load((CONFIG_DIR / name).read_text(encoding='utf-8'))['follower_node']['ros__parameters']
        out = vision.blackhat_bev(
            bev, valid,
            kernel=params['rule.bh_kernel'],
            min_diff=params['rule.bh_min'],
            rel=params['rule.bh_rel'],
            kernel2=params['rule.bh_kernel2'],
            edge_fill=params['rule.bh_edge_fill'],
        )
        # Interior tape cells detected cleanly with zero false positives outside tape
        assert (out[10:-10, 78:82] > 0).mean() >= 0.95, f'{name} failed to detect low-contrast glare/far tape'
        assert int((out[:, :74] > 0).sum()) == 0 and int((out[:, 86:] > 0).sum()) == 0
