"""lf_gcs_adapter: conversion, staleness and the mission state machine, without a ROS graph."""
import math
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from datetime import datetime, timezone
import pytest
from line_follower_gcs.adapter import display_snapshot
from line_follower_gcs.lf_adapter import (AdapterCore, base_to_odom, build_mission, build_snapshot,
                                          quaternion_to_yaw, yaw_to_quaternion)

def stamp(sec=100):
    from builtin_interfaces.msg import Time
    return Time(sec=sec, nanosec=0)


def core(**kw):
    times = iter(datetime(2026, 12, 3, 1, 2, 3 + i, tzinfo=timezone.utc) for i in range(10))
    return AdapterCore(0., utc_now=lambda: next(times), **kw)


def feed(c, now=1.):
    c.on_lf_pose(1., 2., math.pi/2, now)
    c.on_lf_path([(1., 2.), (1., 2.5), (1., 3.)], now)
    c.on_local_path([(0., 0., 0, .9, .1), (.2, 0., 1, .8, .2)], 'base_link', .26, 1, now)
    c.on_cmd(.26, .1, now)
    c.on_status('state=TRACK v=0.26 w=0.10', now)


def test_base_link_to_odom_transform():
    # robot at (1, 2) facing +y: robot x forward -> odom +y, robot y left -> odom -x
    out = base_to_odom([(1., 0., 'a'), (0., 1., 'b')], (1., 2., math.pi/2))
    assert out[0][:2] == pytest.approx((1., 3.)) and out[0][2] == 'a'
    assert out[1][:2] == pytest.approx((0., 2.))
    assert quaternion_to_yaw(*yaw_to_quaternion(-2.)) == pytest.approx(-2.)


def test_local_path_in_odom_frame_is_kept_and_other_frames_dropped():
    c = core()
    c.on_local_path([(5., 6., 0, 1., 0.)], 'odom', .2, 0, 1.)
    assert c.local[1] == [(5., 6., 0, 1., 0.)]
    c = core()
    c.on_local_path([(5., 6., 0, 1., 0.)], 'base_link', .2, 0, 1.)   # no pose yet
    c.on_local_path([(5., 6., 0, 1., 0.)], 'map', .2, 0, 1.)
    assert c.local is None and c.dropped_local == 2


def test_snapshot_has_pose_observed_and_planned_through_display_snapshot():
    c = core()
    feed(c)
    msg = build_snapshot(c, 1.2, stamp())
    data = display_snapshot(msg)
    assert data['pose'] == pytest.approx((1., 2., math.pi/2))
    assert data['observed'] == [[(1., 2.), (1., 2.5), (1., 3.)]]
    assert data['planned'][0][0] == pytest.approx((1., 2.)) and data['planned'][0][1] == pytest.approx((1., 2.2))
    assert data['memory'] and data['mode'] == 1
    assert msg.selected_path.speed_limit == pytest.approx(.26) and msg.selected_path.header.frame_id == 'odom'
    assert msg.observed_graph.header.frame_id == 'odom' and msg.header.frame_id == 'odom'


def test_unavailable_statuses_are_marked_not_ok():
    c = core()
    feed(c)
    data = display_snapshot(build_snapshot(c, 1.2, stamp()))
    for name in ('candidates', 'safety_status', 'perception_status'):
        assert name in data['stale_sources']
    assert data['stop_reason'] == 'STALE: safety_status' and not data['candidates']


def test_odom_fallback_and_staleness():
    c = core(stale_sec=1., odom_fallback=True)
    c.on_odom(3., 4., .5, 1.)
    msg = build_snapshot(c, 1.5, stamp())
    data = display_snapshot(msg)
    assert data['pose'] == pytest.approx((3., 4., .5))
    assert c.view(1.5)['pose_source'] == 'odom'
    assert not data['observed'] and not data['planned']
    assert {'observed_graph', 'selected_path', 'path_status'} <= set(data['stale_sources'])
    c.on_lf_pose(1., 1., 0., 1.6)                      # preferred pose wins while fresh
    assert c.view(1.7)['pose_source'] == 'lf_pose'
    assert c.view(2.7)['pose'] is None
    msg = build_snapshot(c, 5., stamp())              # everything older than stale_sec
    assert not msg.pose_valid and 'pose' in msg.stale_sources
    assert display_snapshot(msg)['pose'] is None


def test_observed_and_planned_expire():
    c = core()
    feed(c, 1.)
    c.on_lf_pose(1., 2., math.pi/2, 2.5)
    data = display_snapshot(build_snapshot(c, 2.5, stamp()))
    assert data['pose'] and not data['observed'] and not data['planned']
    assert 'observed_graph' in data['stale_sources'] and 'selected_path' in data['stale_sources']


def test_state_machine_run_id_is_stable():
    c = core(move_eps=.005, stop_sec=5.)
    assert c.mission(0.5)['state'] == 'STARTUP_WAIT' and c.mission(0.5)['run_id'] == ''
    c.on_cmd(.001, 0., 1.)
    assert c.mission(1.)['state'] == 'STARTUP_WAIT'
    c.on_cmd(.26, .1, 2.)
    m = c.mission(2.)
    assert m['state'] == 'RUNNING' and m['drive_enabled'] and m['run_id'] == 'lf-20261203-010203'
    assert m['reason'] == 'v 0.26 m/s · ω +0.10 rad/s' and m['elapsed'] == 2.
    c.on_status('state=TRACK v=0.26', 2.)
    assert c.mission(2.1)['reason'].endswith(' · state=TRACK')
    c.on_cmd(0., 0., 3.)
    assert c.mission(7.)['state'] == 'RUNNING'            # zero for < stop_sec
    m = c.mission(8.1)
    assert m['state'] == 'STOPPED' and not m['drive_enabled'] and 'zero or absent' in m['reason']
    c.on_cmd(.2, 0., 9.)
    m = c.mission(9.)
    assert m['state'] == 'RUNNING' and m['run_id'] == 'lf-20261203-010203'
    # /cmd_vel disappears: after stale_sec it counts as zero, then stop_sec -> STOPPED
    assert c.mission(17.)['state'] == 'STOPPED'
    assert [t[0] for t in c.drain_transitions()] == ['RUNNING', 'STOPPED', 'RUNNING', 'STOPPED']


def test_messages_carry_state_and_events():
    from line_follower_interfaces.msg import MissionState
    c = core()
    c.on_cmd(.3, 0., 1.)
    snap = build_snapshot(c, 1., stamp())
    state = build_mission(c, 1., stamp())
    assert snap.mission.state == MissionState.RUNNING == state.state and state.run_id == snap.mission.run_id
    assert [e.state for e in snap.mission_events] == [MissionState.RUNNING]
    assert display_snapshot(snap)['events'][0]['value'] == MissionState.RUNNING


def test_window_renders_adapter_snapshot():
    from PyQt5.QtWidgets import QApplication
    from line_follower_gcs.window import GcsWindow
    app = QApplication.instance() or QApplication([])
    c = core()
    feed(c)
    window = GcsWindow(mission_commands=False)
    window.show()
    window.on_snapshot(display_snapshot(build_snapshot(c, 1.2, stamp())))
    window.map_panel.repaint()
    app.processEvents()
    assert 'RUNNING' in window.state_label.text() and 'lf-' in window.state_label.text()
    assert window.map_panel.layer_counts['observed'] == 1 and window.map_panel.layer_counts['planned'] >= 1
    window.close()


def test_odom_is_ignored_without_odom_fallback():
    c = core()
    c.on_odom(3., 4., .5, 1.)
    msg = build_snapshot(c, 1.2, stamp())
    assert not msg.pose_valid and 'pose' in msg.stale_sources
    assert display_snapshot(msg)['pose'] is None
    c.on_lf_pose(1., 1., 0., 1.3)
    assert c.pose(1.4) == ((1., 1., 0.), 'lf_pose')


def test_publish_rate_default_is_three_hz():
    from line_follower_gcs.lf_adapter import tick_period
    assert tick_period(3.) == pytest.approx(1/3.) and tick_period(0.) == pytest.approx(10.)


def test_empty_local_path_counts_as_missing():
    c = core()
    c.on_lf_pose(1., 2., 0., 1.)
    c.on_local_path([], 'base_link', .2, 0, 1.)
    msg = build_snapshot(c, 1.1, stamp())
    assert not msg.path_valid and {'selected_path', 'path_status'} <= set(msg.stale_sources)
    assert display_snapshot(msg)['mode'] is None


def test_local_path_needs_a_recent_pose():
    c = core(stale_sec=1., transform_pose_max_age=.2)
    c.on_lf_pose(1., 2., 0., 1.)
    assert c.on_local_path([(0., 0., 0, 1., 0.)], 'base_link', .2, 0, 1.15) is True   # 0.15 s old
    assert c.local[1][0][:2] == pytest.approx((1., 2.))
    c.local = None
    assert c.on_local_path([(0., 0., 0, 1., 0.)], 'base_link', .2, 0, 1.5) is False   # 0.5 s old
    assert c.local is None and c.dropped_local == 1
    msg = build_snapshot(c, 1.6, stamp())
    assert 'selected_path' in msg.stale_sources and msg.pose_valid          # pose itself still within stale_sec
    # odom frame needs no pose; odom_fallback obeys the same age rule
    assert c.on_local_path([(5., 6., 0, 1., 0.)], 'odom', .2, 0, 1.5) is True
    d = core(odom_fallback=True)
    d.on_odom(3., 4., 0., 1.)
    assert d.on_local_path([(1., 0., 0, 1., 0.)], 'base_link', .2, 0, 1.1) is True
    assert d.local[1][0][:2] == pytest.approx((4., 4.))
    assert d.on_local_path([(1., 0., 0, 1., 0.)], 'base_link', .2, 0, 1.5) is False
