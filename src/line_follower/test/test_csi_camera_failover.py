"""csi_camera failure handling without ROS or a camera (system part, 2026-12-06).

The node is built with __new__ and stub parameters/logger/publisher, so rclpy.init() is never called.
Cases come from the 12-04/05 Jetson logs: two launches at once (in use), sessions that never give a
frame (Unknown stream deleted), and a mid-run read failure after frames (ACSync).
"""
import os
import types

import numpy as np
import pytest

from line_follower import csi_camera as cc


class FakeCap:
    def __init__(self, script):
        self.script = list(script)   # True = frame, False = read fails
        self.released = False

    def isOpened(self):
        return True

    def read(self):
        ok = self.script.pop(0) if self.script else True
        return ok, (np.zeros((480, 640, 3), np.uint8) if ok else None)

    def release(self):
        self.released = True


class Log:
    def __init__(self):
        self.lines = []

    def info(self, m):
        self.lines.append(('I', m))

    def warning(self, m):
        self.lines.append(('W', m))

    def error(self, m):
        self.lines.append(('E', m))


def make_node(tmp_path, sessions, params=None, lock=True):
    p = dict(sensor_id=0, width=640, height=480, fps=30, flip_method=2, frame_id='camera_rgb_frame',
             exposure_ns=8333333, gain=0.0, aelock=False, wbmode=1, acquire_wait_ns=0, retry_min_s=0.5,
             retry_max_s=5.0, stall_warn_s=0.2, lock=lock)
    p.update(params or {})
    n = cc.CsiCamera.__new__(cc.CsiCamera)
    n.get_parameter = lambda k: types.SimpleNamespace(value=p[k])
    log = Log()
    n.get_logger = lambda: log
    stamp = cc.Image().header.stamp
    n.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: stamp))
    n.published = []
    n.pub = types.SimpleNamespace(publish=lambda m: n.published.append(m))
    n.cap = None
    n.frames = 0
    n.t_log = cc.time.monotonic()
    n.stop = False
    n.lock = cc.CameraLock(0, lock_dir=str(tmp_path)) if lock else None
    n.locked = n.lock is None
    n.lock_warned = False
    n.session_frames = 0
    n.fails = 0
    n.hinted = False
    n.t_frame = None
    n.gaps = 0
    n.gap_max = 0.0
    n.reopens = 0
    caps = [FakeCap(s) for s in sessions]
    n.opened = []

    def fake_open():
        c = caps.pop(0) if caps else FakeCap([True] * 100)
        n.opened.append(c)
        return c
    n.open = fake_open
    n.slept = []
    n._sleep = lambda s: n.slept.append(round(s, 3))
    return n, log


def test_retry_delay_doubles_and_caps():
    assert [cc.retry_delay(k, 0.5, 5.0) for k in range(7)] == [0.0, 0.5, 1.0, 2.0, 4.0, 5.0, 5.0]


def test_pipeline_unchanged_by_default():
    base = cc.pipeline(0, 640, 480, 30, 2, 8333333, 0.0, False, 1)
    assert 'acquire-wait' not in base
    assert base == cc.pipeline(0, 640, 480, 30, 2, 8333333, 0.0, False, 1, 0)
    assert 'acquire-wait=1000000000' in cc.pipeline(0, 640, 480, 30, 2, 8333333, 0.0, False, 1, 1000000000)


def test_healthy_stream_publishes_every_frame_without_sleep(tmp_path):
    n, log = make_node(tmp_path, [[True] * 50])
    for _ in range(50):
        n.spin_once()
    assert len(n.published) == 50 and n.slept == [] and len(n.opened) == 1
    assert not [line for line in log.lines if line[0] in 'WE']


def test_sessions_without_frames_back_off_then_hint(tmp_path):
    # 12-05 11:24: open succeeds, the first read fails, again and again
    n, log = make_node(tmp_path, [[False]] * 6 + [[True] * 5])
    for _ in range(6 + 5):          # open and the first read happen in one spin_once
        n.spin_once()
    assert n.slept[:6] == [0.5, 1.0, 2.0, 4.0, 5.0, 5.0]
    errors = [m for lvl, m in log.lines if lvl == 'E']
    assert len(errors) == 1 and 'no frame in 5 sessions' in errors[0]
    assert len(n.published) == 5 and n.fails == 0


def test_mid_run_failure_reopens_at_once(tmp_path):
    # ACSync: frames, then one failed read; the next session must start without waiting
    n, log = make_node(tmp_path, [[True] * 10 + [False], [True] * 10])
    for _ in range(11 + 10):
        n.spin_once()
    assert n.slept == [] and len(n.opened) == 2 and len(n.published) == 20
    assert n.opened[0].released


def test_second_camera_waits_for_lock(tmp_path):
    a, _ = make_node(tmp_path, [[True] * 5])
    b, logb = make_node(tmp_path, [[True] * 5])
    a.spin_once()
    assert a.locked and len(a.published) == 1
    for _ in range(3):
        b.spin_once()
    assert not b.locked and b.opened == [] and b.slept == [2.0, 2.0, 2.0]
    errs = [m for lvl, m in logb.lines if lvl == 'E']
    assert len(errs) == 1 and f'pid {os.getpid()}' in errs[0]
    a.close()                       # the first launch ends
    b.spin_once()
    assert b.locked and len(b.published) == 1


def test_lock_released_when_holder_process_dies(tmp_path):
    import subprocess
    import sys
    path = tmp_path / 'lf_csi_camera_0.lock'
    code = ('import fcntl,os,sys,time; fd=os.open(sys.argv[1],os.O_RDWR|os.O_CREAT); '
            'fcntl.flock(fd,fcntl.LOCK_EX); print("ok",flush=True); time.sleep(30)')
    p = subprocess.Popen([sys.executable, '-c', code, str(path)], stdout=subprocess.PIPE, text=True)
    assert p.stdout.readline().strip() == 'ok'
    lk = cc.CameraLock(0, lock_dir=str(tmp_path))
    assert not lk.try_acquire()
    p.kill()                         # SIGKILL: no cleanup code runs
    p.wait()
    assert lk.try_acquire()
    lk.release()


def test_frame_gaps_are_counted(tmp_path):
    n, log = make_node(tmp_path, [[True] * 5])
    t = [100.0]
    real = cc.time.monotonic
    cc.time.monotonic = lambda: t[0]
    try:
        n.t_log = 100.0
        for dt in (0.0, 0.033, 0.033, 0.5, 0.033):
            t[0] += dt
            n.spin_once()
        assert n.gaps == 1 and n.gap_max == pytest.approx(0.5)
        n.t_log = t[0] - 10.0          # close the 10 s log window on the next frame
        t[0] += 0.033
        n.spin_once()
        warn = [m for lvl, m in log.lines if lvl == 'W']
        assert warn and 'frame gaps > 200 ms: 1 (max 500 ms)' in warn[-1]
    finally:
        cc.time.monotonic = real


def test_stop_flag_skips_reopen(tmp_path):
    n, _ = make_node(tmp_path, [[True, False]])
    n.spin_once()
    n.stop = True
    n.spin_once()
    assert n.slept == [] and n.reopens == 0
    n.close()
    assert n.cap is None


def test_unusable_lock_file_runs_unlocked(tmp_path):
    # a lock file we may not open (another user's, sticky /tmp): warn once and stream anyway
    n, log = make_node(tmp_path, [[True] * 3])
    path = tmp_path / 'lf_csi_camera_0.lock'
    path.write_text('1\n')
    path.chmod(0o000)
    try:
        if os.access(path, os.R_OK | os.W_OK):
            pytest.skip('running as root: permissions not enforced')
        n.spin_once()
        assert n.locked and len(n.published) == 1
        assert any('without the camera lock' in m for lvl, m in log.lines if lvl == 'W')
    finally:
        path.chmod(0o644)


def test_full_disk_lock_write_does_not_stop_the_camera(tmp_path, monkeypatch):
    # /tmp is on '/': with the disk full the pid write fails (ENOSPC); the camera must still stream
    import errno as _errno
    n, log = make_node(tmp_path, [[True] * 3])
    real_write = cc.os.write

    def full(fd, data):
        raise OSError(_errno.ENOSPC, 'No space left on device')
    monkeypatch.setattr(cc.os, 'write', full)
    n.spin_once()
    monkeypatch.setattr(cc.os, 'write', real_write)
    assert n.locked and n.lock.fd is not None and len(n.published) == 1
    assert any('pid not written' in m for lvl, m in log.lines if lvl == 'W')
    other = cc.CameraLock(0, lock_dir=str(tmp_path))
    assert not other.try_acquire()          # the lock itself is held
    n.close()


def test_outage_across_a_reopen_is_one_gap(tmp_path):
    # ACSync: frames, a failed read, the reopened session's first frame 5 s later -> gap 5 s
    n, log = make_node(tmp_path, [[True, True, False], [True, True]])
    t = [100.0]
    real = cc.time.monotonic
    cc.time.monotonic = lambda: t[0]
    try:
        n.t_log = 100.0
        for dt in (0.0, 0.033, 5.0, 0.0, 0.033):
            t[0] += dt
            n.spin_once()
        assert n.reopens == 1 and n.gaps == 1 and n.gap_max == pytest.approx(5.0, abs=0.05)
    finally:
        cc.time.monotonic = real
