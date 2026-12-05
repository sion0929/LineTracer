"""LF_CV_THREADS for the split nodes (system part, 2026-12-06): off unless set to a positive integer."""
import types

import pytest

cv2 = pytest.importorskip('cv2')
from line_follower.split.common import cv_threads  # noqa: E402


class Log:
    def __init__(self):
        self.lines = []

    def info(self, m):
        self.lines.append(m)

    def warning(self, m):
        self.lines.append(m)


def node():
    log = Log()
    return types.SimpleNamespace(get_logger=lambda: log), log


@pytest.mark.parametrize('raw', [None, '', '0', '-1', ' '])
def test_unset_or_non_positive_keeps_opencv_default(raw):
    before = cv2.getNumThreads()
    n, log = node()
    assert cv_threads(n, {} if raw is None else {'LF_CV_THREADS': raw}) is None
    assert cv2.getNumThreads() == before and log.lines == []


def test_bad_value_is_ignored_with_a_warning():
    n, log = node()
    assert cv_threads(n, {'LF_CV_THREADS': 'three'}) is None
    assert 'not an integer' in log.lines[0]


def test_positive_value_sets_threads():
    before = cv2.getNumThreads()
    try:
        n, log = node()
        assert cv_threads(n, {'LF_CV_THREADS': '3'}) == 3
        assert cv2.getNumThreads() == 3 and 'cv2 threads 3' in log.lines[0]
    finally:
        cv2.setNumThreads(before if before > 0 else -1)
