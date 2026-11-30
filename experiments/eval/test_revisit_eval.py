import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import revisit_eval as RV  # noqa: E402


def test_test_points_follow_the_route_not_the_point_order():
    """A plus-shaped route driven twice: points along BOTH arms are test points (the first version
    lost the arm along x), points within 11 cm of the crossing are not."""
    arm_x = np.column_stack((np.linspace(-1, 1, 201), np.zeros(201)))
    arm_y = np.column_stack((np.zeros(201), np.linspace(-1, 1, 201)))
    route = np.vstack((arm_x, arm_y[::-1]))
    cent, arc = RV.route_points(route)
    assert abs(arc[1] - arc[0] - 0.01) < 1e-9
    path = np.vstack((cent, cent))                      # the robot drives the route twice
    t = np.arange(len(path)) * 0.02                     # 0.5 m/s: the passes are > 5 s apart
    tps = RV.test_points(cent, arc, t, path)
    pts = cent[[k for k, *_ in tps]]
    along_x = np.abs(pts[:, 1]) < 1e-9
    along_y = np.abs(pts[:, 0]) < 1e-9
    assert along_x.sum() > 40 and along_y.sum() > 40
    assert np.hypot(pts[:, 0], pts[:, 1]).min() > RV.HALF + 0.03 - 0.01
