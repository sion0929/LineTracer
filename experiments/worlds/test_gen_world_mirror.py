"""gen_world.generate(mirror=True) must be the exact left-right mirror image of mirror=False, hill
heights included (the line on a ramp was buried when x was mirrored twice for the height)."""
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gen_world as G  # noqa: E402


def stl_points(path):
    with open(path, "rb") as f:
        _, n = struct.unpack("<80sI", f.read(84))
        tri = np.array([struct.unpack("<12fH", f.read(50))[3:12] for _ in range(n)], float)
    return tri.reshape(-1, 3)


@pytest.mark.parametrize("seed,kw", [
    (5001, dict(difficulty="normal", hills=2, loop_corners=2, detours=1, gaps=3)),
    (9003, dict(difficulty="normal", hills=3)),
])
def test_mirror_is_exact_mirror_with_hill_heights(tmp_path, seed, kw):
    diff = kw.pop("difficulty")
    a = G.generate(seed, diff, 0, tmp_path / "a.sdf", mirror=False, **kw)
    b = G.generate(seed, diff, 0, tmp_path / "b.sdf", mirror=True, **kw)
    width = b["mat_bounds"][2]
    ca, cb = np.asarray(a["centerline"]), np.asarray(b["centerline"])
    assert ca.shape == cb.shape
    assert np.allclose(cb[:, 0], width - ca[:, 0]) and np.allclose(cb[:, 1], ca[:, 1])
    assert ca[:, 2].max() > 0.02, "this case must have a ramp"
    assert np.allclose(cb[:, 2], ca[:, 2]), "hill heights must follow the mirrored ramps"
    # the line mesh: same set of heights, x mirrored
    pa, pb = stl_points(tmp_path / "a.stl"), stl_points(tmp_path / "b.stl")
    assert abs(pa[:, 2].max() - pb[:, 2].max()) < 1e-6
    ka = np.round(np.column_stack([width - pa[:, 0], pa[:, 1], pa[:, 2]]), 4)
    kb = np.round(pb, 4)
    sa = {tuple(r) for r in ka}
    sb = {tuple(r) for r in kb}
    assert len(sa ^ sb) <= 0.01 * len(sa)
