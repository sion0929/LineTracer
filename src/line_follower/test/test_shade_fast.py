"""vision.saturation_u8 / reject_shaded: the lookup-table saturation is bit-identical to the
original numpy formula (rule.shade_ratio must not change when it gets faster)."""
import cv2
import numpy as np

from line_follower import vision


def _sat_ref(bgr):
    mx = bgr.max(axis=2).astype(np.float32)
    mn = bgr.min(axis=2).astype(np.float32)
    return np.clip(255.0 * (mx - mn) / (mx + 1.0), 0, 255).astype(np.uint8)


def _reject_shaded_ref(line, valid, bgr, theta=0.0, x_max=vision.X_FAR, scale=1.0, ratio=2.5, min_ground=0.06):
    crop, m, r0 = vision.roi_view(bgr, theta, x_max, scale)
    sbev = cv2.warpPerspective(_sat_ref(crop), m, (vision.BW, vision.BH - r0), flags=cv2.INTER_LINEAR)
    lsub = line[r0:]
    ground = (valid[r0:] > 0) & (lsub == 0)
    if not ground.any():
        return line
    g = float(np.median(sbev[ground]))
    if g < 255.0 * min_ground:
        return line
    out = line.copy()
    out[r0:] = np.where(sbev.astype(np.float32) > ratio * g, 0, lsub).astype(np.uint8)
    return out


def test_saturation_all_max_min_pairs():
    # every (max, min) pair, with the max in each channel position
    pix = np.array([[a, c, c] for a in range(256) for c in range(a + 1)], np.uint8).reshape(-1, 1, 3)
    for order in ([0, 1, 2], [1, 0, 2], [2, 1, 0]):
        p = np.ascontiguousarray(pix[:, :, order])
        assert np.array_equal(vision.saturation_u8(p), _sat_ref(p))


def test_saturation_non_contiguous_crop():
    rng = np.random.default_rng(1)
    img = rng.integers(0, 256, (480, 640, 3), dtype=np.uint8)
    crop = img[123:301, 17:600]          # a roi_view-style slice (row stride != width)
    assert np.array_equal(vision.saturation_u8(crop), _sat_ref(crop))


def test_reject_shaded_matches_reference():
    rng = np.random.default_rng(2)
    for _ in range(5):
        bgr = rng.integers(0, 256, (vision.H, vision.W, 3), dtype=np.uint8)
        bgr = cv2.GaussianBlur(bgr, (0, 0), 3)       # smooth like a camera image
        line = (rng.random((vision.BH, vision.BW)) > 0.97).astype(np.uint8) * 255
        valid = np.ones((vision.BH, vision.BW), np.uint8)
        for ratio in (1.2, 2.0, 3.0):
            got = vision.reject_shaded(line, valid, bgr, 0.02, 1.1, 1.0, ratio=ratio)
            ref = _reject_shaded_ref(line, valid, bgr, 0.02, 1.1, 1.0, ratio=ratio)
            assert np.array_equal(got, ref)
