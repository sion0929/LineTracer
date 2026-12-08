#!/usr/bin/env python3
"""Side-by-side comparison video: deployed black-hat overlay vs overlay_blackhat_mat1209.

Every camera frame of a bag goes through the runtime RulePerception.process() twice (same pitch,
x_far 1.10, calib from gt_builder). Colours everywhere: yellow = both detect, green = only the new
setting, red = only the current setting.

usage: render_compare_video.py OUT_DIR BAG [BAG ...]
"""
import concurrent.futures
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

THIS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(THIS_DIR))
import e2e_runtime_check as e  # noqa: E402

gb, vision = e.gb, e.vision
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
OLD_K, NEW_K = "deployed(36/.18)", "WINNER"
YEL, GRN, RED = (0, 230, 255), (60, 230, 60), (40, 40, 255)
W_OUT, H_OUT = 1280, 720
TL_Y0, TL_H = 560, 150          # timeline box (left column)


def _text(img, xy, s, size, color=(255, 255, 255)):
    pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
    ImageDraw.Draw(pil).text(xy, s, font=ImageFont.truetype(FONT, size), fill=color[::-1])
    img[:] = cv2.cvtColor(np.asarray(pil), cv2.COLOR_RGB2BGR)


def _template(bag, split):
    t = np.full((H_OUT, W_OUT, 3), 24, np.uint8)
    _text(t, (660, 2), "지금 설정  (min 36 / rel 0.18)  —  노랑: 둘 다, 빨강: 지금 설정만", 17)
    _text(t, (660, 362), "새 설정  overlay_blackhat_mat1209  —  노랑: 둘 다, 초록: 새 설정만", 17)
    _text(t, (10, 488), f"{bag}  ({split})   카메라 + 두 설정 차이", 18)
    _text(t, (10, 514), "노랑 = 둘 다 잡음   초록 = 새 설정만 잡음   빨강 = 지금 설정만 잡음", 16, (210, 210, 210))
    _text(t, (10, 538), "아래 그래프: 프레임별 초록(위) / 빨강(아래) 칸 수, 흰 선 = 지금 위치", 14, (170, 170, 170))
    return t


def _process(bag, perc_old, perc_new, keep_frames):
    """Yield (stamp, undistorted bgr, bev, valid, old, new) for every camera frame."""
    th, xf = gb.BASE_PITCH_RAD, gb.X_FAR_EVAL
    r0 = vision.roi_row0(xf)
    mcap = sorted((e.BAG_ROOT / bag).glob("*.mcap"))[0]
    for data in gb.iter_topic(mcap, "/camera/image_raw"):
        bgr, ts = gb.decode_ros_image(data)
        und = vision.undistort(bgr)
        gray_u = vision.undistort(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
        old = perc_old.process(und, gray_u, th, xf)
        new = perc_new.process(und, gray_u, th, xf)
        o, n = old.line[r0:] > 0, new.line[r0:] > 0
        if keep_frames:
            bev, _, _ = vision.bev_roi(und, th, xf, scale=1.0)
            yield ts, und, bev, old.valid[r0:] > 0, o, n
        else:
            yield ts, None, None, None, o, n


def _bev_panel(bev, valid, o, n, which):
    p = bev.copy()
    p[~valid] = (p[~valid] * 0.25).astype(np.uint8)
    both = o & n
    if which == "old":
        p[o & ~n] = RED
    else:
        p[n & ~o] = GRN
    p[both] = YEL
    return cv2.resize(p, (640, int(round(p.shape[0] * 2))), interpolation=cv2.INTER_NEAREST)


def _camera_panel(und, o, n):
    th, xf = gb.BASE_PITCH_RAD, gb.X_FAR_EVAL
    crop, m, _ = vision.roi_view(und, th, xf, 1.0)
    u0, _, v0, _ = vision._roi_box(th, xf, vision.ROI_MARGIN)
    diff = np.zeros(o.shape + (3,), np.uint8)
    diff[o & ~n] = RED
    diff[n & ~o] = GRN
    diff[o & n] = YEL
    back = cv2.warpPerspective(diff, m, (crop.shape[1], crop.shape[0]),
                               flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP)
    img = und.copy()
    sub = img[v0:v0 + crop.shape[0], u0:u0 + crop.shape[1]]
    hit = back.any(axis=2)
    sub[hit] = back[hit]
    return img


def _timeline(gain, loss, t_rel, dur):
    box = np.full((TL_H, 620, 3), 36, np.uint8)
    mid = TL_H // 2
    cv2.line(box, (0, mid), (619, mid), (90, 90, 90), 1)
    top = max(60.0, float(np.percentile(np.r_[gain, loss], 99.5)))
    xs = (t_rel / max(dur, 1e-6) * 619).astype(int)
    for x, g, l in zip(xs, gain, loss):
        if g > 0:
            cv2.line(box, (x, mid), (x, mid - int(min(1.0, g / top) * (mid - 2))), GRN, 1)
        if l > 0:
            cv2.line(box, (x, mid), (x, mid + int(min(1.0, l / top) * (mid - 2))), RED, 1)
    return box


def render_bag(args):
    out_dir, bag, split = args
    cv2.setNumThreads(1)
    mk = lambda k: e.RulePerception(e.FakeNode(dict(e.BASE, **e.CONFIGS[k])))  # noqa: E731
    p_old, p_new = mk(OLD_K), mk(NEW_K)
    # pass 1: per-frame difference counts for the timeline
    stamps, gain, loss, both = [], [], [], []
    for ts, _, _, _, o, n in _process(bag, p_old, p_new, keep_frames=False):
        stamps.append(ts)
        gain.append(int((n & ~o).sum()))
        loss.append(int((o & ~n).sum()))
        both.append(int((o & n).sum()))
    stamps = np.asarray(stamps)
    gain, loss, both = map(np.asarray, (gain, loss, both))
    t_rel = stamps - stamps[0]
    dur = float(t_rel[-1])
    fps = (len(stamps) - 1) / max(dur, 1e-6)
    tl = _timeline(gain, loss, t_rel, dur)
    tmpl = _template(bag, split)
    out = Path(out_dir) / f"compare_{bag}.mp4"
    vw = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"avc1"), fps, (W_OUT, H_OUT))
    if not vw.isOpened():
        out = out.with_suffix(".mp4")
        vw = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), fps, (W_OUT, H_OUT))
    # pass 2: render
    for i, (ts, und, bev, valid, o, n) in enumerate(_process(bag, p_old, p_new, keep_frames=True)):
        f = tmpl.copy()
        f[0:480, 0:640] = _camera_panel(und, o, n)
        top = _bev_panel(bev, valid, o, n, "old")
        bot = _bev_panel(bev, valid, o, n, "new")
        f[26:26 + top.shape[0], 640:1280] = top
        f[386:386 + bot.shape[0], 640:1280] = bot
        box = tl.copy()
        x = int(t_rel[i] / max(dur, 1e-6) * 619)
        cv2.line(box, (x, 0), (x, TL_H - 1), (255, 255, 255), 1)
        f[TL_Y0:TL_Y0 + TL_H, 10:630] = box
        cv2.putText(f, f"t={t_rel[i]:6.2f}s  frame {i}", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        cv2.putText(f, f"both {both[i]:4d}  new-only {gain[i]:4d}  current-only {loss[i]:4d}",
                    (10, H_OUT - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1)
        vw.write(f)
    vw.release()
    return {"bag": bag, "split": split, "video": str(out), "frames": len(stamps), "fps": round(fps, 2),
            "dur_s": round(dur, 1), "both_px": int(both.sum()), "new_only_px": int(gain.sum()),
            "current_only_px": int(loss.sum()),
            "t_rel": t_rel.round(3).tolist(), "gain": gain.tolist(), "loss": loss.tolist(), "both": both.tolist()}


def main():
    out_dir = Path(sys.argv[1])
    out_dir.mkdir(parents=True, exist_ok=True)
    split_of = {b: s for s, bs in e.SPLITS.items() for b in bs}
    bags = sys.argv[2:]
    with concurrent.futures.ProcessPoolExecutor(max_workers=len(bags)) as ex:
        res = list(ex.map(render_bag, [(str(out_dir), b, split_of.get(b, "?")) for b in bags]))
    for r in res:
        print(f"{r['bag']:10s} {r['split']:5s} {r['frames']:5d} frames {r['fps']:5.1f} fps {r['dur_s']:6.1f}s | "
              f"both {r['both_px']:8d}  new-only {r['new_only_px']:7d}  current-only {r['current_only_px']:6d} -> {r['video']}")
    (out_dir / "compare_stats.json").write_text(json.dumps(res), encoding="utf-8")


if __name__ == "__main__":
    main()
