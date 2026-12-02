#!/usr/bin/env python3
"""Tile tracks (gen_tiles.py, official-like 22 cm tiles) with box obstacles.

Each map gets 1-4 boxes on level, straight parts of the route (not on a ramp, a crossing, a corner,
the first 1.2 m or the last 0.6 m), at least 0.6 m apart along the route. A box is either
  'on_line'  centred on the line (blocks the route: planning / control must go round it), or
  'side'     beside the line, its near face 4-14 cm from the line centre (must not be hit, must not
             become a false line).
Sizes and colours follow gen_world.py (obstacles100): 11-19 x 11-18 x 12-22 cm, random RGB 0.18-0.76
(dark boxes included: the hardest case for a dark-line detector). The JSON gets
obstacles=[{name, pose[6], size[3], rgba[4], kind, s}], the SDF the matching static box models.

Splits (rule R8): obs_000-199 train, 200-249 val, 250-299 test (final checks only).

    python3 experiments/worlds/gen_obstacle_tiles.py --n 300 --preview
"""
import argparse
import json
import math
import random
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gen_tiles as GT  # noqa: E402
import gen_world as GW  # noqa: E402

LINE_HALF = 0.01


def straight_ok(c, arc, k, half=0.30):
    """Heading change within +-half m of route index k is below 4 deg."""
    i0 = int(np.searchsorted(arc, arc[k] - half))
    i1 = min(len(arc) - 1, int(np.searchsorted(arc, arc[k] + half)))
    if i1 - i0 < 4:
        return False
    h = np.unwrap(np.arctan2(np.diff(c[i0:i1 + 1, 1]), np.diff(c[i0:i1 + 1, 0])))
    return float(h.max() - h.min()) < math.radians(4.0)


def ramp_clear(meta, x, y, margin=0.35):
    for r in meta.get("ramps") or []:
        L = r["up"] + r["deck"] + r["down"]
        cs, sn = math.cos(r["heading"]), math.sin(r["heading"])
        u = (x - r["x0"]) * cs + (y - r["y0"]) * sn
        v = -(x - r["x0"]) * sn + (y - r["y0"]) * cs
        if -margin < u < L + margin and abs(v) < r.get("width", 0.66) / 2 + margin:
            return False
    return True


def ink_points(meta):
    pts = [np.asarray(meta["centerline"])[:, :2]]
    for line in meta.get("painted", []) + meta.get("markings", []):
        if len(line) > 1:
            a = np.asarray(line, float)[:, :2]
            # densify to 1 cm
            seg = []
            for p, q in zip(a, a[1:]):
                n = max(1, int(math.hypot(*(q - p)) / 0.01))
                seg.append(p + (q - p) * np.linspace(0, 1, n, endpoint=False)[:, None])
            seg.append(a[-1:])
            pts.append(np.concatenate(seg))
    return np.concatenate(pts)


def footprint(x, y, yaw, size, n=6):
    """Points on the box outline and inside (ground footprint)."""
    w, d = size[0] / 2, size[1] / 2
    u, v = np.meshgrid(np.linspace(-w, w, n), np.linspace(-d, d, n))
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + u.ravel() * c - v.ravel() * s, y + u.ravel() * s + v.ravel() * c], 1)


def place_boxes(rng, meta, count):
    c = np.asarray(meta["centerline"], float)[:, :2]
    arc = np.asarray(meta["arc_m"], float)
    ink = ink_points(meta)
    L = arc[-1]
    cand = [k for k in range(len(c)) if 1.2 < arc[k] < L - 0.6 and k % 3 == 0]
    rng.shuffle(cand)
    boxes = []
    for k in cand:
        if len(boxes) >= count:
            break
        if not straight_ok(c, arc, k):
            continue
        if any(abs(arc[k] - b["s"]) < 0.6 for b in boxes):
            continue
        x, y = c[k]
        # a crossing / other route part nearby: skip
        far = np.abs(arc - arc[k]) > 0.6
        if np.any(np.hypot(c[far, 0] - x, c[far, 1] - y) < 0.45):
            continue
        if not ramp_clear(meta, x, y):
            continue
        k2 = min(len(c) - 1, k + 2)
        h = math.atan2(c[k2, 1] - c[k, 1], c[k2, 0] - c[k, 0])
        size = [rng.uniform(0.11, 0.19), rng.uniform(0.11, 0.18), rng.uniform(0.12, 0.22)]
        kind = "on_line" if rng.random() < 0.5 else "side"
        yaw = h + rng.uniform(-0.30, 0.30)
        bx, by = x, y
        if kind == "side":
            # half extent across the line (rotated box), then the near-face gap 4-14 cm
            across = abs(size[0] / 2 * math.sin(yaw - h)) + abs(size[1] / 2 * math.cos(yaw - h))
            off = (across + rng.uniform(0.04, 0.14)) * rng.choice((-1, 1))
            bx, by = x - off * math.sin(h), y + off * math.cos(h)
        fp = footprint(bx, by, yaw, size)
        if not (0.1 < fp[:, 0].min() and fp[:, 0].max() < meta["mat_bounds"][2] - 0.1
                and 0.1 < fp[:, 1].min() and fp[:, 1].max() < meta["mat_bounds"][3] - 0.1):
            continue
        dmin = np.min(np.hypot(ink[:, None, 0] - fp[None, :, 0], ink[:, None, 1] - fp[None, :, 1]), axis=1)
        own = np.hypot(ink[:, 0] - x, ink[:, 1] - y) < 0.35
        if kind == "side" and np.any(dmin < LINE_HALF + 0.02):
            continue                                   # a side box never covers any line
        if np.any((dmin < 0.03) & ~own):
            continue                                   # never on another line (crossing, marking)
        boxes.append({"name": f"obstacle_{len(boxes) + 1:02}",
                      "pose": [round(bx, 4), round(by, 4), round(size[2] / 2, 4), 0, 0, round(yaw, 4)],
                      "size": [round(v, 4) for v in size],
                      "rgba": [round(rng.uniform(0.18, 0.76), 3) for _ in range(3)] + [1.0],
                      "kind": kind, "on_line": kind == "on_line", "s": round(float(arc[k]), 3)})
    return boxes


def add_to_sdf(sdf, boxes):
    tree = ET.parse(sdf)
    world = tree.getroot().find("world")
    for b in boxes:
        model = GW.add(world, "model", name=b["name"])
        GW.add(model, "static", "true")
        GW.add(model, "pose", b["pose"])
        GW.surface(GW.add(model, "link", name="body"), "box", b["size"], (0,) * 6, b["rgba"])
    ET.indent(tree)
    tree.write(sdf, encoding="utf-8", xml_declaration=True)


def preview(out, names):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    (out / "previews").mkdir(exist_ok=True)
    for page in range(0, len(names), 30):
        fig, axes = plt.subplots(5, 6, figsize=(18, 15))
        for ax, n in zip(axes.ravel(), names[page:page + 30]):
            m = json.loads((out / "maps" / f"{n}.json").read_text())
            for line in m.get("painted", [m["centerline"]]) + m.get("markings", []):
                a = np.asarray(line)
                ax.plot(a[:, 0], a[:, 1], "k-", lw=0.8)
            for r in m.get("ramps") or []:
                ax.plot(r["x0"], r["y0"], "^", color="#c2561a", ms=5)
            for b in m["obstacles"]:
                fp = footprint(b["pose"][0], b["pose"][1], b["pose"][5], b["size"], 2)[[0, 1, 3, 2]]
                ax.add_patch(Polygon(fp, closed=True, color=b["rgba"][:3],
                                     ec="red" if b["kind"] == "on_line" else "blue", lw=1.2))
            ax.set_title(f"{n}  on {sum(b['kind'] == 'on_line' for b in m['obstacles'])} "
                         f"side {sum(b['kind'] == 'side' for b in m['obstacles'])}", fontsize=8)
            ax.set_aspect("equal")
            ax.set_xlim(0, 3.3)
            ax.set_ylim(0, 3.3)
            ax.set_xticks([])
            ax.set_yticks([])
        for ax in axes.ravel()[len(names[page:page + 30]):]:
            ax.axis("off")
        fig.tight_layout()
        fig.savefig(out / "previews" / f"page_{page // 30:02d}.png", dpi=70)
        plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=300)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", type=Path, default=HERE / "suites" / "obstacles_tiles300")
    ap.add_argument("--boxes", default="1-4")
    ap.add_argument("--preview", action="store_true")
    a = ap.parse_args()
    out = a.out.resolve()
    (out / "maps").mkdir(parents=True, exist_ok=True)
    lo, hi = (int(v) for v in a.boxes.split("-"))
    rng = random.Random(a.seed)
    names, rows = [], []
    i = 0
    while len(names) < a.n:
        r = GT.make(rng, len(names), out, rng.randint(50, 72), rng.randint(1, 2), 0.5, 0.85, 0, "obs")
        i += 1
        if r is None:
            continue
        name, meta = r
        boxes = place_boxes(rng, meta, rng.randint(lo, hi))
        if not boxes:
            for f in (out / "maps").glob(f"{name}.*"):
                f.unlink()
            continue
        meta["obstacles"] = boxes
        meta["case"]["params"]["obstacles"] = len(boxes)
        meta["case"]["params"]["on_line"] = sum(b["kind"] == "on_line" for b in boxes)
        (out / "maps" / f"{name}.json").write_text(json.dumps(meta, separators=(",", ":")) + "\n")
        add_to_sdf(out / "maps" / f"{name}.sdf", boxes)
        names.append(name)
        rows.append((name, meta["case"]["length_m"], meta["case"]["params"]))
    split = lambda k: "train" if k < 200 else "val" if k < 250 else "test"  # noqa: E731
    with (out / "index.csv").open("w") as f:
        f.write("map,split,length_m,tiles,corners,arcs,crossings,hill,boxes,on_line\n")
        for k, (n, L, p) in enumerate(rows):
            f.write(f"{n},{split(k)},{L},{p['tiles']},{p['corners']},{p['arcs']},{p['crossings']},"
                    f"{int(p['hill'])},{p['obstacles']},{p['on_line']}\n")
    for sp in ("train", "val", "test"):
        (out / f"list_{sp}.txt").write_text("".join(
            f"{(out / 'maps' / (n + '.json')).relative_to(HERE.parents[1])}\n"
            for k, n in enumerate(names) if split(k) == sp))
    nb = sum(p["obstacles"] for _, _, p in rows)
    no = sum(p["on_line"] for _, _, p in rows)
    print(f"{len(names)} maps ({i} tries) -> {out}: {nb} boxes, {no} on the line, {nb - no} beside it")
    if a.preview:
        preview(out, names)


if __name__ == "__main__":
    main()
