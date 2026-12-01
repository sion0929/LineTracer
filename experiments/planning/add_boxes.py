#!/usr/bin/env python3
"""Copy tuning maps with boxes on early straight stretches (obstacle-avoidance tests).

For each input map (JSON + SDF next to it), boxes are put on straight parts of the route
(heading change < 5 deg over +-0.3 m), clear of every other part of the track (>= 0.45 m), of
ramps and of the start / finish, between --from and --to metres along the route: the first one
on the line, the next ones >= 1.2 m further on, on the line or 0.22-0.28 m beside it. Box sizes
and SDF / JSON format follow experiments/worlds/gen_world.py, so bench.py --backend obstacle
scores them (contacts, detours).

  python3 experiments/planning/add_boxes.py experiments/worlds/suites/decoy1000/part0/maps/decoy_00{00..19}.json \
      --out experiments/worlds/suites/decoy_boxes --boxes 2 --seed 1
"""
import argparse
import json
import math
import random
from pathlib import Path

import numpy as np

BOX_SDF = '''    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 {yaw}</pose>
      <link name="body">
        <collision name="box_collision">
          <pose>0 0 0 0 0 0</pose>
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        </collision>
        <visual name="box_visual">
          <pose>0 0 0 0 0 0</pose>
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material>
            <ambient>{r} {g} {b} 1</ambient>
            <diffuse>{r} {g} {b} 1</diffuse>
            <specular>0 0 0 1</specular>
          </material>
        </visual>
      </link>
    </model>
'''


def on_ramp(meta, x, y, pad=0.5):
    for r in meta.get('ramps', []) or []:
        if not r or 'heading' not in r:
            continue
        h = r['heading']
        L = r['up'] + r['deck'] + r['down']
        dx, dy = x - r['x0'], y - r['y0']
        u = dx * math.cos(h) + dy * math.sin(h)
        w = -dx * math.sin(h) + dy * math.cos(h)
        if -pad < u < L + pad and abs(w) < r.get('width', 0.66) / 2 + pad:
            return True
    return False


def candidates(meta, a0, a1):
    cl = np.asarray(meta['centerline'], float)[:, :2]
    arc = np.asarray(meta['arc_m'], float)
    head = np.arctan2(np.gradient(cl[:, 1]), np.gradient(cl[:, 0]))
    others = [np.asarray(p, float)[:, :2] for p in meta.get('painted', [])] + \
        [np.asarray(p, float)[:, :2] for p in meta.get('markings', [])]
    out = []
    for k in range(len(cl)):
        if not (a0 <= arc[k] <= a1):
            continue
        win = np.abs(arc - arc[k]) <= 0.3
        dh = np.abs((head[win] - head[k] + np.pi) % (2 * np.pi) - np.pi)
        if dh.max() > math.radians(5):
            continue
        far = np.abs(arc - arc[k]) > 0.6
        if far.any() and np.min(np.hypot(*(cl[far] - cl[k]).T)) < 0.45:
            continue
        if any(np.min(np.hypot(*(o - cl[k]).T)) < 0.45 and
               np.min(np.hypot(*(o - cl[k]).T)) > 0.03 for o in others if len(o)):
            continue
        if on_ramp(meta, *cl[k]):
            continue
        out.append((float(arc[k]), float(cl[k, 0]), float(cl[k, 1]), float(head[k])))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('maps', nargs='+')
    ap.add_argument('--out', required=True)
    ap.add_argument('--boxes', type=int, default=2)
    ap.add_argument('--from', dest='a0', type=float, default=1.2)
    ap.add_argument('--to', dest='a1', type=float, default=4.5)
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()
    out = Path(a.out) / 'maps'
    out.mkdir(parents=True, exist_ok=True)
    listing = []
    for mp in a.maps:
        mp = Path(mp)
        meta = json.loads(mp.read_text())
        rng = random.Random(f'{a.seed}-{mp.stem}')
        cand = candidates(meta, a.a0, a.a1)
        boxes = []
        for arc, x, y, h in cand:
            if len(boxes) >= a.boxes:
                break
            if boxes and arc - boxes[-1]['arc'] < 1.2:
                continue
            lat = 0.0 if not boxes or rng.random() < 0.6 else rng.choice((-1, 1)) * rng.uniform(0.22, 0.28)
            size = [rng.uniform(0.11, 0.19), rng.uniform(0.11, 0.18), rng.uniform(0.12, 0.22)]
            bx, by = x - lat * math.sin(h), y + lat * math.cos(h)
            boxes.append({'arc': arc, 'name': f'obstacle_{len(boxes) + 1:02}',
                          'pose': [bx, by, size[2] / 2, 0, 0, h + rng.uniform(-0.3, 0.3)],
                          'size': size, 'rgba': [rng.uniform(0.18, 0.76) for _ in range(3)] + [1.0],
                          'on_line': lat == 0.0})
        if not boxes:
            print(f'{mp.stem}: no room for a box, skipped')
            continue
        sdf = mp.with_suffix('.sdf').read_text()
        models = ''.join(BOX_SDF.format(name=b['name'], x=b['pose'][0], y=b['pose'][1], z=b['pose'][2],
                                        yaw=b['pose'][5], sx=b['size'][0], sy=b['size'][1], sz=b['size'][2],
                                        r=b['rgba'][0], g=b['rgba'][1], b=b['rgba'][2]) for b in boxes)
        k = sdf.rindex('</world>')
        sdf = sdf[:k] + models + sdf[k:]
        # meshes referenced relative to the map ('./x.stl') are copied next to the copy
        import re
        import shutil
        for rel in set(re.findall(r'<uri>\./([^<]+)</uri>', sdf)):
            shutil.copy2(mp.parent / rel, out / rel)
        meta['obstacles'] = [{k2: v for k2, v in b.items() if k2 != 'arc'} for b in boxes]
        name = mp.stem + '_box'
        (out / f'{name}.json').write_text(json.dumps(meta, indent=1))
        (out / f'{name}.sdf').write_text(sdf)
        listing.append(str(out / f'{name}.sdf'))
        print(f'{name}: ' + ', '.join(f'{b["arc"]:.2f} m {"on line" if b["on_line"] else "beside"}' for b in boxes))
    (Path(a.out) / 'list.txt').write_text('\n'.join(listing) + '\n')


if __name__ == '__main__':
    main()
