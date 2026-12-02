#!/usr/bin/env python3
"""Test maps for the planning team: one situation per track, scoring metadata in "plan".

Built on gen_cases.py (turtle program -> centre line, distractor paint, ramps, gaps).
Every map JSON gets a "plan" key (decision points with arc length s on the stored
'centerline', decoy ends, gaps, finish T, ramps). Deterministic: no random numbers are
drawn; the "seed" field of a map is 20000 + id (outside every range of docs/MAPS.md).

  python3 experiments/worlds/gen_plan_cases.py [--out DIR] [--groups a,b] [--no-preview]
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gen_cases as GC  # noqa: E402

LEAD_IN, LEAD_OUT = GC.LEAD_IN, GC.LEAD_OUT
SEED0 = 20000
SHARP = 0.012          # "radius 0" for turns >= 130 deg: 1.2 cm arc (a mitred SQ corner would spike)
R11 = 0.11
RAMP3 = (0.44, 0.44, 0.44)
MIN_LEN = 3.1
VAL_MOD, VAL_REM = 5, 4   # split: id % 5 == 4 -> val

GROUP_ORDER = ["loop_recross", "acute_hairpin", "short_finish", "shallow_y", "multi_gap", "ramp_corner",
               "dark_marks", "control_plain", "dead_end_cross", "false_straight", "t_or_finish",
               "corner_chain", "near_parallel", "double_cross", "cross_after_ramp"]


# ------------------------------------------------------------------ small helpers
def lr(deg):
    return "left" if deg > 0 else "right"


def corner(r, deg):
    if r == 0:
        return ("SQ", deg) if abs(deg) < 130 else ("A", SHARP, deg)
    return ("A", r, deg)


def pt(mk, fwd=0.0, left=0.0):
    x, y, h = mk[0], mk[1], mk[2]
    return (x + fwd * math.cos(h) - left * math.sin(h), y + fwd * math.sin(h) + left * math.cos(h))


def line_at(mk, rel, a0, a1):
    """Straight paint through the mark point with heading h+rel, from -a0 to +a1."""
    x, y, h = mk[0], mk[1], mk[2] + rel
    return GC.ray(x - a0 * math.cos(h), y - a0 * math.sin(h), h, a0 + a1)


def ray_from(p, heading, length):
    return GC.ray(p[0], p[1], heading, length)


def pose_at(pts, s):
    arc = GC.arc_of(pts)
    for i in range(len(pts) - 1):
        if arc[i + 1] >= s - 1e-12:
            t = (s - arc[i]) / max(arc[i + 1] - arc[i], 1e-12)
            a, b = pts[i], pts[i + 1]
            return (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), math.atan2(b[1] - a[1], b[0] - a[0]))
    a, b = pts[-2], pts[-1]
    return (b[0], b[1], math.atan2(b[1] - a[1], b[0] - a[0]))


def insert_pts(pts, svals):
    arc = GC.arc_of(pts)
    ins, k, out = sorted(svals), 0, [pts[0]]
    for i in range(len(pts) - 1):
        while k < len(ins) and ins[k] < arc[i + 1] - 1e-9:
            if ins[k] > arc[i] + 1e-9:
                t = (ins[k] - arc[i]) / (arc[i + 1] - arc[i])
                out.append((pts[i][0] + t * (pts[i + 1][0] - pts[i][0]), pts[i][1] + t * (pts[i + 1][1] - pts[i][1])))
            k += 1
        out.append(pts[i + 1])
    return out


def D(s, kind, correct, decoy=None, notes=""):
    return {"s": s, "kind": kind, "correct": correct, "decoy_end": decoy, "notes": notes}


def corner_decs(M, corners, notes=""):
    return [D(M[n][3], "corner", lr(d), None, notes) for n, d in corners]


def fit_prog(items, total):
    """items: ('S', w) weighted straight, ('F', L) fixed straight, ('C', r, deg) corner (marked c0, c1, ...),
    ('RAMP', up, deck, down, h), raw commands. total = whole route length incl. lead-in/out."""
    fixed, wsum = LEAD_IN + LEAD_OUT, 0.0
    for it in items:
        if it[0] == "S":
            wsum += it[1]
        elif it[0] == "F":
            fixed += it[1]
        elif it[0] == "C" and (it[1] > 0 or abs(it[2]) >= 130):
            fixed += (it[1] or SHARP) * math.radians(abs(it[2]))
        elif it[0] == "RAMP":
            fixed += sum(it[1:4])
    u = (total - fixed) / wsum
    assert u > 0.05, (items, total)
    prog, corners = [], []
    for it in items:
        if it[0] == "S":
            prog.append(("S", it[1] * u))
        elif it[0] == "F":
            prog.append(("S", it[1]))
        elif it[0] == "C":
            name = f"c{len(corners)}"
            prog += [("MARK", name), corner(it[1], it[2])]
            corners.append((name, it[2]))
        else:
            prog.append(it)
    return prog, corners


def wavy(m, r, a, tag):
    prog = [("MARK", tag + "a"), ("A", r, m * a), ("MARK", tag + "b"), ("A", r, -2 * m * a), ("MARK", tag + "c"), ("A", r, m * a)]
    return prog, [(tag + "a", m * a), (tag + "b", -m * a), (tag + "c", m * a)]


def zig(m, a, ln, tag):
    prog = [("MARK", tag + "a"), ("SQ", m * a), ("S", ln), ("MARK", tag + "b"), ("SQ", -2 * m * a), ("S", ln),
            ("MARK", tag + "c"), ("SQ", m * a)]
    return prog, [(tag + "a", m * a), (tag + "b", -m * a), (tag + "c", m * a)]


def blob(cx, cy, diam):
    R, rings, rho = diam / 2, [], diam / 2 - 0.01
    while rho > 0.0:
        if rho >= 0.008:
            rings.append([(cx + rho * math.cos(2 * math.pi * k / 24), cy + rho * math.sin(2 * math.pi * k / 24)) for k in range(25)])
        else:
            rings.append([(cx - 0.002, cy), (cx + 0.002, cy)])
            break
        rho -= 0.015
    return rings


def ramp_from_marks(M, r0, d0, d1, r1, height):
    x, y, h, s = M[r0]
    u = lambda a, b: (M[b][0] - M[a][0]) * math.cos(h) + (M[b][1] - M[a][1]) * math.sin(h)  # noqa: E731
    return {"x0": x, "y0": y, "heading": h, "up": u(r0, d0), "deck": u(d0, d1), "down": u(d1, r1),
            "height": height, "s0": s}


# ------------------------------------------------------------------ groups
# each group function yields (name, params, prog, post); m = +1 (left variant) / -1 (mirrored)
# post(M, pts, ramps) -> {"paint","gaps","dec","decoys","ramps","marks","finish_bar","expect_self","extra"}
def g_loop_recross(m):
    base = [(0.10, 90, 0.25, None), (0.10, 75, 0.40, None), (0.10, 60, 0.20, None), (0.18, 90, 0.35, None),
            (0.18, 75, 0.55, None), (0.18, 60, 0.80, None), (0.28, 90, 0.45, None), (0.28, 75, 0.30, None),
            (0.28, 60, 0.60, None), (0.14, 90, 0.75, None), (0.18, 90, 0.35, 0.05), (0.14, 75, 0.50, 0.04)]
    for r, th, d, hgt in base:
        al = 180 - th / 2
        g = -2 * r * math.sin(math.radians(th / 2)) + 2 * d * math.cos(math.radians(th / 2))
        assert g >= 0, (r, th, d)
        loop = [("MARK", "q"), ("A", r, m * al), ("S", g), ("A", r, m * al), ("MARK", "e"), ("S", d), ("MARK", "x2"), ("S", 0.5)]
        sim, _, sm = GC.run_program(loop)
        back = -sm["x2"][0]
        minx = min(p[0] for p in sim)
        assert back > 0.1, (r, th, d, back)
        if hgt is None:
            pre = [("S", max(0.2, back + 0.3 - LEAD_IN))]
        else:
            pre = [("S", 0.1), ("RAMP", *RAMP3, hgt), ("S", max(back, -minx) + 0.3)]
        name = f"r{round(r * 100):02d}_a{th}_d{round(d * 100):02d}" + ("_ramp" if hgt else "")
        params = {"loop_r_cm": round(r * 100), "cross_angle_deg": th, "exit_to_cross_cm": round(d * 100),
                  "ramp_h_cm": round(hgt * 100) if hgt else None}

        def post(M, pts, ramps, m=m):
            cr = GC.seg_intersections(pts, pts, same=True)
            assert len(cr) == 1, len(cr)
            i, t, j, u, p, ang = cr[0]
            arc = GC.arc_of(pts)
            s1 = arc[i] + t * math.dist(pts[i], pts[i + 1])
            s2 = arc[j] + u * math.dist(pts[j], pts[j + 1])
            dec = [D(s1, "cross", "straight", None, "first pass over the point that the loop will re-cross"),
                   D(M["q"][3], "corner", lr(m), None, "loop start"),
                   D(s2, "cross", "straight", None, "route re-crosses its own earlier path")]
            return {"dec": dec, "expect_self": 1, "extra": {"recross": {"s_first": round(s1, 4), "s_second": round(s2, 4),
                                                                      "xy": [p[0], p[1]], "angle_deg": round(ang, 1)}}}
        yield name, params, [*pre, *loop], post


def g_acute_hairpin(m):
    def simple(name, params, prog, corners):
        return name, params, prog, (lambda M, pts, ramps: {"dec": corner_decs(M, corners)})
    for deg, r in ((120, 0), (150, 0), (170, 0), (135, 0.08), (160, 0.12)):
        yield simple(f"t{deg}_r{round(r * 100):02d}", {"turn_deg": deg, "radius_cm": round(r * 100), "kind": "single"},
                     [("MARK", "c1"), corner(r, m * deg), ("S", 0.8)], [("c1", m * deg)])
    for r in (0.05, 0.15):
        yield simple(f"u_r{round(r * 100):02d}", {"turn_deg": 180, "radius_cm": round(r * 100), "kind": "hairpin"},
                     [("MARK", "c1"), ("A", r, m * 180), ("S", 0.8)], [("c1", m * 180)])
    for a, gap in ((150, 0.30), (170, 0.50)):
        yield simple(f"zz{a}_g{round(gap * 100):02d}", {"turn_deg": a, "radius_cm": 0, "kind": "double", "gap_cm": round(gap * 100)},
                     [("MARK", "c1"), corner(0, m * a), ("S", gap), ("MARK", "c2"), corner(0, -m * a), ("S", 0.6)],
                     [("c1", m * a), ("c2", -m * a)])
    yield simple("uu_r10_g40", {"turn_deg": 180, "radius_cm": 10, "kind": "double_hairpin", "gap_cm": 40},
                 [("MARK", "c1"), ("A", 0.10, m * 180), ("S", 0.4), ("MARK", "c2"), ("A", 0.10, -m * 180), ("S", 0.6)],
                 [("c1", m * 180), ("c2", -m * 180)])
    yield simple("t150_r00_ramp", {"turn_deg": 150, "radius_cm": 0, "kind": "single", "ramp_h_cm": 5},
                 [("S", 0.2), ("RAMP", *RAMP3, 0.05), ("S", 1.5), ("MARK", "c1"), corner(0, m * 150), ("S", 0.8)], [("c1", m * 150)])
    yield simple("u_r10_ramp", {"turn_deg": 180, "radius_cm": 10, "kind": "hairpin", "ramp_h_cm": 4},
                 [("S", 0.2), ("RAMP", *RAMP3, 0.04), ("S", 1.7), ("MARK", "c1"), ("A", 0.10, m * 180), ("S", 0.8)], [("c1", m * 180)])


def g_short_finish(m):
    A = lambda: [("S", 1)]  # noqa: E731
    B = lambda: [("S", 1), ("C", 0, m * 90), ("S", 1)]  # noqa: E731
    C = lambda: [("S", 1), ("C", R11, m * 90), ("S", 1), ("C", R11, -m * 90), ("S", 1)]  # noqa: E731
    Dd = lambda: [("S", 1), ("C", 0, m * 90), ("F", 0.5), ("C", 0, m * 90), ("S", 1)]  # noqa: E731
    Rm = lambda: [("S", 1), ("RAMP", *RAMP3, 0.05), ("S", 1), ("C", 0, m * 90), ("S", 1)]  # noqa: E731
    for shape, fn, lens in (("straight", A, (6.0, 8.0, 9.9)), ("corner", B, (6.5, 8.0, 9.5)), ("s_r11", C, (7.0, 8.5, 9.9)),
                            ("u_sq", Dd, (6.0, 9.0)), ("corner_ramp", Rm, (8.0,))):
        for L in lens:
            prog, corners = fit_prog(fn(), L)
            yield (f"{shape}_L{L:.1f}", {"shape": shape, "total_length_m": L, "ramp_h_cm": 5 if "ramp" in shape else None}, prog,
                   (lambda M, pts, ramps, c=corners: {"dec": corner_decs(M, c)}))


def g_shallow_y(m):
    base = [(15, 20, None), (15, 60, None), (15, 150, None), (20, 40, None), (20, 100, None), (25, 30, None),
            (25, 80, None), (25, 150, None), (30, 20, None), (30, 60, None), (30, 120, None), (20, 100, 0.05)]
    for a, stub, hgt in base:
        pre = [("S", 0.3)] if not hgt else [("S", 0.2), ("RAMP", *RAMP3, hgt), ("S", 0.4)]
        prog = [*pre, ("MARK", "y"), ("SQ", m * a / 2), ("S", 1.6)]

        def post(M, pts, ramps, a=a, stub=stub, m=m):
            x, y, h, s = M["y"]
            hd = h - m * math.radians(a / 2)
            ln = ray_from((x, y), hd, stub / 100)
            end = ln[-1]
            return {"paint": [ln], "decoys": [end],
                    "dec": [D(s, "split", lr(m), end, f"Y split {a} deg (+-{a / 2} deg around the stem); the other branch is a {stub} cm dead end")]}
        yield f"a{a}_stub{stub}" + ("_ramp" if hgt else ""), {"y_angle_deg": a, "stub_cm": stub, "ramp_h_cm": round(hgt * 100) if hgt else None}, prog, post


def g_multi_gap(m):
    def gaps_post(starts, gl, kinds):
        def post(M, pts, ramps):
            gaps = [(s0, s0 + gl) for s0 in starts(M)]
            dec = [D(s0, "gap", kinds[i] if isinstance(kinds, list) else kinds, None, f"gap {round(gl * 100)} cm") for i, (s0, _) in enumerate(gaps)]
            return {"gaps": gaps, "dec": dec}
        return post
    for n, gl, sp in ((2, 3, 10), (2, 15, 60), (3, 5, 15), (3, 10, 30), (3, 15, 45), (4, 3, 10), (4, 8, 20), (4, 15, 60)):
        glm, spm = gl / 100, sp / 100
        span = n * (glm + spm) + 0.2
        yield f"straight_n{n}_g{gl:02d}_sp{sp:02d}", {"n_gaps": n, "gap_cm": gl, "spacing_cm": sp, "on": "straight"}, \
            [("S", 0.3), ("MARK", "g0"), ("S", span)], \
            gaps_post(lambda M, n=n, glm=glm, spm=spm: [M["g0"][3] + 0.05 + k * (glm + spm) for k in range(n)], glm, "straight")
    for n, gl, sp, r, ang in ((3, 6, 10, 0.35, 90), (2, 12, 15, 0.35, 90)):
        glm, spm = gl / 100, sp / 100
        yield f"arc_n{n}_g{gl:02d}_sp{sp:02d}", {"n_gaps": n, "gap_cm": gl, "spacing_cm": sp, "on": f"arc r{round(r * 100)} {ang} deg"}, \
            [("S", 0.3), ("MARK", "g0"), ("A", r, m * ang), ("S", 0.4)], \
            gaps_post(lambda M, n=n, glm=glm, spm=spm: [M["g0"][3] + 0.04 + k * (glm + spm) for k in range(n)], glm, lr(m))
    yield "corner_n3_g08_sp12", {"n_gaps": 3, "gap_cm": 8, "spacing_cm": 12, "on": "r11 corner (middle gap inside the arc)"}, \
        [("S", 0.3), ("MARK", "c"), ("A", R11, m * 90), ("S", 0.5)], \
        gaps_post(lambda M: [M["c"][3] - 0.21, M["c"][3] + 0.0, M["c"][3] + 0.2], 0.08, ["straight", lr(m), "straight"])
    yield "ramp_n3_g08_sp20", {"n_gaps": 3, "gap_cm": 8, "spacing_cm": 20, "on": "straight after ramp", "ramp_h_cm": 5}, \
        [("S", 0.2), ("RAMP", *RAMP3, 0.05), ("S", 0.3), ("MARK", "g0"), ("S", 1.2)], \
        gaps_post(lambda M: [M["g0"][3] + 0.05 + k * 0.28 for k in range(3)], 0.08, "straight")


def g_ramp_corner(m):
    H = 0.05

    def mk_post(corners, ramp_marks, hgt, extra_dec=None):
        def post(M, pts, ramps):
            return {"ramps": [ramp_from_marks(M, *ramp_marks, hgt)], "dec": corner_decs(M, corners, "corner on the ramp")}
        return post

    def deck(name, params, wig, corners, pre, post_len, hgt=H):
        prog = [("S", 0.3), ("MARK", "r0"), ("S", 0.44), ("MARK", "d0"), ("S", pre), *wig, ("S", post_len), ("MARK", "d1"),
                ("S", 0.44), ("MARK", "r1"), ("S", 0.3)]
        return name, {**params, "ramp_h_cm": round(hgt * 100)}, prog, mk_post(corners, ("r0", "d0", "d1", "r1"), hgt)
    w, c = wavy(m, 0.4, 30, "w")
    yield deck("deck_mid_wavy_r40_a30", {"where": "deck middle", "shape": "wavy", "r_cm": 40, "turn_deg": 30}, w, c, 0.25, 0.25)
    w, c = wavy(m, 0.3, 45, "w")
    yield deck("deck_mid_wavy_r30_a45", {"where": "deck middle", "shape": "wavy", "r_cm": 30, "turn_deg": 45}, w, c, 0.25, 0.25)
    w, c = zig(m, 25, 0.30, "w")
    yield deck("deck_mid_zig_a25", {"where": "deck middle", "shape": "zigzag", "turn_deg": 25, "leg_cm": 30}, w, c, 0.25, 0.25)
    w, c = zig(m, 35, 0.25, "w")
    yield deck("deck_mid_zig_a35", {"where": "deck middle", "shape": "zigzag", "turn_deg": 35, "leg_cm": 25}, w, c, 0.25, 0.25, 0.06)
    w, c = wavy(m, 0.4, 25, "w")
    yield deck("top_start_wavy_a25", {"where": "top (deck start)", "shape": "wavy", "r_cm": 40, "turn_deg": 25}, w, c, 0.0, 0.35)
    w, c = wavy(m, 0.4, 25, "w")
    yield deck("top_end_wavy_a25", {"where": "top (deck end)", "shape": "wavy", "r_cm": 40, "turn_deg": 25}, w, c, 0.35, 0.0)
    w, c = zig(m, 30, 0.25, "w")
    yield deck("top_start_zig_a30", {"where": "top (deck start)", "shape": "zigzag", "turn_deg": 30, "leg_cm": 25}, w, c, 0.0, 0.35)
    w, c = wavy(m, 0.4, 25, "w")
    prog = [("S", 0.3), ("MARK", "r0"), ("S", 0.1), *w, ("S", 0.1), ("MARK", "d0"), ("S", 0.3), ("MARK", "d1"), ("S", 0.44), ("MARK", "r1"), ("S", 0.3)]
    yield "slope_wavy_a25", {"where": "up slope", "shape": "wavy", "r_cm": 40, "turn_deg": 25, "ramp_h_cm": 4}, prog, \
        mk_post(c, ("r0", "d0", "d1", "r1"), 0.04)
    for r, d, hgt in ((0, 0.0, 0.05), (R11, 0.05, 0.07)):
        yield f"foot_in_r{round(r * 100):02d}_d{round(d * 100):02d}", {"where": "foot, corner before ramp", "radius_cm": round(r * 100),
                                                                      "dist_cm": round(d * 100), "ramp_h_cm": round(hgt * 100)}, \
            [("S", 0.2), ("MARK", "c"), corner(r, m * 90), ("S", d), ("RAMP", *RAMP3, hgt), ("S", 0.6)], \
            (lambda M, pts, ramps: {"dec": corner_decs(M, [("c", m * 90)], "corner right before the ramp foot")})
    for r, d, deg, hgt in ((0, 0.0, 90, 0.05), (R11, 0.05, 120, 0.04)):
        yield f"foot_out_r{round(r * 100):02d}_d{round(d * 100):02d}_t{deg}", {"where": "foot, corner after ramp", "radius_cm": round(r * 100),
                                                                           "dist_cm": round(d * 100), "turn_deg": deg, "ramp_h_cm": round(hgt * 100)}, \
            [("S", 0.3), ("RAMP", *RAMP3, hgt), ("S", d), ("MARK", "c"), corner(r, m * deg), ("S", 0.8)], \
            (lambda M, pts, ramps, deg=deg: {"dec": corner_decs(M, [("c", m * deg)], "corner right after the ramp foot")})


def g_dark_marks(m):
    def feat(name, params, prog, builder, corners=None):
        def post(M, pts, ramps):
            paint, info = [], []
            f = M["f"][3]
            for kind, s_off, left, a, size in builder:
                x, y, h = pose_at(pts, f + s_off)
                p = (x - left * math.sin(h), y + left * math.cos(h))
                if kind == "blob":
                    paint += blob(*p, size)
                    info.append({"kind": "blob", "xy": list(p), "diam_cm": round(size * 100, 1)})
                else:
                    ang = h + a
                    st = ray_from((p[0] - size / 2 * math.cos(ang), p[1] - size / 2 * math.sin(ang)), ang, size) if kind == "stroke" else \
                        ray_from(p, ang, size)
                    paint.append(st)
                    info.append({"kind": "stroke", "xy": list(p), "len_cm": round(size * 100, 1), "angle_deg": round(math.degrees(a))})
            return {"paint": paint, "marks": info, "dec": corner_decs(M, corners) if corners else []}
        return name, params, prog, post
    S = [("S", 0.5), ("MARK", "f"), ("S", 1.2)]
    d90, d60, d20 = math.pi / 2, math.pi / 3, math.radians(20)
    yield feat("blob4_beside", {"marks": "blob 4 cm, 5 cm beside"}, S, [("blob", 0.3, m * 0.05, 0, 0.04)])
    yield feat("blob6_touch", {"marks": "blob 6 cm touching the line"}, S, [("blob", 0.3, m * 0.04, 0, 0.06)])
    yield feat("blob8_on", {"marks": "blob 8 cm on the line"}, S, [("blob", 0.3, 0.0, 0, 0.08)])
    yield feat("stroke5_across90", {"marks": "stroke 5 cm across 90 deg"}, S, [("stroke", 0.3, 0.0, d90, 0.05)])
    yield feat("stroke10_across60", {"marks": "stroke 10 cm across 60 deg"}, S, [("stroke", 0.3, 0.0, d60, 0.10)])
    yield feat("stroke15_across90", {"marks": "stroke 15 cm across 90 deg"}, S, [("stroke", 0.3, 0.0, d90, 0.15)])
    yield feat("stroke10_beside", {"marks": "stroke 10 cm parallel, 4 cm beside"}, S, [("stroke", 0.3, m * 0.04, 0.0, 0.10)])
    yield feat("stroke15_touch20", {"marks": "stroke 15 cm leaving the line at 20 deg"}, S, [("ray", 0.3, 0.0, m * d20, 0.15)])
    yield feat("cluster4", {"marks": "4 blobs 4-6 cm within +-12 cm"}, S,
               [("blob", 0.0, m * 0.10, 0, 0.05), ("blob", 0.15, -m * 0.12, 0, 0.04), ("blob", 0.30, m * 0.06, 0, 0.06), ("blob", 0.45, -m * 0.09, 0, 0.04)])
    yield feat("arc_mix", {"marks": "2 strokes + 2 blobs around an r25 arc"},
               [("S", 0.3), ("MARK", "f"), ("A", 0.25, m * 90), ("S", 0.5)],
               [("stroke", 0.15, 0.0, d90, 0.10), ("blob", 0.30, -m * 0.07, 0, 0.05), ("stroke", 0.5, m * 0.05, d60, 0.08), ("blob", 0.7, m * 0.03, 0, 0.06)],
               [("f", m * 90)])
    yield feat("corner_outside", {"marks": "blob 6 cm outside a square corner + stroke after it"},
               [("S", 0.5), ("MARK", "f"), ("SQ", m * 90), ("S", 1.0)],
               [("blob", 0.05, -m * 0.05, 0, 0.06), ("stroke", 0.35, 0.0, d90, 0.10)], [("f", m * 90)])
    yield feat("ramp_blob6_stroke10", {"marks": "blob 6 cm beside + stroke 10 cm after a ramp", "ramp_h_cm": 5},
               [("S", 0.2), ("RAMP", *RAMP3, 0.05), ("S", 0.3), ("MARK", "f"), ("S", 1.2)],
               [("blob", 0.2, m * 0.04, 0, 0.06), ("stroke", 0.5, 0.0, d90, 0.10)])


def g_control_plain(m):
    cases = [
        ("L4_corner90_r00", 4.0, [("S", 1), ("C", 0, m * 90), ("S", 1)]),
        ("L5_corner90_r11", 5.0, [("S", 1), ("C", R11, m * 90), ("S", 1)]),
        ("L5_s_r11", 5.0, [("S", 1), ("C", R11, m * 90), ("F", 0.2), ("C", R11, -m * 90), ("S", 1)]),
        ("L6_u_sq", 6.0, [("S", 1), ("C", 0, m * 90), ("F", 0.4), ("C", 0, m * 90), ("S", 1)]),
        ("L6.5_zigzag3_r00", 6.5, [("S", 1), ("C", 0, m * 90), ("F", 0.5), ("C", 0, -m * 90), ("F", 0.5), ("C", 0, m * 90), ("S", 1)]),
        ("L7_arcs_r25", 7.0, [("S", 1), ("C", 0.25, m * 90), ("S", 0.5), ("C", 0.25, -m * 90), ("S", 0.5), ("C", 0.25, m * 90), ("S", 1)]),
        ("L8_mix4", 8.0, [("S", 1), ("C", 0, m * 90), ("S", 0.6), ("C", R11, m * 90), ("S", 1), ("C", 0, -m * 90), ("S", 0.6), ("C", R11, -m * 90), ("S", 1)]),
        ("L9_mix5", 9.0, [("S", 1), ("C", 0, m * 90), ("S", 1), ("C", R11, m * 90), ("S", 1), ("C", 0, -m * 90), ("F", 0.5), ("C", R11, -m * 90), ("S", 1), ("C", 0, m * 90), ("S", 1)]),
        ("L5.5_acute150", 5.5, [("S", 1), ("C", 0, m * 150), ("S", 1)]),
        ("L7.5_u_arc_r12", 7.5, [("S", 1), ("C", 0.12, m * 180), ("S", 1)]),
        ("L6_ramp_corner", 6.0, [("F", 0.2), ("RAMP", *RAMP3, 0.05), ("S", 1), ("C", 0, m * 90), ("S", 1)]),
    ]
    for name, L, items in cases:
        prog, corners = fit_prog(items, L)
        yield name, {"total_length_m": L, "corners": len(corners), "ramp_h_cm": 5 if "ramp" in name else None}, prog, \
            (lambda M, pts, ramps, c=corners: {"dec": corner_decs(M, c)})


def g_dead_end_cross(m):
    base = [(5, 90, 0.30, None), (15, 75, 0.0, None), (30, 90, 0.30, None), (60, 60, 0.30, None), (60, 90, 0.30, None),
            (120, 75, 0.0, None), (150, 90, 0.30, None), (150, 60, 0.30, None), (200, 90, 0.30, None), (200, 75, 0.30, None),
            (30, 60, 0.30, None), (60, 90, 0.30, 0.05)]
    for stub, ang, opp, hgt in base:
        pre = [("S", 0.7)] if not hgt else [("S", 0.2), ("RAMP", *RAMP3, hgt), ("S", 0.4)]
        prog = [*pre, ("MARK", "x"), ("SQ", m * ang), ("S", 1.4)]

        def post(M, pts, ramps, stub=stub, ang=ang, opp=opp, m=m):
            x, y, h, s = M["x"]
            st = ray_from((x, y), h, stub / 100)
            paint, decoys = [st], [st[-1]]
            if opp:
                oa = ray_from((x, y), h + m * math.radians(ang) + math.pi, opp)
                paint.append(oa)
                decoys.append(oa[-1])
            return {"paint": paint, "decoys": decoys,
                    "dec": [D(s, "cross", lr(m), st[-1], f"straight continuation is a {stub} cm dead end; route turns {ang} deg"
                              + ("; opposite arm 30 cm" if opp else "; T (no opposite arm)"))]}
        yield f"stub{stub:03d}_a{ang}" + ("_ramp" if hgt else ""), {"stub_cm": stub, "angle": ang, "opposite_arm_cm": round(opp * 100),
                                                                     "ramp_h_cm": round(hgt * 100) if hgt else None}, prog, post


def g_false_straight(m):
    base = [(0, 5, 90, None), (0, 10, 90, None), (0, 20, 90, None), (0, 40, 90, None), (R11, 5, 90, None), (R11, 15, 90, None),
            (R11, 30, 90, None), (R11, 40, 90, None), (0, 20, 120, None), (0, 30, 60, None), (R11, 20, 60, None), (0, 15, 90, 0.05)]
    for r, tail, deg, hgt in base:
        pre = [("S", 0.8)] if not hgt else [("S", 0.2), ("RAMP", *RAMP3, hgt), ("S", 0.4)]
        prog = [*pre, ("MARK", "c"), corner(r, m * deg), ("S", 1.2)]

        def post(M, pts, ramps, r=r, tail=tail, deg=deg, m=m):
            tl = r * math.tan(math.radians(deg) / 2)
            x, y, h, s = M["c"]
            ln = ray_from((x, y), h, tl + tail / 100)
            return {"paint": [ln], "decoys": [ln[-1]],
                    "dec": [D(s, "corner", lr(m), ln[-1], f"{deg} deg corner r{round(r * 100)}; straight tail {tail} cm beyond the corner vertex")]}
        yield f"r{round(r * 100):02d}_tail{tail:02d}_t{deg}" + ("_ramp" if hgt else ""), {"radius_cm": round(r * 100), "tail_cm": tail, "turn_deg": deg,
                                                                                         "ramp_h_cm": round(hgt * 100) if hgt else None}, prog, post


def g_t_or_finish(m):
    def fb(l, r):
        return (l, r) if m > 0 else (r, l)

    def finish(name, l, r, hgt=None):
        pre = [("S", 0.5)] if not hgt else [("S", 0.2), ("RAMP", *RAMP3, hgt), ("S", 0.4)]
        prog = [*pre, ("MARK", "c"), ("A", R11, m * 90), ("S", 1.0)]
        post = lambda M, pts, ramps: {"finish_bar": fb(l, r), "dec": corner_decs(M, [("c", m * 90)]),  # noqa: E731
                                      "extra": {"finish_bar_left_right_m": [l, r], "note": "left/right of the driving direction before mirroring: see finish_t"}}
        return name, {"role": "finish", "bar_left_cm": round(l * 100), "bar_right_cm": round(r * 100), "bar_total_cm": round((l + r) * 100),
                      "ramp_h_cm": round(hgt * 100) if hgt else None}, prog, post
    yield finish("fin_sym10", 0.05, 0.05)
    yield finish("fin_sym20", 0.10, 0.10)
    yield finish("fin_sym40", 0.20, 0.20)
    yield finish("fin_sym60", 0.30, 0.30)
    yield finish("fin_asym5_55", 0.05, 0.55)
    yield finish("fin_asym5_30", 0.05, 0.30)
    yield finish("fin_sym40_ramp", 0.20, 0.20, 0.05)
    for stub in (10, 30, 60):
        def post(M, pts, ramps, stub=stub, m=m):
            x, y, h, s = M["t"]
            ln = ray_from((x, y), h - m * math.pi / 2, stub / 100)
            return {"paint": [ln], "decoys": [ln[-1]],
                    "dec": [D(s, "t", lr(m), ln[-1], f"mid-route T: route turns along the bar, other bar side is a {stub} cm stub")]}
        yield f"branch_stub{stub:02d}", {"role": "branch_T", "stub_cm": stub}, [("S", 0.6), ("MARK", "t"), ("SQ", m * 90), ("S", 1.2)], post
    for name, l, r in (("cross_sym20", 0.10, 0.10), ("cross_asym5_30", 0.05, 0.30)):
        def post(M, pts, ramps, l=l, r=r, m=m):
            ll, rr = fb(l, r)
            x, y, h, s = M["b"]
            p0 = pt(M["b"], 0.0, -rr)
            return {"paint": [ray_from(p0, h + math.pi / 2, ll + rr)],
                    "dec": [D(s, "cross", "straight", None, "T-like bar crossing the route (route continues straight): not a finish")]}
        yield name, {"role": "bar_crossing", "bar_left_cm": round(l * 100), "bar_right_cm": round(r * 100)}, \
            [("S", 0.8), ("MARK", "b"), ("S", 1.2)], post


def g_corner_chain(m):
    base = [("S", 0, 5), ("S", 0, 15), ("S", 0, 40), ("S", R11, 5), ("S", R11, 20), ("S", R11, 40),
            ("U", 0, 5), ("U", 0, 20), ("U", 0, 40), ("U", R11, 10), ("U", R11, 30), ("S", 0, 15, 0.05)]
    for kind, r, sp, *hh in base:
        hgt = hh[0] if hh else None
        sign2 = -1 if kind == "S" else 1
        pre = [("S", 0.5)] if not hgt else [("S", 0.2), ("RAMP", *RAMP3, hgt), ("S", 0.4)]
        prog = [*pre, ("MARK", "c1"), corner(r, m * 90), ("S", sp / 100), ("MARK", "c2"), corner(r, sign2 * m * 90), ("S", 0.8)]
        yield f"{kind.lower()}_r{round(r * 100):02d}_sp{sp:02d}" + ("_ramp" if hgt else ""), \
            {"shape": "S" if kind == "S" else "U", "radius_cm": round(r * 100), "spacing_cm": sp, "ramp_h_cm": round(hgt * 100) if hgt else None}, prog, \
            (lambda M, pts, ramps, s2=sign2: {"dec": corner_decs(M, [("c1", m * 90), ("c2", s2 * m * 90)])})


def g_near_parallel(m):
    for off, ln in ((10, 0.5), (10, 1.5), (15, 1.0), (15, 2.0), (20, 0.5), (20, 1.5), (25, 1.0), (25, 2.0)):
        def post(M, pts, ramps, off=off, ln=ln, m=m):
            a = pt(M["p"], 0.0, m * off / 100)
            line = ray_from(a, M["p"][2], ln)
            return {"paint": [line], "decoys": [line[0], line[-1]], "dec": []}
        yield f"straight_o{off}_l{round(ln * 100):03d}", {"offset_cm": off, "length_m": ln, "on": "straight"}, \
            [("S", 0.3), ("MARK", "p"), ("S", ln + 0.3)], post
    for name, off, side_in, kind in (("arc_out12", 12, False, "arc"), ("arc_in20", 20, True, "arc"), ("sbend_out15", 15, False, "sbend")):
        if kind == "arc":
            wig, corners = [("MARK", "a0"), ("A", 0.4, m * 90), ("MARK", "a1")], [("a0", m * 90)]
        else:
            wig, corners = [("MARK", "a0"), ("A", 0.35, m * 40), ("MARK", "a0b"), ("A", 0.35, -m * 80), ("MARK", "a0c"), ("A", 0.35, m * 40), ("MARK", "a1")], \
                [("a0", m * 40), ("a0b", -m * 40), ("a0c", m * 40)]
        prog = [("S", 0.4), *wig, ("S", 0.6)]

        def post(M, pts, ramps, off=off, side_in=side_in, m=m, kind=kind, corners=corners):
            arc = GC.arc_of(pts)
            lo, hi = M["a0"][3] - 0.15, M["a1"][3] + 0.15
            seg = [p for p, s in zip(pts, arc) if lo <= s <= hi]
            sgn = m if (side_in or kind == "sbend") else -m
            line = GC.offset_polyline(seg, sgn * off / 100)
            dec = corner_decs(M, corners, "curve with a parallel line beside it")
            return {"paint": [line], "decoys": [line[0], line[-1]], "dec": dec}
        yield name, {"offset_cm": off, "length_m": "~0.9-1.3", "on": kind}, prog, post

    def post(M, pts, ramps, m=m):
        line = ray_from(pt(M["p"], 0.0, m * 0.20), M["p"][2], 1.5)
        return {"paint": [line], "decoys": [line[0], line[-1]], "dec": []}
    yield "ramp_o20_l150", {"offset_cm": 20, "length_m": 1.5, "on": "ramp", "ramp_h_cm": 5}, [("S", 0.2), ("MARK", "p"), ("RAMP", *RAMP3, 0.05), ("S", 0.4)], post


def g_double_cross(m):
    base = [("SS", 15, 90, 90, None), ("SS", 25, 75, 60, None), ("SS", 35, 90, 75, None), ("SS", 50, 60, 90, None),
            ("ST", 15, 90, 90, None), ("ST", 30, 75, 90, None), ("ST", 50, 90, 60, None),
            ("TS", 20, 90, 75, None), ("TS", 40, 60, 90, None), ("TT", 25, 90, 90, None), ("TT", 50, 75, 75, None),
            ("SS", 30, 90, 90, 0.05)]
    for typ, dl, a1, a2, hgt in base:
        d = dl / 100
        t1, t2 = typ[0] == "T", typ[1] == "T"
        pre = [("S", 0.6)] if not hgt else [("S", 0.2), ("RAMP", *RAMP3, hgt), ("S", 0.4)]
        prog = [*pre, ("MARK", "x1")]
        if t1:
            prog.append(("SQ", m * a1))
        prog += [("S", d), ("MARK", "x2")]
        if t2:
            prog.append(("SQ", (-m if t1 else m) * a2))
        prog.append(("S", 1.0))

        def post(M, pts, ramps, t1=t1, t2=t2, a1=a1, a2=a2, m=m):
            paint, decoys, dec = [], [], []
            for k, (tk, ang, sg) in enumerate(((t1, a1, m), (t2, a2, -m if t1 else m)), 1):
                mk = M[f"x{k}"]
                if tk:
                    st = ray_from(mk[:2], mk[2], 0.30)
                    oa = ray_from(mk[:2], mk[2] + sg * math.radians(ang) + math.pi, 0.25)
                    paint += [st, oa]
                    decoys += [st[-1], oa[-1]]
                    dec.append(D(mk[3], "cross", lr(sg), st[-1], f"crossing {k}: straight is a 30 cm dead end, route turns {ang} deg"))
                else:
                    paint.append(line_at(mk, math.radians(ang), 0.25, 0.25))
                    dec.append(D(mk[3], "cross", "straight", None, f"crossing {k}: route goes straight over a bar at {ang} deg"))
            return {"paint": paint, "decoys": decoys, "dec": dec}
        yield f"{typ}_d{dl}_a{a1}_{a2}" + ("_ramp" if hgt else ""), {"types": typ, "distance_cm": dl, "angle1": a1, "angle2": a2,
                                                                       "ramp_h_cm": round(hgt * 100) if hgt else None}, prog, post


def g_cross_after_ramp(m):
    for d, ang, h in ((10, 90, 0.03), (20, 75, 0.05), (30, 90, 0.07), (45, 60, 0.05), (60, 90, 0.03)):
        def post(M, pts, ramps, ang=ang):
            return {"paint": [line_at(M["x"], math.radians(ang), 0.25, 0.25)],
                    "dec": [D(M["x"][3], "cross", "straight", None, f"bar crossing at {ang} deg right after the ramp foot")]}
        yield f"cross_d{d:02d}_a{ang}_h{round(h * 100)}", {"kind": "cross", "dist_cm": d, "angle": ang, "ramp_h_cm": round(h * 100)}, \
            [("S", 0.3), ("RAMP", *RAMP3, h), ("S", d / 100), ("MARK", "x"), ("S", 1.0)], post
    for d, r, h in ((10, 0, 0.05), (20, R11, 0.03), (30, 0, 0.05), (40, 0, 0.07), (60, R11, 0.05)):
        yield f"corner_d{d:02d}_r{round(r * 100):02d}_h{round(h * 100)}", {"kind": "corner", "dist_cm": d, "radius_cm": round(r * 100), "ramp_h_cm": round(h * 100)}, \
            [("S", 0.3), ("RAMP", *RAMP3, h), ("S", d / 100), ("MARK", "c"), corner(r, m * 90), ("S", 1.0)], \
            (lambda M, pts, ramps: {"dec": corner_decs(M, [("c", m * 90)], "corner after the ramp foot")})
    for d, h in ((15, 0.05), (45, 0.03)):
        def post(M, pts, ramps, m=m):
            x, y, hd, s = M["x"]
            st = ray_from((x, y), hd, 0.30)
            oa = ray_from((x, y), hd + m * math.pi / 2 + math.pi, 0.25)
            return {"paint": [st, oa], "decoys": [st[-1], oa[-1]],
                    "dec": [D(s, "cross", lr(m), st[-1], "crossing after the ramp foot; straight is a 30 cm dead end")]}
        yield f"deadend_d{d:02d}_h{round(h * 100)}", {"kind": "dead_end_cross", "dist_cm": d, "ramp_h_cm": round(h * 100)}, \
            [("S", 0.3), ("RAMP", *RAMP3, h), ("S", d / 100), ("MARK", "x"), ("SQ", m * 90), ("S", 1.2)], post


GROUP_FUNCS = {g: globals()[f"g_{g}"] for g in GROUP_ORDER}


# ------------------------------------------------------------------ build
def check_ramps(name, pts, ramps):
    arc = GC.arc_of(pts)
    for r in ramps:
        L = r["up"] + r["deck"] + r["down"]
        c, s = math.cos(r["heading"]), math.sin(r["heading"])
        for p, a in zip(pts, arc):
            u = (p[0] - r["x0"]) * c + (p[1] - r["y0"]) * s
            v = -(p[0] - r["x0"]) * s + (p[1] - r["y0"]) * c
            inside = 0.02 < u < L - 0.02 and abs(v) < 0.30
            on_ramp = r["s0"] - 0.05 <= a <= r["s0"] + L + 0.6
            if inside and not on_ramp:
                raise AssertionError(f"{name}: route re-enters ramp rectangle at s={a:.2f}")
            if inside and abs(v) > 0.27:
                raise AssertionError(f"{name}: route leaves the ramp deck laterally (v={v:.2f})")


def build_map(out_dir, mid, group, name, params, prog, post, m):
    mname = f"plan_{mid:04d}"
    full = [("S", LEAD_IN), *prog, ("S", LEAD_OUT)]
    full = [c for c in full if not (c[0] == "S" and c[1] < 1e-6)]
    pts, ramps, marks = GC.run_program(full)
    short = MIN_LEN - GC.arc_of(pts)[-1]
    if short > 0:                                   # keep every track >= 3 m: longer lead-out
        full[-1] = ("S", LEAD_OUT + short)
        pts, ramps, marks = GC.run_program(full)
    o = post(marks, pts, ramps) if post else {}
    gaps = o.get("gaps", [])
    ramps = ramps + o.get("ramps", [])
    if gaps:
        pts = insert_pts(pts, [s for g in gaps for s in g])
    check_ramps(mname, pts, ramps)
    arc = GC.arc_of(pts)
    L = arc[-1]
    case = {"group": group, "name": name, "mirror": m < 0, "params": params, "feature_s": []}
    fb = o.get("finish_bar", (0.10, 0.10))
    meta = GC.write_track(out_dir / "maps", mname, pts, o.get("paint", []), ramps, [(a + 1e-7, b - 1e-7) for a, b in gaps],
                          case, SEED0 + mid, finish_bar=fb)
    dx, dy = pts[0][0] - meta["centerline"][0][0], pts[0][1] - meta["centerline"][0][1]
    sh = lambda p: [round(p[0] - dx, 4), round(p[1] - dy, 4)]  # noqa: E731
    decs = sorted(o.get("dec", []), key=lambda d: d["s"])
    for d in decs:
        d["s"] = round(d["s"], 4)
        d["decoy_end"] = sh(d["decoy_end"]) if d["decoy_end"] is not None else None
    end = meta["centerline"][-1]
    decs.append(D(round(L, 4), "finish", "stop", None, "finish T"))
    plan = {
        "type": group, "params": params, "variant": name, "id": mid, "mirror": m < 0, "split": split_of(mid),
        "route_length_m": round(L, 4), "decisions": decs,
        "gaps": [{"s": round(a, 4), "length_m": round(b - a, 4)} for a, b in gaps],
        "finish_t": {"s": round(L, 4), "xy": [round(end[0], 4), round(end[1], 4)], "bar_left_m": fb[0], "bar_right_m": fb[1]},
        "decoy_ends": [sh(p) for p in o.get("decoys", [])],
        "ramps": meta["ramps"],
        "marks": [{**mk, "xy": sh(mk["xy"])} for mk in o.get("marks", [])],
        "seed": SEED0 + mid,
        "s_definition": "arc length [m] on 'centerline' (= arc_m); corner: start of the turn (vertex for square corners); "
                        "cross/split/t: the point where the route meets the junction; gap: start of the gap",
    }
    plan.update(o.get("extra", {}))
    ds = [d["s"] for d in decs if d["kind"] != "finish"]
    meta["case"]["feature_s"] = [min(ds), max(ds)] if ds else [0.0, 0.0]
    meta["plan"] = plan
    if o.get("expect_self") is not None:
        got = sum(1 for c in meta["case"]["crossings"] if c["kind"] == "self")
        assert got == o["expect_self"], (mname, got)
    elif any(c["kind"] == "self" for c in meta["case"]["crossings"]):
        raise AssertionError(f"{mname} {group}/{name}: unexpected self crossing")
    (out_dir / "maps" / f"{mname}.json").write_text(json.dumps(meta, separators=(",", ":")) + "\n")
    return meta


def split_of(mid):
    return "val" if mid % VAL_MOD == VAL_REM else "train"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=HERE / "suites" / "plan_cases")
    ap.add_argument("--groups", default="")
    ap.add_argument("--no-preview", action="store_true")
    a = ap.parse_args()
    want = set(filter(None, a.groups.split(",")))
    rows, mid = [], 0
    for group in GROUP_ORDER:
        variants = {m: list(GROUP_FUNCS[group](m)) for m in (1, -1)}
        for k in range(len(variants[1])):
            for m in (1, -1):
                name, params, prog, post = variants[m][k]
                if want and group not in want:
                    continue
                meta = build_map(a.out, mid, group, name + ("_m" if m < 0 else ""), params, prog, post, m)
                p = meta["plan"]
                rows.append({"id": mid, "group": group, "map": f"plan_{mid:04d}", "variant": p["variant"], "mirror": int(m < 0),
                             "length_m": p["route_length_m"], "n_decisions": len(p["decisions"]), "seed": SEED0 + mid,
                             "split": p["split"], "params": json.dumps(params, ensure_ascii=False)})
                mid += 1
    a.out.mkdir(parents=True, exist_ok=True)
    with (a.out / "index.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    def rel(r):
        f = (a.out / "maps" / (r["map"] + ".sdf")).resolve()
        return f.relative_to(HERE.parents[1]) if f.is_relative_to(HERE.parents[1]) else f
    (a.out / "list.txt").write_text("".join(f"{rel(r)}\n" for r in rows))
    for sp in ("train", "val"):
        (a.out / f"list_{sp}.txt").write_text("".join(f"{rel(r)}\n" for r in rows if r["split"] == sp))
    for g in GROUP_ORDER:
        if any(r["group"] == g for r in rows):
            (a.out / f"list_{g}.txt").write_text("".join(f"{rel(r)}\n" for r in rows if r["group"] == g))
    print(f"{len(rows)} maps -> {a.out}  (total route length {sum(r['length_m'] for r in rows):.1f} m)")
    for g in GROUP_ORDER:
        rs = [r for r in rows if r["group"] == g]
        if rs:
            print(f"  {g:18} {len(rs):3d}  {sum(r['length_m'] for r in rs):7.1f} m  ({min(r['length_m'] for r in rs):.2f}-{max(r['length_m'] for r in rs):.2f})")
    if not a.no_preview:
        preview(a.out, rows)


def preview(out, rows):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colors = {"cross": "#8e44ad", "split": "#d35400", "corner": "#27ae60", "t": "#16a085", "gap": "#7f8c8d", "finish": "#2e86c1"}
    (out / "previews").mkdir(exist_ok=True)
    for g in GROUP_ORDER:
        rs = [r for r in rows if r["group"] == g]
        if not rs:
            continue
        cols = min(6, len(rs))
        nr = (len(rs) + cols - 1) // cols
        fig, axs = plt.subplots(nr, cols, figsize=(3.4 * cols, 3.4 * nr), squeeze=False)
        for ax, r in zip(axs.flat, rs):
            m = json.loads((out / "maps" / f"{r['map']}.json").read_text())
            for seg in m["painted"]:
                ax.plot([p[0] for p in seg], [p[1] for p in seg], "k-", lw=1.5)
            for seg in m["markings"]:
                ax.plot([p[0] for p in seg], [p[1] for p in seg], "-", color="#c0392b", lw=1.1)
            for rp in m["ramps"]:
                c, s_ = math.cos(rp["heading"]), math.sin(rp["heading"])
                L = rp["up"] + rp["deck"] + rp["down"]
                q = [(rp["x0"] + u * c - v * s_, rp["y0"] + u * s_ + v * c) for u, v in ((0, -.3), (L, -.3), (L, .3), (0, .3), (0, -.3))]
                ax.fill(*zip(*q), color="#e6c26b", alpha=0.5)
            cl, arc = m["centerline"], m["arc_m"]
            for d in m["plan"]["decisions"]:
                i = min(range(len(arc)), key=lambda k: abs(arc[k] - d["s"]))
                ax.plot(cl[i][0], cl[i][1], "o", color=colors.get(d["kind"], "k"), ms=4)
                if d["decoy_end"]:
                    ax.plot(*d["decoy_end"], "x", color="#e67e22", ms=6, mew=1.5)
            for p in m["plan"]["decoy_ends"]:
                ax.plot(*p, "+", color="#e67e22", ms=5)
            ax.plot(*m["start_pose"][:2], "s", color="#2e86c1", ms=3)
            ax.set_aspect("equal")
            ax.set_title(f"{r['id']} {r['variant']}", fontsize=7)
            ax.set_xticks([]); ax.set_yticks([])
        for ax in list(axs.flat)[len(rs):]:
            ax.axis("off")
        fig.suptitle(f"{g}  (black: route, red: decoy paint, o: decisions, x: decoy ends, yellow: ramp)", fontsize=9)
        fig.tight_layout()
        fig.savefig(out / "previews" / f"preview_{g}.png", dpi=60)
        plt.close(fig)


if __name__ == "__main__":
    main()
