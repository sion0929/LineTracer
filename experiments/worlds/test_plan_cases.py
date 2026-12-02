"""Checks the metadata of the planning test maps (suites/plan_cases).

  ~/miniforge3/envs/lf_b_dl/bin/python -m pytest -q experiments/worlds/test_plan_cases.py

Uses the generated set in experiments/worlds/suites/plan_cases if it exists, otherwise generates
it into a temporary directory first.
"""
import csv
import json
import math
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

KINDS = {"cross", "split", "corner", "t", "gap", "finish"}
CORRECT = {"straight", "left", "right", "stop"}


@pytest.fixture(scope="module")
def suite(tmp_path_factory):
    out = HERE / "suites" / "plan_cases"
    if not (out / "index.csv").exists():
        import gen_plan_cases
        out = tmp_path_factory.mktemp("plan_cases")
        sys.argv = ["gen_plan_cases.py", "--out", str(out), "--no-preview"]
        gen_plan_cases.main()
    rows = list(csv.DictReader((out / "index.csv").open()))
    maps = {r["map"]: json.loads((out / "maps" / f"{r['map']}.json").read_text()) for r in rows}
    return out, rows, maps


def seg_dist(p, a, b):
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def ink_dist(p, lines):
    return min((seg_dist(p, a, b) for ln in lines for a, b in zip(ln, ln[1:])), default=math.inf)


def point_at(m, s):
    cl, arc = m["centerline"], m["arc_m"]
    for i in range(len(arc) - 1):
        if arc[i + 1] >= s:
            t = (s - arc[i]) / (arc[i + 1] - arc[i])
            return (cl[i][0] + t * (cl[i + 1][0] - cl[i][0]), cl[i][1] + t * (cl[i + 1][1] - cl[i][1]))
    return tuple(cl[-1][:2])


def test_index(suite):
    out, rows, maps = suite
    assert len(rows) >= 200
    assert [int(r["id"]) for r in rows] == list(range(len(rows)))        # numbered from 0, contiguous
    for r in rows:
        i = int(r["id"])
        assert r["map"] == f"plan_{i:04d}"
        assert r["split"] == ("val" if i % 5 == 4 else "train")
        assert int(r["seed"]) == 20000 + i
        for ext in ("sdf", "stl", "json"):
            assert (out / "maps" / f"{r['map']}.{ext}").exists()
        m = maps[r["map"]]
        assert m["plan"]["type"] == r["group"] == m["case"]["group"]
        assert m["plan"]["id"] == i and m["plan"]["split"] == r["split"] and m["seed"] == 20000 + i
    assert len({r["group"] for r in rows}) == 15


def test_plan_schema_and_decisions(suite):
    _, rows, maps = suite
    for name, m in maps.items():
        p = m["plan"]
        for k in ("type", "params", "decisions", "gaps", "finish_t", "decoy_ends", "ramps"):
            assert k in p, (name, k)
        L = m["arc_m"][-1]
        assert abs(p["route_length_m"] - L) < 1e-3
        assert 3.0 <= L <= 10.0, (name, L)
        decs = p["decisions"]
        assert decs and decs[-1]["kind"] == "finish" and decs[-1]["correct"] == "stop"
        ss = [d["s"] for d in decs]
        assert ss == sorted(ss), name
        for d in decs:
            assert d["kind"] in KINDS and d["correct"] in CORRECT, (name, d)
            assert -1e-6 <= d["s"] <= L + 1e-3, (name, d)
            assert set(d) >= {"s", "kind", "correct", "decoy_end", "notes"}
            if d["kind"] in ("split", "t") or (d["kind"] == "corner"):
                assert d["correct"] in ("left", "right", "straight")
        assert abs(p["finish_t"]["s"] - L) < 1e-3
        end = m["centerline"][-1]
        assert math.dist(p["finish_t"]["xy"], end[:2]) < 1e-3
        assert p["ramps"] == m["ramps"]


def test_decoy_ends_on_ink(suite):
    _, _, maps = suite
    n = 0
    for name, m in maps.items():
        ink = [[(q[0], q[1]) for q in seg] for seg in m["painted"] + m["markings"]]
        p = m["plan"]
        for e in p["decoy_ends"]:
            assert ink_dist(e, ink) <= 0.01, (name, e)
            n += 1
        for d in p["decisions"]:
            if d["decoy_end"] is not None:
                assert ink_dist(d["decoy_end"], ink) <= 0.01, (name, d)
                assert any(math.dist(d["decoy_end"], e) < 1e-3 for e in p["decoy_ends"]), (name, d)
    assert n > 100


def test_gaps_match_painted_gaps(suite):
    _, _, maps = suite
    total = 0
    for name, m in maps.items():
        p = m["plan"]
        painted = [[(q[0], q[1]) for q in seg] for seg in m["painted"]]
        L = m["arc_m"][-1]
        gaps = p["gaps"]
        assert len(painted) == len(gaps) + 1, (name, len(painted), len(gaps))
        assert [g["s"] for g in gaps] == sorted(g["s"] for g in gaps)
        kinds_gap = [d for d in p["decisions"] if d["kind"] == "gap"]
        assert len(kinds_gap) == len(gaps)
        for g, d in zip(gaps, kinds_gap):
            s0, ln = g["s"], g["length_m"]
            assert abs(d["s"] - s0) < 1e-3
            assert 0 < ln and s0 >= 0 and s0 + ln <= L + 1e-6
            assert ink_dist(point_at(m, s0 - 0.003), painted) < 0.002          # ink just before
            assert ink_dist(point_at(m, s0 + ln + 0.003), painted) < 0.002     # ink just after
            assert ink_dist(point_at(m, s0 + ln / 2), painted) > 0.4 * ln      # nothing painted in the gap
            total += 1
    assert total > 20


def test_group_rules(suite):
    _, rows, maps = suite
    for r in rows:
        m, g = maps[r["map"]], r["group"]
        p, L = m["plan"], m["arc_m"][-1]
        prm = p["params"]
        selfc = [c for c in m["case"]["crossings"] if c["kind"] == "self"]
        if g == "loop_recross":
            assert len(selfc) == 1
            crs = [d for d in p["decisions"] if d["kind"] == "cross"]
            assert len(crs) == 2 and crs[0]["s"] < crs[1]["s"]
            assert abs(p["recross"]["angle_deg"] - prm["cross_angle_deg"]) < 2.0
            assert abs(selfc[0]["s"][0] - crs[0]["s"]) < 0.02 and abs(selfc[0]["s"][1] - crs[1]["s"]) < 0.02
        else:
            assert not selfc, (r["map"], g)
        if g == "short_finish":
            assert 6.0 - 1e-3 <= L <= 10.0 and abs(L - prm["total_length_m"]) < 0.01
        if g == "multi_gap":
            assert 2 <= len(p["gaps"]) <= 4 and all(0.03 - 1e-6 <= q["length_m"] <= 0.15 + 1e-6 for q in p["gaps"])
        if g == "dead_end_cross":
            d = next(d for d in p["decisions"] if d["kind"] == "cross")
            assert d["correct"] in ("left", "right")
            assert abs(math.dist(point_at(m, d["s"]), d["decoy_end"]) - prm["stub_cm"] / 100) < 0.01
        if g == "shallow_y":
            d = next(d for d in p["decisions"] if d["kind"] == "split")
            assert d["correct"] in ("left", "right")
            assert abs(math.dist(point_at(m, d["s"]), d["decoy_end"]) - prm["stub_cm"] / 100) < 0.01
        if g == "false_straight":
            d = next(d for d in p["decisions"] if d["kind"] == "corner")
            assert math.dist(point_at(m, d["s"]), d["decoy_end"]) >= prm["tail_cm"] / 100 - 0.01
        if g == "double_cross":
            assert len([d for d in p["decisions"] if d["kind"] == "cross"]) == 2
        if g == "t_or_finish" and prm["role"] == "finish":
            ft = p["finish_t"]
            assert abs(ft["bar_left_m"] + ft["bar_right_m"] - prm["bar_total_cm"] / 100) < 1e-6
            assert sorted([round(ft["bar_left_m"], 3), round(ft["bar_right_m"], 3)]) == sorted(
                [prm["bar_left_cm"] / 100, prm["bar_right_cm"] / 100])
        if g in ("ramp_corner", "cross_after_ramp") or prm.get("ramp_h_cm"):
            assert p["ramps"], r["map"]
        if g == "dark_marks":
            assert p["marks"]
        if g in ("loop_recross", "acute_hairpin", "ramp_corner", "multi_gap", "corner_chain", "short_finish", "control_plain"):
            assert len(p["decisions"]) >= 1
