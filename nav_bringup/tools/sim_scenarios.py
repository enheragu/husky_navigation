#!/usr/bin/env python3
"""DEV tool: the closed-loop simulation scenarios (tools/nav_sim.py via tools/sim_run.sh) and their summary.

  sim_scenarios.py <out dir> [--set base|lab|doors|shape] [--only S1,S3] [--planner grid|graph] [--summary-only]
                   [--ros-port 11451]

Sets: base (map v0002: S1-S8, following / detour / re-route / localization / joystick / people / inferred / narrow),
lab (map v0004: the real lab corridor between the relevo and the parking spot, narrow-passage mode, with seeded random
boxes and people), doors (map v0004: simulated doors across the lab corridor + door annotations in a scratch file:
automatic / glass / manual / never opening), shape (map v0004: the same routes with and without route shaping). These
versions have no navigation grid: the stack plans them on the path graph whatever --planner says.
Writes <out>/<name>/scenario.json, runs each scenario (one ROS master at a time) and collects
<out>/<name>/sim_summary.json into <out>/summary.json + a markdown table on stdout."""
import argparse
import json
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WEST = math.radians(-170.0)            # heading of edge 93 (east -> west)
S1 = {"start": [93.0, -27.2, WEST], "goal": {"waypoints_map": [[-30.0, -48.0]]}}   # edges 93, 91, 92, 165: 135 m

SCENARIOS = [
    dict(S1, name="S1_follow", expect="SUCCEEDED", timeout_s=600,
         note="route following on wide driven paths (135 m)"),
    dict(S1, name="S2_detour", expect="SUCCEEDED", timeout_s=600,
         people=[{"path": [[40.2, -31.4]], "radius": 0.35}, {"path": [[40.6, -31.0]], "radius": 0.3}],
         note="two people standing on the path centre line (4.2 m wide path): detour inside the corridor"),
    dict(name="S3_reroute", expect="SUCCEEDED", timeout_s=900,
         start=[-58.0, -51.6, 2.82], goal={"waypoints_map": [[-128.0, -70.0]]},
         walls=[{"p0": [-71.9, -47.1], "p1": [-70.1, -58.9]}],
         note="barrier across the whole path (edge 163): wait, then re-route back to the junction and around (~180 m)"),
    dict(S1, name="S4_localization", expect="SUCCEEDED", timeout_s=700,
         loc=[{"t0": 20, "t1": 45, "status": "DEGRADED"}, {"t0": 70, "t1": 85, "status": "LOST"}],
         note="DEGRADED 20-45 s (slow), LOST 70-85 s (stop, resume 3 s after OK)"),
    dict(S1, name="S5_joystick", expect="SUCCEEDED", timeout_s=700,
         joy=[{"t0": 40, "t1": 46, "v": 0.0, "w": 0.0}], resume_at=[60.0],
         note="operator takes over 40-46 s (joystick zero = stop through twist_mux), mission paused until resume at 60 s"),
    dict(S1, name="S6_people", expect="SUCCEEDED", timeout_s=700,
         people=[{"path": [[67.0, -24.0], [67.5, -37.0]], "speed": 1.2, "t0": 25, "loop": True},
                 {"path": [[30.0, -31.0], [92.0, -28.0]], "speed": 0.9, "t0": 30},
                 {"path": [[5.0, -30.0], [6.0, -43.0]], "speed": 1.3, "t0": 120, "loop": True}],
         note="a person crossing back and forth, one walking towards the robot along the path, another crossing later"),
    dict(name="S7_refuse_inferred", expect="REFUSED", timeout_s=60,
         start=[93.0, -27.2, WEST], goal={"waypoints_map": [[-187.6, -55.0]]},
         note="goal only reachable over not-yet-driven (inferred) edges, allow_inferred false"),
    dict(name="S8_narrow", expect="SUCCEEDED", timeout_s=600,
         start=[34.5, 33.4, math.radians(166.0)], goal={"waypoints_map": [[-9.0, 43.6]]},
         note="narrow driven path (edge 176: p10 width 1.24 m, minimum 0.37 m)"),
]
# ---- map v0004: the lab corridor (shaped route relevo -> parking every 2.5 m, free space left / right of it)
LAB_PATH = [(105.02, -114.32), (102.29, -114.29), (100.34, -112.9), (99.49, -110.57), (98.94, -108.14),
            (98.41, -105.71), (97.78, -103.3), (97.15, -100.89), (96.52, -98.48), (95.94, -96.06), (95.42, -93.63),
            (94.79, -91.22), (94.23, -88.79), (93.64, -86.38), (93.05, -83.96), (92.48, -81.54), (91.88, -79.12),
            (91.29, -76.7), (90.63, -74.3), (89.95, -71.91), (90.33, -69.6), (91.83, -67.64), (90.84, -65.47)]
LAB_SIDES = [(1.7, 1.95), (0.95, 0.95), (0.65, 0.35), (0.7, 0.75), (0.8, 0.7), (0.85, 0.65), (0.85, 0.65), (0.65, 0.7),
             (0.6, 0.75), (0.7, 0.55), (0.85, 0.6), (2.0, 0.65), (0.65, 0.65), (0.7, 0.6), (0.7, 0.6), (0.7, 0.55),
             (0.75, 0.55), (0.75, 0.55), (0.7, 0.8), (0.6, 0.7), (0.95, 0.45), (0.7, 2.0), (0.4, 1.7)]
RELEVO, PARKING = (105.02, -114.32), (90.37, -65.32)          # annotations re-projected onto v0004
HALL = (90.33, -69.6)          # lab path s = 50 m: the hall 4 m before the parking spot (its last metres touch columns)
V4 = {"map_version": "v0004"}
V4P = {"map_version": "v0004", "perceive_touching_cells": True}     # nav_sim: small boxes marked by every cell they touch


def lab_pose(s):
    """(x, y, yaw, left / right unit normal) on the lab path at arc length s (2.5 m knots)."""
    k = min(max(int(s // 2.5), 0), len(LAB_PATH) - 2)
    a, b = LAB_PATH[k], LAB_PATH[k + 1]
    f = (s - 2.5 * k) / 2.5
    yaw = math.atan2(b[1] - a[1], b[0] - a[0])
    return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), yaw, k


def lab_random(seed):
    """Seeded random obstacles in the lab corridor: 1-2 boxes (r 0.15-0.25 m) at s 8-46 m, odd seeds anywhere inside
    the free space (lateral offset bounded by the corridor's sides: mostly blocking it), even seeds against the wider
    side's wall (room left beside them: the free gap is reported), and in half of the runs a person standing on the path
    for ~50 s around the robot's arrival (it must wait and go on)."""
    import random
    rnd = random.Random(seed)
    people = []
    for _ in range(rnd.choice((1, 1, 2))):
        s_b = rnd.uniform(8.0, 46.0)
        x, y, yaw, k = lab_pose(s_b)
        sl, sr = LAB_SIDES[k]
        r = rnd.uniform(0.15, 0.25)
        if seed % 2:
            u = rnd.uniform(-(sr - r - 0.05), sl - r - 0.05)
        else:
            u = (sl - r - 0.02) if sl >= sr else -(sr - r - 0.02)
        gap = max(sl - (u + r), sr + (u - r))                  # widest free gap beside the box (m)
        people.append({"path": [[round(x - math.sin(yaw) * u, 2), round(y + math.cos(yaw) * u, 2)]],
                       "radius": round(r, 2), "box": True, "s": round(s_b, 1), "offset": round(u, 2),
                       "gap_m": round(gap, 2)})
    if rnd.random() < 0.5:
        s_p = rnd.uniform(15.0, 45.0)
        x, y, _, _ = lab_pose(s_p)
        t_arr = 8.0 + s_p / 0.22
        people.append({"path": [[round(x, 2), round(y, 2)]], "radius": 0.3, "t0": round(t_arr - 30.0, 1),
                       "t1": round(t_arr + 20.0, 1), "s": round(s_p, 1)})
    return people


def door_at(s, glass=False, auto=True, **kw):
    """A door across the lab corridor at arc length s (wall to wall) and its annotation (kind puerta)."""
    x, y, yaw, k = lab_pose(s)
    h = yaw + math.pi / 2
    sl, sr = LAB_SIDES[k]
    p0 = [round(x - math.cos(h) * (sr + 0.15), 2), round(y - math.sin(h) * (sr + 0.15), 2)]
    p1 = [round(x + math.cos(h) * (sl + 0.15), 2), round(y + math.sin(h) * (sl + 0.15), 2)]
    d = dict({"p0": p0, "p1": p1, "glass": glass, "auto": auto}, **kw)
    poi = {"id": "sim_door_%d" % int(s), "name": "Puerta simulada", "kind": "puerta", "map_version": "v0004",
           "x": round(x, 3), "y": round(y, 3), "heading_deg": round(math.degrees(h), 1), "width_m": round(sl + sr, 2),
           "door": "auto" if auto else "manual", "glass": bool(glass), "lat": 0.0, "lon": 0.0}
    return d, poi


LAB_START = [RELEVO[0], RELEVO[1], math.radians(176.0)]
LAB = [dict(V4P, name="L1_lab_in", expect="SUCCEEDED", timeout_s=420, start=LAB_START,
            goal={"waypoints_map": [list(PARKING)]}, note="relevo -> parking, empty corridor (narrow-passage mode)"),
       dict(V4P, name="L2_lab_out", expect="SUCCEEDED", timeout_s=480, start=[PARKING[0], PARKING[1], math.radians(-12.0)],
            goal={"waypoints_map": [list(RELEVO)]},
            note="parking -> relevo, empty corridor (start heading -12 deg = the route's: parked at its recorded 13 deg the "
                 "footprint overlaps the map's column cells)"),
       dict(V4P, name="L2b_lab_out_hall", expect="SUCCEEDED", timeout_s=420, start=[90.06, -69.65, math.radians(-125.0)],
            goal={"waypoints_map": [list(RELEVO)]},
            note="the hall 6 m from the parking -> relevo, empty corridor (leaving the parking itself: walls within cm)")]
for _k in range(3, 11):
    LAB.append(dict(V4P, name="L%d_lab_random" % _k, expect="NO_CONTACT", timeout_s=420, start=LAB_START,
                    goal={"waypoints_map": [list(HALL)]}, people=lab_random(_k),
                    note="relevo -> the hall before the parking with seeded random boxes / a person standing for a "
                         "while (seed %d)" % _k))
_DS = 30.0                                                     # the simulated doors are across the corridor here
_D_START = list(lab_pose(18.0)[:3])
_D_GOAL = [list(lab_pose(42.0)[:2])]
DOORS = []
for _name, _kw, _sc in (
        ("D1_door_auto", dict(glass=False, auto=True, open_after_s=3.0), dict(expect="SUCCEEDED")),
        ("D2_door_glass_auto", dict(glass=True, auto=True, open_after_s=2.0), dict(expect="SUCCEEDED")),
        ("D3_door_glass_manual", dict(glass=True, auto=False, open_after_s=15.0, confirm_after_open_s=3.0),
         dict(expect="SUCCEEDED")),
        ("D4_door_never_opens", dict(glass=False, auto=False, open_after_s=1e9), dict(expect="CANCELED")),
        ("D5_door_glass_slow", dict(glass=True, auto=True, open_after_s=20.0),
         dict(expect="CONTACT", note_extra="known limit: an automatic glass door slower than door_glass_wait_s"))):
    _d, _poi = door_at(_DS, **_kw)
    DOORS.append(dict(V4, name=_name, timeout_s=300, start=_D_START, goal={"waypoints_map": _D_GOAL}, doors=[_d],
                      annotations=[_poi], note="door across the lab corridor at s = %.0f m: %s" % (_DS, _kw), **_sc))
SHAPE = []
for _name, _st, _gl in (("R1", [93.0, -27.2, math.radians(153.4)], [-30.0, -48.0]),
                        ("R2", [-30.0, -48.0, math.radians(105.8)], [-128.0, -70.0]),
                        ("R3", [120.0, -20.0, math.radians(-97.2)], [170.0, -80.0])):
    for _shape in (False, True):
        SHAPE.append(dict(V4, name="%s_%s" % (_name, "shaped" if _shape else "graph"), expect="SUCCEEDED",
                          timeout_s=900, start=_st, goal={"waypoints_map": [_gl]},
                          nav_args="" if _shape else "shape:=false",
                          note="route shaping %s" % ("on" if _shape else "off (graph edges as is)")))
SETS = {"base": SCENARIOS, "lab": LAB, "doors": DOORS, "shape": SHAPE}
OUTCOME = {0: "SUCCEEDED", 1: "FAILED", 2: "CANCELED", 3: "REFUSED", -1: "NONE"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--only")
    ap.add_argument("--summary-only", action="store_true")
    ap.add_argument("--set", default="base", choices=sorted(SETS))
    ap.add_argument("--ros-port", type=int, default=11451)
    ap.add_argument("--planner", default="", choices=("", "grid", "graph"), help="default: the stack's (route_manager.yaml)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    only = set(a.only.split(",")) if a.only else None
    scenarios = SETS[a.set]
    for sc in scenarios:
        key = sc["name"].split("_")[0]
        if only and key not in only and sc["name"] not in only:
            continue
        d = os.path.join(a.out, sc["name"])
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, "scenario.json"), "w") as f:
            json.dump(sc, f, indent=1)
        if a.summary_only:
            continue
        print("running %s ..." % sc["name"], flush=True)
        env = dict(os.environ, ROS_PORT=str(a.ros_port), MAP_VERSION=sc.get("map_version", "v0002"), PLANNER=a.planner)
        nav_args = sc.get("nav_args", "")
        if sc.get("annotations"):
            # a scratch annotations file with the scenario's doors (never the map's own annotations)
            ann = os.path.join(d, "annotations.json")
            with open(ann, "w") as f:
                json.dump({"format": "umh_annotations/1", "pois": sc["annotations"]}, f, indent=1)
            nav_args += " annotations:=%s" % ann
        if nav_args.strip():
            env["NAV_ARGS"] = nav_args.strip()
        with open(os.path.join(d, "run.log"), "w") as log:
            subprocess.call([os.path.join(HERE, "sim_run.sh"), os.path.join(d, "scenario.json"), d], stdout=log,
                            stderr=subprocess.STDOUT, env=env)
    rows = []
    for sc in scenarios:
        p = os.path.join(a.out, sc["name"], "sim_summary.json")
        if not os.path.exists(p):
            continue
        s = json.load(open(p))["summary"]
        cpu = {}
        cp = os.path.join(a.out, sc["name"], "cpu.json")
        if os.path.exists(cp):
            c = json.load(open(cp))["nodes"]
            cpu = {n: c[n]["avg_cores"] for n in c if n in ("/move_base_flex", "/nav/route_manager", "/nav/cmd_gate",
                                                            "/twist_mux", "/nav_sim")}
        oc = OUTCOME.get(s["result"]["outcome"] if s["result"] else -1)
        ev = [e for _, e in s["events"]]
        ok = oc == sc["expect"]
        n_coll = s["collisions_static"] + s["collisions_dynamic"]
        if sc["expect"] == "NO_CONTACT":
            ok = n_coll == 0
        elif sc["expect"] == "CONTACT":
            ok = n_coll > 0
        elif n_coll:
            ok = False
        rows.append({"scenario": sc["name"], "expect": sc["expect"], "outcome": oc, "ok": ok,
                     "contact_speed_max": s.get("contact_speed_max"), "doors_opened_t": s.get("doors_opened_t"),
                     "narrow_s": sum("narrow-passage mode" in e for e in ev),
                     "message": s["result"]["message"] if s["result"] else "", "duration_s": s["result"]["duration_s"]
                     if s["result"] else None, "path_m": s["path_m"], "v_max": s["v_max"],
                     "v_mean_moving": s["v_mean_moving"], "min_clear_static_m": s["min_clearance_static_m"],
                     "min_clear_dynamic_m": s["min_clearance_dynamic_m"], "collisions": s["collisions_static"] +
                     s["collisions_dynamic"], "xt": s["cross_track_m"],
                     "detours": sum("detour of" in e for e in ev), "reroutes": sum("re-routed" in e for e in ev),
                     "blocked": sum("-> BLOCKED" in e for e in ev), "cpu": cpu, "note": sc["note"]})
    json.dump(rows, open(os.path.join(a.out, "summary.json"), "w"), indent=1)
    print("| scenario | expected | outcome | ok | time s | path m | v max / mean | clearance static / dynamic m | "
          "collisions | cross-track med / p95 / max m | detours | re-routes | blocked |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        xt = r["xt"]
        print("| %s | %s | %s | %s | %s | %.0f | %.2f / %.2f | %.2f / %s | %d | %s / %s / %s | %d | %d | %d |" % (
            r["scenario"], r["expect"], r["outcome"], "yes" if r["ok"] else "NO",
            "%.0f" % r["duration_s"] if r["duration_s"] else "-", r["path_m"], r["v_max"], r["v_mean_moving"],
            r["min_clear_static_m"], "%.2f" % r["min_clear_dynamic_m"] if r["min_clear_dynamic_m"] < 90 else "-",
            r["collisions"], xt["median"], xt["p95"], xt["max"], r["detours"], r["reroutes"], r["blocked"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
