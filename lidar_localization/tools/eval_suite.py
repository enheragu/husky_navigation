#!/usr/bin/env python3
"""Offline validation suite of lidar_localization on the 2026-11-30 outings (runs tools/eval_offline.py per scenario,
in parallel, then tabulates). Python 3.8 venv or 3.12; no ROS.

  eval_suite.py --out <dir> [--jobs 3] [--only <name prefix>] [--table-only]

Scenarios (night localized in map v0001 = day only; ground truth = night trajectory of v0002 re-expressed in v0001):
  night_full / day_full                       whole outing, GNSS on
  night_full_odometry_outside                 same, but no registration while OUT_OF_MAP (odometry only outside the
                                              map, then re-acquisition)
  cold_<T>_{gnss,nognss,wrongprior,wronggnss}  cold start at T s for 150 s: GNSS prior, no GNSS, an operator prior 30 m
                                              off with the heading 90 deg off (no GNSS), GNSS biased by 40 m
  fault_*                                     the robot's real FAST-LIO divergence (day, t = 1033 s) and injected
                                              divergence / jump / IMU gap on the night
Inputs: FAST-LIO recordings of the PC replays (tools/record_fastlio.py), small.npz extracts, maps/umh, place db."""
import argparse
import json
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
if not os.environ.get("NAV_DEV_ENV"):
    sys.exit("eval_suite.py: source dev/dev_env.sh first (NAV_* paths of this PC)")
RES = os.environ["NAV_RESULTS"]
DEV = os.environ["NAV_DEV_OUT"] + "/localization"
M = os.environ["NAV_MAP_ROOT"]
RUNS = {
    "night": dict(rec=DEV + "/runs/rec_night/fastlio_rec", small=RES + "/husky_night/kiss/small.npz",
                  gt=M + "/v0002/trajectories/husky_a200_2026-11-30_18h44m_fastlio.tum", gt_version="v0002", offset=-0.035),
    "day": dict(rec=DEV + "/runs/rec_day/fastlio_rec", small=RES + "/husky_day/kiss/small.npz",
                gt=M + "/v0001/trajectories/husky_a200_2026-11-30_16h58m_kiss.tum", gt_version=None, offset=0.0),
}
COLD_T = (0, 120, 300, 450, 600, 900, 1100, 1350, 1550)


def scenarios():
    S = [("night_full", "night", []), ("day_full", "day", [])]
    for T in COLD_T:
        base = ["--start", str(T), "--duration", "150"]
        S.append(("cold_%04d_gnss" % T, "night", base))
        S.append(("cold_%04d_nognss" % T, "night", base + ["--no-gnss"]))
        S.append(("cold_%04d_wrongprior" % T, "night", base + ["--no-gnss", "--prior", "WRONG"]))
        S.append(("cold_%04d_wronggnss" % T, "night", base + ["--gnss-offset", "40", "0"]))
    S.append(("night_full_odometry_outside", "night", ["--set", "register_out_of_map=false"]))
    S.append(("fault_day_robot_divergence", "day", ["--start", "900", "--duration", "400", "--odom-from",
                                                    RES + "/husky_day/fastlio_odom_full.bag"]))
    S.append(("fault_night_diverge_500", "night", ["--start", "400", "--duration", "250", "--fault", "diverge:500"]))
    S.append(("fault_night_jump_1000", "night", ["--start", "900", "--duration", "250", "--fault", "jump:1000:3:-2:10"]))
    S.append(("fault_night_gap_1200", "night", ["--start", "1100", "--duration", "250", "--fault", "gap:1200:3"]))
    return S


def wrong_prior(run, T):
    """An operator prior 30 m off the true position and 90 deg off the true heading, given at the start."""
    import numpy as np
    sys.path.insert(0, os.path.join(HERE, "..", "src"))
    sys.path.insert(0, os.path.join(HERE, "..", "..", "map_session_logger", "src"))
    sys.path.insert(0, os.path.join(HERE, "..", "..", "umh_map_builder", "src"))
    from lidar_localization.evaluation import load_tum
    from map_session_logger.geometry import yaw_of
    t, P = load_tum(RUNS[run]["gt"])
    k = int(np.argmin(np.abs(t - (t[0] + T))))
    x, y = P[k, 0, 3] + 30.0, P[k, 1, 3] - 5.0
    yaw = float(np.degrees(yaw_of(P[k, :3, :3]))) + 90.0
    return "%.1f:%.2f:%.2f:%.1f:3:10" % (T, x, y, yaw)


def run_one(name, run, extra, out, py):
    r = RUNS[run]
    o = os.path.join(out, name)
    if os.path.exists(os.path.join(o, "summary.json")):
        return name, "cached"
    extra = [wrong_prior(run, float(extra[extra.index("--start") + 1])) if e == "WRONG" else e for e in extra]
    cmd = [py, os.path.join(HERE, "eval_offline.py"), "--rec", r["rec"], "--small", r["small"], "--map-root", M,
           "--version", "v0001", "--db", DEV + "/db/v0001_placedb.npz", "--gt", r["gt"], "--out", o,
           "--est-offset", str(r["offset"]), "--set", "icp_threads=1"] + \
        (["--gt-version", r["gt_version"]] if r["gt_version"] else []) + extra
    with open(o + ".log", "w") as f:
        p = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, env=dict(os.environ, OMP_NUM_THREADS="1"))
    return name, p.returncode


def fmt(v, nd=2):
    return "-" if v is None else (("%." + str(nd) + "f") % v)


def table(out):
    rows = {}
    for name, run, _ in scenarios():
        f = os.path.join(out, name, "summary.json")
        if os.path.exists(f):
            with open(f) as fh:
                rows[name] = json.load(fh)
    lines = []
    lines.append("| scenario | first lock s | confirmed s | OK | DEGRADED | OUT_OF_MAP | LOST | xy OK med / p95 / max m | yaw OK med / p95 / max deg | max xy err while locked m | CPU cores |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|---|")
    for name, s in rows.items():
        tf = s.get("time_fraction", {})
        e = s.get("errors", {}).get("OK", {})
        xy, yw = e.get("xy", {}), e.get("yaw_deg", {})
        lines.append("| %s | %s | %s | %.1f %% | %.1f %% | %.1f %% | %.1f %% | %s / %s / %s | %s / %s / %s | %s | %.3f |" % (
            name, fmt(s.get("time_to_first_lock_s"), 1), fmt(s.get("time_to_confirmed_s"), 1),
            100 * tf.get("OK", 0), 100 * tf.get("DEGRADED", 0), 100 * tf.get("OUT_OF_MAP", 0), 100 * tf.get("LOST", 0),
            fmt(xy.get("median"), 3), fmt(xy.get("p95"), 3), fmt(xy.get("max"), 3),
            fmt(yw.get("median")), fmt(yw.get("p95")), fmt(yw.get("max")), fmt(s.get("max_xy_error_locked"), 2),
            s.get("cpu_cores_avg", 0)))
    # cold starts pivoted: first lock / confirmed (s) per start time and variant, largest error while locked
    lines += ["", "| start T (s) | GNSS | no GNSS | wrong operator prior (no GNSS) | GNSS biased 40 m | max xy err while locked (m) |",
              "|---|---|---|---|---|---|"]
    for T in COLD_T:
        cells, mx = [], []
        for v in ("gnss", "nognss", "wrongprior", "wronggnss"):
            r = rows.get("cold_%04d_%s" % (T, v))
            if r is None:
                cells.append("?")
                continue
            a_, c_ = r.get("time_to_first_lock_s"), r.get("time_to_confirmed_s")
            cells.append("no lock" if a_ is None else "%.1f / %.1f" % (a_, c_ if c_ is not None else float("nan")))
            if r.get("max_xy_error_locked") is not None:
                mx.append(r["max_xy_error_locked"])
        lines.append("| %d | %s | %.2f |" % (T, " | ".join(cells), max(mx) if mx else float("nan")))
    with open(os.path.join(out, "suite.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    with open(os.path.join(out, "suite.json"), "w") as f:
        json.dump(rows, f, indent=1, default=float)
    print("\n".join(lines))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=DEV + "/suite")
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--only", default=None)
    ap.add_argument("--table-only", action="store_true")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    if not a.table_only:
        todo = [s for s in scenarios() if a.only is None or s[0].startswith(a.only)]
        with ThreadPoolExecutor(a.jobs) as ex:
            for name, rc in ex.map(lambda s: run_one(s[0], s[1], s[2], a.out, sys.executable), todo):
                print(name, rc, flush=True)
    table(a.out)


if __name__ == "__main__":
    main()
