#!/usr/bin/env python3
"""DEV tool: CPU use per ROS node (pid from each node's XML-RPC getPid, utime + stime from /proc/<pid>/stat;
helpers shared with the GUI: nav_gui.health).

  cpu_monitor.py <out.json> [--period 5] [--nodes /laserMapping /lidar_localization ...]

Samples every --period seconds until SIGINT/SIGTERM, then writes per node: average CPU in cores over its lifetime
in the run, p95 / max over the sampling windows, peak RSS (MB), and the per-window series. Respawned nodes (new pid)
are followed. Python 3.8+, no ROS imports beyond the master's XML-RPC API (ROS_MASTER_URI)."""
import argparse
import json
import os
import signal
import sys
import time

try:
    from xmlrpc.client import ServerProxy
except ImportError:  # pragma: no cover
    from xmlrpclib import ServerProxy

try:                    # the shared helpers (also the GUI's CPU panel); from the source tree when not installed
    from nav_gui.health import node_pids, proc_cpu
except ImportError:
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "nav_gui", "src"))
    from nav_gui.health import node_pids, proc_cpu


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--period", type=float, default=5.0)
    ap.add_argument("--nodes", nargs="*", default=None)
    a = ap.parse_args()
    master = ServerProxy(os.environ.get("ROS_MASTER_URI", "http://localhost:11311"))
    stop = []
    signal.signal(signal.SIGINT, lambda *x: stop.append(1))
    signal.signal(signal.SIGTERM, lambda *x: stop.append(1))
    stats = {}   # node -> dict
    last = {}    # (node, pid) -> (wall, cpu)
    t_start = time.time()
    while not stop:
        now = time.time()
        for n, pid in node_pids(master, set(a.nodes) if a.nodes else None).items():
            r = proc_cpu(pid)
            if r is None:
                continue
            cpu, rss = r
            s = stats.setdefault(n, {"pids": [], "cpu_s": 0.0, "wall_s": 0.0, "series": [], "rss_mb_max": 0.0})
            if pid not in s["pids"]:
                s["pids"].append(pid)
            s["rss_mb_max"] = max(s["rss_mb_max"], rss)
            k = (n, pid)
            if k in last:
                dw, dc = now - last[k][0], cpu - last[k][1]
                if dw > 0:
                    s["cpu_s"] += dc
                    s["wall_s"] += dw
                    s["series"].append([round(now - t_start, 1), round(dc / dw, 3)])
            last[k] = (now, cpu)
        for _ in range(int(a.period * 10)):
            if stop:
                break
            time.sleep(0.1)
    out = {"period_s": a.period, "duration_s": round(time.time() - t_start, 1), "nodes": {}}
    for n, s in sorted(stats.items()):
        ser = sorted(v for _, v in s["series"])
        out["nodes"][n] = {"pids": s["pids"], "avg_cores": round(s["cpu_s"] / s["wall_s"], 3) if s["wall_s"] else None,
                           "p95_cores": ser[int(0.95 * (len(ser) - 1))] if ser else None,
                           "max_cores": ser[-1] if ser else None, "rss_mb_max": round(s["rss_mb_max"], 1),
                           "measured_s": round(s["wall_s"], 1), "series": s["series"]}
    with open(a.out, "w") as f:
        json.dump(out, f, indent=1)
    for n, s in out["nodes"].items():
        print("%-28s avg %.3f cores  p95 %.3f  max %.3f  rss %.0f MB" % (n, s["avg_cores"] or 0, s["p95_cores"] or 0,
                                                                         s["max_cores"] or 0, s["rss_mb_max"]))


if __name__ == "__main__":
    main()
