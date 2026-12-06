"""Continuity check of a LiDAR odometry (no ROS): rate, gaps and impossible steps.

FAST-LIO can diverge after half a second without LiDAR, so an odometry is only usable when every scan is there and no
pose jumps.
Slow vertical drift (a few m over a run) is normal LiDAR odometry drift that the map builder corrects: reported, not
a failure.
"""
import numpy as np


def continuity(stamps, xyz, max_gap_s=0.5, max_step_m=1.0):
    """stamps (N,) s, xyz (N, 3) -> dict with the figures and `ok` (no gap > max_gap_s, no step > max_step_m)."""
    t = np.asarray(stamps, dtype=float)
    p = np.asarray(xyz, dtype=float).reshape(-1, 3)
    if len(t) != len(p):
        raise ValueError("stamps and xyz differ in length")
    if len(t) < 2:
        return {"n": int(len(t)), "ok": False, "reason": "fewer than 2 poses"}
    o = np.argsort(t, kind="stable")
    t, p = t[o], p[o]
    dt = np.diff(t)
    step = np.linalg.norm(np.diff(p, axis=0), axis=1)
    gaps = np.where(dt > max_gap_s)[0]
    jumps = np.where(step > max_step_m)[0]
    span = float(t[-1] - t[0])
    out = {
        "n": int(len(t)), "span_s": round(span, 3), "rate_hz": round((len(t) - 1) / span, 3) if span > 0 else None,
        "n_gaps": int(len(gaps)), "gap_total_s": round(float(dt[gaps].sum()), 3), "max_dt_s": round(float(dt.max()), 3),
        "gaps": [[round(float(t[i] - t[0]), 2), round(float(dt[i]), 2)] for i in gaps[:20]],
        "n_jumps": int(len(jumps)), "max_step_m": round(float(step.max()), 3),
        "jumps": [[round(float(t[i + 1] - t[0]), 2), round(float(step[i]), 2)] for i in jumps[:20]],
        "path_m": round(float(step.sum()), 1), "z_min": round(float(p[:, 2].min()), 2), "z_max": round(float(p[:, 2].max()), 2),
        "max_gap_s": max_gap_s, "max_step_m_limit": max_step_m,
    }
    out["ok"] = out["n_gaps"] == 0 and out["n_jumps"] == 0
    if not out["ok"]:
        first = []
        if len(gaps):
            first.append("gap %.2f s at t = %.1f s" % (dt[gaps[0]], t[gaps[0]] - t[0]))
        if len(jumps):
            first.append("step %.2f m at t = %.1f s" % (step[jumps[0]], t[jumps[0] + 1] - t[0]))
        out["reason"] = "; ".join(first)
    return out
