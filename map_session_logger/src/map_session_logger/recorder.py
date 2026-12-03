"""ROS-agnostic recorder core shared by the rospy node and the offline generator (same format, same logic).

Feed it odometry poses, GNSS fixes, accelerometer samples, wheel odometry and (deskewed) scans in roughly
time order; it selects keyframes, reduces them and writes the session through SessionWriter. Keyframes wait
up to `gnss_wait_s` for the GNSS fix that follows them so the nearest fix can be stored with the keyframe.
"""
import datetime
import math
import os

import numpy as np

from . import __version__
from . import surface as SURF
from .geometry import inv, matrix_to_tq, pose_matrix, rot_angle, voxel_downsample
from .keyframes import (COVERED_DEFAULTS, KeyframeSelector, NoveltyFilter, RangeImage, TimeBuffer, covered_fraction,
                        crop_range, mean_accel, reduce_scan)
from .session_format import FORMAT, SessionWriter, encode_points

DEFAULTS = {
    # keyframe policy
    "kf_min_dist_m": 1.0, "kf_min_angle_deg": 10.0, "kf_max_interval_s": 10.0,
    "kf_still_dist_m": 0.1, "kf_still_angle_deg": 2.0,
    # scan reduction
    "min_range_m": 1.0, "max_range_m": 80.0,     # range image (visibility) uses the full range
    "store_max_range_m": 40.0,                    # stored points (the map uses <= 40 m)
    "voxel_m": 0.2,
    "novelty_window_m": 60.0, "novelty_refine_ratio": 0.3,
    "xyz_scale_m": 0.01,
    "fields": {"intensity": "uint16", "reflectivity": "uint8"},
    "range_image": {"rows": 64, "cols": 360, "el_min_deg": -24.0, "el_max_deg": 24.0, "scale": 28.0},
    # associations
    "gnss_max_dt_s": 1.0, "gnss_wait_s": 1.5, "imu_window_s": 1.0, "wheel_max_dt_s": 0.2,
    # streams / storage
    "odom_rate_hz": 5.0, "fsync_interval_s": 2.0, "chunk_max_mb": 32,
    # close-range ground surface stream (surface.bin; map surface layer), see surface.SURFACE_DEFAULTS
    "surface": dict(SURF.SURFACE_DEFAULTS),
    # fine voxels of the close points inside fine-map zones (keyframe arrays fine_xyz)
    "fine": {"enable": False, "voxel_m": 0.1, "max_range_m": 12.0, "xyz_scale_m": 0.005,
             "covered_min": 0.5,           # keyframes under a ceiling (covered_fraction) are zones by themselves
             "novelty_window_m": 60.0, "novelty_refine_ratio": 0.3},
}


def merged_config(cfg=None):
    out = dict(DEFAULTS)
    for k, v in (cfg or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            d = dict(out[k])
            d.update(v)
            out[k] = d
        else:
            out[k] = v
    return out


def session_name(robot, stamp):
    """<robot>_<YYYY-mm-dd_HHhMMmSSs> in local time (bag folders use the same style)."""
    return "%s_%s" % (robot, datetime.datetime.fromtimestamp(stamp).strftime("%Y-%m-%d_%Hh%Mm%Ss"))


class _PendingKf(object):
    __slots__ = ("row", "arrays", "aux")

    def __init__(self, row, arrays):
        self.row = row
        self.arrays = arrays
        self.aux = []           # (stream, arrays, n) written right after the keyframe


class SessionRecorder(object):
    """meta: dict merged into session.yaml (robot, source, sensor, frames, extrinsics...); cfg: see DEFAULTS.
    The session folder <out_root>/<name> is created at the first keyframe (name from its stamp unless given)."""

    def __init__(self, out_root, meta, cfg=None, name=None, clock=None, log=None, zone_test=None):
        """zone_test: optional callable (stamp, T_odom_scan) -> bool: the keyframe lies in a fine-map zone."""
        self.cfg = merged_config(cfg)
        c = self.cfg
        self.out_root = out_root
        self.meta = dict(meta)
        self.name = name
        self.clock = clock
        self.log = log or (lambda msg: None)
        self.selector = KeyframeSelector(c["kf_min_dist_m"], c["kf_min_angle_deg"], c["kf_max_interval_s"],
                                         c["kf_still_dist_m"], c["kf_still_angle_deg"])
        self.novelty = NoveltyFilter(c["voxel_m"], c["novelty_window_m"], c["novelty_refine_ratio"])
        self.rimg = RangeImage.from_params(c["range_image"])
        self.gnss = TimeBuffer(120.0)
        self.imu = TimeBuffer(5.0)
        self.wheel = TimeBuffer(5.0)
        self.writer = None
        self.pending = []
        self.next_id = 0
        self.path_m = 0.0
        self.last_kf_pos = None
        self.last_odom_written = -1e18
        self.first_stamp = None
        self.last_stamp = None
        self.n_gnss = 0
        self.odom_buffer = []  # odometry lines before the writer exists
        # close-range surface stream
        sp = c["surface"]
        self.surf = SURF.SurfaceAccumulator(sp) if sp.get("enable") else None
        self.surf_count = 0
        self.surf_last_T = None
        self.surf_stats = {"scans": 0, "records": 0, "cells": 0, "cal_obs": 0}
        T_bs = (self.meta.get("extrinsics") or {}).get("T_base_scan")
        self.T_scan_base = inv(pose_matrix(np.array(T_bs[:3], float), np.array(T_bs[3:7], float))) if T_bs else np.eye(4)
        self.last_kf_T = None
        self.last_written_kf = None    # (kf_id, stamp) of the last keyframe handed to the writer
        # fine voxels in zones
        fp = c["fine"]
        self.fine = fp if fp.get("enable") else None
        self.zone_test = zone_test
        self.fine_novelty = NoveltyFilter(fp["voxel_m"], fp["novelty_window_m"], fp["novelty_refine_ratio"]) \
            if self.fine else None
        self.fine_stats = {"keyframes": 0, "points": 0, "path_m": 0.0, "covered_keyframes": 0, "zone_keyframes": 0}
        self.last_fine = False
        self.prev_kf_step = None

    # ------------------------------------------------------------------ inputs
    def add_odom(self, stamp, T):
        """Odometry pose T_odom_scan (4x4) at stamp: decimated into odom.csv."""
        if stamp - self.last_odom_written < 1.0 / max(self.cfg["odom_rate_hz"], 1e-6) - 1e-6:
            return
        self.last_odom_written = stamp
        t, q = matrix_to_tq(np.asarray(T))
        if self.writer is None:
            self.odom_buffer.append((stamp, t, q))
            self.odom_buffer = self.odom_buffer[-50:]
        else:
            self.writer.add_odom(stamp, t, q)

    def add_gnss(self, fix):
        self.gnss.add(fix.stamp, fix)
        if self.writer is not None:
            self.writer.add_gnss(fix)
            self.n_gnss += 1
        self.poll(fix.stamp)

    def add_imu(self, stamp, acc_scan):
        """Accelerometer sample (m/s^2) already rotated into the scan frame."""
        self.imu.add(stamp, np.asarray(acc_scan, dtype=np.float64))

    def add_wheel(self, stamp, x, y, yaw):
        self.wheel.add(stamp, (float(x), float(y), float(yaw)))

    def wants_keyframe(self, stamp, T):
        """Cheap policy check (no state change): call it before decoding/deskewing a scan."""
        return self.selector.reason(stamp, T)

    def add_scan(self, stamp, T, xyz, attrs, reason=None):
        """Deskewed scan (scan frame at `stamp`) with its pose T_odom_scan. attrs: dict name -> (N,) values.
        Returns the new kf_id, or None if the policy rejects it."""
        reason = reason or self.selector.reason(stamp, T)
        if reason is None:
            return None
        self.selector.accept(stamp, T)
        c = self.cfg
        T = np.asarray(T, dtype=np.float64)
        self.prev_kf_step = None
        if self.last_kf_pos is not None:
            self.prev_kf_step = float(np.linalg.norm(T[:3, 3] - self.last_kf_pos))
            self.path_m += self.prev_kf_step
        self.last_kf_pos = T[:3, 3].copy()
        xyz = np.asarray(xyz, dtype=np.float64)
        n_scan = len(xyz)
        full = crop_range(xyz, c["min_range_m"], c["max_range_m"])[0]
        rimg = self.rimg.encode(full)
        rxyz, rattrs, _ = reduce_scan(xyz, {k: v for k, v in attrs.items() if k in c["fields"]},
                                      c["min_range_m"], min(c["store_max_range_m"], c["max_range_m"]), c["voxel_m"])
        keep = self.novelty.filter(T, rxyz, self.path_m)
        arrays = encode_points(rxyz[keep], {k: v[keep] for k, v in rattrs.items()}, c["fields"], c["xyz_scale_m"])
        arrays["rimg"] = rimg
        if self.fine is not None:
            self._fine(stamp, T, xyz, rimg, arrays)
        t, q = matrix_to_tq(T)
        row = {"kf_id": self.next_id, "stamp": float(stamp), "reason": reason, "n_points": int(arrays["xyz"].shape[1]),
               "n_scan_points": int(n_scan), "x": t[0], "y": t[1], "z": t[2], "qx": q[0], "qy": q[1], "qz": q[2], "qw": q[3],
               "path_m": self.path_m}
        acc = mean_accel(self.imu, stamp, c["imu_window_s"])
        if acc is not None:
            row.update({"acc_x": acc[0], "acc_y": acc[1], "acc_z": acc[2]})
        w = self.wheel.nearest(stamp, c["wheel_max_dt_s"])
        if w is not None:
            row.update({"wheel_x": w[1][0], "wheel_y": w[1][1], "wheel_yaw": w[1][2]})
        self.next_id += 1
        self.first_stamp = stamp if self.first_stamp is None else self.first_stamp
        self.last_stamp = stamp
        pk = _PendingKf(row, arrays)
        self.last_kf_T = T
        if self.surf is not None:
            self.surf.add_pose((T @ self.T_scan_base)[:2, 3])
            cells = self.surf.emit(self.path_m)
            if cells is not None:
                pk.aux.append(("surface", SURF.encode_cells(cells, inv(T), c["surface"]), len(cells["key"])))
                self._count_surface(cells)
        self.pending.append(pk)
        self.poll(stamp)
        return row["kf_id"]

    # ------------------------------------------------------------------ close-range surface stream
    def wants_surface(self, stamp, T, is_keyframe=False):
        """Cheap check: should this scan feed the surface stream (every n-th scan while moving; keyframe scans only
        with every_n_scans 0)? Call before decoding the organised scan."""
        if self.surf is None:
            return False
        sp = self.cfg["surface"]
        n = int(sp["every_n_scans"])
        self.surf_count += 1
        if n <= 0 and not is_keyframe:
            return False
        if n > 0 and self.surf_count % n:
            return False
        if self.surf_last_T is not None:
            D = inv(self.surf_last_T) @ np.asarray(T)
            if np.linalg.norm(D[:3, 3]) < sp["min_motion_m"] and np.degrees(rot_angle(D[:3, :3])) < sp["min_turn_deg"]:
                return False
        return True

    def add_surface_scan(self, stamp, T, xyz, rng, refl, valid):
        """One organised scan for the surface stream: xyz (H, W, 3) deskewed into the scan frame at `stamp` (pose
        T = T_odom_scan), rng (H, W) m, refl (H, W) reflectivity, valid (H, W). Heights are levelled with the
        accelerometer (scan frame 'up'), cells are on the odometry frame's 0.2 m lattice."""
        if self.surf is None:
            return 0
        T = np.asarray(T, np.float64)
        self.surf_last_T = T
        acc = mean_accel(self.imu, stamp, self.cfg["imu_window_s"])
        up = np.array([0.0, 0.0, 1.0]) if acc is None else acc / max(np.linalg.norm(acc), 1e-6)
        X = np.asarray(xyz, np.float64)
        P = X @ T[:3, :3].T + T[:3, 3]
        Pc = np.stack([P[..., 0], P[..., 1], X @ up], axis=-1)
        cells = SURF.scan_cells(Pc, np.asarray(rng, np.float64), refl, valid, 0.0, self.cfg["surface"], z_out=P[..., 2])
        path = self.path_m + (float(np.linalg.norm(T[:3, 3] - self.last_kf_pos)) if self.last_kf_pos is not None else 0.0)
        self.surf.add(cells, path, stamp)
        self.surf.add_pose((T @ self.T_scan_base)[:2, 3])
        self.surf_stats["scans"] += 1
        return len(cells["key"])

    def _count_surface(self, cells):
        self.surf_stats["records"] += 1
        self.surf_stats["cells"] += int(len(cells["key"]))
        self.surf_stats["cal_obs"] += int(len(cells.get("cal_idx", [])))

    # ------------------------------------------------------------------ fine voxels
    def _fine(self, stamp, T, xyz, rimg, arrays):
        fp = self.fine
        acc = mean_accel(self.imu, stamp, self.cfg["imu_window_s"])
        cov = covered_fraction(rimg, self.rimg, acc)
        in_zone = bool(self.zone_test(stamp, T)) if self.zone_test is not None else False
        on = in_zone or (np.isfinite(cov) and cov >= fp["covered_min"])
        if not on:
            self.last_fine = False
            return
        fx = crop_range(np.asarray(xyz, np.float64), self.cfg["min_range_m"], fp["max_range_m"])[0]
        fv, _, _ = voxel_downsample(fx, fp["voxel_m"])
        keep = self.fine_novelty.filter(T, fv, self.path_m)
        q = np.round(fv[keep] / fp["xyz_scale_m"])
        q = q[np.all(np.abs(q) <= 32767, axis=1)]
        arrays["fine_xyz"] = q.T.astype(np.int16)
        st = self.fine_stats
        st["keyframes"] += 1
        st["points"] += int(q.shape[0])
        st["zone_keyframes"] += int(in_zone)
        st["covered_keyframes"] += int(np.isfinite(cov) and cov >= fp["covered_min"])
        if self.last_fine and self.prev_kf_step is not None:
            st["path_m"] += self.prev_kf_step
        self.last_fine = True

    # ------------------------------------------------------------------ output
    def _ensure_writer(self, stamp):
        if self.writer is not None:
            return
        c = self.cfg
        name = self.name or session_name(self.meta.get("robot", "robot"), stamp)
        path = os.path.join(self.out_root, name)
        k = 1
        while os.path.exists(path):
            k += 1
            path = os.path.join(self.out_root, "%s_%d" % (name, k))
        meta = {"format": FORMAT, "session_id": os.path.basename(path)}
        meta.update(self.meta)
        meta.setdefault("software", {})
        meta["software"].setdefault("package", "map_session_logger")
        meta["software"].setdefault("version", __version__)
        meta["start_stamp"] = float(stamp)
        meta["start_utc"] = datetime.datetime.utcfromtimestamp(stamp).isoformat() + "Z"
        meta["keyframe_policy"] = self.selector.params()
        meta["scan"] = {"frame": meta.get("frames", {}).get("scan", "scan"), "deskewed": True,
                        "min_range_m": c["min_range_m"], "max_range_m": c["max_range_m"],
                        "store_max_range_m": min(c["store_max_range_m"], c["max_range_m"]), "voxel_m": c["voxel_m"],
                        "voxel_filter": "centroid", "novelty_filter": self.novelty.params(),
                        "xyz_scale_m": c["xyz_scale_m"], "xyz_layout": "int16 planar (3, N) in the scan frame",
                        "fields": dict(c["fields"]), "range_image": self.rimg.params()}
        if self.fine is not None:
            meta["scan"]["fine"] = {"voxel_m": self.fine["voxel_m"], "max_range_m": self.fine["max_range_m"],
                                    "xyz_scale_m": self.fine["xyz_scale_m"], "xyz_layout": "int16 planar (3, K), "
                                    "keyframe array fine_xyz", "covered_min": self.fine["covered_min"],
                                    "covered_params": dict(COVERED_DEFAULTS), "zones": self.zone_test is not None,
                                    "novelty_filter": self.fine_novelty.params()}
        if self.surf is not None:
            sp = c["surface"]
            meta["surface"] = {"stream": "surface.bin / surface.csv (records referencing a keyframe; arrays in its "
                                         "scan frame, codec map_session_logger.surface.encode_cells)",
                               "cell_z": "odom",   # cell positions are odometry-frame points (sessions written before
                                                   # 2026-12-03 01:00 stored a sensor-relative height: no z)
                               "params": {k: v for k, v in sp.items() if k not in ("g_r_m", "g_log")},
                               "curve": self.surf.curve.as_dict(),
                               "units": {"xyz_m": SURF.SURF_SCALE_M, "refl": SURF.REFL_SCALE, "tex_m": SURF.TEX_SCALE_M,
                                         "r_med_m": SURF.RMED_SCALE_M, "cal_l_log": SURF.CAL_L_SCALE}}
        meta["associations"] = {"gnss_max_dt_s": c["gnss_max_dt_s"], "imu_window_s": c["imu_window_s"],
                                "wheel_max_dt_s": c["wheel_max_dt_s"], "odom_rate_hz": c["odom_rate_hz"]}
        kw = {"chunk_max_bytes": int(c["chunk_max_mb"] * (1 << 20)), "fsync_interval_s": c["fsync_interval_s"]}
        if self.clock is not None:
            kw["clock"] = self.clock
        self.writer = SessionWriter(path, meta, **kw)
        self.log("map_session_logger: recording session %s" % path)
        for o in self.odom_buffer:
            self.writer.add_odom(*o)
        self.odom_buffer = []
        # GNSS fixes received before the first keyframe (last 120 s) are kept too
        for _, fix in zip(self.gnss.t, self.gnss.v):
            self.writer.add_gnss(fix)
            self.n_gnss += 1

    def poll(self, now_stamp, force=False):
        """Write pending keyframes whose GNSS association is settled (a later fix exists or the wait expired)."""
        c = self.cfg
        last_fix = self.gnss.last_stamp()
        while self.pending:
            p = self.pending[0]
            st = p.row["stamp"]
            settled = force or (last_fix is not None and last_fix >= st) or (now_stamp - st >= c["gnss_wait_s"])
            if not settled:
                break
            self.pending.pop(0)
            fx = self.gnss.nearest(st, c["gnss_max_dt_s"])
            if fx is not None:
                f = fx[1]
                cov = f.cov if f.cov is not None else [math.nan] * 9
                p.row.update({"gnss_dt": f.stamp - st, "gnss_status": f.status, "gnss_service": f.service, "lat": f.lat,
                              "lon": f.lon, "alt": f.alt, "gnss_var_e": cov[0], "gnss_var_n": cov[4], "gnss_var_u": cov[8],
                              "gnss_cov_type": f.cov_type})
            self._ensure_writer(st)
            self.writer.add_keyframe(p.row, p.arrays)
            self.last_written_kf = (p.row["kf_id"], st)
            for name, arrays, n in p.aux:
                self.writer.add_aux(name, p.row["kf_id"], st, arrays, n)

    def close(self, extra_meta=None):
        if self.surf is not None and self.last_kf_T is not None:
            cells = self.surf.emit(self.path_m, flush=True)
            if cells is not None:
                arrays = SURF.encode_cells(cells, inv(self.last_kf_T), self.cfg["surface"])
                self._count_surface(cells)
                if self.pending:
                    self.pending[-1].aux.append(("surface", arrays, len(cells["key"])))
                elif self.writer is not None and self.last_written_kf is not None:
                    self.writer.add_aux("surface", self.last_written_kf[0], self.last_written_kf[1], arrays,
                                        len(cells["key"]))
        self.poll(self.last_stamp or 0.0, force=True)
        if self.writer is None:
            return None
        meta = {"end_stamp": self.last_stamp,
                "end_utc": datetime.datetime.utcfromtimestamp(self.last_stamp or 0).isoformat() + "Z", "stats": {"path_m": round(self.path_m, 3), "n_gnss_fixes": self.n_gnss,
                                                        "duration_s": round((self.last_stamp or 0) - (self.first_stamp or 0), 3)}}
        if self.surf is not None:
            meta["stats"]["surface"] = dict(self.surf_stats)
        if self.fine is not None:
            meta["stats"]["fine"] = dict(self.fine_stats, path_m=round(self.fine_stats["path_m"], 1))
        if extra_meta:
            for k, v in extra_meta.items():
                if k == "stats":
                    meta["stats"].update(v)
                else:
                    meta[k] = v
        path = self.writer.path
        self.writer.close(meta)
        return path

    def status(self):
        """Small summary for the node's ~status topic (GUI): session name, keyframes written / pending, path length."""
        w = self.writer
        return {"session": os.path.basename(w.path) if w is not None else None,
                "keyframes": w.n_keyframes if w is not None else 0, "pending": len(self.pending),
                "path_m": round(self.path_m, 1), "gnss_fixes": self.n_gnss,
                "duration_s": round((self.last_stamp or 0.0) - (self.first_stamp or self.last_stamp or 0.0), 1)}

    @property
    def session_path(self):
        return self.writer.path if self.writer is not None else None

