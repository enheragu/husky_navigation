"""The localizer state machine (no ROS): FAST-LIO odometry + scans in, map pose / map->odom / status out.

Segments: a stretch of FAST-LIO odometry the divergence guard trusts. Within a segment, the map pose of the body is
T_map_body(t) = T_map_ci T_ci_body(t), with T_map_ci estimated by CorrectionFilter from scan-to-map registrations.
A guard failure (jump, impossible speed, vertical runaway, IMU / odometry gap) ends the segment: map->odom is frozen
at the last trustworthy instant (the robot's EKF odom->base_link carries the pose on), the status is LOST, a FAST-LIO
restart may be requested, and the next segment (FAST-LIO restarted or clean again) is re-anchored by a local
relocalization around that bridged pose.

Lock life cycle: none -> tentative (one verified, unambiguous relocalization) -> confirmed (`confirm_registrations`
consecutive tracking registrations pass and agree, over `confirm_dist_m` of motion or `confirm_time_s`) ; a failed
or contradicting registration while tentative drops the lock. Status (for the planner):
  OK          locked, tracking registrations good, small covariance
  DEGRADED    tentative lock, or tracking failing / odometry warnings / covariance large (slow down)
  OUT_OF_MAP  farther than out_of_map_m from where the map was recorded AND too uncertain (outside_max_sigma_*): stop
  LOST        no trustworthy map pose (not localized yet, odometry failure, lock lost): stop
Outside the map (> out_of_map_m from its keyframes) the pose goes on with the odometry, the RTK fixes (gnss_outside_*) and
the registrations against the map's edge; the status is OK / DEGRADED by the same rules as inside while the uncertainty
stays below outside_max_sigma_*, so that missions can explore.
"""
import math
import time

import numpy as np

from map_session_logger.geometry import inv, transform, yaw_of
from umh_map_builder.registration import Target, evaluate

from .buffers import BUFFER_DEFAULTS, GravityEstimator, PoseBuffer, ScanBuffer
from .filter import FILTER_DEFAULTS, CorrectionFilter, registration_covariance
from .guard import GUARD_DEFAULTS, OdomGuard
from .relocalization import RELOC_DEFAULTS, Prior, Query, Relocalizer, icp, scan_context_query

OK, DEGRADED, OUT_OF_MAP, LOST = "OK", "DEGRADED", "OUT_OF_MAP", "LOST"
STATUS_LEVEL = {OK: 0, DEGRADED: 1, OUT_OF_MAP: 1, LOST: 2}

LOC_DEFAULTS = {
    # tracking (scan-to-map registration from the prediction)
    "track_period_s": 1.0, "track_period_fast_s": 0.5, "track_idle_period_s": 5.0, "track_min_motion_m": 0.3,
    "track_stages": ((1.0, 0.3), (0.5, 0.1)),
    "track_src_voxel_m": 0.5, "track_src_max_points": 3000, "track_icp_iterations": 15, "icp_threads": 2,
    "track_target_radius_m": 60.0, "track_target_rebuild_m": 15.0,
    # KISS voxel map of the tracking target. Default 0.3 m / 20 points since 2026-12-03 (was 1.0 m / 8): xy error
    # median 7.0 -> 2.6 cm (night in day map), 10.9 -> 2.2 cm (v0005), tracking CPU not higher on the PC; robot CPU / RAM
    # still to confirm (docs/lidar_localization.md)
    "track_target_voxel_m": 0.3, "track_target_max_points": 20,
    # fine-map zones: near fine tiles (tiles_fine/, fine voxels recorded in the zones) the target takes them within
    # fine_radius_m (0.2 m tiles beyond) with a denser voxel map; zone_dense_target: the same denser voxel map on the
    # 0.2 m tiles inside products/zones.yaml zones (control experiment)
    "fine_enable": False, "fine_radius_m": 20.0, "fine_min_points": 2000, "fine_rebuild_m": 5.0,
    "fine_voxel_map_m": 0.3, "fine_max_points_per_voxel": 20, "zone_dense_target": False,
    "track_min_overlap": 0.3, "track_min_inlier_ratio": 0.5, "track_max_rmse_m": 0.12,
    "track_min_struct_points": 80, "track_min_overlap_struct": 0.25, "track_min_inlier_struct": 0.5,
    "track_wide_sigma_xy_m": 0.6, "track_wide_sigma_yaw_deg": 3.0,   # above: bird's-eye search around the prediction
    "fail_to_degraded": 4, "conflict_to_widen": 3,
    "ok_sigma_xy_m": 0.5, "ok_sigma_yaw_deg": 2.0, "lost_sigma_xy_m": 15.0,
    "max_registration_age_s": 15.0,      # in the map and moving, without a good registration -> DEGRADED
    "out_of_map_m": 15.0, "in_map_m": 10.0,
    "register_out_of_map": True,         # keep registering against the map edge outside the map (false: do not)
    # outside the map: fixes with a 1-sigma up to gnss_outside_sigma_m and an RTK status (>= 2) correct the pose, as
    # measurements of gnss_outside_floor_m at best (offset map - RTK, correlated errors); above outside_max_sigma_*: OUT_OF_MAP
    "gnss_outside_sigma_m": 0.5, "gnss_outside_floor_m": 0.3, "gnss_outside_max_age_s": 1.5,
    "outside_wide_period_s": 5.0,        # between verified searches out there (seconds of CPU each, seldom a match)
    "outside_max_sigma_xy_m": 1.0, "outside_max_sigma_yaw_deg": 4.0,     # 0 = always OUT_OF_MAP outside
    "lock_sigma_xy_m": 0.3, "lock_sigma_yaw_deg": 1.5,
    "confirm_registrations": 3, "confirm_dist_m": 5.0, "confirm_time_s": 8.0,   # time alone only for a unique lock
    # relocalization attempts while not locked
    "reloc_period_s": 2.0, "reloc_max_period_s": 20.0, "reloc_min_motion_m": 1.5, "reloc_retry_still_s": 30.0,
    "reloc_min_submap_points": 1000, "reloc_src_voxel_m": 0.3, "reloc_src_max_points": 15000,
    "gnss_max_sigma_m": 15.0, "gnss_max_age_s": 3.0, "gnss_sigma_floor_m": 2.0, "gnss_conflict_s": 20.0,
    "prior_timeout_s": 60.0,
    # odometry failures
    "recover_clean_s": 3.0,
    "bridge_sigma_xy_m": 1.0, "bridge_sigma_per_m": 0.15, "bridge_sigma_yaw_deg": 5.0, "bridge_sigma_yaw_per_m": 0.5,
    "restart_fastlio": True, "restart_min_interval_s": 30.0,
}


def merged(defaults, params):
    p = dict(defaults)
    p.update({k: v for k, v in (params or {}).items() if k in defaults})
    return p


class Localizer(object):
    """lookup_odom_base(t) -> T_odom_base (4x4) or None: the robot's EKF odometry (TF odom -> base_link).
    T_base_body: FAST-LIO body (os_imu) in base_link; antenna_base: GNSS antenna in base_link.
    restart_cb(reason): asks the ROS side to restart FAST-LIO."""

    def __init__(self, mapv, placedb, params=None, T_base_body=None, antenna_base=None, lookup_odom_base=None,
                 restart_cb=None, log=print):
        params = params or {}
        self.p = merged(LOC_DEFAULTS, params)
        self.map = mapv
        self.log = log
        self.target_mode = "coarse"
        self.filter = CorrectionFilter(merged(FILTER_DEFAULTS, params))
        self.guard = OdomGuard(merged(GUARD_DEFAULTS, params))
        self.reloc = Relocalizer(mapv, placedb, merged(RELOC_DEFAULTS, params), log=log)
        self.scans = ScanBuffer(merged(BUFFER_DEFAULTS, params))
        self.gravity = GravityEstimator(merged(BUFFER_DEFAULTS, params))
        self.odom = PoseBuffer()
        self.T_base_body = np.eye(4) if T_base_body is None else np.array(T_base_body, dtype=float)
        self.T_body_base = inv(self.T_base_body)
        ant = np.array([0.365, 0.0, 0.296]) if antenna_base is None else np.asarray(antenna_base, dtype=float)
        self.antenna_body = transform(self.T_body_base, ant[None])[0]
        self.lookup_odom_base = lookup_odom_base or (lambda t: None)
        self.restart_cb = restart_cb
        self.events = []
        self.registrations = []
        self.gnss = None                       # (t, antenna xy (2,), sigma)
        self.rtk = None                        # (t, antenna xy (2,), sigma without the floor): last RTK fix
        self.prior = None                      # (t_given, T_map_body at t_given, sigma_xy, sigma_yaw, T_ci_body at t_given)
        self.frozen = None                     # (T_map_odom, t, path at freeze) after an odometry failure
        self.last_restart = -1e18
        self.status, self.reason = LOST, "not localized yet"
        self.now = None
        self._clock_checks_from = -1e18
        self._idle_since = -1e18               # end of the last long step
        self._new_segment(None, first=True)

    # ================================================================== inputs
    def on_imu(self, t, acc):
        self.guard.on_imu(t)
        self.gravity.on_imu(t, acc)

    def on_wheel(self, t, v):
        self.guard.on_wheel(t, v)

    def on_gnss(self, t, lat, lon, status, var_e, var_n):
        """NavSatFix: status < 0 or a missing covariance is ignored; altitude is never used."""
        if status < 0 or not (np.isfinite(lat) and np.isfinite(lon)) or not (var_e > 0):
            return
        enu = self.map.enu.to_enu(lat, lon, self.map.enu.h0)
        sig = max(math.sqrt(max(var_e, var_n if var_n > 0 else var_e)), self.p["gnss_sigma_floor_m"])
        self.gnss = (float(t), np.asarray(enu, dtype=float)[:2], sig)
        raw = math.sqrt(max(var_e, var_n if var_n > 0 else var_e))
        if status >= 2 and raw <= self.p["gnss_outside_sigma_m"]:
            self.rtk = (self.gnss[0], self.gnss[1], raw)

    def set_prior(self, t, T_map_base, sigma_xy, sigma_yaw):
        """Operator pose prior (e.g. /initialpose) of base_link at time t: forces a relocalization constrained to it."""
        T_ci_body = self.odom.at(t, max_extrap=0.5)
        if T_ci_body is None:
            T_ci_body = self.odom.last()[1]      # None before the first odometry: the prior is used as given
        self.prior = (float(t), np.array(T_map_base, dtype=float) @ self.T_base_body, float(sigma_xy), float(sigma_yaw),
                      None if T_ci_body is None else np.array(T_ci_body), self.segment)
        self._event(t, "prior", "operator prior xy (%.1f, %.1f) yaw %.0f deg sigma %.1f m / %.0f deg" % (
            T_map_base[0, 3], T_map_base[1, 3], math.degrees(yaw_of(T_map_base[:3, :3])), sigma_xy, math.degrees(sigma_yaw)))
        self.request_relocalization(t, "operator prior")

    def request_relocalization(self, t, why="requested"):
        """Drop the lock (if any) and relocalize as soon as possible: the next step tries at once, even with the robot
        still since the last attempt (the operator asked), and the retry back-off starts again."""
        if self.lock is not None:
            self._drop_lock(t, why, keep_bridge=False)
        self.next_reloc = -1e18
        self.reloc_backoff = self.p["reloc_period_s"]
        self.reloc_requested = True

    def on_odometry(self, t, T_ci_body):
        t = float(t)
        T = np.array(T_ci_body, dtype=float)
        self.now = t
        ev = self.guard.on_odometry(t, T)
        if ev == "reset":
            self._event(t, "fastlio_reset", "FAST-LIO restarted (new camera_init frame)")
            if self.segment_active:
                self._end_segment(t, "FAST-LIO restarted", self.odom.last()[0] or t)
            self._new_segment(t)
        last_t, last_T = self.odom.last()
        self.odom.add(t, T)
        self.gravity.on_odometry(t, T[:3, :3])
        health, reasons, onset = self.guard.health(t, clock=False)     # t is a stamp: other messages may be queued
        if health == "fail" and self.segment_active:
            self._end_segment(t, "; ".join(reasons), onset)
        elif not self.segment_active and self.guard.clean_for(t) >= self.p["recover_clean_s"]:
            self._new_segment(t)
            self.odom.add(t, T)
            last_T = None
        if self.segment_active and self.filter.initialised and last_T is not None:
            d = float(np.linalg.norm(T[:3, 3] - last_T[:3, 3]))
            self.path += d
            self.filter.predict((self.filter.T @ T)[:3, 3], d, t - last_t)
        elif last_T is not None:
            self.path += float(np.linalg.norm(T[:3, 3] - last_T[:3, 3]))

    def on_scan(self, t, pts_body):
        """Deskewed scan in the body frame at stamp t (FAST-LIO publishes it with the /odometry/fastlio stamp)."""
        T = self.odom.at(t, max_gap=0.15)
        if T is None or not self.segment_active:
            return False
        self.scans.add(t, T, pts_body)
        return True

    # ================================================================== outputs
    def T_map_body(self, t=None):
        if self.lock is None or not self.segment_active:
            return None
        T = self.odom.at(t) if t is not None else self.odom.last()[1]
        return None if T is None else self.filter.pose(T)

    def T_map_base(self, t=None):
        T = self.T_map_body(t)
        if T is not None:
            return T @ self.T_body_base
        if self.frozen is not None and t is not None:
            To = self.lookup_odom_base(t)
            if To is not None:
                return self.frozen[0] @ To
        return None

    def T_map_odom(self, t):
        """map -> odom at t: from the map pose and the EKF odometry at the same stamp (frozen after a failure)."""
        Tb = self.T_map_body(t)
        if Tb is not None:
            To = self.lookup_odom_base(t)
            return None if To is None else (Tb @ self.T_body_base) @ inv(To)
        return self.frozen[0] if self.frozen is not None else None

    def covariance_base(self, t=None):
        """6x6 [rot, trans] covariance of base_link (map axes), or None."""
        Tb = self.T_map_base(t)
        if Tb is None or not self.filter.initialised or self.lock is None:
            return None
        return self.filter.cov_at(Tb[:3, 3])

    def info(self):
        sxy, sz, syaw = self.filter.sigmas() if (self.filter.initialised and self.lock) else (float("inf"),) * 3
        return {"status": self.status, "reason": self.reason, "lock": self.lock or "none", "segment": self.segment,
                "sigma_xy": sxy, "sigma_yaw_deg": math.degrees(syaw), "in_map": self.in_map,
                "map_distance": self.map_dist, "registrations_ok": self.n_reg_ok, "registration_failures": self.consec_fail,
                "last_registration_age": (self.now - self.last_reg_ok) if (self.now and self.last_reg_ok) else None,
                "fastlio": self.guard.health(self.now, clock=False)[0] if self.now else "unknown"}

    # ================================================================== heavy work (call periodically)
    def step(self, now=None):
        """Runs at most one registration or relocalization if due, then updates the status. Returns the kind of work
        done ('track', 'reloc' or None). `now` should be the clock (ROS time): with only data stamps, an IMU or
        odometry outage would not be noticed until the data comes back."""
        now = self.now if now is None else float(now)
        if now is None:
            return None
        # outage checks against the clock only when the message callbacks had the time to run since the last heavy
        # step (a 2 s relocalization holds the node's lock / the GIL: stale inputs then are not an outage)
        clock = now >= self._clock_checks_from
        health, reasons, onset = self.guard.health(now, clock=clock, idle_since=self._idle_since)
        if health == "fail" and self.segment_active:
            self._end_segment(now, "; ".join(reasons), onset)
        w0 = time.time()
        work = None
        if self.segment_active and self.scans.latest()[0] is not None:
            if self.lock is None:
                if now >= self.next_reloc:
                    work = "reloc"
                    self._relocalize(now)
            elif now >= self.next_track:
                work = "track"
                self._track(now)
        busy = time.time() - w0
        if busy > 0.2:     # long step: give the message callbacks time to catch up before judging outages
            self._idle_since = now + busy
            self._clock_checks_from = now + busy + 0.3
        self._update_status(now, clock)
        return work

    # ------------------------------------------------------------------ segments
    def _new_segment(self, t, first=False):
        self.segment = 0 if first else self.segment + 1
        self.segment_active = True
        self.segment_start = t
        if not first:
            self.guard.reset()
        self.scans.clear()
        self.filter.clear()
        self.gravity.reset()
        self.odom.clear()
        self.lock = None
        self.lock_info = None
        self.path = 0.0
        self.next_reloc = -1e18 if first or t is None else t + 1.0
        self.reloc_backoff = self.p["reloc_period_s"]
        self.last_reloc_path = -1e18
        self.last_reloc_t = -1e18
        self.last_reloc_gnss = False
        self.last_reloc_reason = None
        self.reloc_requested = False           # operator request: next attempt even without motion / retry time
        self.gnss_conflict_since = None
        self.rtk_used = -1e18                  # stamp of the last RTK fix tried / accepted outside the map
        self.rtk_ok = -1e18
        self.last_wide = -1e18
        self.next_track = -1e18
        self.last_track_path = -1e18
        self.consec_fail = 0
        self.conflicts = 0
        self.n_reg_ok = 0
        self.last_reg_ok = None
        self.in_map = True
        self.map_dist = float("nan")
        self.target = None
        self.target_mode = "coarse"
        if not first:
            self._event(t, "segment", "odometry segment %d starts" % self.segment)

    def _end_segment(self, t, reason, onset):
        self.segment_active = False
        self._event(t, "odometry_failure", reason)
        if self.lock is not None:
            # last trustworthy instant: just before the onset of the failure
            t_f = (onset if onset is not None else t) - 0.2
            T_ci = self.odom.at(t_f, max_gap=1.0)
            To = self.lookup_odom_base(t_f)
            if T_ci is not None and To is not None:
                Tb = self.filter.pose(T_ci) @ self.T_body_base
                self.frozen = (Tb @ inv(To), t_f, To)
                self._event(t, "freeze", "map->odom frozen at t=%.2f (EKF odometry carries the pose)" % t_f)
            self.lock = None
        self.status, self.reason = LOST, "odometry failure: " + reason
        if self.p["restart_fastlio"] and self.restart_cb is not None and t - self.last_restart >= self.p["restart_min_interval_s"]:
            self.last_restart = t
            self._event(t, "restart_request", "FAST-LIO restart requested")
            self.restart_cb(reason)

    def _drop_lock(self, t, why, keep_bridge=True):
        if keep_bridge and self.lock == "confirmed":
            Tb = self.T_map_body(t)
            To = self.lookup_odom_base(t)
            if Tb is not None and To is not None:
                self.frozen = ((Tb @ self.T_body_base) @ inv(To), t, To)
        self.lock = None
        self.lock_info = None
        self.filter.clear()
        self._event(t, "unlock", why)
        self.next_reloc = t + 0.5
        self.reloc_backoff = self.p["reloc_period_s"]

    # ------------------------------------------------------------------ relocalization
    def _priors(self, now, T_ci):
        p = self.p
        pri = []
        if self.prior is not None:
            tg, Tmb, sxy, syaw, Tci_g, seg = self.prior
            if now - tg > p["prior_timeout_s"]:
                self._event(now, "prior_expired", "operator prior dropped after %.0f s" % (now - tg))
                self.prior = None
            else:
                if seg == self.segment and Tci_g is not None:
                    T = Tmb @ inv(Tci_g) @ T_ci          # propagated with the odometry since it was given
                else:
                    T = Tmb
                pri.append(Prior(T[:2, 3], sxy, float(yaw_of(T[:3, :3])), syaw, "operator"))
        if self.frozen is not None and not pri:
            Tmo, t_f, To_f = self.frozen
            To = self.lookup_odom_base(now)
            if To is None:   # the EKF's latest transform may be slightly older than the clock
                To = self.lookup_odom_base(now - 0.15)
            if To is not None:
                Tmb = Tmo @ To @ self.T_base_body
                moved = float(np.linalg.norm(To[:2, 3] - To_f[:2, 3]))
                sxy = p["bridge_sigma_xy_m"] + p["bridge_sigma_per_m"] * moved
                syaw = math.radians(p["bridge_sigma_yaw_deg"] + p["bridge_sigma_yaw_per_m"] * moved)
                pri.append(Prior(Tmb[:2, 3], sxy, float(yaw_of(Tmb[:3, :3])), syaw, "bridge"))
        g = self._gnss_ok(now)
        if g is not None and not pri:
            pri.append(Prior(g[1], g[2] + float(np.linalg.norm(self.antenna_body[:2])), None, None, "gnss"))
        return pri

    def _gnss_ok(self, now):
        g = self.gnss
        if g is None or now - g[0] > self.p["gnss_max_age_s"] or g[2] > self.p["gnss_max_sigma_m"]:
            return None
        return g

    def _query(self, t, T_ci):
        up = self.gravity.up_body(T_ci[:3, :3])
        if up is None:
            return None
        src = self.scans.submap(T_ci, voxel=self.p["reloc_src_voxel_m"], max_points=self.p["reloc_src_max_points"])
        desc = scan_context_query(self.scans.recent_points(T_ci), up)
        return Query(t, src, up, desc)

    def _relocalize(self, now):
        p = self.p
        t, T_ci = self.scans.latest()
        moved = self.path - self.last_reloc_path
        pri = self._priors(now, T_ci)
        fresh = (self.prior is not None and self.prior[0] > self.last_reloc_t) or \
            (self._gnss_ok(now) is not None and not self.last_reloc_gnss)
        if moved < p["reloc_min_motion_m"] and not fresh and not self.reloc_requested and \
                now - self.last_reloc_t < p["reloc_retry_still_s"]:
            return
        q = self._query(t, T_ci)
        if q is None or len(q.src) < p["reloc_min_submap_points"]:
            self.next_reloc = now + 1.0
            return
        self.reloc_requested = False
        # an operator prior overrides the GNSS gate (the operator may know the receiver is off); its own risk is
        # covered by the whole-map alternatives check
        g = None if any(pr.source == "operator" for pr in pri) else self._gnss_ok(now)
        res = self.reloc.search(q, pri, gnss=(g[1], g[2]) if g is not None else None, lever_body=self.antenna_body)
        self.last_reloc_path, self.last_reloc_t, self.last_reloc_gnss = self.path, now, g is not None
        srcs = ",".join(pr.source for pr in pri) or "global"
        self.last_reloc_reason = "%s [%s]" % (res["reason"], srcs)
        if res["ok"]:
            if self.prior is not None and not any(pr.source == "operator" for pr in pri):
                self.prior = None
            T_map_ci = res["T"] @ inv(T_ci)
            sxy, syaw = p["lock_sigma_xy_m"], math.radians(p["lock_sigma_yaw_deg"])
            P = np.diag([math.radians(0.5) ** 2] * 2 + [syaw ** 2] + [sxy ** 2] * 2 + [(0.5 * sxy) ** 2])
            # the filter refers to the current body position
            T_now = self.odom.last()[1]
            self.filter.reset(T_map_ci, P, (T_map_ci @ T_now)[:3, 3])
            self.lock = "tentative"
            self.lock_info = {"t": now, "path": self.path, "n_ok": 0, "source": res["source"], "unique": res["unique"]}
            self.frozen = None
            self.next_track = now
            self._event(now, "lock_tentative", "%s [priors: %s] xy (%.1f, %.1f) yaw %.0f deg, %.1f s" % (
                res["reason"], srcs, res["T"][0, 3], res["T"][1, 3], math.degrees(yaw_of(res["T"][:3, :3])),
                res["time_s"]), res)
            self.reloc_backoff = p["reloc_period_s"]
        else:
            self._event(now, "reloc_failed", "%s [priors: %s] (%d hypotheses, rejected %s, %.1f s)" % (
                res["reason"], srcs, res["n_hypotheses"], res["rejected"], res["time_s"]), res)
            self.next_reloc = now + self.reloc_backoff
            self.reloc_backoff = min(self.reloc_backoff * 1.5, p["reloc_max_period_s"])

    # ------------------------------------------------------------------ tracking
    def _zone_mode(self, xy):
        """'fine' (fine tiles around), 'dense' (zone, 0.2 m tiles, denser target) or 'coarse'."""
        p = self.p
        if p["fine_enable"] or p["zone_dense_target"]:
            if getattr(self.map, "fine_tiles", None) is None and hasattr(self.map, "load_fine"):
                self.map.load_fine(log=self.log)
        if p["fine_enable"] and getattr(self.map, "n_fine", 0):
            n = len(self.map.points_near(xy, p["fine_radius_m"], fine=True))
            if n >= p["fine_min_points"]:
                return "fine"
        if p["zone_dense_target"] and hasattr(self.map, "in_zone") and self.map.in_zone(xy):
            return "dense"
        return "coarse"

    def _track_target(self, xy):
        p = self.p
        mode = self._zone_mode(xy) if (p["fine_enable"] or p["zone_dense_target"]) else "coarse"
        rebuild = p["track_target_rebuild_m"] if mode == "coarse" else p["fine_rebuild_m"]
        if self.target is None or np.hypot(*(self.target[1][:2] - xy)) > rebuild or self.target_mode != mode:
            c = np.array([xy[0], xy[1], 0.0])
            if mode == "fine":
                pts = np.concatenate([self.map.points_near(c[:2], p["track_target_radius_m"],
                                                           exclude_radius=p["fine_radius_m"]),
                                      self.map.points_near(c[:2], p["fine_radius_m"], fine=True)])
            else:
                pts = self.map.points_near(c[:2], p["track_target_radius_m"])
            c[2] = self.map.sensor_z_near(c[:2]) if len(pts) else 0.0
            vm, mp = ((p["fine_voxel_map_m"], p["fine_max_points_per_voxel"]) if mode != "coarse" else
                      (p["track_target_voxel_m"], p["track_target_max_points"]))
            self.target = (Target(pts - c, voxel_map=vm, max_points_per_voxel=int(mp)) if len(pts) > 500 else None, c)
            self.target_mode = mode
        return self.target

    def _track(self, now):
        p = self.p
        t, T_ci = self.scans.latest()
        T_pred = self.filter.pose(T_ci)
        xy = T_pred[:2, 3]
        self.map_dist = self.map.coverage_distance(xy)
        if self.in_map and self.map_dist > p["out_of_map_m"]:
            self.in_map = False
            self.consec_fail = 0                          # failures against the map say nothing out here
            self._event(now, "out_of_map", "%.0f m from the map keyframes" % self.map_dist)
        elif not self.in_map and self.map_dist < p["in_map_m"]:
            self.in_map = True
            self._event(now, "in_map", "back within %.0f m of the map keyframes" % self.map_dist)
        moving = self.path - self.last_track_path >= p["track_min_motion_m"]
        fast = self.lock == "tentative" or self.consec_fail > 0 or self.status != OK
        period = p["track_period_fast_s"] if fast else p["track_period_s"]
        if not moving and self.lock == "confirmed":
            period = p["track_idle_period_s"]
        self.next_track = now + period
        self.last_track_path = self.path
        self.filter.predict(T_pred[:3, 3], 0.0, 0.0)      # re-centre on the body at the scan stamp
        if not self.in_map and self._rtk_update(now):
            T_pred = self.filter.pose(T_ci)
            xy = T_pred[:2, 3]
            self.filter.predict(T_pred[:3, 3], 0.0, 0.0)
        sxy, _, syaw = self.filter.sigmas()
        if not self.in_map and not p["register_out_of_map"]:
            self.registrations.append({"t": t, "now": now, "lock": self.lock, "in_map": False, "mode": "skipped"})
            return
        src = self.scans.submap(T_ci, voxel=p["track_src_voxel_m"], max_points=p["track_src_max_points"])
        rec = {"t": t, "now": now, "lock": self.lock, "in_map": self.in_map, "n_src": len(src)}
        meas = None
        if not self.in_map and self._track_target(xy)[0] is None:
            rec.update({"mode": "none", "reason": "no_map"})      # nothing of the map in sight: no search either
        elif (sxy > p["track_wide_sigma_xy_m"] or math.degrees(syaw) > p["track_wide_sigma_yaw_deg"]) and \
                not self.in_map and now - self.last_wide < p["outside_wide_period_s"]:
            rec.update({"mode": "none", "reason": "wide_wait"})
        elif sxy > p["track_wide_sigma_xy_m"] or math.degrees(syaw) > p["track_wide_sigma_yaw_deg"]:
            self.last_wide = now
            # uncertain (outside the map for a while, conflicts): verified search around the prediction
            q = self._query(t, T_ci)
            if q is not None:
                g = self._gnss_ok(now)
                res = self.reloc.search(q, [Prior(xy, sxy, float(yaw_of(T_pred[:3, :3])), syaw, "track")],
                                        gnss=(g[1], g[2]) if g is not None else None, lever_body=self.antenna_body,
                                        use_sc=False)
                rec.update({"mode": "wide", "reason": res["reason"], "time_s": res["time_s"]})
                if res["ok"]:
                    ev = res["ev"]
                    meas = (res["T"], ev)
        else:
            rec["mode"] = "icp"
            tgt, c = self._track_target(xy)
            rec["target"] = self.target_mode
            if tgt is not None and len(src) >= 300:
                T0 = np.array(T_pred)
                T0[:3, 3] -= c
                T = icp(src, tgt, T0, p["track_stages"], p["track_src_voxel_m"], p["track_icp_iterations"],
                        threads=p["icp_threads"])
                ev = evaluate(src, tgt, T)
                T[:3, 3] += c
                ev["target_origin"] = c
                reason = None
                if ev["overlap"] < p["track_min_overlap"]:
                    reason = "overlap"
                elif ev["inlier_ratio"] < p["track_min_inlier_ratio"]:
                    reason = "inlier_ratio"
                elif ev["rmse"] > p["track_max_rmse_m"]:
                    reason = "rmse"
                elif ev["n_struct"] < p["track_min_struct_points"]:
                    reason = "no_structure"
                elif ev["overlap_struct"] < p["track_min_overlap_struct"] or ev["inlier_struct"] < p["track_min_inlier_struct"]:
                    reason = "structure_mismatch"
                rec["reason"] = reason or "ok"
                if reason is None:
                    meas = (T, ev)
            else:
                rec["reason"] = "no_map" if tgt is None else "few_points"
        if meas is not None:
            T, ev = meas
            R = registration_covariance(ev.get("info", np.zeros((6, 6))), ev.get("n_inliers", 0), ev["rmse"],
                                        centre_offset=T_pred[:3, 3] - ev["target_origin"])
            ok, d2, x = self.filter.update(T, T_ci, R)
            rec.update({"ok": ok, "d2": d2, "corr_m": float(np.linalg.norm(x[3:])), "corr_deg": math.degrees(abs(x[2])),
                        "overlap": ev["overlap"], "rmse": ev["rmse"], "score": ev["score"], "min_eig_t": ev["min_eig_t"]})
            if ok:
                self.consec_fail = 0
                self.conflicts = 0
                self.n_reg_ok += 1
                self.last_reg_ok = now
                if self.lock == "tentative":
                    li = self.lock_info
                    li["n_ok"] += 1
                    if li["n_ok"] >= p["confirm_registrations"] and (self.path - li["path"] >= p["confirm_dist_m"] or (
                            li["unique"] and now - li["t"] >= p["confirm_time_s"])):
                        self.lock = "confirmed"
                        self._event(now, "lock_confirmed", "after %d registrations, %.1f m, %.1f s" % (
                            li["n_ok"], self.path - li["path"], now - li["t"]))
            else:
                self.conflicts += 1
                if self.lock == "tentative":
                    self._drop_lock(now, "tentative lock contradicted by a registration (d2 %.0f)" % d2, keep_bridge=False)
                elif self.conflicts >= p["conflict_to_widen"]:
                    self.filter.inflate(1.0, math.radians(3.0))
                    self._event(now, "conflict", "%d registrations disagree with the estimate: widening the search" % self.conflicts)
                    self.conflicts = 0
        else:
            rec["ok"] = False
            if self.in_map:
                self.consec_fail += 1
            if self.lock == "tentative" and rec.get("reason") not in ("few_points",):
                self._drop_lock(now, "tentative lock not confirmed (%s)" % rec.get("reason"), keep_bridge=False)
        self.registrations.append(rec)

    def _rtk_update(self, now):
        """Outside the map: correct the pose with the last RTK fix (antenna position), once. True when it was accepted."""
        g = self.rtk
        if g is None or g[0] <= self.rtk_used or now - g[0] > self.p["gnss_outside_max_age_s"]:
            return False
        T_ci = self.odom.at(g[0], max_extrap=0.15)
        if T_ci is None:
            return False
        self.rtk_used = g[0]
        ok, d2, x = self.filter.update_position(transform(self.filter.pose(T_ci), self.antenna_body[None])[0], g[1],
                                                max(g[2], self.p["gnss_outside_floor_m"]))
        self.registrations.append({"t": g[0], "now": now, "lock": self.lock, "in_map": False, "mode": "rtk", "ok": ok, "d2": d2,
                                   "corr_m": float(np.linalg.norm(x[3:])), "corr_deg": math.degrees(abs(x[2]))})
        if ok:
            self.rtk_ok = g[0]
        return ok

    # ------------------------------------------------------------------ status
    def _update_status(self, now, clock=True):
        p = self.p
        health, reasons, _ = self.guard.health(now, clock=clock, idle_since=self._idle_since)
        if not self.segment_active:
            st, why = LOST, self.reason if self.status == LOST else "odometry failure"
        elif self.lock is None:
            if self.frozen is not None:
                st, why = LOST, "relocalizing after an odometry failure / lost lock"
            else:
                st, why = LOST, "not localized yet" + (" (last attempt: %s)" % self.last_reloc_reason
                                                       if self.last_reloc_reason else "")
        else:
            sxy, _, syaw = self.filter.sigmas()
            if sxy > p["lost_sigma_xy_m"]:
                self._drop_lock(now, "covariance too large (%.1f m)" % sxy)
                st, why = LOST, "covariance too large"
            elif self.lock == "tentative":
                st, why = DEGRADED, "lock not confirmed yet"
            elif not self.in_map and (sxy > p["outside_max_sigma_xy_m"] or
                                      math.degrees(syaw) > p["outside_max_sigma_yaw_deg"]):
                st, why = OUT_OF_MAP, "%.0f m from the map, sigma %.2f m, %.1f deg" % (self.map_dist, sxy, math.degrees(syaw))
            elif health == "warn":
                st, why = DEGRADED, "odometry: " + "; ".join(reasons)
            elif self.consec_fail >= p["fail_to_degraded"]:
                st, why = DEGRADED, "%d registrations failed" % self.consec_fail
            elif sxy > p["ok_sigma_xy_m"] or math.degrees(syaw) > p["ok_sigma_yaw_deg"]:
                st, why = DEGRADED, "uncertain (sigma %.2f m, %.1f deg)" % (sxy, math.degrees(syaw))
            elif self.last_reg_ok is not None and now - self.last_reg_ok > p["max_registration_age_s"] and self.consec_fail > 0:
                st, why = DEGRADED, "no good registration for %.0f s" % (now - self.last_reg_ok)
            elif self._gnss_conflict(now):
                st, why = DEGRADED, "GNSS disagrees with the LiDAR pose for %.0f s" % (now - self.gnss_conflict_since)
            elif not self.in_map:
                st, why = OK, "outside the map: " + ("RTK" if now - self.rtk_ok <= 5.0 else "odometry")
            else:
                st, why = OK, "tracking"
        if st != self.status:
            self._event(now, "status", "%s -> %s (%s)" % (self.status, st, why))
        self.status, self.reason = st, why

    def _gnss_conflict(self, now):
        """True when a fresh GNSS fix has disagreed with the locked pose (antenna) beyond gate for gnss_conflict_s."""
        g = self._gnss_ok(now)
        Tb = self.T_map_body(g[0]) if g is not None else None
        if Tb is None:
            return self.gnss_conflict_since is not None and now - self.gnss_conflict_since >= self.p["gnss_conflict_s"]
        dev = float(np.hypot(*(transform(Tb, self.antenna_body[None])[0, :2] - g[1])))
        rp = self.reloc.p
        if dev > rp["gnss_gate_sigmas"] * g[2] + rp["gnss_gate_margin_m"]:
            if self.gnss_conflict_since is None:
                self.gnss_conflict_since = now
                self._event(now, "gnss_conflict", "GNSS fix %.1f m from the LiDAR pose (sigma %.1f m)" % (dev, g[2]))
        else:
            self.gnss_conflict_since = None
        return self.gnss_conflict_since is not None and now - self.gnss_conflict_since >= self.p["gnss_conflict_s"]

    def _event(self, t, kind, text, data=None):
        e = {"t": t, "kind": kind, "text": text}
        if data is not None:
            e["data"] = {k: v for k, v in data.items() if k in ("ok", "reason", "source", "score", "n_hypotheses",
                                                                    "rejected", "verified", "time_s")}
        self.events.append(e)
        self.log("[%s] %s: %s" % ("%.2f" % t if t is not None else "-", kind, text))
