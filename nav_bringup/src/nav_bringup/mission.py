"""Route manager state machine (ROS-free; Python 3.8+). The node feeds observations at a fixed rate (tick) and executes
the returned commands; time is injected so the logic is unit-testable and runs unchanged in the simulator.

States: IDLE -> WAIT_LOCALIZATION -> FOLLOWING <-> DETOUR / BLOCKED -> SUCCEEDED | FAILED | CANCELED, plus PAUSED
(request, or the velocity gate's autonomy STOP: paused_by), OVERRIDE (joystick), STOPPED_LOCALIZATION and HELD.

Policies (parameters in MISSION_DEFAULTS):
- localization `LOST` / `OUT_OF_MAP` / stale: stop; resume after `resume_ok_s` of OK / DEGRADED (auto_resume_after_loc);
  `DEGRADED`: speed limit `degraded_speed`; a mission does not START unless OK (start_requires_ok);
- joystick in use: stop (the joystick has priority in twist_mux anyway) and PAUSE: autonomy resumes after an explicit
  resume (~resume, the GUI) or a FRESH dead-man press after the takeover ended (obs "deadman_presses" grew since the
  pause; keeping the dead-man held while releasing the joystick does not restart the robot);
- every resume after a pause / takeover continues from the nearest route point AHEAD of the progress (never back to
  where the pause started); a robot driven off the route (> rejoin_max_offset_m) gets a connector planned to that point;
- the velocity gate holds the output for an operator / safety reason (obs "hold": dead-man released, e_stop lock, stale
  obstacle layer; cmd_gate.HOLD_REASONS): HELD, the controller is stopped (no stall, no oscillation failure, no
  re-route while the operator lets go of the dead-man) and the route continues as soon as the hold ends;
- blockage on the route ahead (live layer): detour inside the corridor if one exists AND it clears every blockage it
  rejoins into (the whole blocked stretch), else stop and wait `blocked_wait_s` (people move away), then close the zone of
  the blockage (router.blockage: round the obstacle on the grid, the edge on the graph) and plan the rest again from the
  robot; no alternative: FAILED, or (`blocked_no_alternative: wait`, the robot's config) stay
  BLOCKED for the operator (joystick past it, or cancel; continues by itself if it clears). A re-route longer than
  max(`reroute_max_factor` x the remaining length, the remaining + `reroute_max_extra_m`) is not taken silently: BLOCKED
  (no_alternative `long_reroute`) until the operator accepts it (~accept_reroute) or it clears. A blockage found again
  within `block_reentry_s` with less than `block_reentry_m` of progress is the same blockage: its wait keeps counting
  (before 2026-12-02 a detour around a first blockage that ran into a second, undetourable one reset the wait every
  cycle: BLOCKED <-> DETOUR livelock, never re-routed);
- controller failures (move_base_flex exe_path outcomes) are retried `ctrl_retries` times, then handled as a
  blockage at the robot's position;
- final heading (spec `final_yaw_deg`, map / ENU degrees; GeoJSON route property): at the goal the robot turns in place
  to it (ALIGNING, an exe_path goal at the robot's position with that orientation) when the footprint swept by the turn
  is free in the live layer and the static map (route_core.turn_room); otherwise, or if the turn does not finish within
  `final_turn_timeout_s`, the route ends SUCCEEDED with code `goal_reached_no_turn` and the reason;
- speed near the unexpected: a live obstacle that the static map does not explain (people, parked things) within
  `near_slow_m` of the footprint (ahead and to the sides) caps the speed at `near_speed`, held `near_hold_s` after the
  last sighting; on top of it, an obstacle in front scales the speed down further (`prox_*`; a wall of the map beside
  the path is not in front: it only counts when it is nearer than `side_gap_hi_m`). No motion prediction:
  slow enough that people can step aside and the robot can stop;
- folds (the route turns back on itself: out to a waypoint and back along the same path; route_core.Route.folds): the
  controller gets one leg at a time, and the blockage check and the detours stay inside it, so the waypoint is never
  skipped; the next leg starts within `fold_reach_m` of the fold (or stuck / blocked within `goal_stuck_tol_m` of it);
- route shaping (path_shape): every route (start, re-route, rejoin) is shaped inside the static configuration space
  (shorter, smoother, away from the edges of the walkable ground) before it is followed; the corridor and the detours
  use the same static c-space;
- narrow-passage mode (route poses flagged narrow by path_shape: free width < 1.3 m, narrow edges, doors; padded): the
  path is the free-space centreline, the speed scales with the side gap (`narrow_speed_min` .. `narrow_speed_max`),
  the controller switches to `narrow` (TebNarrow: footprint + 12 cm), live obstacles within the footprint +
  `narrow_margin_m` that protrude into the static free space beside the path block the passage, detours stay inside
  the passage (`narrow_detour_half_m`), else stop and wait (BLOCKED, `block_narrow`) and then the usual re-route;
- narrow places (free width between the obstacles of the static map < `min_free_width_m` on the shaped route,
  path_shape.narrow_places; marked doors excepted): not for the autonomy. Every plan and re-route closes them too
  (router.narrow: the cut across them) and goes round when the way round is within the limit of a re-route
  (reroute_cap); the others stay on the route, and the robot stops `door_stop_m` before them: BLOCKED (no_alternative
  `narrow_place`) until the joystick has taken it past. A route that starts inside one drives out of it. Both are told
  when the route is planned (Route.warnings). Measured places (`fine_min_width_m` > 0, indoors: the static map's
  cover layer >= `fine_cover` under the whole place): from `fine_measure_m` before one, the live layer's fine near zone
  (live "near", nav_bringup.near_cloud) measures it with the robot's outline by height; at least `fine_min_width_m`
  wide, bounded by obstacles on both sides and with its floor seen, it is crossed (at `fine_speed`, controller `tight`,
  the 0.2 m cells there replaced by that measurement, repeated every tick: narrower again = stop before it or where
  the robot is). The version's fine map (set_fine_map) measures them at plan time: one it finds wide enough is not
  gone round;
- doors (map annotations, kind puerta, on the route; every pass through a door on its own, path_shape.door_passes):
  approach slowly (`door_approach_speed`), stop with the front `door_stop_m` before the door line (DOOR_WAIT), cross
  (DOOR_CROSSING, `door_cross_speed`, narrow controller) once the doorway is seen free for `door_open_confirm_s`
  (glass «acristalada»: also at least `door_glass_wait_s` waited, and a glass door that is not automatic needs the
  operator: ~door_confirm / a fresh dead-man press); after `door_wait_timeout_s` the GUI asks the operator (the robot
  keeps waiting)."""
import math

import numpy as np

from nav_bringup import parking as PK
from nav_bringup import path_shape as PS
from nav_bringup import route_core as RC

IDLE, WAIT_LOC, FOLLOWING, DETOUR, BLOCKED, PAUSED, OVERRIDE, STOPPED_LOC, HELD = (
    "IDLE", "WAIT_LOCALIZATION", "FOLLOWING", "DETOUR", "BLOCKED", "PAUSED", "OVERRIDE", "STOPPED_LOCALIZATION", "HELD")
ALIGNING = "ALIGNING"               # at the goal: turning in place to the requested final heading
PARKING, LEAVING = "PARKING", "LEAVING"    # into a parking spot at the end / out of it before the route (parking.py)
DOOR_WAIT, DOOR_CROSS = "DOOR_WAIT", "DOOR_CROSSING"     # stopped before a door / crossing it
SUCCEEDED, FAILED, CANCELED, REFUSED = "SUCCEEDED", "FAILED", "CANCELED", "REFUSED"
ACTIVE = (FOLLOWING, DETOUR, ALIGNING, DOOR_CROSS)
WAITS = (WAIT_LOC, STOPPED_LOC, PAUSED, OVERRIDE, HELD, DOOR_WAIT)
TERMINAL = (SUCCEEDED, FAILED, CANCELED, REFUSED)
DRIVING = ACTIVE + (PARKING, LEAVING)                  # the gate lets commands through (heartbeat active)

MISSION_DEFAULTS = {
    "max_speed": 0.5,
    "degraded_speed": 0.25,
    "start_requires_ok": True,
    "wait_localization_s": 120.0,     # a mission waiting this long for OK localization fails
    "resume_ok_s": 3.0,
    "auto_resume_after_loc": True,
    "auto_resume_after_override": False,
    "out_of_map_stops": True,
    "loc_timeout_s": 1.5,
    "pose_timeout_s": 1.0,
    "live_timeout_s": 2.0,
    "goal_tolerance_m": 1.0,
    "goal_stuck_tol_m": 1.5,          # stuck (no progress / the controller failing / blocked) this close to the route's
                                      # end = arrived: SUCCEEDED, code goal_reached_near (UX review 2026-12-03: BLOCKED
                                      # 1 m short of the goal, then a 1091 m re-route offered)
    "blocked_wait_s": 10.0,
    "detour_retry_s": 2.0,
    "detour_rejoin_reach_m": 1.0,     # the robot this close to the detour's rejoin point: the progress jumps there
    "max_reroutes": 3,
    "reroute_max_factor": 3.0,        # a re-route longer than max(this x the remaining length, the remaining +
    "reroute_max_extra_m": 150.0,     # this) waits BLOCKED (no_alternative "long_reroute") for the operator to accept
                                      # it (~accept_reroute) or for the blockage to clear (factor <= 0: no limit; sim
                                      # 2026-12-03 seed 129: a 104 m route silently re-routed into 1074 m)
    "reroute_min_remaining_m": 5.0,   # less of the route left: a blockage is not re-routed, it waits (no_alternative
                                      # "near_goal": joystick the rest, cancel, or it clears)
    "door_width_margin_m": 0.08,      # a door on a planned route narrower than the robot + 2 x this: warned at plan
                                      # time (feedback / plan "warnings", route GeoJSON doors[].too_narrow)
    "block_reentry_s": 20.0,          # blocked again within this (and < block_reentry_m of progress): same blockage,
    "block_reentry_m": 3.0,           # its blocked_wait_s keeps counting (no BLOCKED <-> DETOUR livelock)
    "detour_chain_max": 4,            # a detour must clear the blockages it rejoins into: up to this many re-plans
                                      # (0: not checked)
    "blocked_no_alternative": "fail", # no re-route left: "fail" (FAILED) | "wait" (BLOCKED until it clears or the
                                      # operator takes over / cancels; route_manager.yaml sets "wait")
    "ctrl_retries": 3,
    "ctrl_reset_m": 2.0,              # the controller failure count restarts after this much progress
    "stuck_s": 30.0,                  # no progress along the route for this long while active -> handled as blocked
    "stuck_min_progress_m": 0.5,
    "prox_slow_m": 2.0,               # live obstacle ahead closer than this to the footprint: speed scales down ...
    "prox_stop_m": 0.4,               # ... to prox_min_speed at this distance
    "prox_min_speed": 0.15,
    "prox_lateral_m": 0.6,            # obstacles counted within this of the footprint's sides (those the static map
                                      # explains: only where the robot would run into them; before 2026-12-17 a wall
                                      # 0.4 m BESIDE the path meant prox_min_speed: 17 % of 11.7 km driven by hand)
    "side_gap_lo_m": 0.10,            # passing close to anything: speed at a gap <= this beside the robot ...
    "side_gap_hi_m": 0.35,            # ... to no limit from this on (linear between)
    "side_speed": 0.25,
    "start_max_offset_m": 3.0,        # the robot must be this close to the route start (start_from_robot false)
    "rejoin_back_m": 1.0,             # resume: rejoin the route at most this far behind the progress ...
    "rejoin_max_offset_m": 2.0,       # ... directly if the robot is this close to it, else through a planned connector
    "near_speed": 0.3,                # unexpected live obstacle (not in the static map: people ...) near the robot:
    "near_slow_m": 3.0,               # ... within this of the footprint caps the speed at near_speed (0 / <= 0: off)
    "near_behind_m": 0.5,             # ... ignored farther than this behind the rear bumper
    "near_min_cells": 3,              # ... at least this many unexpected lethal live cells (0.2 m)
    "near_hold_s": 2.0,               # ... cap held this long after the last sighting (layer at ~2 Hz, occlusions)
    "park_snap_m": 0.6,               # a route goal this close to a parking spot parks there
    "park_reach_m": 1.5,              # parking at the end: the route left the robot this close to the approach point
    "park_speed": 0.15,
    "park_turn_margin_m": 0.0,        # the turn at the approach point needs this room in the live layer (its 0.2 m cells
                                      # already place an obstacle up to 0.14 m nearer; in the lab the room is ~0.16 m)               # the velocity gate's cap during a parking maneuver (parking.py drives at 0.1)
    "parking": {},                    # parking.PARK_DEFAULTS overrides
    "seen_speed": 0.3,                # on ground seen but never driven (navigation grid: seen, doubtful): the live layer does
                                      # not tell grass from paving there (<= 0: off)
    "near_static_tol_m": 0.5,         # live cells within this of a static obstacle are explained by the map
    "final_turn": True,               # turn in place to the requested final heading at the goal (when there is room)
    "final_turn_tol_deg": 10.0,       # heading reached within this
    "final_turn_timeout_s": 25.0,
    "final_turn_margin_m": 0.10,      # footprint grown by this for the room check
    # narrow-passage mode (route poses flagged by path_shape)
    "narrow_mode": True,
    "narrow_speed_min": 0.15,         # speed at a side gap <= narrow_gap_lo_m ...
    "narrow_speed_max": 0.25,         # ... and at >= narrow_gap_hi_m (linear between)
    "narrow_gap_lo_m": 0.05,          # side gap = free space beside the footprint (static map across the path ahead,
    "narrow_gap_hi_m": 0.30,          #   and live obstacles beside / just ahead of the robot)
    "narrow_lookahead_m": 1.5,
    "narrow_margin_m": 0.08,          # live obstacles reaching the footprint + this ...
    "narrow_intrude_m": 0.25,         # ... that protrude more than this into the static free space beside the path
                                      #     (0.15 gave false blocks on the live grid's odom lattice: sim c3 L1)
    "narrow_static_tol_m": 0.2,       # live cells this close to a static obstacle explain a closed door's frame
    "narrow_detour_half_m": 0.8,      # a detour in a narrow passage stays within this of the path, obstacles inflated
    "narrow_teb_clear_m": 0.12,       # by half the robot width + this (teb.yaml TebNarrow min_obstacle_dist)
    "narrow_detour_max_extra_m": 4.0,
    "min_free_width_m": 0.95,         # narrow places: less free width than this between the static map's obstacles is
                                      # not for the autonomy (0: off): routes go round them, or stop before them and
                                      # wait for the joystick (55 sims on v0007: none of the 7 routes under it arrived,
                                      # 2026-12-16)
    "narrow_round_max": 6,            # ways round them planned for one route, at most (each takes as long as the route)
    "fine_min_width_m": 0.0,          # a narrow place that the fine near zone measures at least this wide (the robot's
                                      # width + the room on both sides, by its outline by height: near_cloud.PROFILE)
                                      # is crossed; 0: never, all wait for the joystick (route_manager.yaml: 0.80)
    "fine_speed": 0.15,               # ... at this speed, with the tight controller
    "fine_measure_m": 3.0,            # ... measured from this far before it (front bumper); the whole place must lie
    "fine_reach_m": 4.5,              # within this of the robot (near_radius_m 5 m - 0.5)
    "fine_seen_frac": 0.7,            # ... with at least this much of its floor seen (0.2 m live grid under the sweep)
    "fine_side_m": 1.0,               # ... each side's free space measured up to this
    "fine_hyst_m": 0.03,              # crossing: narrower than fine_min_width_m - this = stop
    "fine_cover": 2,                  # only places whose route lies all on the static map's `cover` class >= this (2
                                      # interior, 1 roofed too; 0 anywhere): outdoors a narrow place is mostly kerbs,
                                      # grass or drops, which the near zone (body band) does not see. No cover layer:
                                      # none
    # doors (map annotations kind puerta on the route)
    "doors": True,
    "door_approach_m": 4.0,           # slow down within this of the door line (front bumper)
    "door_approach_speed": 0.25,
    "door_stop_m": 1.2,               # stop with the front bumper this far before the door line
    "door_cross_speed": 0.2,
    "door_open_confirm_s": 1.0,       # the doorway seen free (and observed) this long = open
    "door_seen_frac": 0.7,            # ... with at least this fraction of its cells observed
    "door_glass_wait_s": 6.0,         # glass (invisible to the LiDAR when closed): also waited at least this long
    "door_wait_timeout_s": 30.0,      # then the GUI asks the operator to open it / confirm (the robot keeps waiting)
    "door_clear_m": 0.5,              # door passed when the rear bumper is this far past the door line
    "door_own_m": 1.0,                # a blockage found with the front bumper this close before the door line is the
                                      # (closed) door itself, its live cells blurred by ~0.3-0.5 m: the door logic
                                      # handles it (its doorway checks start that far before the line). 0.6 before
                                      # 2026-12-03 13:30: the narrow-passage intrusion check stopped 6 m before a
                                      # closed door that opens only when approached (sim c7 D1)
}
# mbf_msgs/ExePath result outcomes
MBF_SUCCESS = 0
MBF_RETRYABLE = {102, 103, 104, 105, 106, 108, 109}     # no valid cmd, patience, collision, oscillation, stuck,
                                                         # missed path, blocked path


def _same_place(a, b):
    """Two narrow places (path_shape.narrow_places) of different routes are the same one: on the same edge of the graph, or,
    without edges, their narrowest points as close as the places are long (+ 3 m)."""
    if a["edge"] is not None or b["edge"] is not None:
        return a["edge"] == b["edge"]
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"]) <= 3.0 + max(a["s1"] - a["s"], b["s1"] - b["s"])


def _in(q, places):
    return any(_same_place(q, k) for k in places)


class Mission(object):
    def __init__(self, router, params=None, route_params=None, log=print, shape_params=None):
        self.router = router
        self.p = dict(MISSION_DEFAULTS)
        self.p.update(params or {})
        self.rp = RC.merged(route_params)
        self.shp = PS.merged(shape_params)
        self.log = log
        self.static = None                # (GridSpec, mask) of the static map's obstacles (set_static_obstacles)
        self.static_raw = None            # (GridSpec, undilated mask): room check of the final turn
        self.static_tight = None          # (GridSpec, mask dilated by narrow_static_tol_m): walls of narrow passages
        self.cs = None                    # path_shape.CSpace: route shaping, corridor, narrow passages (set_cspace)
        self.fine_map = None              # (N, 3) map xy + height of the version's fine map (set_fine_map)
        self.cover = None                 # (GridSpec, uint8) the static map's cover layer (set_cover)
        self.doors = []                   # map annotations (path_shape.load_features)
        self.spots = []                   # parking spots of the map annotations (parking.spot dicts; set_spots)
        self.reset()

    def set_spots(self, spots):
        """Parking spots (parking.spot dicts, map frame): a route whose goal is one of them ends parked in it; a route
        started with the robot parked in one leaves it first."""
        self.spots = list(spots or [])

    def _parking(self, robot_pose):
        """spec park / leave: a 'via' goal within park_snap_m of a parking spot (or spec park given) -> the route ends at
        its approach point and parks; a robot parked in a spot (pose with heading) leaves it first."""
        sp, p = self.spec, self.p
        pk = sp.get("park")
        if isinstance(pk, str):
            pk = next((q for q in self.spots if pk in (q.get("id"), q.get("name"))), None)
            if pk is None:
                raise ValueError("unknown parking spot %r" % sp.get("park"))
        if pk is None and sp.get("mode") == "via" and sp.get("points") is not None and len(sp["points"]) and \
                sp.get("park", True) is not False:
            g = np.asarray(sp["points"], float)[-1]
            near = [(math.hypot(g[0] - q["x"], g[1] - q["y"]), i) for i, q in enumerate(self.spots)]
            near = [d for d in near if d[0] <= p["park_snap_m"]]
            if near:
                pk = self.spots[min(near)[1]]
        sp["park"] = pk or None
        if pk and sp.get("mode") == "via":
            pts = np.array(sp["points"], float)
            if math.hypot(pts[-1, 0] - pk["x"], pts[-1, 1] - pk["y"]) <= p["park_snap_m"]:
                pts[-1] = (pk["ax"], pk["ay"])
            else:
                pts = np.vstack([pts, [(pk["ax"], pk["ay"])]])
            sp["points"] = pts
            sp.pop("final_yaw_deg", None)
        if sp.get("leave") is None and robot_pose is not None and len(robot_pose) >= 3 and sp["start_from_robot"]:
            sp["leave"] = PK.parked_at(robot_pose, self.spots, p.get("parking"))

    def set_static_obstacles(self, grid, mask, raw=None):
        """Map-frame mask of what the static map explains (route_core.static_obstacle_mask), for the near cap; raw:
        the undilated obstacles (room check of the final turn; dilated by narrow_static_tol_m: what explains live
        cells in narrow passages and doorways)."""
        self.static = (grid, mask)
        self.static_raw = (grid, raw) if raw is not None else None
        if raw is not None:
            from scipy import ndimage
            it = int(round(self.p["narrow_static_tol_m"] / grid.res))
            self.static_tight = (grid, ndimage.binary_dilation(raw, iterations=it) if it > 0 else raw)

    def set_cover(self, grid, cover):
        """The static map's cover layer (products traversability `cover`: 0 exterior, 1 roofed, 2 interior; None: the
        version has none): where narrow places may be measured (fine_cover)."""
        self.cover = None if cover is None else (grid, np.asarray(cover))

    def set_fine_map(self, points):
        """The version's fine map (near_cloud.load_fine_map: (N, 3) map x y + height over the floor): narrow places
        measured at plan time."""
        self.fine_map = None if points is None or not len(points) else np.asarray(points, float)

    def set_cspace(self, cs, doors=None):
        """Static configuration space (path_shape.CSpace) and the doors of the map annotations."""
        self.cs = cs
        if doors is not None:
            self.doors = list(doors)

    def _ground(self, zones=()):
        """The router with the mission's closed zones, and these, closed."""
        return self.router.close(self.closed + list(zones))

    def _shape(self, route, router=None, shape=True):
        """The shaped route with its annotations; router: the one that planned it (its closed zones stay closed). shape
        False: the route as planned, with the annotations."""
        for sg in route.segments:                 # edge attributes path_shape may use (cover class, when present)
            if sg.get("kind") == "edge" and "cover_class" not in sg:
                e = getattr(self.router, "edges", {}).get(sg.get("edge"))
                if e is not None and e.get("cover_class") is not None:
                    sg["cover_class"] = e["cover_class"]
        r = PS.shape_route(route, self.cs, self.shp if shape else dict(self.shp, enable=False),
                           self.doors if self.p["doors"] else (), log=self.log,
                           ground=(router or self._ground()).ground())
        # doors narrower than the robot + 2 x door_width_margin_m: too_narrow / need_m on route.doors, route.warnings()
        r.mark_doors(self.rp["robot_width_m"] + 2.0 * self.p["door_width_margin_m"])
        r.narrow_runs = PS.narrow_places(r, self.p["min_free_width_m"], self.doors, self.shp)
        for q in r.narrow_runs:
            self._fine_mark(r, q)
        r.narrow_places = PS.join_places(r.narrow_runs, self.shp["narrow_join_m"])
        for q in r.narrow_places:
            self._fine_mark(r, q)                 # a joined place spans its runs
        return r

    def reset(self):
        self.state = IDLE
        self.spec = None
        self.route = None
        self.tracker = None
        self.closed = []                  # closed zones: the blockages the route goes round (route_core, "Closed zones")
        self.reroutes = 0
        self.ctrl_fail = 0
        self.t_state = 0.0
        self.t_start = None
        self.s_rejoin = None
        self.detour_rt = None             # DETOUR: the detour as a Route, to check that it stays free (None: not checked)
        self.detour_path = None           # the last detour taken, (K, 2) up to the rejoin point
        self.detour_ll = None             # DETOUR: the detour being driven, [[lat, lon], ...] up to the rejoin point
        self.t_blocked = None
        self.block_ep = None              # blockage episode {"t0", "s0", "t_last"} (same blockage across re-entries)
        self.no_alt = None                # BLOCKED with no re-route left (blocked_no_alternative "wait"): the reason code
        self.narrow_wait = None           # BLOCKED before a narrow place (no_alt "narrow_place"): the place
        self.long_reroute = None          # BLOCKED, the re-route found is too long: {length_m, remaining_m, cap_m, zone}
        self.reroute_ok = False           # ... and the operator accepted it (taken at the next tick)
        self.t_now = 0.0
        self.t_detour_try = -1e9
        self.ok_since = None
        self.last_sent = None
        self.sent_once = False            # the route was sent to the controller at least once
        self.paused_by = None             # "request" | "stop" (gate STOP) | "joystick" (takeover) | "offroute"
        self.presses_at_pause = None      # the gate's dead-man press count when a takeover paused the route
        self.need_rejoin = False          # a resume after a pause: rejoin the route ahead of the robot
        self.hold = None                  # the gate's hold reason while HELD
        self.speed = 0.0
        self.message = ""
        self.code = None                  # machine-readable reason of a refusal / end (feedback "code", for the GUI)
        self.error = None                 # a refused route: {"kind", "point", "name", "dist_m"} (routing.RouteError)
        self.result = None
        self.travelled = 0.0
        self.last_xy = None
        self.block_info = None
        self.prog = (0.0, None)           # (best progress, time it last increased)
        self.leg_sent = None              # the tracker's leg of the last path sent to the controller
        self.stuck = False
        self.prox_d = None
        self.near = (None, 0)              # (distance m, cells) of the unexpected obstacles at the last tick
        self.near_t = None                 # last time one was within near_slow_m
        self.t_align = None                # ALIGNING since
        self.turn_note = None              # why the final turn was skipped / not completed
        self.warnings = []                 # plan-time warnings: [{"kind": "door_narrow", "name", "width_m", "need_m", "s_m"}]
        self.narrow_on = False             # the controller was last sent in narrow-passage mode
        self.tight_on = False              # ... in a measured narrow place (controller "tight")
        self.fine_last = None              # the last measurement: {"s_m", "width_m", "why"}
        self.narrow_gap = None             # side gap used for the narrow speed (m)
        self.block_narrow = False          # BLOCKED inside a narrow passage
        self.ctrl_block = False            # the current blockage comes from controller failures only
        self.ctrl_fail_s = 0.0             # progress at the last controller failure
        self.door_st = {}                  # door id -> {"state": pending | cleared | passed, "t0", "t_free", ...}
        self.door_fb = None                # the door being approached / waited for / crossed (feedback)
        self.man = None                    # PARKING / LEAVING: the maneuver (parking.Maneuver)
        self.man_note = None               # how the last one ended
        self.man_t = None                  # last tick of the maneuver (its clock stops while held)
        self.last_pose = None
        self.man_hold = None               # a pause request during a maneuver: it waits (resume goes on)

    # ------------------------------------------------------------------ helpers
    def _set(self, t, state, msg=""):
        if state in ACTIVE and self.state in WAITS:
            # the no-progress watchdog counts only time spent driving (not a pause / hold / localization wait)
            self.prog = (self.tracker.s if self.tracker else 0.0, None)
        if state != self.state:
            self.log("mission: %s -> %s %s" % (self.state, state, msg))
        if state != BLOCKED:
            self.no_alt = None
            self.long_reroute = None
            self.reroute_ok = False
            self.stuck = False                    # (a later blockage by a person clears when the person leaves)
        self.state = state
        self.t_state = t
        if msg:
            self.message = msg

    def _finish(self, t, outcome, msg, cmds, code=None):
        self.code = code
        self._set(t, outcome, msg)
        self.result = (outcome, msg)
        cmds.append(("stop",))
        cmds.append(("speed_limit", 0.0))
        cmds.append(("done", outcome, msg))
        return cmds

    def _enter_blocked(self, t, s, msg):
        """BLOCKED; a blockage found again soon after the last one, without progress, is the same blockage: its wait
        (t_blocked) keeps counting so that the re-route comes after blocked_wait_s however often a detour is tried."""
        ep, p = self.block_ep, self.p
        if ep is None or t - ep["t_last"] > p["block_reentry_s"] or s - ep["s0"] > p["block_reentry_m"]:
            ep = self.block_ep = {"t0": t, "s0": s, "t_last": t}
        ep["t_last"] = t
        self.t_blocked = ep["t0"]
        self._set(t, BLOCKED, msg)

    def _no_alternative(self, t, msg, cmds, code):
        """No re-route left: FAILED, or wait BLOCKED for the operator (blocked_no_alternative "wait")."""
        if self.p["blocked_no_alternative"] == "wait":
            self.code = code
            self._set(t, BLOCKED, msg + ": waiting (joystick past it, or cancel; continues if it clears)")
            self.no_alt = code
            cmds.append(("stop",))
            self.last_sent = None
            return cmds
        return self._finish(t, FAILED, msg, cmds, code)

    def _pass(self, s):
        """Drops from the request the waypoints behind route progress s; returns what it held before."""
        before = self.spec.get("passed")
        if self.spec["mode"] == "via":
            passed = 0
            for k, q in enumerate(self.spec["points"]):
                d = (self.route.x - q[0]) ** 2 + (self.route.y - q[1]) ** 2
                if self.route.s[int(d.argmin())] <= s:
                    passed = k + 1
            self.spec["passed"] = passed
        return before

    def _unpass(self, before):
        if before is None:
            self.spec.pop("passed", None)
        else:
            self.spec["passed"] = before

    def _plan(self, start_xy, router=None, join=False):
        """Plan (or re-plan from start_xy) according to the spec, on router (default: with the mission's closed zones).
        join: a drawn line is joined where it is near, not at its beginning. Raises ValueError."""
        sp, router = self.spec, router or self._ground()
        ai = sp.get("allow_inferred")
        if sp["mode"] == "via":
            pts = list(sp["points"])
            names = ["waypoint %d" % (k + 1) for k in range(len(pts))]
            if sp.get("guides") is not None and hasattr(router, "plan_line"):          # a line the operator drew
                k0 = min(sp.get("passed", 0), len(pts) - 1)
                return router.plan_line(start_xy, pts[k0:], sp["guides"][k0:], ai, names[k0:], join)
            if start_xy is not None:
                k0 = sp.get("passed", 0)
                pts = [start_xy] + [q for q in pts[k0:]]
                names = ["the robot"] + names[k0:]
            return router.plan_via(pts, allow_inferred=ai, names=names, robot=start_xy is not None)
        if sp["mode"] == "follow":
            return router.plan_follow(sp["points"], allow_inferred=ai, start=start_xy, start_name="the robot")
        if sp["mode"] == "edges":
            return router.plan_edges(sp["edges"], start=start_xy, allow_inferred=ai, start_name="the robot")
        raise ValueError("unknown route mode %r" % sp["mode"])

    def _plan_shaped(self, plan, remaining=None):
        """The shaped route of plan(router) (a route on that router; its errors are raised), round its narrow places: each
        one that has a way round without another narrow place, all of them together no longer than a re-route taken without
        the operator (reroute_cap of the remaining length; default and at least: of the direct route). The others stay on
        it (Route.narrow_places)."""
        ground = self._ground()
        direct = best = self._shape(plan(ground), ground)
        cap = self.reroute_cap(direct.length if remaining is None else remaining)
        if cap is not None and direct.length > cap:          # it waits for the operator (long_reroute) in any case
            cap = self.reroute_cap(direct.length)
        cuts, round_, kept = [], [], []
        left = int(self.p["narrow_round_max"])
        while left > 0:
            q = next((q for q in best.narrow_runs if q["at"] is None and not _in(q, kept) and not self._fine_map_ok(q)),
                     None)
            if q is None:
                break
            new, n = self._way_round(plan, best, cuts, q, cap, left)
            left -= n
            if new is None:
                kept.append(q)
            else:
                best, cuts = new
                round_.append(q)
        if round_:
            best.goes_round = {"kind": "narrow_round", "width_m": min(q["width_m"] for q in round_),
                               "need_m": round_[0]["need_m"], "length_m": round(best.length, 1),
                               "direct_m": round(direct.length, 1)}
        return best

    def _way_round(self, plan, route, cuts, q, cap, left):
        """plan() without the narrow place q of route, and without any other that route does not have, in at most `left`
        plans: ((route, zones closed for it) or None (no way, longer than cap, or a point of the request would be left on
        another path), plans made)."""
        cuts, n = list(cuts), 0
        known = [k for k in route.narrow_runs if k["at"] is None and not _same_place(k, q)]
        ends = {k["at"] for k in route.narrow_runs} | {"start"}
        off = RC.approach_length(route)
        r = route
        while q is not None:
            zone = self.router.narrow(r, q)
            if n >= left or any(z.get("edge") == zone.get("edge") and math.hypot(z["x"] - zone["x"], z["y"] - zone["y"])
                                < 1.0 for z in cuts):
                return None, n                               # closed there already
            cuts.append(zone)
            n += 1
            try:
                ground = self._ground(cuts)
                g = plan(ground)
            except (ValueError, KeyError):
                return None, n
            if RC.approach_length(g) > off + 0.1:
                return None, n
            # a route of the grid is as narrow as planned: it is shaped only when that shows no other narrow place
            for shape in (True,) if ground.ground() is None else (False, True):
                r = self._shape(g, ground, shape)
                if (cap is not None and r.length > cap * (1.0 if shape else 1.02)) or \
                        any(k["at"] not in ends for k in r.narrow_runs if k["at"]):
                    return None, n
                q = next((k for k in r.narrow_runs if k["at"] is None and not _in(k, known)), None)
                if q is not None:
                    break
        return (r, cuts), n

    def _narrow_now(self, s):
        """Narrow-passage mode at progress s (or within narrow_lookahead_m ahead)."""
        return bool(self.p["narrow_mode"] and self.route is not None and
                    self.route.narrow_at(s, s + self.p["narrow_lookahead_m"]))

    def _send_route(self, cmds, from_s=None):
        tr = self.tracker
        s = tr.s if from_s is None else from_s
        P = self.route.poses(max(s - 0.5, tr.leg_start), tr.leg_end)
        if len(P) < 2:
            P = self.route.poses(max(tr.leg_end - 1.0, tr.leg_start), tr.leg_end)
        self.leg_sent = tr.leg
        self.narrow_on = self._narrow_now(s) or self.state == DOOR_CROSS
        self.tight_on = self._fine_place(s, s + self.p["narrow_lookahead_m"]) is not None
        cmds.append(("send_path", P, "tight" if self.tight_on else "narrow" if self.narrow_on else "route"))
        self.last_sent = "route"
        self.sent_once = True

    def _next_leg(self, t, why, cmds, pose):
        """At a fold (or as close as it gets): follow the next leg from the robot's position."""
        if self.leg_sent == self.tracker.leg:
            self.tracker.advance()
        if pose is not None:
            self.tracker.update(pose[:2])
        self.s_rejoin = None
        self.block_ep = None
        self.log("mission: turning back at %.1f m (%s)" % (self.tracker.s, why))
        if self.state != DOOR_CROSS:
            self._set(t, FOLLOWING, "turning back at %.1f m (%s)" % (self.tracker.s, why))
        self._send_route(cmds)
        return cmds

    def _goal_distance(self, pose):
        """Distance left to the route's end: along the route, or straight when that is larger (a robot beside the end)."""
        d = self.tracker.remaining
        if pose is not None:
            d = max(d, math.hypot(pose[0] - self.route.x[-1], pose[1] - self.route.y[-1])) if \
                d <= self.p["reroute_min_remaining_m"] else d
        return d

    def _speed(self, status):
        v = min(float(self.spec.get("max_speed") or self.p["max_speed"]), self.p["max_speed"])
        if status == "DEGRADED":
            v = min(v, self.p["degraded_speed"])
        return v

    def _on_seen(self, s):
        """The robot is, or is about to be (its length ahead), on ground seen but not driven."""
        return any((self.route.segment_at(q) or {}).get("ground") in ("seen", "doubtful", "air")
                   for q in (s, s + self.rp["robot_length_m"]))

    # ------------------------------------------------------------------ API
    def start(self, t, spec, robot_xy=None):
        """spec: dict(mode 'via' | 'follow' | 'edges', points (N, 2) map xy or edges [ids], allow_inferred,
        max_speed, start_from_robot; guides (via): pieces of a drawn line, grid_router.line_points; park: a parking
        spot (dict, or its id / name among set_spots; False: never park), else a via goal on a spot parks there).
        Plans immediately (robot_xy needed when start_from_robot; (x, y, yaw): a robot parked in a spot leaves it
        first). Returns (ok, message, route or None)."""
        self.reset()
        self.spec = dict(spec)
        self.spec.setdefault("start_from_robot", True)
        self.t_start = t
        if self.spec["start_from_robot"] and robot_xy is None:
            return self._refuse(t, "robot pose unknown (no map -> base_link)", "no_pose")
        try:
            self._parking(robot_xy)
        except ValueError as e:
            return self._refuse(t, "no route: %s" % e, "no_route")
        leave = self.spec.get("leave")
        robot_xy = None if robot_xy is None else tuple(robot_xy[:2])
        try:
            xy0 = (leave["ax"], leave["ay"]) if leave and self.spec["start_from_robot"] else \
                robot_xy if self.spec["start_from_robot"] else None
            self.route = self._plan_shaped(lambda router: self._plan(xy0, router))
        except (ValueError, KeyError) as e:
            if getattr(e, "code", None):
                self.error = {"kind": e.code, "point": e.point, "name": e.name, "dist_m": e.dist_m,
                              "max_m": e.max_m}
            return self._refuse(t, "no route: %s" % e, "no_route")
        if self.route.inferred_length() > 0 and not self.spec.get("allow_inferred"):
            return self._refuse(t, "route needs %.0f m of not-yet-driven edges (allow_inferred false)"
                                % self.route.inferred_length(), "needs_inferred")
        self.tracker = RC.RouteTracker(self.route, self.rp)
        if robot_xy is not None:
            s, d = self.tracker.update(robot_xy)
            if not self.spec["start_from_robot"] and (d > self.p["start_max_offset_m"] or not self.router.direct(
                    robot_xy, (self.route.x[0], self.route.y[0]))):
                return self._refuse(t, "robot %.1f m from the route start" % d, "far_from_start")
        msg = "route %.0f m (driven %.0f, inferred %.0f)" % (
            self.route.length, self.route.driven_length(), self.route.inferred_length())
        if leave and self.spec["start_from_robot"]:
            self.man = PK.Maneuver("leave", leave, self.p.get("parking"), self.rp["robot_length_m"], self.rp["robot_width_m"])
            self._set(t, LEAVING, self._warn(msg + "; leaving the parking spot %s first" % (leave.get("name") or "")))
            return True, self.message, self.route
        self._set(t, WAIT_LOC, self._warn(msg))
        return True, self.message, self.route

    def _warn(self, msg):
        """Takes the warnings of the new route; returns msg with them in words."""
        self.warnings = self.route.warnings()
        return "; warning: ".join([msg] + [RC.warning_text(w) for w in self.warnings])

    def _refuse(self, t, msg, code="refused"):
        self.code = code
        self._set(t, REFUSED, msg)
        self.result = (REFUSED, msg)
        return False, msg, None

    def fail_internal(self, t, what):
        """A bug in this core (an exception in tick, caught by the node): end FAILED with code internal_error instead of
        leaving the route active with the controller on its last path."""
        if self.state in TERMINAL or self.state == IDLE:
            return []
        return self._finish(t, FAILED, "internal error in the route manager: %s" % what, [], "internal_error")

    def cancel(self, t):
        if self.state in TERMINAL or self.state == IDLE:
            return []
        return self._finish(t, CANCELED, "canceled", [], "canceled")

    def pause(self, t, by="request"):
        """by: 'request' (~pause) or 'stop' (the gate's autonomy STOP, resumed when it is released)."""
        if self.state in TERMINAL or self.state == IDLE:
            return False
        if self.state in (PARKING, LEAVING):
            self.man_hold = by
            self.message = "%s: the maneuver waits" % ("STOP latched" if by == "stop" else "paused by request")
            return True
        self.paused_by = by
        self._set(t, PAUSED, "STOP latched: paused" if by == "stop" else "paused by request")
        return True

    def resume(self, t, why="resume requested"):
        if self.state in (PARKING, LEAVING) and self.man_hold:
            self.man_hold = None
            return True
        if self.state in (PAUSED, OVERRIDE):
            self.paused_by = None
            self.need_rejoin = self.sent_once
            self._set(t, WAIT_LOC, why)
            return True
        return False

    def _rejoin(self, t, pose, cmds):
        """Continue the route from where the robot is now: near it, from the nearest point ahead of the progress; off it (the
        operator drove it somewhere else), a new plan from there through the waypoints left, or when there is none, a
        connector to that point spliced in. Returns False (and pauses) when there is no way."""
        r, xy = self.route, np.asarray(pose[:2], float)
        # only inside the current leg: the way back past a fold can lie closer than the way out (fuzz v3 seed 3410441:
        # 0.75 m from the way out, 0 m from the way back after a detour; the waypoint was skipped)
        k0 = r.index_at(max(self.tracker.s - self.p["rejoin_back_m"], self.tracker.leg_start))
        k1 = r.index_at(self.tracker.leg_end) + 1
        d = np.hypot(r.x[k0:k1] - xy[0], r.y[k0:k1] - xy[1])
        # stretches about as close (the way out to a waypoint and the way back): the first one
        near = np.flatnonzero(d <= d.min() + self.rp["track_tie_m"])
        near = near[:int(np.argmax(np.r_[np.diff(near) > 1, True])) + 1]
        k = k0 + int(near[np.argmin(d[near])])
        s_join = float(r.s[k])
        # (also near the end of the route: before 2026-12-03 a robot driven > 2 m off the route next to its end was
        # "at the goal" without going there: fuzz v3 seeds 144 / 206 / 558)
        if d.min() > self.p["rejoin_max_offset_m"] or not self.router.direct(xy, (r.x[k], r.y[k])):
            new = self._replan_here(xy, s_join)
            if new is not None:
                return self._take_route(new, xy, cmds, "mission: new route of %.0f m from here (robot %.1f m off the old one)"
                                        % (new.length, d.min()))
            try:
                con = self._ground().plan_via([xy, (r.x[k], r.y[k])], allow_inferred=self.spec.get("allow_inferred"),
                                              names=["the robot", "the route ahead"])
            except (ValueError, KeyError) as e:
                self.paused_by = "offroute"
                self._set(t, PAUSED, "robot %.1f m off the route and no way back to it (%s): drive it closer "
                                     "and resume" % (d.min(), e))
                return False
            new = self._shape(RC.Route.from_legs([{"x": con.x, "y": con.y, "z": con.z, "yaw": con.yaw,
                                                   "corridor_width_m": con.width, "segments": con.segments},
                                                  r.cut(s_join)], r.map_version, r.mode))
            new.goes_round = r.goes_round
            return self._take_route(new, xy, cmds, "mission: rejoin through a %.0f m connector (robot %.1f m off the route)"
                                    % (con.length, d.min()))
        self.tracker.seek(s_join)                 # >= the progress - rejoin_back_m by construction
        return True

    def _take_route(self, new, xy, cmds, why):
        self.route = new
        self.door_st = {}                         # a new route: its doors are waited for again (in a doorway: crossed)
        self.tracker = RC.RouteTracker(new, self.rp)
        self.tracker.update(xy)
        cmds.append(("route", new))
        self.log(self._warn(why))
        return True

    def _replan_here(self, xy, s):
        """The route from xy through the waypoints ahead of progress s, or None: no way, a request by edges or a line to
        follow to the letter, ground that needs a permission it does not have, or much longer than what was left (a
        connector back to the old route is better then)."""
        if self.spec["mode"] != "via":
            return None
        rem, before = max(self.route.length - s, 0.0), self._pass(s)
        if before is not None:                    # (counted on the last route: the waypoints before it stay dropped)
            self.spec["passed"] = max(self.spec["passed"], before)
        self.spec["passed"] = min(self.spec["passed"], len(self.spec["points"]) - 1)
        try:
            new = self._plan_shaped(lambda router: self._plan(xy, router, True), rem)
        except (ValueError, KeyError):
            new = None
        cap = self.reroute_cap(rem)
        if new is None or (new.inferred_length() > 0 and not self.spec.get("allow_inferred")) or \
                (cap is not None and new.length > cap):
            self._unpass(before)
            return None
        return new

    # ------------------------------------------------------------------ tick
    def tick(self, t, obs):
        """obs: pose (x, y, yaw) in map or None, pose_t, loc_status, loc_t, joy (bool: joystick in use),
        ctrl: None or dict(state 'active' | 'succeeded' | 'failed', outcome int, message), ctrl_new (bool: a new
        result since the last tick), live: None or dict(grid, lethal, unknown, T_grid_map, t), hold: None or the
        velocity gate's hold reason (cmd_gate.HOLD_REASONS), deadman_presses: None or the gate's count of fresh dead-man
        presses, stop_latched: the gate's autonomy STOP."""
        cmds = []
        if self.state in TERMINAL or self.state == IDLE:
            return cmds
        p = self.p
        self.t_now = t
        pose = obs.get("pose")
        pose_ok = pose is not None and t - obs.get("pose_t", -1e9) <= p["pose_timeout_s"]
        st = obs.get("loc_status") or "UNKNOWN"
        if t - obs.get("loc_t", -1e9) > p["loc_timeout_s"]:
            st = "STALE"
        loc_go = st in ("OK", "DEGRADED") and pose_ok
        if pose_ok:
            s, xt = self.tracker.update(pose[:2])
            if self.state == DETOUR and self.s_rejoin is not None and s < self.s_rejoin - 0.5:
                # at the detour's rejoin point: the progress jumps there. A detour over an earlier stretch of the same
                # leg pulls the windowed projection back along it, out of reach of the rejoin point (fuzz v3 seed
                # 3410135: back from 12.9 to 5.6 m, the route resent from there, the loop driven again)
                k = self.route.index_at(self.s_rejoin)
                if math.hypot(pose[0] - self.route.x[k], pose[1] - self.route.y[k]) <= p["detour_rejoin_reach_m"]:
                    self.tracker.seek(self.s_rejoin, keep=True)
                    s, xt = self.tracker.s, float(math.hypot(pose[0] - self.route.x[k], pose[1] - self.route.y[k]))
            if self.last_xy is not None:
                self.travelled += math.hypot(pose[0] - self.last_xy[0], pose[1] - self.last_xy[1])
            self.last_xy = (pose[0], pose[1])
            self.last_pose = tuple(pose)
        else:
            s, xt = self.tracker.s, None
        self.cross_track = xt
        ctrl = obs.get("ctrl") or {}
        ctrl_new = obs.get("ctrl_new", False)
        if self.state in (PARKING, LEAVING):
            return self._maneuver_tick(t, pose if pose_ok else None, loc_go, st, obs, cmds)
        # ---- joystick override
        if obs.get("joy"):
            if self.state != OVERRIDE:
                self._set(t, OVERRIDE, "joystick in use: autonomy paused")
                cmds += [("stop",), ("speed_limit", 0.0)]
            return cmds
        if obs.get("stop_latched"):              # the gate's STOP: paused until it is released (never by a dead-man press)
            if not (self.state == PAUSED and self.paused_by == "stop"):
                self.pause(t, "stop")
                cmds += [("stop",), ("speed_limit", 0.0)]
                self.last_sent = None
            return cmds
        if self.state == OVERRIDE:
            if p["auto_resume_after_override"]:
                self.need_rejoin = self.sent_once
                self._set(t, WAIT_LOC, "joystick released")
            else:
                self.paused_by = "joystick"
                self.presses_at_pause = obs.get("deadman_presses")
                self._set(t, PAUSED, "joystick released: waiting for a fresh dead-man press or resume")
                return cmds
        if self.state == PAUSED and self.paused_by == "joystick" and self.presses_at_pause is not None and \
                (obs.get("deadman_presses") or 0) > self.presses_at_pause:
            self.resume(t, "dead-man pressed again after the joystick takeover")
        if self.state == PAUSED:
            if self.last_sent is not None:
                cmds += [("stop",), ("speed_limit", 0.0)]
                self.last_sent = None
            return cmds
        # ---- the velocity gate holds the output (dead-man released, e_stop lock, stale layer): wait, do not stall
        hold = obs.get("hold")
        if hold:
            self.hold = hold
            if self.state != HELD:
                self._set(t, HELD, "held by the velocity gate: %s" % hold)
                cmds += [("stop",), ("speed_limit", 0.0)]
                self.last_sent = None
            return cmds
        if self.state == HELD:
            self.hold = None
            if loc_go and self.sent_once:
                if self.need_rejoin and pose_ok:
                    # a resume (after a takeover / pause) that waited in HELD: rejoin the route ahead first (before
                    # 2026-12-03 the route was resent from the old progress, the robot possibly metres off it: fuzz
                    # seed 519)
                    self.need_rejoin = False
                    if not self._rejoin(t, pose, cmds):
                        return cmds
                    s = self.tracker.s
                if self._door_hold(t, s, obs, cmds):
                    return cmds
                self._set(t, FOLLOWING, "gate hold released: following")
                self.speed = self._speed(st)
                cmds.append(("speed_limit", self.speed))
                self._send_route(cmds)
                return cmds
            self._set(t, STOPPED_LOC if self.sent_once else WAIT_LOC, "gate hold released")
        # ---- localization gate
        stop_loc = not loc_go or (st == "OUT_OF_MAP" and p["out_of_map_stops"])
        if stop_loc:
            self.ok_since = None
            if self.state in ACTIVE or self.state in (BLOCKED, DOOR_WAIT):
                self._set(t, STOPPED_LOC, "localization %s" % st)
                cmds += [("stop",), ("speed_limit", 0.0)]
                self.last_sent = None
            elif self.state == WAIT_LOC and t - self.t_state > p["wait_localization_s"]:
                return self._finish(t, FAILED, "no usable localization for %.0f s" % p["wait_localization_s"], cmds,
                                    "loc_timeout")
            return cmds
        if self.state in (WAIT_LOC, STOPPED_LOC):
            need_ok = self.state == WAIT_LOC and p["start_requires_ok"] and self.last_sent is None and \
                self.tracker.s < 1.0
            good = st == "OK" or (st == "DEGRADED" and not need_ok)
            if not good:
                self.ok_since = None
                if t - self.t_state > p["wait_localization_s"]:
                    return self._finish(t, FAILED, "localization not OK for %.0f s" % p["wait_localization_s"],
                                        cmds, "loc_timeout")
                return cmds
            if self.ok_since is None:
                self.ok_since = t
            if self.state == STOPPED_LOC and (not p["auto_resume_after_loc"] or t - self.ok_since < p["resume_ok_s"]):
                return cmds
            if self.need_rejoin and pose_ok:
                self.need_rejoin = False
                if not self._rejoin(t, pose, cmds):
                    return cmds
            if self._door_hold(t, self.tracker.s, obs, cmds):
                return cmds
            self._set(t, FOLLOWING, "localization %s: following" % st)
            self.speed = self._speed(st)
            cmds.append(("speed_limit", self.speed))
            self._send_route(cmds)
            return cmds
        # ---- active states (and DOOR_WAIT)
        v = self._speed(st)
        if p["seen_speed"] > 0 and self._on_seen(s):
            v = min(v, p["seen_speed"])
        live = obs.get("live")
        live_ok = live is not None and t - live.get("t", -1e9) <= p["live_timeout_s"]
        lv = live if live_ok else None
        # cap the speed near obstacles the static map does not explain (people around / ahead of the robot)
        if live_ok and pose_ok and p["near_speed"] > 0:
            self.near = RC.unexpected_obstacles(pose, live, self.static, self.rp, p["near_slow_m"], p["near_behind_m"])
            if self.near[1] >= p["near_min_cells"]:
                self.near_t = t
        else:
            self.near = (None, 0)
        if self.near_t is not None and t - self.near_t <= p["near_hold_s"]:
            v = min(v, p["near_speed"])
        # slow down near live obstacles ahead (people stepping in front: perception + controller latency); in a narrow
        # passage only what is in front of the footprint itself (+ narrow_margin_m) counts, not the passage's walls
        nar = self._narrow_now(s)
        lat = p["narrow_margin_m"] if nar else p["prox_lateral_m"]
        seen = live_ok and pose_ok
        self.prox_d = RC.front_clearance(pose, live, self.rp, lat, static=self.static_tight,
                                         margin_m=p["narrow_margin_m"]) if seen else None
        if self.prox_d is not None and self.prox_d < p["prox_slow_m"]:
            a = (self.prox_d - p["prox_stop_m"]) / max(p["prox_slow_m"] - p["prox_stop_m"], 1e-6)
            v = min(v, max(p["prox_min_speed"], p["prox_min_speed"] + a * (v - p["prox_min_speed"])))
        if seen and not nar and v > p["side_speed"]:
            a = (RC.side_clearance(pose, live, self.rp) - p["side_gap_lo_m"]) / max(p["side_gap_hi_m"] - p["side_gap_lo_m"], 1e-6)
            v = min(v, p["side_speed"] + max(a, 0.0) * (v - p["side_speed"]))
        # narrow passage: speed from the side gap; doors: approach / crossing speed
        self.narrow_gap = None
        if nar:
            v = min(v, self._narrow_speed(s, pose if pose_ok else None, lv))
        dr = self._door_next(s) if p["doors"] else None
        if dr is not None:
            v = min(v, self._door_speed(dr, s))
        q = self._narrow_next(s)
        if q is not None and q["s"] - s - self.rp["robot_length_m"] / 2.0 <= p["door_approach_m"]:
            v = min(v, p["door_approach_speed"])
        if q is not None and q.get("measure_m") and q["at"] != "start" and pose_ok and \
                q["s"] - s - self.rp["robot_length_m"] / 2.0 <= p["fine_measure_m"]:
            self._fine_update(t, q, lv, pose)
        if self._fine_place(s, s + self.rp["robot_length_m"] / 2.0) is not None:
            v = min(v, p["fine_speed"])
        v = round(v, 2)
        if v != self.speed and self.state in ACTIVE:
            self.speed = v
            cmds.append(("speed_limit", v))
        if self.state == ALIGNING:
            return self._align_tick(t, pose if pose_ok else None, ctrl, ctrl_new, cmds)
        if self.state == DOOR_WAIT:
            return self._door_wait_tick(t, s, dr, lv, obs, cmds)
        if self._narrow_hold(t, s, pose if pose_ok else None, cmds):
            return cmds
        if self.state == DOOR_CROSS and (dr is None or self._door_state(dr)["state"] != "cleared"):
            self._set(t, FOLLOWING, "door passed")
            self._send_route(cmds)
            return cmds
        if dr is not None and self.state in ACTIVE:
            res = self._door_active(t, s, dr, lv, obs, cmds)
            if res is not None:
                return res
        if self.state in ACTIVE:
            if self.leg_sent != self.tracker.leg:             # the tracker reached the fold
                return self._next_leg(t, "fold reached", cmds, pose if pose_ok else None)
            if ctrl_new and ctrl.get("state") == "succeeded" and pose_ok and \
                    self.tracker.fold_distance(pose) <= p["goal_tolerance_m"]:
                return self._next_leg(t, "the controller finished the leg", cmds, pose)
        if self.state == FOLLOWING and nar != self.narrow_on and self.sent_once:
            self.log("mission: %s narrow-passage mode at %.1f m" % ("entering" if nar else "leaving", s))
            self._send_route(cmds)            # the controller of the new mode
        elif self.state == FOLLOWING and self.sent_once and \
                (self._fine_place(s, s + p["narrow_lookahead_m"]) is not None) != self.tight_on:
            self.log("mission: %s a measured narrow place at %.1f m" % ("entering" if not self.tight_on else "leaving", s))
            self._send_route(cmds)
        # stuck watchdog: no progress while active (e.g. the controller cannot pass a narrow spot)
        if self.state in ACTIVE:
            if self.prog[1] is None or s > self.prog[0] + p["stuck_min_progress_m"]:
                self.prog = (max(s, self.prog[0]), t)
            elif t - self.prog[1] > p["stuck_s"]:
                if pose_ok and self.tracker.fold_distance(pose) <= p["goal_stuck_tol_m"]:
                    self.prog = (s, t)
                    return self._next_leg(t, "no progress for %.0f s" % p["stuck_s"], cmds, pose)
                if self._goal_distance(pose if pose_ok else None) <= p["goal_stuck_tol_m"]:
                    return self._at_goal(t, pose if pose_ok else None, lv, cmds,
                                         near="no progress for %.0f s" % p["stuck_s"])
                self.prog = (s, t)
                self.block_narrow = self.route.narrow_at(s)
                self._set(t, BLOCKED, "no progress for %.0f s at %.1f m" % (p["stuck_s"], s))
                self.stuck = True
                self.t_blocked = t - p["blocked_wait_s"]       # re-route on the next tick
                cmds.append(("stop",))
                self.last_sent = None
                return cmds
        else:
            self.prog = (s, None)
        # goal reached?
        if self._goal_distance(pose if pose_ok else None) <= p["goal_tolerance_m"] and \
                (ctrl.get("state") == "succeeded" or self.tracker.remaining <= 0.3):
            return self._at_goal(t, pose if pose_ok else None, lv, cmds)
        blk = None
        if live_ok and self.state != DETOUR:
            blk, ncell = RC.first_blocked(self.route, s, live["grid"], live["lethal"], live["T_grid_map"], self.rp,
                                          robot_pose=pose if pose_ok else None, s_max=self.tracker.leg_end)
            blk = self._narrow_blocked(s, live, blk, pose if pose_ok else None)
            blk = self._fine_blocked(s, live, blk, pose if pose_ok else None)
            blk = self._not_the_door(blk)
            self.block_info = None if blk is None else {"s": blk, "cells": ncell, "dist_m": blk - s}
        elif live_ok and self.state == DETOUR and self.s_rejoin is not None:
            blk, ncell = RC.first_blocked(self.route, max(s, self.s_rejoin), live["grid"], live["lethal"],
                                          live["T_grid_map"], self.rp, s_max=self.tracker.leg_end)
            blk = self._not_the_door(blk)
            if blk is None and pose_ok and t - self.t_detour_try >= p["detour_retry_s"] and \
                    self._detour_blocked(pose, live):
                # more of the obstacle is seen now than when the detour was planned: planned again from here
                blk, _ = RC.first_blocked(self.route, s, live["grid"], live["lethal"], live["T_grid_map"], self.rp,
                                          robot_pose=pose, s_max=self.tracker.leg_end)
                blk = s + 0.5 if blk is None else blk
        # detour finished
        if self.state == DETOUR and self.s_rejoin is not None and s >= self.s_rejoin - 0.5:
            self._set(t, FOLLOWING, "back on the route")
            self.s_rejoin = None
        # controller result
        if self.ctrl_fail and s > self.ctrl_fail_s + p["ctrl_reset_m"]:
            self.ctrl_fail = 0                      # it got past the place where the controller failed
        if ctrl_new and ctrl.get("state") == "failed" and self.state in ACTIVE:
            # (a result that arrives while stopped (BLOCKED ...) belongs to a goal already canceled: ignored)
            self.ctrl_fail += 1
            self.ctrl_fail_s = s
            oc = ctrl.get("outcome")
            if self.state in ACTIVE and self.ctrl_fail <= p["ctrl_retries"] and blk is None:
                self.log("mission: controller failed (%s %s), retry %d" % (oc, ctrl.get("message"), self.ctrl_fail))
                self._send_route(cmds)
                return cmds
            if self._goal_distance(pose if pose_ok else None) <= p["goal_stuck_tol_m"]:
                return self._at_goal(t, pose if pose_ok else None, lv, cmds,
                                     near="the controller failed %d times" % self.ctrl_fail)
            if blk is None:
                # no obstacle in the live layer explains it: the controller cannot pass here. Handled like the
                # no-progress watchdog (stuck: not "cleared" by an empty live layer, re-route after blocked_wait_s);
                # before 2026-12-03 an empty live layer cleared it at once: FOLLOWING <-> BLOCKED for ever on a
                # controller that kept failing (fuzz seeds 15 / 46 / 108 / 350, test/mission_fuzz.py)
                blk = s + 0.5
                self.ctrl_block = True
        elif ctrl_new and ctrl.get("state") == "succeeded" and self.state in ACTIVE:
            # the controller thinks it is done but the route is not: resend the rest
            self._send_route(cmds)
            return cmds
        if self.state in ACTIVE and ctrl.get("state") == "active":
            self.ctrl_fail = 0 if ctrl_new else self.ctrl_fail
        # ---- blockage handling
        if blk is not None and self.state in ACTIVE:
            narrow_blk = bool(p["narrow_mode"] and self.route.narrow_at(min(s, blk), blk))
            if self.ctrl_block:                      # nothing to detour around
                self.ctrl_block = False
                self.stuck = True
                res = (None, "the controller failed %d times" % self.ctrl_fail)
            else:
                res = self._try_detour(t, s, pose, blk, live, narrow_blk) if live_ok else (None, "no live layer")
            if res[0] is not None:
                return cmds + res[0]
            self.block_narrow = narrow_blk
            self._enter_blocked(t, s, "%s blocked %.1f m ahead (%s)" % (
                "narrow passage" if narrow_blk else "route", blk - s, res[1]))
            cmds += [("stop",)]
            self.last_sent = None
            return cmds
        if self.state == BLOCKED:
            if self.block_ep is not None:
                self.block_ep["t_last"] = t
            if blk is None and live_ok and not self.stuck:
                self._set(t, FOLLOWING, "blockage cleared")
                self._send_route(cmds)
                return cmds
            if self.no_alt:                          # no re-route left: wait for the operator or a clear path
                if self.no_alt == "long_reroute" and self.reroute_ok:     # the operator accepted the long re-route:
                    return self._reroute(t, s, pose, blk, cmds, live if live_ok else None)    # planned again
                return cmds
            if t - self.t_blocked >= p["blocked_wait_s"]:
                return self._reroute(t, s, pose, blk, cmds, live if live_ok else None)
            if live_ok and t - self.t_detour_try >= p["detour_retry_s"] and blk is not None:
                res = self._try_detour(t, s, pose, blk, live, self.block_narrow)
                if res[0] is not None:
                    return cmds + res[0]
        return cmds

    # ------------------------------------------------------------------ narrow passages
    def _narrow_speed(self, s, pose, live):
        """Speed in a narrow passage from the side gap: the free space beside the footprint across the path over the
        next narrow_lookahead_m (static map, the path being the free-space centreline) and the live obstacles beside /
        just ahead of the robot (whichever is smaller)."""
        p, r = self.p, self.route
        hw = self.rp["robot_width_m"] / 2.0
        m = (r.s >= s - 0.5) & (r.s <= s + p["narrow_lookahead_m"]) & r.narrow
        gap = float("inf")
        if m.any() and np.isfinite(r.side_l[m]).any():
            gap = float(np.nanmin(np.minimum(r.side_l[m], r.side_r[m]))) - hw
        if live is not None and pose is not None:
            gap = min(gap, RC.side_clearance(pose, live, self.rp, ahead_m=1.0, lateral_m=0.6))
        if not math.isfinite(gap):
            gap = p["narrow_gap_hi_m"]
        self.narrow_gap = gap
        a = (gap - p["narrow_gap_lo_m"]) / max(p["narrow_gap_hi_m"] - p["narrow_gap_lo_m"], 1e-6)
        return p["narrow_speed_min"] + min(max(a, 0.0), 1.0) * (p["narrow_speed_max"] - p["narrow_speed_min"])

    def _narrow_blocked(self, s, live, blk, pose=None):
        """In a narrow passage ahead, live obstacles within the footprint + narrow_margin_m that protrude into the free
        space the static map gives beside the path (more than narrow_intrude_m: a box against the wall, a person; not
        the passage's own walls) block it too (the normal check uses the footprint shrunk by block_margin_m; TEB keeps
        only a few cm in a narrow passage, and the live layer's 0.2 m cells blur where an obstacle ends). Before
        2026-12-03 the live cells were tested against the static obstacles + narrow_static_tol_m, which also "explained"
        a box standing against the wall (sim lab corridor L3: squeezed past it, contact)."""
        p = self.p
        s1 = min(s + self.rp["block_check_m"], self.tracker.leg_end)
        if not p["narrow_mode"] or not self.route.narrow_at(s, s1):
            return blk
        m = (self.route.s >= s) & (self.route.s <= s1) & self.route.narrow
        if not m.any():                        # narrow_at's +-0.13 m tolerance: the only narrow pose just outside
            return blk
        a, b = float(self.route.s[m].min()), float(self.route.s[m].max())
        bn, _ = RC.intrusions_in_sweep(self.route, a, b, live, self.rp, -p["narrow_margin_m"], p["narrow_intrude_m"],
                                       robot_pose=pose, static=self.static_raw)
        if bn is None:
            return blk
        return bn if blk is None else min(blk, bn)

    def _narrow_next(self, s):
        """The first narrow place of the route (Route.narrow_places) that the robot is not past, or None. The one a route
        starts in does not count: the robot drives out of it."""
        for q in self.route.narrow_places if self.route is not None else ():
            if q["at"] != "start" and s < q["s1"] - 0.15:
                return q
        return None

    def _narrow_hold(self, t, s, pose, cmds):
        """Before a narrow place (or inside, the joystick released there): stopped, BLOCKED (no_alternative
        "narrow_place") until the joystick has taken the robot past it, or the place is measured wide enough
        (fine_min_width_m). True when it acted (cmds)."""
        q, p = self._narrow_next(s), self.p
        waiting = self.state == BLOCKED and self.no_alt == "narrow_place"
        if self._fine_ok(q):
            if not waiting:
                return False
            self.prog = (s, None)
            self._set(t, FOLLOWING, "narrow place measured %.2f m wide: crossing it" % q["fine_ok_m"])
            self._send_route(cmds)
            return True
        if q is not None and (q is self.narrow_wait if waiting else
                              q["s"] - s - self.rp["robot_length_m"] / 2.0 <= p["door_stop_m"] + 0.1):
            if q["at"] == "goal" and self._goal_distance(pose) <= p["goal_stuck_tol_m"]:
                self._at_goal(t, pose, None, cmds, near="the destination is in a narrow place")
            elif not waiting:
                self.code = "narrow_place"
                self._set(t, BLOCKED, RC.warning_text(RC.narrow_warning(q)))
                self.no_alt, self.narrow_wait = "narrow_place", q
                cmds.append(("stop",))
                self.last_sent = None
            return True
        if waiting:                                      # past it without a takeover (pushed, another input)
            self.prog = (s, None)
            self._set(t, FOLLOWING, "past the narrow place")
            self._send_route(cmds)
        return waiting

    # ------------------------------------------------------------------ measured narrow places
    def _fine_on(self):
        return self.p["fine_min_width_m"] > 0

    def _fine_ok(self, q):
        """The narrow place q (a dict of the route's narrow_places) was measured wide enough and is being crossed."""
        return q is not None and self._fine_on() and q.get("fine_ok_m") is not None

    def _fine_place(self, s0, s1):
        """The measured narrow place whose stretch (from the robot's length + 1 m before it to its length after it)
        meets [s0, s1], or None."""
        if self.route is None:
            return None
        hl = self.rp["robot_length_m"] / 2.0
        for q in self.route.narrow_places:
            if self._fine_ok(q) and s0 <= q["s1"] + hl and s1 >= q["s"] - hl - 1.0:
                return q
        return None

    def _fine_mark(self, route, q):
        """Plan time: measure_m (the width the robot must measure to cross the place; None: it never does, outdoors or
        off) and fine_map_m (its width on the version's fine map) of the narrow place q."""
        q["measure_m"] = self.p["fine_min_width_m"] if self._fine_on() and self._fine_cover_ok(route, q) else None
        q["fine_map_m"] = self._fine_map_width(route, q) if q["measure_m"] else None

    def _fine_cover_ok(self, route, q):
        """The route through the narrow place q lies all on cover >= fine_cover (the static map's cover layer)."""
        if self.p["fine_cover"] <= 0:
            return True
        if self.cover is None:
            return False
        g, C = self.cover
        P = route.poses(q["s"] - 0.25, q["s1"] + 0.25)
        if not len(P):
            return False
        i, j, ok = g.index(P[:, :2])
        return bool(ok.all() and np.all(C[j, i] >= self.p["fine_cover"]))

    def _fine_width(self, points, Q, max_side):
        """The width the robot has along the poses Q (K, 3) (its width + the room left + right, by its outline by
        height), the smallest of them, and whether obstacles bound it on both sides there (within max_side): (w,
        bounded) or (None, False)."""
        from nav_bringup import near_cloud as NC
        w, _, _, both = NC.profile_widths_along(points, Q, max_side_m=max_side)
        if not len(w):
            return None, False
        k = int(np.argmin(w))
        return float(w[k]), bool(both[k])

    def _fine_map_width(self, route, q):
        """A narrow place measured on the version's fine map (None: no fine map there, or open on a side)."""
        if self.fine_map is None or not self._fine_on():
            return None
        P = route.poses(q["s"] - 0.25, q["s1"] + 0.25)
        lo, hi = P[:, :2].min(0) - 1.5, P[:, :2].max(0) + 1.5
        F = self.fine_map[np.all((self.fine_map[:, :2] >= lo) & (self.fine_map[:, :2] <= hi), 1)]
        if len(F) < 20:
            return None
        w, bounded = self._fine_width(F, P, self.p["fine_side_m"])
        return round(w, 2) if bounded else None

    def _fine_map_ok(self, q):
        return bool(q.get("measure_m")) and q.get("fine_map_m") is not None and \
            q["fine_map_m"] >= self.p["fine_min_width_m"]

    def _fine_measure(self, t, q, live, pose, s0=None):
        """The narrow place q (from s0 on) measured with the live layer's near zone: (width or None, why)."""
        p = self.p
        if live is None or live.get("near") is None or t - live.get("near_t", -1e9) > p["live_timeout_s"]:
            return None, "no fine near zone"
        a = q["s"] - 0.25 if s0 is None else max(s0, q["s"] - 0.25)
        P = self.route.poses(a, q["s1"] + 0.25)
        if len(P) == 0:
            return None, "past it"
        Tg = live["T_grid_map"]
        Q = np.c_[RC.transform_xy(Tg, P[:, :2]), P[:, 2] + math.atan2(Tg[1, 0], Tg[0, 0])]
        if pose is not None:
            r = RC.transform_xy(Tg, np.asarray(pose[:2], float)[None])[0]
            if float(np.max(np.hypot(Q[:, 0] - r[0], Q[:, 1] - r[1]))) > p["fine_reach_m"]:
                return None, "not all of it within %.1f m" % p["fine_reach_m"]
        w, bounded = self._fine_width(live["near"], Q, p["fine_side_m"])
        if s0 is not None:
            return w, ""                     # crossing: only the width (the floor under and beside it is not in view)
        _, _, seen = RC.unexpected_in_sweep(self.route, a, q["s1"] + 0.25, live, None, self.rp, 0.0)
        if seen < p["fine_seen_frac"]:
            return None, "%.0f %% of its floor seen" % (100.0 * seen)
        # the narrowest pose must be bounded on both sides: a side open within fine_side_m means that what narrows
        # the place in the static map is not in the body band (a kerb, a drop, the ground)
        if w is not None and not bounded:
            return None, "open on a side: not an obstacle it measures"
        return w, ""

    def _fine_update(self, t, q, live, pose):
        """Measures the narrow place ahead: wide enough -> crossed (fine_ok); a place being crossed that measures
        narrower than fine_min_width_m - fine_hyst_m is not any more (the robot stops: _narrow_hold)."""
        p = self.p
        crossing = self._fine_ok(q)
        w, why = self._fine_measure(t, q, live, pose, self.tracker.s if crossing else None)
        self.fine_last = {"s_m": round(q["s"], 1), "width_m": None if w is None else round(w, 2), "why": why}
        if crossing:
            if w is None and why == "past it":
                return
            if w is None or w < p["fine_min_width_m"] - p["fine_hyst_m"]:
                q.pop("fine_ok_m", None)
                self.log("mission: measured narrow place at %.1f m now %s: stop" % (
                    q["s"], "%.2f m wide" % w if w is not None else why))
            return
        if w is not None and w >= p["fine_min_width_m"]:
            q["fine_ok_m"] = round(w, 2)
            self.log("mission: narrow place at %.1f m measured %.2f m wide (needs %.2f): crossing it at %.2f m/s" % (
                q["s"], w, p["fine_min_width_m"], p["fine_speed"]))

    def _fine_blocked(self, s, live, blk, pose=None):
        """In a measured narrow place the 0.2 m cells overlap its walls: their blockages there are left to the near
        zone's measurement (_fine_update); a blockage beyond the place still counts."""
        q = self._fine_place(s, s + self.rp["block_check_m"])
        if q is None or blk is None:
            return blk
        hl = self.rp["robot_length_m"] / 2.0
        b = q["s1"] + hl
        if blk > b:
            return blk
        s1 = min(s + self.rp["block_check_m"], self.tracker.leg_end)
        if b >= s1:
            return None
        nb, _ = RC.first_blocked(self.route, b, live["grid"], live["lethal"], live["T_grid_map"], self.rp,
                                 robot_pose=pose, s_max=s1)
        return nb

    # ------------------------------------------------------------------ doors
    def _door_key(self, d):
        """One state per pass through the door (the way back waits for it again)."""
        return str(d.get("id") or d.get("name")) + ("#%d" % d["pass"] if d.get("pass") else "")

    def _door_state(self, d):
        return self.door_st.setdefault(self._door_key(d), {"state": "pending"})

    def _door_next(self, s):
        """The first door on the route not passed yet (a door is passed once the rear bumper is door_clear_m past its
        line), or None."""
        hl = self.rp["robot_length_m"] / 2.0
        self.door_fb = None
        for d in self.route.doors if self.route is not None else ():
            st = self._door_state(d)
            if st["state"] == "passed":
                continue
            if s >= d["s"] + hl + self.p["door_clear_m"]:
                st["state"] = "passed"
                self.log("mission: door «%s» passed" % d.get("name"))
                continue
            return d
        return None

    def _door_speed(self, d, s):
        hl = self.rp["robot_length_m"] / 2.0
        st = self._door_state(d)
        if st["state"] == "cleared":
            return self.p["door_cross_speed"]
        if d["s"] - s - hl <= self.p["door_approach_m"]:
            return self.p["door_approach_speed"]
        return float("inf")

    def _not_the_door(self, blk):
        """A blockage at a door not passed yet is the door itself (closed): the door logic handles it, also when it is
        not the next one (the second door of a vestibule, seen closed while crossing the first)."""
        hl = self.rp["robot_length_m"] / 2.0
        q = self._narrow_next(self.tracker.s)
        if blk is not None and q is not None and not self._fine_ok(q) and blk >= q["s"] - hl - self.p["door_own_m"]:
            return None                       # at or past a narrow place ahead: the robot stops before it in any case
        if blk is None or not self.p["doors"]:
            return blk
        for d in self.route.doors:
            if self._door_state(d)["state"] != "passed" and d["s"] - hl - self.p["door_own_m"] <= blk <= d["s"] + 0.6:
                return None
        return blk

    def _door_back(self):
        """Route poses from this far before the door line are swept by the doorway checks (wait / crossing): their
        footprint starts door_own_m before the line, the stretch whose blockages _not_the_door leaves to the door."""
        return max(self.p["door_own_m"] - self.rp["robot_length_m"] / 2.0, 0.0) + 0.1

    def _door_feedback(self, d, s, t, phase):
        st = self._door_state(d)
        hl = self.rp["robot_length_m"] / 2.0
        glass, typ = bool(d.get("glass")), d.get("door")
        self.door_fb = {"name": d.get("name"), "id": d.get("id"), "glass": glass, "type": typ, "phase": phase,
                        "dist_m": round(float(d["s"] - s - hl), 2),
                        "waited_s": round(t - st["t0"], 1) if st.get("t0") is not None else 0.0,
                        "timeout": bool(st.get("timeout")), "needs_confirm": bool(glass and typ != "auto"),
                        "seen_open": bool(st.get("seen_open")), "confirmed": st.get("confirmed"),
                        "width_m": d.get("width_m")}

    def _door_stop_zone(self, d, s):
        hl = self.rp["robot_length_m"] / 2.0
        ds = d["s"] - s
        return ds > 0.15 and ds - hl <= self.p["door_stop_m"] + 0.1

    def _enter_door_wait(self, t, d, obs, cmds):
        st = self._door_state(d)
        if st.get("t0") is None:
            st["t0"] = t
        if st.get("presses0") is None:
            st["presses0"] = obs.get("deadman_presses")
        self._set(t, DOOR_WAIT, "stopped before the door «%s»: waiting for it to open" % d.get("name"))
        cmds.append(("stop",))
        self.last_sent = None

    def _door_hold(self, t, s, obs, cmds):
        """Resuming (hold released, localization back) in front of a door still to be opened: back to DOOR_WAIT
        instead of sending the route; the same before a narrow place (BLOCKED)."""
        if self._narrow_hold(t, s, obs.get("pose"), cmds):
            return True
        if not self.p["doors"] or self.route is None:
            return False
        d = self._door_next(s)
        if d is None or self._door_state(d)["state"] != "pending" or not self._door_stop_zone(d, s):
            return False
        self._enter_door_wait(t, d, obs, cmds)
        return True

    def _door_active(self, t, s, d, live, obs, cmds):
        """FOLLOWING / DETOUR / DOOR_CROSSING with a door ahead: stop before it (DOOR_WAIT), cross it once cleared.
        Returns cmds when it acted, else None."""
        st = self._door_state(d)
        hl = self.rp["robot_length_m"] / 2.0
        ds = d["s"] - s
        if st["state"] == "pending":
            if ds <= 0.15:                                    # already in the doorway (resumed there): go through
                st["state"], st["how"] = "cleared", "in the doorway"
            elif self._door_stop_zone(d, s):
                self._door_feedback(d, s, t, "wait")
                self._enter_door_wait(t, d, obs, cmds)
                return cmds
            else:
                if ds - hl <= self.p["door_approach_m"]:
                    self._door_feedback(d, s, t, "approach")
                return None
        if st["state"] == "cleared":
            self._door_feedback(d, s, t, "cross")
            if self.state != DOOR_CROSS:
                self._set(t, DOOR_CROSS, "crossing the door «%s» (%s)" % (d.get("name"), st.get("how", "open")))
                self._send_route(cmds)
                return cmds
            # the door closes / someone steps in before the front bumper reaches the door line: wait again
            if live is not None and ds - hl > 0.05:
                b, _, _ = RC.unexpected_in_sweep(self.route, d["s"] - self._door_back(), d["s"] + 1.0, live,
                                                 self.static_tight, self.rp, self.rp["block_margin_m"])
                if b is not None:
                    st["state"], st["t_free"], st["confirmed"] = "pending", None, None
                    self._enter_door_wait(t, d, obs, cmds)
                    return cmds
        return None

    def _door_wait_tick(self, t, s, d, live, obs, cmds):
        """DOOR_WAIT: cross when the doorway is seen free (unexpected live obstacles none, observed) for
        door_open_confirm_s; glass doors (invisible to the LiDAR when closed) also wait door_glass_wait_s, and a glass
        door that is not automatic needs the operator (door_confirm or a fresh dead-man press). After
        door_wait_timeout_s the feedback asks the operator; the robot keeps waiting."""
        p = self.p
        if d is None:
            self._set(t, FOLLOWING, "no door ahead")
            self._send_route(cmds)
            return cmds
        st = self._door_state(d)
        if st.get("t0") is None:
            st["t0"] = t
        waited = t - st["t0"]
        free = False
        if live is not None:
            b, _, seen = RC.unexpected_in_sweep(self.route, d["s"] - self._door_back(), d["s"] + 1.2, live,
                                                self.static_tight, self.rp, self.rp["block_margin_m"])
            free = b is None
            st["seen_open"] = bool(free and seen >= p["door_seen_frac"])
        else:
            st["seen_open"] = False
        if st["seen_open"]:
            st["t_free"] = st.get("t_free") or t
        else:
            st["t_free"] = None
        free_for = t - st["t_free"] if st.get("t_free") is not None else 0.0
        pr, pr0 = obs.get("deadman_presses"), st.get("presses0")
        if pr is not None and pr0 is not None and pr > pr0 and not st.get("confirmed"):
            st["confirmed"] = "joystick"
        conf = st.get("confirmed")
        glass, typ = bool(d.get("glass")), d.get("door")
        if glass and typ != "auto":
            go, how = bool(conf) and free, "confirmed by the operator (%s)" % conf
        elif glass:
            go = free_for >= p["door_open_confirm_s"] and waited >= p["door_glass_wait_s"]
            how = "glass: seen open %.0f s after %.0f s" % (free_for, waited)
            if not go and conf and free:
                go, how = True, "confirmed by the operator (%s)" % conf
        else:
            go, how = free_for >= p["door_open_confirm_s"], "seen open"
            if not go and conf and free:
                go, how = True, "confirmed by the operator (%s)" % conf
        self._door_feedback(d, s, t, "wait")
        if go:
            st["state"], st["how"] = "cleared", how
            self.door_fb["phase"] = "cross"
            self._set(t, DOOR_CROSS, "door «%s» open (%s): crossing" % (d.get("name"), how))
            self._send_route(cmds)
            return cmds
        if waited >= p["door_wait_timeout_s"] and not st.get("timeout"):
            st["timeout"] = True
            self.door_fb["timeout"] = True
            self._set(t, DOOR_WAIT, "door «%s» not open after %.0f s: open it or confirm it is open (GUI, or release "
                                    "and press the dead-man again)" % (d.get("name"), waited))
        return cmds

    def door_confirm(self, t, by="gui"):
        """The operator says the door ahead is open (glass doors: needed unless automatic). True if a door is waited
        for."""
        if self.state != DOOR_WAIT or self.route is None:
            return False
        d = self._door_next(self.tracker.s)
        if d is None:
            return False
        self._door_state(d)["confirmed"] = by
        return True

    def _final_yaw(self):
        fy = (self.spec or {}).get("final_yaw_deg")
        return None if fy is None or not self.p["final_turn"] else math.radians(float(fy))

    def _at_goal(self, t, pose, live, cmds, near=None):
        """At the goal: turn in place to the final heading if one was requested and there is room, else done. near
        (why it stopped short, within goal_stuck_tol_m): arrived there, code goal_reached_near."""
        fy = self._final_yaw()
        done = "goal reached (%.0f m travelled)" % self.travelled
        park = (self.spec or {}).get("park")
        if park is not None and pose is not None:
            d = math.hypot(pose[0] - park["ax"], pose[1] - park["ay"])
            if d > self.p["park_reach_m"]:
                self.man_note = "%.1f m from the approach point" % d
                return self._finish(t, SUCCEEDED, done + "; not parked: %s" % self.man_note, cmds, "goal_reached_no_park")
            if live is not None:
                ok, why = RC.turn_room((park["ax"], park["ay"], pose[2]), park["yaw"], self.rp, live, None,
                                       self.p["park_turn_margin_m"])
                if not ok:
                    self.man_note = "no room to turn at the approach point: " + why
                    return self._finish(t, SUCCEEDED, done + "; not parked: %s (park with the joystick)" % self.man_note,
                                        cmds, "goal_reached_no_park")
            self.man = PK.Maneuver("park", park, self.p.get("parking"), self.rp["robot_length_m"], self.rp["robot_width_m"])
            self.man_t = None
            self._set(t, PARKING, "at the parking spot %s: parking" % (park.get("name") or ""))
            cmds += [("stop",), ("speed_limit", self.p["park_speed"])]
            return cmds
        if near is not None:
            rem = self.tracker.remaining if self.tracker else 0.0
            done = "goal reached %.1f m short of the end (%s; %.0f m travelled)" % (rem, near, self.travelled)
            return self._finish(t, SUCCEEDED, done + ("; final heading skipped" if fy is not None else ""), cmds,
                                "goal_reached_near")
        if fy is None:
            return self._finish(t, SUCCEEDED, done, cmds, "goal_reached")
        if pose is None:
            self.turn_note = "no pose"
            return self._finish(t, SUCCEEDED, done + "; final heading skipped (no pose)", cmds, "goal_reached_no_turn")
        if abs(RC.wrap_angle(fy - pose[2])) <= math.radians(self.p["final_turn_tol_deg"]):
            return self._finish(t, SUCCEEDED, done + "; already at the final heading", cmds, "goal_reached")
        ok, why = RC.turn_room(pose, fy, self.rp, live, self.static_raw, self.p["final_turn_margin_m"])
        if not ok:
            self.turn_note = why
            return self._finish(t, SUCCEEDED, done + "; final heading %.0f deg skipped: no room to turn in place (%s)"
                                % (math.degrees(fy), why), cmds, "goal_reached_no_turn")
        self.t_align = t
        self._set(t, ALIGNING, "at the goal: turning in place to %.0f deg" % math.degrees(fy))
        cmds.append(("send_path", np.array([[pose[0], pose[1], pose[2]], [pose[0], pose[1], fy]]), "align"))
        self.last_sent = "align"
        return cmds

    def _maneuver_tick(self, t, pose, loc_go, st, obs, cmds):
        """PARKING / LEAVING: the maneuver's own commands (twist) while the localization is good and nothing holds it (the
        gate's hold, its STOP, a pause request: it waits, its time limit stopped). The joystick ends it: parking, the
        route ends there (the operator finishes by hand); leaving, the route is taken over as anywhere else (OVERRIDE)."""
        p = self.p
        if obs.get("joy"):
            if self.state == LEAVING:
                self.man, self.man_note = None, "left to the operator (joystick)"
                self._set(t, OVERRIDE, "joystick in use: autonomy paused (leaving the parking spot left to the operator)")
                cmds += [("twist", 0.0, 0.0), ("stop",), ("speed_limit", 0.0)]
                return cmds
            return self._man_end(t, False, "joystick in use", cmds)
        held = obs.get("hold") or not loc_go or obs.get("stop_latched") or self.man_hold
        if held:
            if self.man is not None and self.man.t0 is not None and self.man_t is not None:
                self.man.t0 += t - self.man_t                      # its time limit counts only while it may move
            self.man_t = t
            cmds.append(("twist", 0.0, 0.0))
            return cmds
        self.man_t = t
        obst = None
        live = obs.get("live")
        if live is not None and t - live.get("t", -1e9) <= p["live_timeout_s"] and pose is not None:
            obst = RC.live_points(live, pose[:2], 3.0)
        res, v, w, why = self.man.step(t, pose, obs.get("loc_sigma"), obst)
        if res == "run":
            cmds += [("speed_limit", p["park_speed"]), ("twist", v, w)]
            return cmds
        return self._man_end(t, res == "done", why, cmds)

    def _man_end(self, t, ok, why, cmds):
        park = self.state == PARKING
        self.man_note = why
        cmds.append(("twist", 0.0, 0.0))
        if park:
            if ok:
                return self._finish(t, SUCCEEDED, "goal reached and parked (%.0f m travelled)" % self.travelled, cmds,
                                    "parked")
            return self._finish(t, SUCCEEDED, "goal reached; parking stopped: %s (finish with the joystick)" % why, cmds,
                                "goal_reached_no_park")
        if ok:
            self.man = None
            self._set(t, WAIT_LOC, "out of the parking spot: starting the route")
            return cmds
        return self._finish(t, FAILED, "could not leave the parking spot: %s (drive it out with the joystick)" % why, cmds,
                            "leave_failed")

    def _align_tick(self, t, pose, ctrl, ctrl_new, cmds):
        fy = self._final_yaw()
        if fy is None:
            return self._finish(t, SUCCEEDED, "goal reached", cmds, "goal_reached")
        err = None if pose is None else abs(RC.wrap_angle(fy - pose[2]))
        tol = math.radians(self.p["final_turn_tol_deg"])
        if err is not None and err <= tol:
            return self._finish(t, SUCCEEDED, "goal reached, turned to %.0f deg" % math.degrees(fy), cmds,
                                "goal_reached")
        if ctrl_new and ctrl.get("state") == "succeeded":
            # the controller's own goal check (its yaw tolerance) is not trusted: only the measured heading counts
            if err is not None and err <= 2.0 * tol:
                return self._finish(t, SUCCEEDED, "goal reached, turned to %.0f deg (%.0f deg off)" % (
                    math.degrees(fy), math.degrees(err)), cmds, "goal_reached")
            self.turn_note = "controller stopped %.0f deg from the heading" % (math.degrees(err) if err is not None else -1)
            return self._finish(t, SUCCEEDED, "goal reached; final turn not completed (%s)" % self.turn_note, cmds,
                                "goal_reached_no_turn")
        if ctrl_new and ctrl.get("state") == "failed":
            self.turn_note = "controller %s" % ctrl.get("outcome")
            return self._finish(t, SUCCEEDED, "goal reached; final turn failed (controller %s %s)" % (
                ctrl.get("outcome"), ctrl.get("message") or ""), cmds, "goal_reached_no_turn")
        if t - self.t_align > self.p["final_turn_timeout_s"]:
            self.turn_note = "timeout"
            return self._finish(t, SUCCEEDED, "goal reached; final turn not completed in %.0f s" %
                                self.p["final_turn_timeout_s"], cmds, "goal_reached_no_turn")
        return cmds

    def _try_detour(self, t, s, pose, blk, live, narrow=False):
        """A detour from the robot past the blockage at blk; it must clear the whole blocked stretch: a blockage right
        after its rejoin point (within the look-ahead from there) is included by planning past it too. In a narrow
        passage the detour stays inside the passage (narrow_detour_half_m of the path, obstacles inflated by the
        half width + narrow_teb_clear_m only)."""
        self.t_detour_try = t
        if pose is None:
            return None, "no pose"
        rp, mh = self.rp, None
        if narrow:
            rp = dict(self.rp, detour_inflate_m=self.rp["robot_width_m"] / 2.0 + self.p["narrow_teb_clear_m"],
                      detour_max_extra_m=self.p["narrow_detour_max_extra_m"], detour_unknown_cost=5.0)
            mh = self.p["narrow_detour_half_m"]
        s_blk = blk
        for _ in range(max(int(self.p["detour_chain_max"]), 1)):
            D, info = RC.plan_detour(self.route, s, pose[:2], s_blk, live["grid"], live["lethal"], live["unknown"],
                                     live["T_grid_map"], rp, cs=self.cs, max_half=mh, s_min=self.tracker.leg_start,
                                     s_max=self.tracker.leg_end)
            if D is None:
                return None, info if s_blk == blk else "%s; the blocked stretch goes on to %.1f m ahead" % (
                    info, s_blk - s)
            if int(self.p["detour_chain_max"]) <= 0:         # 0: no check (the behaviour before 2026-12-02)
                break
            nxt, _ = RC.first_blocked(self.route, info, live["grid"], live["lethal"], live["T_grid_map"], self.rp,
                                      s_max=self.tracker.leg_end)
            if nxt is None:
                break
            s_blk = max(nxt, s_blk + 0.25)
        else:
            return None, "blocked stretch too long for a detour (to %.1f m ahead)" % (s_blk - s)
        P = RC.splice(self.route, s, D, info, self.tracker.leg_end)
        self.leg_sent = self.tracker.leg
        self.s_rejoin = info
        Q = RC.path_with_yaw(D)
        self.detour_rt = RC.Route(Q[:, 0], Q[:, 1], np.zeros(len(Q)), Q[:, 2], np.full(len(Q), np.nan), [])
        if self._detour_blocked(pose, live):      # already grazing an obstacle when planned: left to the controller
            self.detour_rt = None
        self.detour_path, self.detour_ll = D, self._latlon(D, tol_m=0.05)
        self.sent_once = True
        self._set(t, DETOUR, "detour of %.1f m around a blockage %.1f m ahead%s" % (
            len(D) * 0.25, blk - s, " (inside the narrow passage)" if narrow else ""))
        self.last_sent = "detour"
        self.narrow_on = bool(narrow or self._narrow_now(s))
        return [("send_path", P, "narrow" if self.narrow_on else "detour")], ""

    def _detour_blocked(self, pose, live):
        """A live obstacle on what is left of the detour being driven."""
        d = self.detour_rt
        if d is None or len(d.s) < 2:
            return False
        k = int(np.argmin(np.hypot(d.x - pose[0], d.y - pose[1])))
        return RC.first_blocked(d, float(d.s[k]), live["grid"], live["lethal"], live["T_grid_map"], self.rp,
                                robot_pose=pose)[0] is not None

    def _reroute(self, t, s, pose, blk, cmds, live=None):
        accepted, self.reroute_ok = self.reroute_ok, False      # the operator accepted a long re-route (once)
        if pose is not None and self.tracker.fold_distance(pose) <= self.p["goal_stuck_tol_m"]:
            return self._next_leg(t, "blocked", cmds, pose)
        rem0 = self._goal_distance(pose)
        if rem0 <= self.p["goal_stuck_tol_m"]:
            return self._at_goal(t, pose, None, cmds, near="blocked %.1f m ahead" % max((blk or s) - s, 0.0)
                                 if blk is not None else "blocked")
        if rem0 <= self.p["reroute_min_remaining_m"]:
            return self._no_alternative(t, "route blocked %.0f m before the goal: no re-route for the last metres"
                                        % rem0, cmds, "near_goal")
        if live is not None and self._goal_blocked(live):
            # every route ends there: re-routes only drive round to the same obstacle (predeploy sim seed 105: two 6 m
            # re-routes to a goal 0.2-0.4 m from obstacle cells)
            return self._no_alternative(t, "route blocked: an obstacle at the destination itself (no re-route reaches "
                                           "it)", cmds, "goal_blocked")
        zone = self._blocked_zone(s, blk, live)
        if zone is None or self.reroutes >= self.p["max_reroutes"] or pose is None:
            return self._no_alternative(t, "route blocked and no alternative (%s%d re-routes)"
                                        % ("nothing to close, " if zone is None else "", self.reroutes), cmds, "blocked")
        if not self._ground().adds(zone):
            # blocked again where it is closed already (on the way back from it): a re-route changes nothing (the fuzz's
            # "wasted re-route"): the robot is boxed in
            return self._no_alternative(t, "route blocked on both sides at %s (closed already, %d re-routes)"
                                        % (RC.zone_name(zone), self.reroutes), cmds, "blocked")
        self.closed.append(zone)
        self.reroutes += 1
        passed0 = self._pass(s)
        try:
            # out of the blockage (on the graph, back along the blocked edge to the node behind the robot), then the
            # ground without it
            leg, xy0 = self.router.way_out(zone, pose[:2])
            rem = max(self.route.length - s, 0.0)

            def plan(router):
                rest = self._plan(xy0, router, True)
                return rest if leg is None else RC.Route.from_legs(
                    [leg, {"x": rest.x, "y": rest.y, "z": rest.z, "yaw": rest.yaw, "corridor_width_m": rest.width,
                           "segments": rest.segments}], rest.map_version, rest.mode)
            new = self._plan_shaped(plan, rem)
        except (ValueError, KeyError) as e:
            code = "blocked"
            if getattr(e, "code", None) == "snap" and (getattr(e, "point", None) or 0) > 0:
                # a waypoint (the destination) was only reachable through the closed zone: the only known way there is
                # blocked (2026-12-02 in the sim: "waypoint 1 is 88.1 m from the graph" after excluding edge 86)
                code = "dest_blocked"
                self.error = {"kind": "snap", "point": e.point, "name": e.name, "dist_m": e.dist_m, "max_m": e.max_m,
                              "zone": self._zone_out(zone)}
            if code == "dest_blocked":
                return self._no_alternative(t, "route blocked at %s, the only way to %s (without it the nearest "
                                               "path is %.0f m from it)" % (RC.zone_name(zone), e.name, e.dist_m), cmds,
                                            code)
            return self._no_alternative(t, "route blocked at %s and no alternative: %s" % (RC.zone_name(zone), e), cmds,
                                        code)
        if new.inferred_length() > 0 and not self.spec.get("allow_inferred"):
            return self._no_alternative(t, "the only alternative needs ground not driven yet", cmds,
                                        "alternative_inferred")
        cap = self.reroute_cap(rem)
        if cap is not None and new.length > cap and not accepted:
            # not taken silently: the operator accepts it, takes the joystick or cancels (or the blockage clears)
            self.closed.pop()
            self.reroutes -= 1
            self._unpass(passed0)
            self.long_reroute = {"length_m": round(new.length, 1), "remaining_m": round(rem, 1),
                                 "cap_m": round(cap, 1), "zone": self._zone_out(zone),
                                 "path_latlon": self._latlon(np.c_[new.x, new.y])}
            self.code = "long_reroute"
            self._set(t, BLOCKED, "route blocked at %s; the re-route without it is %.0f m (%.0f m were left; "
                                  "limit %.0f m): waiting for the operator to accept it (or joystick past it, or "
                                  "cancel; continues if it clears)" % (RC.zone_name(zone), new.length, rem, cap))
            self.no_alt = "long_reroute"
            cmds.append(("stop",))
            self.last_sent = None
            return cmds
        if accepted:
            self.code = None
        self.long_reroute = None
        self.route = new
        self.door_st = {}                         # e.g. back through a door just passed: wait for it again
        self.block_ep = None
        self.tracker = RC.RouteTracker(new, self.rp)
        self.tracker.update(pose[:2])
        self.prog = (self.tracker.s, None)        # the no-progress watchdog restarts with the new route's arc length
        self._set(t, FOLLOWING, self._warn("re-routed round the blockage at %s (%.0f m)" % (RC.zone_name(zone),
                                                                                          new.length)))
        cmds.append(("route", new))
        self._send_route(cmds)
        return cmds

    def _blocked_zone(self, s, blk, live):
        """The zone to close for the blockage at arc length blk, or, with blk None or the robot stuck at s, for a place it
        does not pass whatever the live layer shows."""
        cells = None if live is None or blk is None else \
            RC.blocking_cells(self.route, blk, live, self.rp, self.static_tight)
        return self.router.blockage(self.route, s if blk is None else blk, cells,
                                    stuck_at=s if blk is None or self.stuck else None)

    def _zone_out(self, z):
        """A closed zone for the status: where it is (map xy, lat / lon) and, when they apply, its edge and the distance the
        route keeps from it."""
        out = {"kind": z["kind"], "x": round(z["x"], 2), "y": round(z["y"], 2), "latlon": None, "edge": z.get("edge"),
               "keep_m": z.get("keep")}
        enu = getattr(self.router, "enu", None)
        if enu is not None:
            a, b, _ = enu.to_geodetic(np.array([[z["x"], z["y"], 0.0]]))
            out["latlon"] = [round(float(a[0]), 7), round(float(b[0]), 7)]
        return out

    def _goal_blocked(self, live):
        """The footprint at the route's end overlaps a live obstacle (False when the end is outside the live grid)."""
        r = self.route
        b, _ = RC.first_blocked(r, max(r.length - 0.05, 0.0), live["grid"], live["lethal"], live["T_grid_map"], self.rp)
        return b is not None

    def _latlon(self, xy, tol_m=0.5, max_pts=300):
        """[[lat, lon], ...] of a path (K, 2) in the map frame, simplified (Douglas-Peucker, tol_m; at most max_pts
        points); None without a georeference."""
        enu = getattr(self.router, "enu", None)
        if enu is None or xy is None or not len(xy):
            return None
        P = RC.simplify(xy, tol_m)
        while len(P) > max_pts:
            tol_m *= 2.0
            P = RC.simplify(xy, tol_m)
        lat, lon, _ = enu.to_geodetic(np.c_[P, np.zeros(len(P))])
        return [[round(float(a), 7), round(float(b), 7)] for a, b in zip(lat, lon)]

    def reroute_cap(self, remaining):
        """Longest re-route taken without the operator for this remaining route length (None: no limit)."""
        f = float(self.p["reroute_max_factor"])
        if f <= 0:
            return None
        return max(f * remaining, remaining + float(self.p["reroute_max_extra_m"]))

    def accept_reroute(self, t, by="gui"):
        """The operator accepts the long re-route the mission waits for (BLOCKED, no_alternative "long_reroute"); it
        is planned again from the robot's pose and taken at the next tick. True if one was waiting."""
        if self.state != BLOCKED or self.no_alt != "long_reroute":
            return False
        self.reroute_ok = True
        self.log("mission: long re-route accepted (%s)" % by)
        return True

    def feedback(self):
        r = self.route
        sg = (r.segment_at(self.tracker.s) if r is not None and self.tracker else None) or {}
        return {"state": self.state, "message": self.message,
                "progress_m": round(self.tracker.s, 1) if self.tracker else 0.0,
                "remaining_m": round(self.tracker.remaining, 1) if self.tracker else 0.0,
                "length_m": round(r.length, 1) if r else 0.0, "speed_limit": self.speed,
                "cross_track_m": None if getattr(self, "cross_track", None) is None else round(self.cross_track, 2),
                "current_edge": sg.get("edge"), "current_ground": sg.get("ground"),
                "excluded_edges": sorted(z["edge"] for z in self.closed if z.get("edge") is not None),
                "closed_zones": [self._zone_out(z) for z in self.closed], "reroutes": self.reroutes,
                "travelled_m": round(self.travelled, 1), "blockage": self.block_info,
                "front_clearance_m": None if self.prox_d is None or not math.isfinite(self.prox_d) else
                round(float(self.prox_d), 2),
                "paused_by": self.paused_by if self.state == PAUSED else None, "code": self.code,
                "error": self.error, "stuck": bool(self.stuck) if self.state == BLOCKED else False,
                "hold": self.hold if self.state == HELD else None,
                "no_alternative": self.no_alt if self.state == BLOCKED else None,
                "long_reroute": self.long_reroute if self.state == BLOCKED else None,
                "narrow_place": RC.narrow_warning(self.narrow_wait)
                if self.state == BLOCKED and self.no_alt == "narrow_place" else None,
                "detour_latlon": self.detour_ll if self.state == DETOUR and self.last_sent == "detour" else None,
                "final_yaw_deg": None if (self.spec or {}).get("final_yaw_deg") is None else
                round(float(self.spec["final_yaw_deg"]), 1), "turn_note": self.turn_note,
                "reroute_in_s": round(max(self.p["blocked_wait_s"] - (self.t_now - self.t_blocked), 0.0), 1)
                if self.state == BLOCKED and not self.no_alt and self.t_blocked is not None else None,
                "unexpected_obstacle_m": None if self.near[0] is None or self.near[1] == 0 else
                round(float(self.near[0]), 2),
                "narrow": bool(self.route is not None and self.tracker is not None and self.state in ACTIVE + (BLOCKED,)
                               and self._narrow_now(self.tracker.s)),
                # the smaller free space beside the footprint (static map ahead / live obstacles beside), >= 0: 0 = none
                # (a door leaf / wall of the static map on the path, or the path off the passage's centre)
                "narrow_gap_m": None if self.narrow_gap is None else round(max(float(self.narrow_gap), 0.0), 2),
                "narrow_measured": self.fine_last if self.state not in TERMINAL else None,
                "tight": bool(self.tight_on) if self.state in ACTIVE else False,
                "warnings": self.warnings if self.state not in TERMINAL else [],
                "block_narrow": bool(self.block_narrow) if self.state == BLOCKED else False,
                "door": self.door_fb if self.state not in TERMINAL else None,
                "parking": dict(self.man.progress(self.last_pose) if self.man is not None and self.last_pose else {},
                                kind=self.man.kind, spot=self.man.s.get("name")) if self.state in (PARKING, LEAVING) and
                self.man is not None else None, "park_note": self.man_note,
                "shaped": bool(r is not None and (r.shape_info or {}).get("shaped"))}
