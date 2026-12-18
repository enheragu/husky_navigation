"""Velocity gate between the controller (move_base_flex) and the robot's twist_mux (ROS-free; Python 3.8+).

The single place where autonomy commands are limited / zeroed, independent of the controller's own configuration:
- hard caps: forward speed <= max_speed (configuration values >= HARD_MAX_SPEED are rejected and replaced by the
  default), reverse <= max_reverse, |yaw rate| <= max_yaw_rate; when the linear speed is scaled down the yaw rate is
  scaled by the same factor (the commanded curvature is kept);
- dynamic limit: min(max_speed, route manager limit, degraded_speed while localization is DEGRADED);
- zero while: the autonomy STOP is latched (set_stop: GUI / service / joystick stop button; released only explicitly);
  localization LOST / OUT_OF_MAP / unknown or older than status_timeout_s; the live obstacle layer older than
  layer_timeout_s; the route manager heartbeat missing / inactive; the joystick in use (a joystick command within
  joy_hold_s, so that autonomy never resumes with a stale command when the operator lets go); the e-stop lock topic
  true; optional autonomy dead-man (a joystick button, or an analog trigger axis, that must be held);
- two speeds: with a second dead-man (deadman_fast_*, R2) the first one (L2) drives at slow_speed at most and the second
  one up to max_speed; with both held, slow. Every other limit and stop is the same for both;
- acceleration limit on speed increases (decreases pass immediately);
- no controller command for cmd_timeout_s: one zero command, then silence (twist_mux then times out the input).
Dead-man: held only while fresh /joy messages (arrival AND header stamp within deadman_timeout_s; the robot's joy_node
republishes the state at 20 Hz while nothing changes) show it pressed: a released trigger stops at the next message, a
silent / lost controller after deadman_timeout_s. Every fresh press (released or silent -> pressed) is counted
(deadman_presses): the route manager resumes a route paused by a joystick takeover on a press that comes after it.
The STOP latch is the gate's own state, NOT twist_mux's e_stop lock (priority 255 would also lock out the joystick):
human inputs keep their twist_mux priority while it is latched. Arming (publishing to the robot instead of the dry-run
topic) can be switched at run time only if allowed, with a dead-man configured, and never while a route is driven.
"""
import math

HARD_MAX_SPEED = 0.79          # m/s: never reachable by configuration
HARD_MAX_YAW_RATE = 1.2        # rad/s

GATE_DEFAULTS = {
    "max_speed": 0.5,
    "max_reverse": 0.2,
    "max_yaw_rate": 0.8,
    "degraded_speed": 0.25,
    "max_accel": 0.8,           # m/s^2 on speed increases
    "max_yaw_accel": 2.0,       # rad/s^2 on yaw-rate increases
    "cmd_timeout_s": 0.3,
    "status_timeout_s": 1.0,
    "layer_timeout_s": 1.0,
    "heartbeat_timeout_s": 1.0,
    "joy_hold_s": 0.5,
    "deadman_button": -1,       # >= 0: autonomy only while this /joy button is held
    "deadman_axis": -1,         # >= 0: autonomy only while this /joy axis is <= deadman_axis_threshold (DS4 trigger
    "deadman_axis_threshold": -0.5,   # via ds4drv: +1 released, -1 fully pressed; -0.5 = pressed beyond 3/4)
    "deadman_fast_button": -1,  # >= 0: a second dead-man (button or axis, as the first one) that drives up to max_speed;
    "deadman_fast_axis": -1,    # the first one then drives at slow_speed at most
    "slow_speed": 0.3,
    "deadman_timeout_s": 0.5,
    "stop_button": -1,          # >= 0: this /joy button latches the autonomy STOP
    "resume_button": -1,        # >= 0: this /joy button held resume_hold_s releases the STOP (and resumes the route)
    "resume_hold_s": 1.0,
    "require_layer": True,
    "require_heartbeat": True,
    "allow_arm": False,         # set_armed at run time (else only the launch-time armed state)
    "no_deadman": False,        # allow arming without a dead-man (not for the first tests)
}
# gate reasons that hold a route without failing it (the route manager waits instead of counting a stall)
HOLD_REASONS = ("stop_latched", "e_stop", "deadman_released", "obstacle_layer_stale")


def merged(params):
    p = dict(GATE_DEFAULTS)
    p.update(params or {})
    errors = []
    if not (0.0 <= float(p["max_speed"]) < HARD_MAX_SPEED):
        errors.append("max_speed %.2f outside [0, %.2f): using %.2f" % (float(p["max_speed"]), HARD_MAX_SPEED,
                                                                         GATE_DEFAULTS["max_speed"]))
        p["max_speed"] = GATE_DEFAULTS["max_speed"]
    p["max_reverse"] = min(abs(float(p["max_reverse"])), float(p["max_speed"]))
    if not (0.0 <= float(p["max_yaw_rate"]) <= HARD_MAX_YAW_RATE):
        errors.append("max_yaw_rate %.2f outside [0, %.2f]: using %.2f" % (float(p["max_yaw_rate"]),
                                                                           HARD_MAX_YAW_RATE,
                                                                           GATE_DEFAULTS["max_yaw_rate"]))
        p["max_yaw_rate"] = GATE_DEFAULTS["max_yaw_rate"]
    p["degraded_speed"] = min(float(p["degraded_speed"]), float(p["max_speed"]))
    p["slow_speed"] = min(max(float(p["slow_speed"]), 0.0), float(p["max_speed"]))
    return p, errors


class CmdGate(object):
    def __init__(self, params=None):
        self.p, self.errors = merged(params)
        self.cmd = None            # (t, vx, wz) last controller command
        self.status = None         # (t, "OK" | "DEGRADED" | ...)
        self.layer_t = None
        self.hb = None             # (t, active, speed_limit)
        self.joy_t = None
        self.deadman = None        # (t, pressed, fast)
        self.deadman_presses = 0   # fresh presses (released / silent -> pressed)
        self.stop = {"latched": False, "source": "", "t": None, "resume": False}
        self.resume_t0 = None      # resume button pressed since
        self.estop = False
        self.armed = False
        self.out = (0.0, 0.0)      # last published command
        self.out_t = None
        self.silent = True
        self.reason = "init"

    # ---------------------------------------------------------------- inputs
    def on_cmd(self, t, vx, wz):
        self.cmd = (t, float(vx), float(wz))

    def on_status(self, t, status):
        self.status = (t, str(status).strip().upper())

    def on_layer(self, t):
        self.layer_t = t

    def on_heartbeat(self, t, active, speed_limit=None):
        self.hb = (t, bool(active), None if speed_limit is None else float(speed_limit))

    def on_joy_cmd(self, t, vx=0.0, wz=0.0):
        self.joy_t = t

    def uses_joy(self):
        p = self.p
        return self.deadman_configured() or max(int(p["stop_button"]), int(p["resume_button"])) >= 0

    def fast_configured(self):
        return int(self.p["deadman_fast_button"]) >= 0 or int(self.p["deadman_fast_axis"]) >= 0

    def deadman_configured(self):
        return int(self.p["deadman_button"]) >= 0 or int(self.p["deadman_axis"]) >= 0 or self.fast_configured()

    def _held(self, button, axis, buttons, axes):
        b, a = int(self.p[button]), int(self.p[axis])
        return (0 <= b < len(buttons) and bool(buttons[b])) or \
               (0 <= a < len(axes) and float(axes[a]) <= float(self.p["deadman_axis_threshold"]))

    def on_joy(self, t, buttons, axes=(), stamp=None):
        """A sensor_msgs/Joy message (stamp: its header stamp, s; an old stamp does not refresh the dead-man): dead-man,
        STOP and resume buttons. Returns 'stop' / 'resume' when this message latched / released the STOP, else None."""
        p = self.p
        if self.deadman_configured():
            slow = self._held("deadman_button", "deadman_axis", buttons, axes)
            fast = self._held("deadman_fast_button", "deadman_fast_axis", buttons, axes)
            was = self.deadman_state(t)
            self.deadman = (min(t, stamp) if stamp else t, slow or fast, fast and not slow)
            if self.deadman[1] and not was and self.deadman_state(t):
                self.deadman_presses += 1
        sb, rb = int(p["stop_button"]), int(p["resume_button"])
        if 0 <= sb < len(buttons) and buttons[sb]:
            self.resume_t0 = None
            return "stop" if self.set_stop(t, True, "joystick")[0] else None
        if 0 <= rb < len(buttons) and buttons[rb]:
            if self.resume_t0 is None:
                self.resume_t0 = t
            elif t - self.resume_t0 >= float(p["resume_hold_s"]) and self.stop["latched"]:
                self.resume_t0 = None
                return "resume" if self.set_stop(t, False, "joystick")[0] else None
        else:
            self.resume_t0 = None
        return None

    def set_stop(self, t, latched, source="service", resume=True):
        """Latch (True) or release (False) the autonomy STOP. Release carries `resume`: whether the route manager should
        resume the route it paused for this STOP. Returns (changed, message)."""
        latched = bool(latched)
        if latched == self.stop["latched"]:
            return False, "STOP already %s" % ("latched" if latched else "released")
        self.stop = {"latched": latched, "source": str(source), "t": t, "resume": bool(resume) and not latched}
        return True, "STOP %s (%s)" % ("latched" if latched else "released", source)

    def set_armed(self, t, armed):
        """Run-time arming (the node switches its output topic). Returns (ok, message)."""
        armed = bool(armed)
        if armed == self.armed:
            return True, "already %s" % ("armed" if armed else "disarmed")
        if armed:
            if not self.p["allow_arm"]:
                return False, "arming at run time is not allowed (launch with allow_arm / gui_arm)"
            if not (self.deadman_configured() or self.p["no_deadman"]):
                return False, "arming needs an autonomy dead-man (deadman_button / deadman_axis)"
            if self.stop["latched"]:
                return False, "STOP latched: release it first"
            if self.hb is not None and t - self.hb[0] <= self.p["heartbeat_timeout_s"] and self.hb[1]:
                return False, "a route is being driven: pause or cancel it first"
        self.armed = armed
        return True, "armed" if armed else "disarmed (dry run)"

    def deadman_state(self, t):
        if not self.deadman_configured():
            return None
        return bool(self.deadman is not None and self.deadman[1] and t - self.deadman[0] <= self.p["deadman_timeout_s"])

    def slow(self, t):
        """True while slow_speed is the limit: two dead-men configured and the fast one not held alone."""
        return self.fast_configured() and not (self.deadman_state(t) and self.deadman[2])

    def state(self, t):
        """Summary for the ~state topic (GUI, route manager)."""
        lim, reason = self.limit(t)
        return {"limit": lim, "reason": reason, "hold": reason in HOLD_REASONS, "out": list(self.out),
                "cmd_in": None if self.cmd is None or t - self.cmd[0] > self.p["cmd_timeout_s"] else
                [round(self.cmd[1], 3), round(self.cmd[2], 3)],
                "last_reason": self.reason, "armed": self.armed, "stop": dict(self.stop),
                "deadman": {"configured": self.deadman_configured(), "held": self.deadman_state(t),
                            "presses": self.deadman_presses, "two_speeds": self.fast_configured(),
                            "fast": bool(self.deadman_state(t)) and not self.slow(t)},
                "max_speed": self.p["max_speed"], "slow_speed": self.p["slow_speed"]}

    def on_estop(self, t, locked):
        self.estop = bool(locked)

    # ---------------------------------------------------------------- logic
    def limit(self, t):
        """(speed limit m/s, reason) at time t; 0 = stop."""
        p = self.p
        if self.stop["latched"]:
            return 0.0, "stop_latched"
        if self.estop:
            return 0.0, "e_stop"
        if self.joy_t is not None and t - self.joy_t <= p["joy_hold_s"]:
            return 0.0, "joystick"
        if self.deadman_configured() and not self.deadman_state(t):
            return 0.0, "deadman_released"
        if self.status is None or t - self.status[0] > p["status_timeout_s"]:
            return 0.0, "localization_stale"
        st = self.status[1]
        if st not in ("OK", "DEGRADED"):
            return 0.0, "localization_%s" % st.lower()
        if p["require_layer"] and (self.layer_t is None or t - self.layer_t > p["layer_timeout_s"]):
            return 0.0, "obstacle_layer_stale"
        v, reason = float(p["max_speed"]), "ok"
        if self.slow(t):
            v, reason = float(p["slow_speed"]), "slow_trigger"
        if p["require_heartbeat"]:
            if self.hb is None or t - self.hb[0] > p["heartbeat_timeout_s"]:
                return 0.0, "route_manager_stale"
            if not self.hb[1]:
                return 0.0, "route_manager_inactive"
            if self.hb[2] is not None and self.hb[2] < v:
                v, reason = max(self.hb[2], 0.0), "route_limit"
        if st == "DEGRADED" and p["degraded_speed"] < v:
            v, reason = p["degraded_speed"], "degraded"
        return v, reason

    def step(self, t):
        """Returns (publish, vx, wz, reason). publish False = stay silent (no fresh controller command)."""
        p = self.p
        if self.cmd is None or t - self.cmd[0] > p["cmd_timeout_s"]:
            if not self.silent:
                self.silent = True
                self.out, self.out_t = (0.0, 0.0), t
                self.reason = "cmd_timeout"
                return True, 0.0, 0.0, self.reason
            return False, 0.0, 0.0, "cmd_timeout"
        vlim, reason = self.limit(t)
        _, vx, wz = self.cmd
        if not (math.isfinite(vx) and math.isfinite(wz)):
            vx, wz, reason = 0.0, 0.0, "non_finite_cmd"
        k = 1.0
        if vx > vlim:
            k = vlim / vx if vx > 1e-9 else 0.0
        elif vx < -min(p["max_reverse"], vlim):
            k = min(p["max_reverse"], vlim) / -vx
        vx *= k
        wz *= k
        if vlim <= 0.0:
            vx, wz = 0.0, 0.0
        wmax = p["max_yaw_rate"]
        if abs(wz) > wmax:
            wz = math.copysign(wmax, wz)
        # acceleration limit on increases of |v| / |w|
        if self.out_t is not None and not self.silent:
            dt = max(t - self.out_t, 0.0)
            v0, w0 = self.out
            if abs(vx) > abs(v0) and (vx * v0 >= 0):
                dv = p["max_accel"] * dt
                if abs(vx) - abs(v0) > dv:
                    vx = math.copysign(abs(v0) + dv, vx)
            elif vx * v0 < 0:          # reversing: through zero first
                vx = 0.0
            if abs(wz) > abs(w0) and (wz * w0 >= 0):
                dw = p["max_yaw_accel"] * dt
                if abs(wz) - abs(w0) > dw:
                    wz = math.copysign(abs(w0) + dw, wz)
        else:
            dt = 0.1
            vx = math.copysign(min(abs(vx), p["max_accel"] * dt), vx)
            wz = math.copysign(min(abs(wz), p["max_yaw_accel"] * dt), wz)
        self.silent = False
        self.out, self.out_t = (vx, wz), t
        self.reason = reason
        return True, vx, wz, reason
