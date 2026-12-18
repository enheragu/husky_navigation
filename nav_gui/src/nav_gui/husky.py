"""The Husky's own status (husky_msgs/HuskyStatus on /status, 1 Hz from husky_base on the robot) for the navigation GUI
(ROS-free parsing; Python 3.8+): battery, hardware e-stop / lockout, motor driver temperatures and faults.

husky_msgs is not needed: the GUI subscribes with rospy.AnyMsg and parses the serialized message here (its layout is
fixed: Header, uint32 uptime, 11 float64, uint16 capacity_estimate, float64 charge_estimate, 6 bool). HuskyStatusMsg is
a minimal genpy message with the same type / md5 so the simulator (nav_bringup/tools/nav_sim.py) can publish it.

charge_estimate does not measure the charge: it follows the voltage and is already 1.0 at 26 V (2026-12-04: 213 Wh taken
of 480 and still 1.0; husky_backport p24, D13). The GUI shows volts; the % only in «Detalles», marked as not reliable.

Thresholds (levels shown by the GUI):
- charge_estimate (the MCU's own estimate, 0..1): warn < 0.30, critical < 0.20 = Clearpath husky_base diagnostics
  (husky_robot, husky_base/src/husky_diagnostics.cpp: LOWPOWER_WARN 0.3, LOWPOWER_ERROR 0.2);
- battery voltage, 24 V sealed lead-acid pack: warn < 24.0 V, critical < 23.2 V. Lead-acid resting-voltage tables put
  12.0 V per 12 V block at about 25-30 % charge and 11.6 V near empty (under load the voltage sags a few tenths more,
  so these are on the safe side); Clearpath's own limits (UNDERVOLT_WARN 19 V, UNDERVOLT_ERROR 18 V) are the MCU's
  protection, far too late to plan the way back. Measured on 2026-11-30: 27.1 V (charge 1.0) at the start, 26.2 V
  after 30 min of driving, 25.2 V (0.61) at the end of the night outing;
- driver temperature warn >= 50 C, critical >= 60 C; motor temperature warn >= 65 C, critical >= 80 C (husky_base
  DRIVER_OVERTEMP_* / MOTOR_OVERTEMP_*; measured up to 33 C / 50 C while driving);
- flags: e_stop (the red mushroom on the robot: motors unpowered), lockout, current_limit = critical; timeout,
  ros_pause, no_battery = warning (husky_base SAFETY_ERROR / SAFETY_WARN groups).
"""
import struct

MD5 = "fd724379c53d89ec4629be3b235dc10d"          # husky_msgs/HuskyStatus (from the 2026-11-30 bags)
TYPE = "husky_msgs/HuskyStatus"
FLOATS = ("ros_control_loop_freq", "mcu_and_user_port_current", "left_driver_current", "right_driver_current",
          "battery_voltage", "left_driver_voltage", "right_driver_voltage", "left_driver_temp", "right_driver_temp",
          "left_motor_temp", "right_motor_temp")
FLAGS = ("timeout", "lockout", "e_stop", "ros_pause", "no_battery", "current_limit")
FLAG_ES = {"timeout": "sin órdenes recientes (timeout)", "lockout": "bloqueo de seguridad (lockout)",
           "e_stop": "seta de emergencia pulsada", "ros_pause": "pausa de ROS", "no_battery": "sin batería detectada",
           "current_limit": "límite de corriente de los motores"}
FLAG_LEVEL = {"lockout": "bad", "e_stop": "bad", "current_limit": "bad", "timeout": "warn", "ros_pause": "warn",
              "no_battery": "warn"}
LIMITS = {"charge_warn": 0.30, "charge_bad": 0.20, "volt_warn": 24.0, "volt_bad": 23.2,
          "driver_temp_warn": 50.0, "driver_temp_bad": 60.0, "motor_temp_warn": 65.0, "motor_temp_bad": 80.0}


def parse(buf):
    """Serialized husky_msgs/HuskyStatus (bytes) -> dict (stamp, uptime, the floats, capacity_estimate,
    charge_estimate, the flags as bools)."""
    b = bytes(buf)
    _seq, secs, nsecs, n = struct.unpack_from("<4I", b, 0)
    o = 16 + n
    d = {"stamp": secs + nsecs * 1e-9}
    d["uptime"], = struct.unpack_from("<I", b, o)
    o += 4
    for k, v in zip(FLOATS, struct.unpack_from("<11d", b, o)):
        d[k] = v
    o += 88
    d["capacity_estimate"], = struct.unpack_from("<H", b, o)
    o += 2
    d["charge_estimate"], = struct.unpack_from("<d", b, o)
    o += 8
    for k, v in zip(FLAGS, struct.unpack_from("<6B", b, o)):
        d[k] = bool(v)
    return d


def serialize(d, seq=0, stamp=0.0, frame_id=""):
    """dict (as parse() returns; missing values 0) -> serialized bytes (the simulator's publisher)."""
    fid = frame_id.encode()
    out = struct.pack("<4I", seq, int(stamp), int(round((stamp % 1) * 1e9)) % 1000000000, len(fid)) + fid
    out += struct.pack("<I", int(d.get("uptime", 0)))
    out += struct.pack("<11d", *[float(d.get(k, 0.0)) for k in FLOATS])
    out += struct.pack("<H", int(d.get("capacity_estimate", 0)))
    out += struct.pack("<d", float(d.get("charge_estimate", 0.0)))
    out += struct.pack("<6B", *[1 if d.get(k) else 0 for k in FLAGS])
    return out


def _worst(a, b):
    order = ("ok", "warn", "bad")
    return a if order.index(a) >= order.index(b) else b


def summary(d, limits=None):
    """GUI payload of a status dict: battery (volts, charge, level ok | warn | bad, text), e_stop, lockout, the flags
    set (Spanish), temperatures with their level, overall level and the Spanish fault lines (Detalles)."""
    L = dict(LIMITS, **(limits or {}))
    v, ch = d.get("battery_voltage"), d.get("charge_estimate")
    lvl = "ok"
    if ch is not None and 0.0 <= ch <= 1.0 and ch > 0:
        lvl = "bad" if ch < L["charge_bad"] else "warn" if ch < L["charge_warn"] else lvl
    if v is not None and v > 1.0:
        lvl = _worst(lvl, "bad" if v < L["volt_bad"] else "warn" if v < L["volt_warn"] else "ok")
    faults = []
    worst = "ok"
    for k in FLAGS:
        if d.get(k):
            faults.append({"level": FLAG_LEVEL[k], "text": FLAG_ES[k], "code": k})
            worst = _worst(worst, FLAG_LEVEL[k])
    td = max(d.get("left_driver_temp") or 0.0, d.get("right_driver_temp") or 0.0)
    tm = max(d.get("left_motor_temp") or 0.0, d.get("right_motor_temp") or 0.0)
    tl = "bad" if td >= L["driver_temp_bad"] or tm >= L["motor_temp_bad"] else \
        "warn" if td >= L["driver_temp_warn"] or tm >= L["motor_temp_warn"] else "ok"
    if tl != "ok":
        faults.append({"level": tl, "code": "temp", "text": "temperatura alta: drivers %.0f °C, motores %.0f °C" % (
            td, tm)})
    if lvl != "ok":
        faults.append({"level": lvl, "code": "battery", "text": "batería %s: %.1f V" % (
            "crítica" if lvl == "bad" else "baja", v or 0.0)})
    worst = _worst(_worst(worst, tl), lvl)
    return {"v": None if v is None else round(v, 2), "charge": None if ch is None else round(ch, 2),
            "battery": lvl, "e_stop": bool(d.get("e_stop")), "lockout": bool(d.get("lockout")),
            "driver_temp": round(td, 1), "motor_temp": round(tm, 1), "temp": tl,
            "currents": [round(d.get(k) or 0.0, 2) for k in ("left_driver_current", "right_driver_current",
                                                              "mcu_and_user_port_current")],
            "faults": faults, "level": worst}


try:                                     # the simulator's publisher (rospy / genpy available)
    import genpy

    class HuskyStatusMsg(genpy.Message):
        """Minimal genpy message with husky_msgs/HuskyStatus's type and md5 (fields as a dict in .d)."""
        _md5sum = MD5
        _type = TYPE
        _has_header = False          # the header is serialized here (rospy must not touch .header)
        _full_text = ""
        __slots__ = ["d", "seq", "stamp", "frame_id"]
        _slot_types = ["dict", "uint32", "float64", "string"]

        def __init__(self, d=None, seq=0, stamp=0.0, frame_id=""):
            self.d, self.seq, self.stamp, self.frame_id = dict(d or {}), seq, stamp, frame_id

        def serialize(self, buff):
            buff.write(serialize(self.d, self.seq, self.stamp, self.frame_id))

        def deserialize(self, s):
            self.d = parse(s)
            return self
except ImportError:                      # pragma: no cover
    HuskyStatusMsg = None
