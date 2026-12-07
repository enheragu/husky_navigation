"""Start / stop of the robot stack (robot.launch) from the GUI (ROS-free; Python 3.8+).

Back ends (~mode_control):
  systemd  (the robot's nav_gui.service): the units slam (mode:=localize) and autonomy (mode:=autonomy, on top of it),
           the same ones as in the web manager, with `sudo -n systemctl restart|stop <unit>.service` (husky_manager's
           sudoers rules) and their state from `systemctl is-active`. Modes: localize = slam, nav = slam + autonomy;
           going from nav to localize stops only the autonomy, so the localization is kept.
  process  (default, no sudo; modes record | localize | nav): the GUI starts `roslaunch husky_nav_robot robot.launch mode:=<m> <args>` itself, in
           its own session (setsid), log in log_dir; stop = SIGINT to its process group (map_session_logger closes its
           session cleanly), SIGTERM / SIGKILL after a timeout. A robot.launch started elsewhere (a terminal, an
           earlier GUI) is found in /proc and shown; the GUI stops it only if it runs as the same user.
  none     display only (simulation, bag replays).
The GUI never adds `armed:=true`: arming is the velocity gate's run-time switch (allow_arm), not a launch argument.
"""
import os
import signal
import subprocess
import time

MODES = ("record", "localize", "nav")
UNIT_MODES = ("localize", "nav")          # systemd: the SLAM always records its map session
SLAM, AUTONOMY = "slam.service", "autonomy.service"


def parse_launch(cmdline):
    """{'mode': ..., 'args': {k: v}} of a robot.launch command line (list), or None if it is not one."""
    if not any(a.endswith("robot.launch") for a in cmdline) or not any("roslaunch" in a for a in cmdline[:3]):
        return None
    args = {}
    for a in cmdline:
        if ":=" in a and not a.startswith("__"):
            k, v = a.split(":=", 1)
            args[k] = v
    return {"mode": args.get("mode", "record"), "args": args}


def find_robot_launch(proc="/proc"):
    """[(pid, uid, parsed)] of the running `roslaunch ... robot.launch` processes."""
    out = []
    for d in os.listdir(proc):
        if not d.isdigit():
            continue
        try:
            with open(os.path.join(proc, d, "cmdline"), "rb") as f:
                cmd = [c.decode("utf-8", "replace") for c in f.read().split(b"\0") if c]
            uid = os.stat(os.path.join(proc, d)).st_uid
        except OSError:
            continue
        if not cmd or "roslaunch" not in " ".join(cmd[:3]) or "husky_nav_robot" not in " ".join(cmd):
            continue
        p = parse_launch(cmd)
        if p is not None:
            out.append((int(d), uid, p))
    return out


class ModeControl(object):
    def __init__(self, backend="process", launch=("roslaunch", "husky_nav_robot", "robot.launch"), log_dir=None,
                 mode_args=None, stop_timeout_s=25.0, proc="/proc", run=subprocess.run):
        if backend not in ("process", "systemd", "none"):
            raise ValueError("mode control backend must be process, systemd or none")
        self.backend, self.launch, self.log_dir = backend, list(launch), log_dir
        self.mode_args = dict(mode_args or {})        # mode -> extra arguments, e.g. {"nav": "allow_arm:=true"}
        self.stop_timeout_s, self.proc, self.run = stop_timeout_s, proc, run
        self.modes = UNIT_MODES if backend == "systemd" else MODES
        self.child = None                             # subprocess.Popen started by this GUI
        self.started = None
        self.last_msg = ""

    # ------------------------------------------------------------------ state
    def status(self):
        st = {"backend": self.backend, "running": False, "mode": None, "pid": None, "owner": None, "args": {},
              "message": self.last_msg, "modes": list(self.modes)}
        if self.backend == "none":
            return st
        if self.backend == "systemd":
            slam, autonomy = self._active()
            if slam or autonomy:
                st.update(running=True, mode="nav" if autonomy else "localize", owner="systemd")
            return st
        if self.child is not None and self.child.poll() is not None:
            self.last_msg = "robot.launch terminó (código %s)" % self.child.returncode
            st["message"] = self.last_msg
            self.child = None
        found = find_robot_launch(self.proc)
        if found:
            pid, uid, p = found[0]
            own = self.child is not None and self.child.pid == pid
            st.update(running=True, mode=p["mode"], pid=pid, args=p["args"],
                      owner="gui" if own else ("external" if uid == os.getuid() else "external (otro usuario)"),
                      since=self.started if own else None, count=len(found))
        return st

    # ------------------------------------------------------------------ actions
    def start(self, mode, extra=""):
        if mode not in self.modes:
            return False, "modo desconocido: %s" % mode
        if self.backend == "none":
            return False, "control de modos desactivado en este backend"
        if self.backend == "systemd":
            slam, autonomy = self._active()
            if mode == "nav":                             # autonomy.service starts slam.service if it is not running
                todo = [] if slam and autonomy else [("restart", AUTONOMY)]
            else:
                todo = ([("stop", AUTONOMY)] if autonomy else []) + ([] if slam else [("restart", SLAM)])
            return self._apply(todo)
        cur = self.status()
        if cur["running"]:
            if cur["mode"] == mode:
                return True, "robot.launch ya está en mode:=%s" % mode
            ok, msg = self.stop()
            if not ok:
                return False, msg
        args = ["mode:=%s" % mode] + (self.mode_args.get(mode, "") + " " + (extra or "")).split()
        args = [a for a in args if ":=" in a and not a.startswith("armed:=")]
        log = subprocess.DEVNULL
        path = None
        if self.log_dir:
            os.makedirs(self.log_dir, exist_ok=True)
            path = os.path.join(self.log_dir, "robot_launch_%s_%s.log" % (mode, time.strftime("%Y%m%d_%H%M%S")))
            log = open(path, "w")
        try:
            self.child = subprocess.Popen(self.launch + args, stdout=log, stderr=subprocess.STDOUT,
                                          stdin=subprocess.DEVNULL, start_new_session=True)
        except OSError as e:
            self.last_msg = "no se pudo lanzar robot.launch: %s" % e
            return False, self.last_msg
        finally:
            if log is not subprocess.DEVNULL:
                log.close()
        self.started = time.time()
        self.last_msg = "robot.launch %s lanzado (pid %d%s)" % (" ".join(args), self.child.pid,
                                                                ", log %s" % path if path else "")
        return True, self.last_msg

    def stop(self):
        if self.backend == "none":
            return False, "control de modos desactivado en este backend"
        if self.backend == "systemd":
            return self._apply([("stop", AUTONOMY), ("stop", SLAM)])
        found = find_robot_launch(self.proc)
        if not found:
            self.child = None
            return True, "robot.launch no estaba en marcha"
        msgs = []
        for pid, uid, _ in found:
            if uid != os.getuid():
                msgs.append("pid %d es de otro usuario: no se puede parar desde aquí" % pid)
                continue
            msgs.append(self._terminate(pid))
        self.child = None
        self.last_msg = "; ".join(msgs)
        return all("parado" in m for m in msgs), self.last_msg

    def _terminate(self, pid):
        try:
            pgid = os.getpgid(pid)
        except OSError:
            return "pid %d ya parado" % pid
        own = os.getpgid(0)

        def send(sig):
            try:
                if pgid != own and pgid == pid:
                    os.killpg(pgid, sig)          # roslaunch leads its own group (started by us or a shell job)
                else:
                    os.kill(pid, sig)             # roslaunch forwards SIGINT to its nodes
            except OSError:
                pass
        for sig, wait in ((signal.SIGINT, self.stop_timeout_s), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
            send(sig)
            end = time.time() + wait
            while time.time() < end:
                if self.child is not None and self.child.pid == pid:
                    self.child.poll()
                if not os.path.exists(os.path.join(self.proc, str(pid))) or _zombie(self.proc, pid):
                    return "pid %d parado (%s)" % (pid, signal.Signals(sig).name)
                time.sleep(0.2)
        return "pid %d no se para" % pid

    def _active(self):
        """(slam, autonomy): are the units active (or starting)?"""
        out = self._systemctl("is-active", SLAM, AUTONOMY)[1].split()
        return tuple(s in ("active", "activating") for s in out) if len(out) == 2 else (False, False)

    def _apply(self, todo):
        """Run the (action, unit) list in order, up to the first failure."""
        for action, unit in todo:
            ok, out = self._systemctl(action, unit, sudo=True)
            if not ok:
                self.last_msg = "%s %s: %s" % (action, unit, out or "error")
                return False, self.last_msg
        self.last_msg = ", ".join("%s %s" % t for t in todo) or "ya estaba en marcha"
        return True, self.last_msg

    def _systemctl(self, action, *units, sudo=False):
        cmd = (["sudo", "-n"] if sudo else []) + ["systemctl", action] + list(units)
        try:
            r = self.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60,
                               universal_newlines=True)
        except (OSError, subprocess.TimeoutExpired) as e:
            return False, str(e)
        return r.returncode == 0, r.stdout.strip()


def _zombie(proc, pid):
    try:
        with open(os.path.join(proc, str(pid), "stat")) as f:
            return f.read().rsplit(")", 1)[1].split()[0] == "Z"
    except (OSError, IndexError):
        return True
