"""Control ownership of the navigation GUI (ROS-free; Python 3.8+): one browser «tiene el control» (send routes, arm,
modes, relocalize, edit marked points); the others only watch until they press «Tomar el control» (the previous one is
told). STOP is never subject to it (app.py lets every viewer send it).

A browser is identified by a random token it keeps in localStorage (sent as the X-Nav-Client header and in the
Socket.IO auth), so control survives page reloads and reconnections. The lease is free again when the owner has been
inactive (no command, no page activity ping) for `timeout_s`, or has had no connected page for `grace_s`. Requests
without a token (scripts, curl, the tests' REST calls) are not subject to it.

This coordinates operators; it is not access control (there is no authentication, docs/nav_gui.md).
"""
import threading


class ControlLease(object):
    def __init__(self, timeout_s=600.0, grace_s=60.0):
        self.timeout_s, self.grace_s = float(timeout_s), float(grace_s)
        self.lock = threading.Lock()
        self.owner = None              # {"token", "label", "since", "t_active"}
        self.sockets = {}              # sid -> token
        self.t_gone = {}               # token -> time its last socket disconnected
        self.prev = None               # the previous owner when someone took control: {"token", "label", "by", "t"}

    def _expired(self, now):
        o = self.owner
        if o is None:
            return True
        if now - o["t_active"] > self.timeout_s:
            return True
        if o["token"] not in self.sockets.values() and now - self.t_gone.get(o["token"], o["t_active"]) > self.grace_s:
            return True
        return False

    def state(self, now, token=None):
        """{owner label | None, mine, free, since} for a page."""
        with self.lock:
            free = self._expired(now)
            o = None if free else self.owner
            return {"owner": o["label"] if o else None, "mine": bool(o and token and o["token"] == token),
                    "free": free, "since": o["since"] if o else None,
                    "idle_s": round(now - o["t_active"], 0) if o else None, "timeout_s": self.timeout_s}

    def check(self, token, label, now):
        """A controlled command from `token`: (allowed, owner label). A free lease is taken implicitly by the first
        command; the owner's commands renew it."""
        if not token:
            return True, None
        with self.lock:
            if self._expired(now):
                self.owner = {"token": token, "label": label, "since": now, "t_active": now}
                return True, label
            if self.owner["token"] == token:
                self.owner["t_active"] = now
                self.owner["label"] = label or self.owner["label"]
                return True, label
            return False, self.owner["label"]

    def take(self, token, label, now):
        """«Tomar el control»: returns the previous owner's label (to tell them) or None."""
        if not token:
            return None
        with self.lock:
            prev = None if self._expired(now) or self.owner["token"] == token else dict(self.owner)
            self.owner = {"token": token, "label": label, "since": now, "t_active": now}
            if prev:
                self.prev = {"token": prev["token"], "label": prev["label"], "by": label, "t": now}
            return prev

    def release(self, token, now):
        with self.lock:
            if self.owner and self.owner["token"] == token:
                self.owner = None
                return True
            return False

    def touch(self, token, now):
        """Page activity of the owner (a tap / key, at most every few seconds) keeps the lease."""
        with self.lock:
            if self.owner and token and self.owner["token"] == token and not self._expired(now):
                self.owner["t_active"] = now
                return True
            return False

    def connect(self, sid, token, now):
        with self.lock:
            if token:
                self.sockets[sid] = token
                self.t_gone.pop(token, None)

    def disconnect(self, sid, now):
        with self.lock:
            tok = self.sockets.pop(sid, None)
            if tok and tok not in self.sockets.values():
                self.t_gone[tok] = now
            return tok

    def sids_of(self, token):
        with self.lock:
            return [s for s, t in self.sockets.items() if t == token]
