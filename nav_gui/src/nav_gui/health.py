"""Host and process health for the GUI's debug panel (ROS-free except the master's XML-RPC API; Python 3.8+).

CPU per ROS node: the node's pid from its XML-RPC getPid, utime + stime from /proc/<pid>/stat (the same helpers are
used by lidar_localization/tools/cpu_monitor.py, the CPU monitor of the evaluation runs). Disks: shutil.disk_usage.
"""
import os
import shutil
import time

try:
    from xmlrpc.client import ServerProxy
except ImportError:  # pragma: no cover
    from xmlrpclib import ServerProxy

CLK = os.sysconf("SC_CLK_TCK")
PAGE = os.sysconf("SC_PAGE_SIZE")


def proc_cpu(pid):
    """(utime + stime in s, rss MB) of a process (and its threads), or None."""
    try:
        with open("/proc/%d/stat" % pid) as f:
            parts = f.read().rsplit(")", 1)[1].split()
        return (int(parts[11]) + int(parts[12])) / float(CLK), int(parts[21]) * PAGE / 1e6
    except (OSError, IndexError, ValueError):
        return None


def node_pids(master, wanted=None, caller="/cpu_monitor"):
    """{node name: pid} of the nodes registered at the master (ServerProxy); only `wanted` if given."""
    out = {}
    try:
        _, _, state = master.getSystemState(caller)
    except Exception:
        return out
    names = set()
    for group in state:
        for _, nodes in group:
            names.update(nodes)
    for n in sorted(names):
        if wanted and n not in wanted:
            continue
        try:
            code, _, uri = master.lookupNode(caller, n)
            if code != 1:
                continue
            code, _, pid = ServerProxy(uri).getPid(caller)
            if code == 1:
                out[n] = int(pid)
        except Exception:
            continue
    return out


def host_cpu():
    """(busy jiffies, total jiffies) of the whole host from /proc/stat."""
    with open("/proc/stat") as f:
        v = [int(x) for x in f.readline().split()[1:]]
    idle = v[3] + (v[4] if len(v) > 4 else 0)
    return sum(v) - idle, sum(v)


class CpuSampler(object):
    """CPU (cores) per ROS node and of the host between two calls of sample(). The pid list is refreshed every
    refresh_s (XML-RPC to every node), the /proc reads are cheap."""

    def __init__(self, master_uri, wanted=None, refresh_s=30.0, caller="/nav_gui"):
        self.master = ServerProxy(master_uri) if master_uri else None
        self.wanted, self.refresh_s, self.caller = wanted, refresh_s, caller
        self.pids, self.t_pids = {}, -1e9
        self.last = {}
        self.last_host = None
        self.own = {"nav_gui (this)": os.getpid()}

    def sample(self, now=None):
        now = time.monotonic() if now is None else now
        if self.master is not None and now - self.t_pids >= self.refresh_s:
            self.pids = node_pids(self.master, self.wanted, self.caller)
            self.t_pids = now
        pids = dict(self.pids)
        pids.update({n: p for n, p in self.own.items() if p not in self.pids.values()})     # once, by its node name
        out = {}
        for n, pid in pids.items():
            r = proc_cpu(pid)
            if r is None:
                self.t_pids = -1e9                      # a node went away (respawn): refresh next time
                continue
            k = (n, pid)
            if k in self.last and now > self.last[k][0]:
                out[n] = {"cores": round((r[0] - self.last[k][1]) / (now - self.last[k][0]), 3), "rss_mb": round(r[1])}
            self.last[k] = (now, r[0])
        host = None
        try:
            b, t = host_cpu()
            if self.last_host is not None and t > self.last_host[1]:
                host = round((b - self.last_host[0]) / float(t - self.last_host[1]) * os.cpu_count(), 2)
            self.last_host = (b, t)
        except (OSError, ValueError):
            pass
        return {"nodes": dict(sorted(out.items(), key=lambda kv: -kv[1]["cores"])), "host_cores": host,
                "ncpu": os.cpu_count(), "load1": round(os.getloadavg()[0], 2)}


def disks(paths):
    """{label: {free_gb, total_gb, used_pct}} of the given {label: path} (missing paths are left out)."""
    out = {}
    for label, p in paths.items():
        try:
            u = shutil.disk_usage(p)
        except OSError:
            continue
        out[label] = {"free_gb": round(u.free / 1e9, 1), "total_gb": round(u.total / 1e9, 1),
                      "used_pct": round(100.0 * u.used / max(u.total, 1), 1), "path": p}
    return out
