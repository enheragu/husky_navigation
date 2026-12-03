#!/usr/bin/env python3
"""DEV: the resource policy of the PC test tools (deploy/predeploy_check.sh, nav_bringup/tools/sim_nightly.sh).

The PC is shared with GPU trainings: our tests must take only what is left over, in a bounded and measured way.
  - every process at nice 19 and ionice best-effort 7, pinned to MAX_CPUS logical CPUs (default 4: two whole physical
    cores, both hyper-threads, so at most two cores' worth of trainings share a core with us); parallel jobs
    <= MAX_CPUS. Several of our jobs at once share the same CPUs (our total stays MAX_CPUS) unless NAV_CPUS says
    otherwise;
  - the job's whole process tree (descendants + every process carrying the job's NAV_RESJOB environment mark, so
    re-parented orphans count too) is sampled: CPU cores and summed RSS every RES_PERIOD_S (10 s) -> resources.tsv;
    mean / peak cores and peak RSS -> a JSON summary;
  - if the summed RSS exceeds MAX_RAM_GB (default 8; checked every 2 s) the tree is stopped (SIGINT, SIGTERM,
    SIGKILL) with a clear message: there is no root and cgroup v1 has no delegation here, so the cap is self-enforced.

  resguard.py cpus                    # the CPU list of the policy (e.g. 6,7,14,15)
  resguard.py apply <pid>             # put a process (the calling shell: $$) under the policy; children inherit it
  resguard.py watch --pid P --label L --tsv F --json F    # sample P's tree until it ends (RAM cap enforced)
  resguard.py run --label L --tsv F --json F -- cmd ...   # apply + run cmd + watch it; exit code: cmd's, 86 = RAM cap
  resguard.py summary F.tsv [--label L]                   # mean / peak cores, peak RSS of a resources.tsv (JSON)
  eval "$(python3 resguard.py shell)"                     # bash: defines res_policy / res_guard (see SHELL below)

Environment: MAX_CPUS (4), MAX_RAM_GB (8), NAV_CPUS (explicit CPU list, e.g. "4,5,12,13"; overrides the choice),
RES_PERIOD_S (10). Standard library only (system python3, any version >= 3.6).
"""
import argparse
import ctypes
import json
import os
import signal
import subprocess
import sys
import time

RAM_ABORT_EXIT = 86
SHELL = r'''RESGUARD_PY=%(me)s
res_policy() { python3 "$RESGUARD_PY" apply $$; }   # this shell (and so everything it starts) under the policy
# res_guard <label> <resources.tsv> <label.json> <command or shell function...>: runs it in a subshell sampled by
# resguard watch (its processes carry NAV_RESJOB); exit code: the command's, or 86 when the RAM cap stopped it
res_guard() {
    local label=$1 tsv=$2 json=$3; shift 3
    local mark="$label.$$.$RANDOM" rc w
    ( export NAV_RESJOB=$mark; "$@" ) &
    local pid=$!
    python3 "$RESGUARD_PY" watch --pid $pid --mark "$mark" --label "$label" --tsv "$tsv" --json "$json" >/dev/null &
    w=$!
    wait $pid; rc=$?
    wait $w; [ $? -eq 86 ] && rc=86
    return $rc
}
'''
CLK = os.sysconf("SC_CLK_TCK")
PAGE = os.sysconf("SC_PAGE_SIZE")


def max_cpus():
    return max(1, int(os.environ.get("MAX_CPUS", "4")))


def max_ram_gb():
    return float(os.environ.get("MAX_RAM_GB", "8"))


def parse_list(s):
    out = []
    for part in s.split(","):
        if "-" in part:
            a, b = part.split("-")
            out += list(range(int(a), int(b) + 1))
        elif part.strip():
            out.append(int(part))
    return out


def policy_cpus():
    """NAV_CPUS, else MAX_CPUS logical CPUs as whole physical cores (both siblings), highest core ids first."""
    allowed = sorted(os.sched_getaffinity(0))
    if os.environ.get("NAV_CPUS"):
        return [c for c in parse_list(os.environ["NAV_CPUS"]) if c in allowed] or allowed
    n = min(max_cpus(), len(allowed))
    groups, seen = [], set()
    for c in reversed(allowed):
        if c in seen:
            continue
        try:
            with open("/sys/devices/system/cpu/cpu%d/topology/thread_siblings_list" % c) as f:
                sib = [s for s in parse_list(f.read().strip()) if s in allowed]
        except (IOError, ValueError):
            sib = [c]
        seen.update(sib)
        groups.append(sorted(sib))
    out = []
    for g in groups:
        for c in g:
            if len(out) < n:
                out.append(c)
    return sorted(out)


def apply(pid):
    """nice 19, ionice best-effort 7, CPU affinity (raising niceness / lowering IO priority needs no root)."""
    cpus = policy_cpus()
    try:
        os.setpriority(os.PRIO_PROCESS, pid, 19)
    except OSError as e:
        sys.stderr.write("resguard: nice failed: %s\n" % e)
    subprocess.call(["ionice", "-c2", "-n7", "-p", str(pid)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    os.sched_setaffinity(pid, cpus)
    return cpus


def describe(cpus):
    return "resource policy: nice 19, ionice best-effort 7, CPUs %s (%d of %d), RAM cap %g GB" % (
        ",".join(map(str, cpus)), len(cpus), os.cpu_count(), max_ram_gb())


# ------------------------------------------------------------------------------------------------ process tree
def read_procs():
    """{pid: (ppid, starttime, cpu ticks, rss bytes)} of every visible process."""
    out = {}
    for name in os.listdir("/proc"):
        if not name.isdigit():
            continue
        try:
            with open("/proc/%s/stat" % name) as f:
                s = f.read()
        except (IOError, OSError):
            continue
        r = s.rfind(")")
        f = s[r + 2:].split()
        # fields after "pid (comm)": state ppid ... utime(14) stime(15) ... starttime(22) vsize(23) rss(24)
        out[int(name)] = (int(f[1]), int(f[19]), int(f[11]) + int(f[12]), int(f[21]) * PAGE)
    return out


class Tree(object):
    def __init__(self, root, mark):
        self.root, self.mark, self.marked = root, mark, {}

    def _is_marked(self, pid, start):
        key = (pid, start)
        if key not in self.marked:
            ok = False
            if self.mark:
                try:
                    with open("/proc/%d/environ" % pid, "rb") as f:
                        ok = ("NAV_RESJOB=%s" % self.mark).encode() in f.read().split(b"\0")
                except (IOError, OSError):
                    pass
            self.marked[key] = ok
        return self.marked[key]

    def members(self, procs):
        kids = {}
        for p, q in procs.items():
            kids.setdefault(q[0], []).append(p)
        out, todo = set(), [self.root] if self.root in procs else []
        while todo:
            p = todo.pop()
            if p in out:
                continue
            out.add(p)
            todo += kids.get(p, [])
        me = os.getpid()
        for p, q in procs.items():
            if p not in out and p != me and self._is_marked(p, q[1]):
                out.add(p)
                todo = kids.get(p, [])
                while todo:
                    c = todo.pop()
                    if c not in out:
                        out.add(c)
                        todo += kids.get(c, [])
        out.discard(me)
        return out


class Child(object):
    """The command we started (run): its exit status, collected also when reaping re-parented orphans."""

    def __init__(self, pid=None):
        self.pid, self.status = pid, None

    def reap(self):
        if self.pid is None:
            return
        try:
            while True:
                pid, st = os.waitpid(-1, os.WNOHANG)
                if pid == 0:
                    return
                if pid == self.pid:
                    self.status = st
        except ChildProcessError:
            if self.status is None:
                self.status = 0

    @property
    def done(self):
        return self.pid is None or self.status is not None


def kill_tree(tree, child):
    for sig, wait in ((signal.SIGINT, 20.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
        pids = tree.members(read_procs())
        if not pids:
            return
        for p in pids:
            try:
                os.kill(p, sig)
            except OSError:
                pass
        t0 = time.time()
        while time.time() - t0 < wait:
            child.reap()
            if not tree.members(read_procs()):
                return
            time.sleep(0.5)


# ------------------------------------------------------------------------------------------------ watch
TSV_HEADER = "time\tlabel\telapsed_s\tdt_s\tprocs\tcores\trss_gb\tload1\n"


def watch(root, label, tsv, out_json, mark=None, child=None):
    """Samples root's tree until it is gone (RAM cap enforced); returns the summary dict. `child`: the Child we
    started (run), else root is someone else's process (watch)."""
    child = child or Child()
    period = float(os.environ.get("RES_PERIOD_S", "10"))
    cap = max_ram_gb()
    tree = Tree(root, mark)
    t_start = t_row = time.time()
    prev, first = {}, True
    row_ticks, row_rss, row_procs = 0, 0.0, 0
    samples, peak_cores, peak_rss = [], 0.0, 0.0
    aborted, root_gone = None, None
    if tsv and not os.path.exists(tsv):
        with open(tsv, "w") as f:
            f.write(TSV_HEADER)
    stop = {"sig": None}

    def on_signal(sig, _frame):
        stop["sig"] = sig
    for s in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(s, on_signal)
    while True:
        child.reap()
        procs = read_procs()
        mem = tree.members(procs)
        cur = {}
        for p in mem:
            key = (p, procs[p][1])
            cur[key] = procs[p][2]
            if key in prev:
                row_ticks += cur[key] - prev[key]
            elif not first:
                row_ticks += cur[key]              # started since the last scan: all its time is in this window
        prev, first = cur, False
        rss = sum(procs[p][3] for p in mem) / 1e9
        row_rss, row_procs = max(row_rss, rss), max(row_procs, len(mem))
        now = time.time()
        if rss > cap and aborted is None:
            aborted = "process tree RSS %.1f GB > MAX_RAM_GB %g" % (rss, cap)
            sys.stderr.write("RESOURCE GUARD: %s: %s; stopping it (SIGINT, then SIGTERM / SIGKILL)\n" % (label, aborted))
            sys.stderr.flush()
            kill_tree(tree, child)
        if stop["sig"] is not None and aborted is None:
            aborted = "stopped by signal %d" % stop["sig"]
            kill_tree(tree, child)
        gone = child.done if child.pid is not None else root not in procs
        if now - t_row >= period or (gone and not mem) or aborted:
            dt = max(now - t_row, 1e-3)
            cores = row_ticks / float(CLK) / dt
            with open("/proc/loadavg") as f:
                load1 = float(f.read().split()[0])
            samples.append((dt, cores, row_rss))
            peak_cores, peak_rss = max(peak_cores, cores), max(peak_rss, row_rss)
            if tsv:
                with open(tsv, "a") as f:
                    f.write("%s\t%s\t%.0f\t%.1f\t%d\t%.2f\t%.2f\t%.1f\n" % (
                        time.strftime("%Y-%m-%dT%H:%M:%S"), label, now - t_start, dt, row_procs, cores, row_rss, load1))
            t_row, row_ticks, row_rss, row_procs = now, 0, 0.0, 0
        if gone:
            if not mem:
                break
            # the job's root has ended: its remaining processes (orphans, marked) get 20 s, then are stopped (ours)
            root_gone = root_gone or now
            if now - root_gone > 20.0:
                sys.stderr.write("resguard: %s: %d leftover process(es) of the job stopped\n" % (label, len(mem)))
                kill_tree(tree, child)
                break
        time.sleep(2.0)
    child.reap()
    wall = time.time() - t_start
    tot = sum(s[0] for s in samples) or 1.0
    summ = {"label": label, "cpus": sorted(os.sched_getaffinity(0)), "max_ram_gb": cap, "wall_s": round(wall, 1),
            "mean_cores": round(sum(s[0] * s[1] for s in samples) / tot, 2), "peak_cores": round(peak_cores, 2),
            "peak_rss_gb": round(peak_rss, 2), "cpu_core_h": round(sum(s[0] * s[1] for s in samples) / 3600.0, 3),
            "aborted": aborted}
    if out_json:
        with open(out_json, "w") as f:
            json.dump(summ, f, indent=1)
    return summ


def exit_code(status):
    if status is None:
        return 1
    if os.WIFEXITED(status):
        return os.WEXITSTATUS(status)
    if os.WIFSIGNALED(status):
        return 128 + os.WTERMSIG(status)
    return 1


def ram_aborted(summ):
    return (summ.get("aborted") or "").startswith("process tree RSS")


def run(label, tsv, out_json, cmd):
    cpus = apply(os.getpid())
    sys.stderr.write("%s: %s\n" % (label, describe(cpus)))
    try:
        ctypes.CDLL(None, use_errno=True).prctl(36, 1, 0, 0, 0)    # PR_SET_CHILD_SUBREAPER: orphans stay in our tree
    except (OSError, AttributeError):
        pass
    mark = "%s.%d.%d" % (label, os.getpid(), int(time.time()))
    env = dict(os.environ, NAV_RESJOB=mark, NAV_RESGUARD="1")
    pid = os.fork()
    if pid == 0:
        try:
            os.execvpe(cmd[0], cmd, env)
        finally:
            os._exit(127)
    child = Child(pid)
    summ = watch(pid, label, tsv, out_json, mark=mark, child=child)
    return RAM_ABORT_EXIT if ram_aborted(summ) else exit_code(child.status)


def summary(tsv, label=None):
    rows = []
    with open(tsv) as f:
        next(f, None)
        for line in f:
            q = line.rstrip("\n").split("\t")
            if len(q) >= 8 and (label is None or q[1] == label):
                rows.append((float(q[3]), float(q[5]), float(q[6]), float(q[7])))
    tot = sum(r[0] for r in rows) or 1.0
    return {"samples": len(rows), "sampled_s": round(sum(r[0] for r in rows), 0),
            "mean_cores": round(sum(r[0] * r[1] for r in rows) / tot, 2),
            "peak_cores": round(max([r[1] for r in rows] or [0.0]), 2),
            "peak_rss_gb": round(max([r[2] for r in rows] or [0.0]), 2),
            "cpu_core_h": round(sum(r[0] * r[1] for r in rows) / 3600.0, 3),
            "mean_load1": round(sum(r[0] * r[3] for r in rows) / tot, 1)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sp = ap.add_subparsers(dest="cmd")
    sp.add_parser("cpus")
    sp.add_parser("shell")
    a_ = sp.add_parser("apply")
    a_.add_argument("pid", type=int)
    for name in ("watch", "run"):
        w = sp.add_parser(name)
        if name == "watch":
            w.add_argument("--pid", type=int, required=True)
            w.add_argument("--mark", help="NAV_RESJOB value marking the job's processes")
        w.add_argument("--label", default="job")
        w.add_argument("--tsv")
        w.add_argument("--json")
        if name == "run":
            w.add_argument("command", nargs=argparse.REMAINDER)
    s = sp.add_parser("summary")
    s.add_argument("tsv")
    s.add_argument("--label")
    a = ap.parse_args(argv)
    if a.cmd == "cpus":
        print(",".join(map(str, policy_cpus())))
    elif a.cmd == "shell":
        print(SHELL % {"me": os.path.abspath(__file__)})
    elif a.cmd == "apply":
        print(describe(apply(a.pid)))
    elif a.cmd == "watch":
        summ = watch(a.pid, a.label, a.tsv, a.json, mark=a.mark)
        print(json.dumps(summ))
        return RAM_ABORT_EXIT if ram_aborted(summ) else 0
    elif a.cmd == "run":
        cmd = a.command[1:] if a.command[:1] == ["--"] else a.command
        if not cmd:
            ap.error("run: no command")
        return run(a.label, a.tsv, a.json, cmd)
    elif a.cmd == "summary":
        print(json.dumps(summary(a.tsv, a.label)))
    else:
        ap.print_help()
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
