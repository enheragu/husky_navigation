"""Session storage format `map_session/1`: append-only, crash-safe writer and the reader shared with the builder.

Layout of one session folder (one robot run):
  session.yaml      metadata; written atomically at start, rewritten atomically at close (closed: true + stats)
  keyframes.csv     commit log / index, one line per keyframe. A keyframe exists iff its line exists: a line is
                    appended only after its record was fsynced. A partial last line (crash) is ignored.
  scans/chunk_NNNNNN.bin
                    append-only keyframe records: header (magic, kf_id, payload length, stamp, crc32) + payload.
                    The payload is a small JSON table of contents + one compressed stream with the arrays (lzma by default, or zlib).
                    A torn or corrupt record is detected by length/CRC and skipped by the reader.
  gnss.csv          every GNSS fix (append-only)
  odom.csv          the odometry stream, decimated (append-only)

Python 3.8+, numpy and PyYAML only (no ROS).
"""
import csv
import io
import json
import lzma
import math
import os
import struct
import time
import zlib

import numpy as np
import yaml

from .geometry import Trajectory, pose_matrix

FORMAT = "map_session/1"
RECORD_MAGIC = b"KFR1"
RECORD_HEADER = struct.Struct("<4sIIdI")  # magic, kf_id, payload_len, stamp, crc32(payload)

KEYFRAME_COLUMNS = [
    "kf_id", "stamp", "reason", "chunk", "offset", "nbytes", "n_points", "n_scan_points",
    "x", "y", "z", "qx", "qy", "qz", "qw", "path_m",
    "acc_x", "acc_y", "acc_z",
    "gnss_dt", "gnss_status", "gnss_service", "lat", "lon", "alt", "gnss_var_e", "gnss_var_n", "gnss_var_u", "gnss_cov_type",
    "wheel_x", "wheel_y", "wheel_yaw",
]
GNSS_COLUMNS = ["stamp", "recv_stamp", "status", "service", "lat", "lon", "alt", "cov_type"] + ["c%d" % i for i in range(9)]
ODOM_COLUMNS = ["stamp", "x", "y", "z", "qx", "qy", "qz", "qw"]
AUX_MAGIC = b"AUX1"
AUX_COLUMNS = ["rec_id", "kf_id", "stamp", "offset", "nbytes", "n"]
_INT_COLUMNS = {"kf_id", "chunk", "offset", "nbytes", "n_points", "n_scan_points", "gnss_status", "gnss_service",
                "gnss_cov_type", "status", "service", "cov_type", "rec_id", "n"}
_STR_COLUMNS = {"reason"}


# ----------------------------------------------------------------------------------------------- records
def _shuffle(a):
    """Byte planes of a multi-byte array (all low bytes, then all high bytes...): compresses much better."""
    b = np.ascontiguousarray(a).view(np.uint8).reshape(-1, a.dtype.itemsize)
    return b.T.tobytes()


def _unshuffle(raw, dtype, count):
    b = np.frombuffer(raw, dtype=np.uint8, count=count * dtype.itemsize).reshape(dtype.itemsize, count)
    return np.ascontiguousarray(b.T).view(dtype).reshape(count)


def encode_arrays(arrays, codec="lzma"):
    """dict name -> ndarray -> bytes: uint32 header length + JSON header + one compressed stream (codec lzma|zlib)
    of the byte-shuffled arrays."""
    toc = []
    blobs = []
    for n, a in arrays.items():
        a = np.ascontiguousarray(a)
        toc.append([n, a.dtype.str, list(a.shape)])
        blobs.append(_shuffle(a) if a.dtype.itemsize > 1 else a.tobytes())
    raw = b"".join(blobs)
    if codec == "lzma":
        body = lzma.compress(raw, preset=6)
    elif codec == "zlib":
        body = zlib.compress(raw, 6)
    else:
        raise ValueError("unknown codec %s" % codec)
    head = json.dumps({"codec": codec, "shuffle": True, "arrays": toc}, separators=(",", ":")).encode()
    return struct.pack("<I", len(head)) + head + body


def decode_arrays(payload):
    (hl,) = struct.unpack_from("<I", payload, 0)
    head = json.loads(payload[4:4 + hl].decode())
    body = payload[4 + hl:]
    raw = lzma.decompress(body) if head["codec"] == "lzma" else zlib.decompress(body)
    out, off = {}, 0
    for name, dt, shape in head["arrays"]:
        dt = np.dtype(dt)
        count = int(np.prod(shape))
        nbytes = count * dt.itemsize
        chunk = raw[off:off + nbytes]
        if dt.itemsize > 1 and head.get("shuffle"):
            a = _unshuffle(chunk, dt, count)
        else:
            a = np.frombuffer(chunk, dtype=dt, count=count)
        out[name] = a.reshape(shape)
        off += nbytes
    return out


def pack_record(kf_id, stamp, payload, magic=RECORD_MAGIC):
    return RECORD_HEADER.pack(magic, int(kf_id), len(payload), float(stamp), zlib.crc32(payload) & 0xFFFFFFFF) + payload


def read_record(f, offset=None, magic_expected=RECORD_MAGIC):
    """Read one record at offset (or the current position). Returns (kf_id, stamp, payload) or None if torn/corrupt."""
    if offset is not None:
        f.seek(offset)
    h = f.read(RECORD_HEADER.size)
    if len(h) < RECORD_HEADER.size:
        return None
    magic, kf_id, n, stamp, crc = RECORD_HEADER.unpack(h)
    if magic != magic_expected:
        return None
    payload = f.read(n)
    if len(payload) < n or (zlib.crc32(payload) & 0xFFFFFFFF) != crc:
        return None
    return kf_id, stamp, payload


# ----------------------------------------------------------------------------------------------- points
def encode_points(xyz, attrs, field_types, xyz_scale):
    """Quantise a reduced scan for storage: xyz -> int16 planar (3, N) in units of xyz_scale; attrs clipped to their dtype."""
    q = np.round(np.asarray(xyz, dtype=np.float64) / xyz_scale)
    keep = np.all(np.abs(q) <= 32767, axis=1)
    out = {"xyz": q[keep].T.astype(np.int16)}
    for name, dt in field_types.items():
        if name not in attrs:
            continue
        info = np.iinfo(np.dtype(dt))
        out[name] = np.clip(np.round(np.asarray(attrs[name], dtype=np.float64)[keep]), info.min, info.max).astype(dt)
    return out


def decode_points(arrays, xyz_scale):
    """Inverse of encode_points: returns xyz float32 (N, 3) and a dict of attribute arrays."""
    xyz = arrays["xyz"].T.astype(np.float32) * np.float32(xyz_scale)
    n = xyz.shape[0]
    attrs = {k: v for k, v in arrays.items() if k not in ("xyz", "rimg") and not k.startswith("fine_")
             and v.ndim == 1 and len(v) == n}
    return xyz, attrs


# ----------------------------------------------------------------------------------------------- helpers
def _fsync(f):
    f.flush()
    os.fsync(f.fileno())


def _fsync_dir(path):
    try:
        fd = os.open(path, os.O_RDONLY)
    except OSError:
        return
    try:
        os.fsync(fd)
    except OSError:
        pass
    finally:
        os.close(fd)


def write_yaml_atomic(path, data):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        yaml.safe_dump(data, f, sort_keys=False, default_flow_style=None, width=120)
        _fsync(f)
    os.replace(tmp, path)
    _fsync_dir(os.path.dirname(os.path.abspath(path)))


def _fmt(v):
    """CSV cell: plain Python repr (numpy 2 scalars would print as np.float64(...)); NaN/None -> empty."""
    if v is None:
        return ""
    if isinstance(v, (bool, np.bool_)):
        return str(int(v))
    if isinstance(v, (int, np.integer)):
        return str(int(v))
    if isinstance(v, (float, np.floating)):
        v = float(v)
        if not math.isfinite(v):
            return ""
        return repr(round(v, 9))
    return str(v)


def to_plain(obj):
    """numpy scalars/arrays -> plain Python (for YAML)."""
    if isinstance(obj, dict):
        return {str(k): to_plain(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [to_plain(v) for v in obj]
    if isinstance(obj, np.ndarray):
        return to_plain(obj.tolist())
    if isinstance(obj, np.integer):
        return int(obj)
    if isinstance(obj, np.floating):
        return float(obj)
    return obj


# ----------------------------------------------------------------------------------------------- writer
class SessionWriter(object):
    """Append-only writer. Records go to the current chunk file at once; their index lines are appended to
    keyframes.csv only after the chunk was fsynced (every `fsync_interval_s`, at chunk rotation and close), so
    a crash loses at most the last interval and never leaves an index line pointing at missing data."""

    def __init__(self, path, meta, chunk_max_bytes=32 << 20, fsync_interval_s=2.0, clock=time.time):
        if os.path.exists(path):
            raise IOError("session folder exists: %s" % path)
        self.path = path
        self.clock = clock
        os.makedirs(os.path.join(path, "scans"))
        self.meta = dict(meta)
        self.meta.setdefault("format", FORMAT)
        self.meta["closed"] = False
        write_yaml_atomic(os.path.join(path, "session.yaml"), to_plain(self.meta))
        self.chunk_max = int(chunk_max_bytes)
        self.fsync_interval = float(fsync_interval_s)
        self.kf_csv = self._open_csv("keyframes.csv", KEYFRAME_COLUMNS)
        self.gnss_csv = self._open_csv("gnss.csv", GNSS_COLUMNS)
        self.odom_csv = self._open_csv("odom.csv", ODOM_COLUMNS)
        _fsync_dir(path)
        self.chunk_idx = -1
        self.chunk = None
        self._rotate()
        self.pending_rows = []
        self.aux = {}            # stream name -> [file, csv file, offset, pending rows, n records]
        self.last_sync = self.clock()
        self.n_keyframes = 0
        self.n_points = 0
        self.bytes_scans = 0
        self.closed = False

    def _open_csv(self, name, cols):
        f = open(os.path.join(self.path, name), "a")
        f.write(",".join(cols) + "\n")
        _fsync(f)
        return f

    def _rotate(self):
        if self.chunk is not None:
            _fsync(self.chunk)
            self.chunk.close()
        self.chunk_idx += 1
        self.chunk = open(os.path.join(self.path, "scans", "chunk_%06d.bin" % self.chunk_idx), "ab")
        self.chunk_off = self.chunk.tell()
        _fsync_dir(os.path.join(self.path, "scans"))

    def add_keyframe(self, row, arrays):
        """row: dict with KEYFRAME_COLUMNS (chunk/offset/nbytes are filled here); arrays: dict of ndarrays."""
        payload = encode_arrays(arrays)
        rec = pack_record(row["kf_id"], row["stamp"], payload)
        if self.chunk_off > 0 and self.chunk_off + len(rec) > self.chunk_max:
            self.sync()
            self._rotate()
        row = dict(row)
        row["chunk"], row["offset"], row["nbytes"] = self.chunk_idx, self.chunk_off, len(rec)
        self.chunk.write(rec)
        self.chunk_off += len(rec)
        self.pending_rows.append(row)
        self.n_keyframes += 1
        self.n_points += int(row.get("n_points") or 0)
        self.bytes_scans += len(rec)
        self.maybe_sync()

    def add_aux(self, stream, kf_id, stamp, arrays, n=0):
        """Auxiliary record (e.g. 'surface': close-range ground cells) referencing keyframe kf_id: appended to
        <stream>.bin; its index line goes to <stream>.csv after the next fsync, like the keyframes."""
        a = self.aux.get(stream)
        if a is None:
            fb = open(os.path.join(self.path, stream + ".bin"), "ab")
            fc = self._open_csv(stream + ".csv", AUX_COLUMNS)
            a = self.aux[stream] = [fb, fc, fb.tell(), [], 0]
            _fsync_dir(self.path)
        rec = pack_record(kf_id, stamp, encode_arrays(arrays), magic=AUX_MAGIC)
        a[0].write(rec)
        a[3].append({"rec_id": a[4], "kf_id": int(kf_id), "stamp": float(stamp), "offset": a[2], "nbytes": len(rec),
                     "n": int(n)})
        a[2] += len(rec)
        a[4] += 1
        self.maybe_sync()

    def add_gnss(self, fix):
        cov = list(fix.cov) if fix.cov is not None else [float("nan")] * 9
        self.gnss_csv.write(",".join(_fmt(v) for v in [fix.stamp, fix.recv_stamp, fix.status, fix.service, fix.lat, fix.lon,
                                                       fix.alt, fix.cov_type] + cov) + "\n")

    def add_odom(self, stamp, t, q):
        self.odom_csv.write(",".join(_fmt(float(v)) for v in [stamp] + list(t) + list(q)) + "\n")

    def maybe_sync(self):
        if self.clock() - self.last_sync >= self.fsync_interval:
            self.sync()

    def sync(self):
        _fsync(self.chunk)
        if self.pending_rows:
            for r in self.pending_rows:
                self.kf_csv.write(",".join(_fmt(r.get(c)) for c in KEYFRAME_COLUMNS) + "\n")
            self.pending_rows = []
        _fsync(self.kf_csv)
        for fb, fc, _, rows, _ in self.aux.values():
            _fsync(fb)
            for r in rows:
                fc.write(",".join(_fmt(r.get(c)) for c in AUX_COLUMNS) + "\n")
            del rows[:]
            _fsync(fc)
        _fsync(self.gnss_csv)
        _fsync(self.odom_csv)
        self.last_sync = self.clock()

    def close(self, extra_meta=None):
        if self.closed:
            return
        self.sync()
        for f in (self.chunk, self.kf_csv, self.gnss_csv, self.odom_csv):
            f.close()
        for fb, fc, _, _, _ in self.aux.values():
            fb.close()
            fc.close()
        self.meta.update(extra_meta or {})
        self.meta["closed"] = True
        self.meta.setdefault("stats", {})
        self.meta["stats"].update({"n_keyframes": self.n_keyframes, "n_points": self.n_points,
                                   "bytes_scans": self.bytes_scans, "bytes_total": folder_bytes(self.path)})
        for name, a in self.aux.items():
            self.meta["stats"]["records_%s" % name] = a[4]
            self.meta["stats"]["bytes_%s" % name] = a[2]
        write_yaml_atomic(os.path.join(self.path, "session.yaml"), to_plain(self.meta))
        self.closed = True


def folder_bytes(path):
    n = 0
    for root, _, files in os.walk(path):
        for f in files:
            try:
                n += os.path.getsize(os.path.join(root, f))
            except OSError:
                pass
    return n


# ----------------------------------------------------------------------------------------------- reader
def read_csv_columns(path, columns=None):
    """Read a session CSV into a dict of numpy arrays. Malformed lines (torn tail) are dropped."""
    with open(path, "r", newline="") as f:
        lines = f.read().split("\n")
    if not lines or not lines[0]:
        return {c: np.zeros(0) for c in (columns or [])}
    header = lines[0].split(",")
    complete = lines[1:-1] if not lines[-1] else lines[1:]  # last element without "\n" is a torn line
    rows = []
    for ln in complete:
        parts = ln.split(",")
        if len(parts) == len(header):
            rows.append(parts)
    out = {}
    for j, c in enumerate(header):
        col = [r[j] for r in rows]
        if c in _STR_COLUMNS:
            out[c] = np.array(col, dtype=object)
        else:
            a = np.array([float(v) if v != "" else np.nan for v in col], dtype=np.float64)
            out[c] = a.astype(np.int64) if (c in _INT_COLUMNS and np.all(np.isfinite(a))) else a
    return out


class Session(object):
    """Read access to one session folder (works on open/crashed sessions too).

    s = Session(path); s.meta; len(s); s.poses (N,4,4) T_odom_scan; s.stamps; s.kf (dict of index columns);
    s.load(i) -> dict(xyz float32 (M,3) scan frame, attrs..., rimg uint8); s.gnss(); s.odometry()."""

    def __init__(self, path, verify=False):
        self.path = os.path.abspath(path)
        with open(os.path.join(self.path, "session.yaml")) as f:
            self.meta = yaml.safe_load(f)
        if str(self.meta.get("format", "")).split("/")[0] != FORMAT.split("/")[0]:
            raise ValueError("not a %s session: %s" % (FORMAT, path))
        self.name = self.meta.get("session_id") or os.path.basename(self.path)
        self.xyz_scale = float(self.meta["scan"]["xyz_scale_m"])
        self.kf = read_csv_columns(os.path.join(self.path, "keyframes.csv"), KEYFRAME_COLUMNS)
        self._files = {}
        if verify:
            ok = np.array([self._read_payload(i) is not None for i in range(len(self.kf["kf_id"]))], bool)
            self.kf = {k: v[ok] for k, v in self.kf.items()}
        self.stamps = self.kf["stamp"]
        self.poses = pose_matrix(np.c_[self.kf["x"], self.kf["y"], self.kf["z"]],
                                 np.c_[self.kf["qx"], self.kf["qy"], self.kf["qz"], self.kf["qw"]]) \
            if len(self.stamps) else np.zeros((0, 4, 4))

    def __len__(self):
        return len(self.stamps)

    def __repr__(self):
        return "Session(%s, %d keyframes)" % (self.name, len(self))

    def close(self):
        for f in self._files.values():
            f.close()
        self._files = {}

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _read_payload(self, i):
        c = int(self.kf["chunk"][i])
        f = self._files.get(c)
        if f is None:
            f = open(os.path.join(self.path, "scans", "chunk_%06d.bin" % c), "rb")
            self._files[c] = f
        rec = read_record(f, int(self.kf["offset"][i]))
        if rec is None or rec[0] != int(self.kf["kf_id"][i]):
            return None
        return rec[2]

    def load(self, i):
        """Keyframe i (row index): {'xyz': float32 (M,3) in the scan frame, <attrs>, 'rimg': uint8 or None,
        'fine_xyz': float32 (K,3) or None (fine voxels of close points in fine-map zones, see scan.fine)}."""
        payload = self._read_payload(i)
        if payload is None:
            raise IOError("corrupt record %d in %s" % (i, self.path))
        arr = decode_arrays(payload)
        xyz, attrs = decode_points(arr, self.xyz_scale)
        out = {"xyz": xyz, "rimg": arr.get("rimg"), "fine_xyz": None}
        out.update(attrs)
        if "fine_xyz" in arr:
            sc = float(self.meta.get("scan", {}).get("fine", {}).get("xyz_scale_m", 0.005))
            out["fine_xyz"] = arr["fine_xyz"].T.astype(np.float32) * np.float32(sc)
        return out

    def array_names(self, i):
        """Names of the arrays stored in keyframe i's record (its table of contents; nothing is decompressed)."""
        payload = self._read_payload(i)
        if payload is None:
            return []
        (hl,) = struct.unpack_from("<I", payload, 0)
        return [a[0] for a in json.loads(payload[4:4 + hl].decode())["arrays"]]

    def has_aux(self, stream):
        return os.path.exists(os.path.join(self.path, stream + ".csv"))

    def aux_records(self, stream):
        """Records of an auxiliary stream (e.g. 'surface'): list of (kf_id, stamp, arrays); records whose keyframe
        is not in the index (crash) or that fail the CRC are skipped. [] if the session has no such stream."""
        csvp = os.path.join(self.path, stream + ".csv")
        if not os.path.exists(csvp):
            return []
        idx = read_csv_columns(csvp, AUX_COLUMNS)
        known = set(int(k) for k in self.kf["kf_id"])
        out = []
        with open(os.path.join(self.path, stream + ".bin"), "rb") as f:
            for j in range(len(idx.get("rec_id", []))):
                kf = int(idx["kf_id"][j])
                if kf not in known:
                    continue
                rec = read_record(f, int(idx["offset"][j]), magic_expected=AUX_MAGIC)
                if rec is None or rec[0] != kf:
                    continue
                out.append((kf, rec[1], decode_arrays(rec[2])))
        return out

    def range_image_model(self):
        from .keyframes import RangeImage
        p = self.meta.get("scan", {}).get("range_image")
        return RangeImage.from_params(p) if p else None

    def gnss(self):
        return read_csv_columns(os.path.join(self.path, "gnss.csv"), GNSS_COLUMNS)

    def odometry(self):
        d = read_csv_columns(os.path.join(self.path, "odom.csv"), ODOM_COLUMNS)
        if len(d["stamp"]) < 2:
            return Trajectory(self.stamps, self.poses)
        return Trajectory(d["stamp"], pose_matrix(np.c_[d["x"], d["y"], d["z"]], np.c_[d["qx"], d["qy"], d["qz"], d["qw"]]))

    def T_base_scan(self):
        e = self.meta.get("extrinsics", {}).get("T_base_scan")
        if not e:
            return np.eye(4)
        return pose_matrix(np.array(e[:3]), np.array(e[3:7]))

    def antenna_in_scan(self):
        """GNSS antenna position in the scan frame (lever arm), from the session extrinsics."""
        e = self.meta.get("extrinsics", {})
        a = e.get("gnss_antenna_in_base")
        if a is None:
            return np.zeros(3)
        Tbs = self.T_base_scan()
        return (np.linalg.inv(Tbs) @ np.r_[np.asarray(a, float), 1.0])[:3]


def list_sessions(root):
    """Session folders directly under root (sorted by name)."""
    out = []
    for n in sorted(os.listdir(root)):
        p = os.path.join(root, n)
        if os.path.isfile(os.path.join(p, "session.yaml")):
            out.append(p)
    return out
