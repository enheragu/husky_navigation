"""sensor_msgs/PointCloud2 -> numpy without ROS imports (works with rospy messages and rosbags messages)."""
import numpy as np

_PF_TYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def cloud_dtype(msg):
    """Structured dtype of one point (only named fields; padding kept through offsets/itemsize)."""
    names, formats, offsets = [], [], []
    endian = ">" if getattr(msg, "is_bigendian", False) else "<"
    for f in msg.fields:
        if f.datatype not in _PF_TYPES:
            continue
        t = endian + _PF_TYPES[f.datatype]
        names.append(f.name)
        formats.append((t, (f.count,)) if f.count > 1 else t)
        offsets.append(f.offset)
    return np.dtype({"names": names, "formats": formats, "offsets": offsets, "itemsize": msg.point_step})


def cloud_to_arrays(msg, fields=None):
    """Returns dict name -> 1-D array (rows flattened). xyz NaNs are removed. `fields`: names to keep (None = all)."""
    dt = cloud_dtype(msg)
    data = msg.data
    if not isinstance(data, (bytes, bytearray, memoryview)):
        data = np.asarray(data, dtype=np.uint8).tobytes()
    rows = []
    h, w = max(int(msg.height), 1), int(msg.width)
    if msg.row_step == w * msg.point_step:
        arr = np.frombuffer(data, dtype=dt, count=h * w)
    else:
        for r in range(h):
            rows.append(np.frombuffer(data, dtype=dt, count=w, offset=r * msg.row_step))
        arr = np.concatenate(rows)
    names = [n for n in dt.names if fields is None or n in fields or n in ("x", "y", "z")]
    out = {n: np.asarray(arr[n]) for n in names}
    if all(k in out for k in ("x", "y", "z")):
        ok = np.isfinite(out["x"]) & np.isfinite(out["y"]) & np.isfinite(out["z"])
        if not ok.all():
            out = {k: v[ok] for k, v in out.items()}
    return out


def xyz_of(arrays):
    return np.stack([arrays["x"], arrays["y"], arrays["z"]], axis=1).astype(np.float64)


def timed_points(msg, fields=None, time_field="t", time_scale=1e-9):
    """Points of a cloud with a per-point time field (ouster_ros /ouster/points: `t` in ns from the header stamp).
    Returns (xyz (N, 3) float64, t_rel (N,) seconds from the header stamp, arrays {name: (N,)} of `fields`); points
    without a return (all-zero xyz, as ouster_ros publishes them) are dropped. t_rel is all zeros if the cloud has no
    time field (no deskew possible)."""
    arr = cloud_to_arrays(msg, list(fields or []) + [time_field])
    xyz = xyz_of(arr)
    ok = np.any(xyz != 0.0, axis=1)
    t_rel = arr[time_field].astype(np.float64) * time_scale if time_field in arr else np.zeros(len(xyz))
    return xyz[ok], t_rel[ok], {k: v[ok] for k, v in arr.items() if k not in ("x", "y", "z", time_field)}


def max_point_time(msg, time_field="t", time_scale=1e-9):
    """Largest per-point time (s from the header stamp) without decoding the cloud; 0.0 if there is no time field."""
    dt = cloud_dtype(msg)
    if time_field not in dt.names:
        return 0.0
    n = max(int(msg.height), 1) * int(msg.width)
    if n == 0:
        return 0.0
    if msg.row_step != int(msg.width) * msg.point_step:
        return float(cloud_to_arrays(msg, [time_field])[time_field].max()) * time_scale
    data = msg.data
    if not isinstance(data, (bytes, bytearray, memoryview)):
        data = np.ascontiguousarray(data, dtype=np.uint8)  # numpy buffer: no copy
    sub = np.dtype({"names": [time_field], "formats": [dt.fields[time_field][0]],
                    "offsets": [dt.fields[time_field][1]], "itemsize": msg.point_step})
    return float(np.frombuffer(data, dtype=sub, count=n)[time_field].max()) * time_scale
