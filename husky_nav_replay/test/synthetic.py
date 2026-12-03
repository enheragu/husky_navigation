"""Synthetic LEGACY packets (no sensor data needed) for the unit tests."""
import json
import os
import struct

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def metadata(w=1024, h=128, cpp=16):
    """Same calibration as the Husky OS1-128 (2026-11-30 metadata), any column count."""
    with open(os.path.join(HERE, "data", "os1_128_fw212_metadata.json")) as f:
        m = json.load(f)
    m["data_format"]["columns_per_frame"] = w
    m["data_format"]["column_window"] = [0, w - 1]
    m["data_format"]["columns_per_packet"] = cpp
    m["data_format"]["pixels_per_column"] = h
    m["beam_altitude_angles"] = m["beam_altitude_angles"][:h]
    m["beam_azimuth_angles"] = m["beam_azimuth_angles"][:h]
    m["data_format"]["pixel_shift_by_row"] = m["data_format"]["pixel_shift_by_row"][:h]
    m["lidar_mode"] = "%dx10" % w
    return json.dumps(m)


def column(ts, m_id, f_id, h, rng, refl, sig, nir, valid=True):
    out = struct.pack("<QHHI", ts, m_id, f_id, m_id * 88)
    for u in range(h):
        out += struct.pack("<IHHHH", int(rng[u]), int(refl[u]), int(sig[u]), int(nir[u]), 0)
    return out + struct.pack("<I", 0xFFFFFFFF if valid else 0)


def frame_packets(f_id, t0_ns, w=1024, h=128, cpp=16, seed=0, skip_packets=(), invalid_cols=(), extra=1):
    """All packets of one frame; range/fields are deterministic functions of (u, v, f_id)."""
    rs = np.random.RandomState(seed + f_id)
    pkts = []
    dt = int(round(1e8 / w))
    for p in range(w // cpp):
        if p in skip_packets:
            continue
        b = b""
        for c in range(cpp):
            v = p * cpp + c
            rng = rs.randint(0, 0x1FFFFF, size=h)  # bit 20 set on some -> must be masked to 20 bits
            rng[rs.rand(h) < 0.1] = 0
            b += column(t0_ns + v * dt, v, f_id, h, rng, rs.randint(0, 65535, h), rs.randint(0, 65535, h),
                        rs.randint(0, 65535, h), valid=(v not in invalid_cols))
        pkts.append(b + b"\x00" * extra)  # ouster_ros 0.5.2 PacketMsg buffers are packet_size + 1 bytes
    return pkts


def imu_packet(gyro_ts, la, av, extra=1):
    return struct.pack("<QQQ6f", gyro_ts - 7, gyro_ts - 3, gyro_ts, *(list(la) + list(av))) + b"\x00" * extra
