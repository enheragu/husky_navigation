# husky_nav_replay (dev only)

Makes a development machine behave like the robot when replaying Husky bags that hold the Ouster OS1-128 as raw
packets (`/ouster/lidar_packets`, `/ouster/imu_packets`, `ouster_ros/PacketMsg`, md5
`4f7b5949e76f86d01e96b0e33ba9b5e3`) plus `ouster_metadata.json`, such as the 2026-11-30 outings. On the robot,
ouster_ros 0.5.2 (OusterReplay + OusterCloud, `timestamp_mode TIME_FROM_PTP_1588`, 1024x10, LEGACY profile,
fw 2.1.2) turns them into `/ouster/points` and `/ouster/imu`. This package does the same without ouster_ros: its
`/ouster/imu` is bit-identical to the robot's recorded one, and its clouds match a port of the ouster_ros 0.5.2 code
byte for byte and give the same FAST-LIO stamps as the robot ([Validation](#validation-2026-11-30-bags)).

**Never deployed to the robot.** `dev/ouster_ros_stub` (package `ouster_ros`, messages only) exists only because a
development machine has no ouster_ros; on the robot it would shadow the real driver.

## What ouster_ros 0.5.2 publishes (from its sources)
The robot's driver logs "Client version 0.5.2+a12011a". That is ouster-ros 0.5.2 (commit c3ff19c and neighbors,
2022-10/11) with the ouster-sdk submodule at a12011a.

| | |
|---|---|
| `/ouster/points` | `sensor_msgs/PointCloud2`, frame `os_sensor`, organized 1024 x 128 (row = ring 0..127, ring 0 = top beam), **staggered** (destaggering only arrived in 0.9.1), `is_dense` true, little endian |
| point (48 bytes, `ouster_ros::Point`, EIGEN_ALIGN16) | x@0, y@4, z@8 float32 (1.0f padding @12); intensity@16 float32 (= SIGNAL); t@20 uint32; reflectivity@24 uint16; ring@26 uint8; **ambient@28 uint16** (= NEAR_IR); **range@32 uint32** (mm, 20-bit legacy) |
| xyz | `ouster::cartesian(range, make_xyz_lut(info))`: the LUT includes `lidar_to_sensor_transform` (180° yaw, +36.18 mm z) and `lidar_origin_to_beam_origin_mm` (15.806). A range of 0 gives (0, 0, 0). |
| stamp | the first non-zero column timestamp of the scan (sensor PTP clock) |
| t | `uint32(int64(column_ts - stamp))`: 0 at the first column, ~100 ms at the last. A missing column has ts 0, and the cast wraps it. |
| scan completion | ScanBatcher a12011a: when the first packet of the next frame arrives. Missing columns are zeroed. Packets that arrive late from the previous frame are dropped. |
| `/ouster/imu` | frame `os_imu`, stamp = IMU gyro timestamp. accel = float32 g × 9.80665 and gyro = float32 deg/s × π / 180, computed in double. Orientation is (0, 0, 0, **0**), orientation_covariance all −1, gyro cov diag 6e-4, accel cov diag 0.01. |
| static TF | os_sensor → os_imu (`imu_to_sensor_transform`) and os_sensor → os_lidar (`lidar_to_sensor_transform`), mm → m |

## Contents
| path | what |
|---|---|
| `src/husky_nav_replay/ouster_legacy.py` | exact numpy port of the above (metadata, LUT, LEGACY batcher, cloud layout, IMU); no ROS, no SDK |
| `src/husky_nav_replay/decoder.py` | `OusterDecoder(meta_json, backend)`: backend `sdk` (default) batches with ouster-sdk; `numpy` uses the port. Handles both ouster-sdk APIs (0.11/0.12 `ouster.sdk.client`, ≥ 0.13 `ouster.sdk.core`). |
| `nodes/ouster_replay_node` | rospy node `/ouster/os_cloud_node` (namespace `ouster`, as on the robot): `lidar_packets`, `imu_packets` → `points`, `imu` + static TF; params `~metadata`, `~backend` (`sdk`; falls back to `numpy` without ouster-sdk), `~lidar_queue` (20000 packets), `~tf_prefix`, `~publish_static_tf` (true) |
| `launch/ouster_replay.launch` | the node only (`metadata:=`, `backend:=`, `lidar_queue:=`) |
| `launch/play_packets.launch` | `/use_sim_time` + node + `scripts/play_packets.sh` (rosbag play `--clock -q --wait-for-subscribers --queue 20000` of the packet topics of every bag in a folder, stdin from /dev/null) |
| `tools/validate_offline.py` | one bag read, no ROS master. Checks: IMU against the recorded `/ouster/imu`; SDK against port decoding; cloud sanity; small fixture |
| `tools/ros_e2e_check.sh`, `tools/check_ros_output.py` | end-to-end check through ROS: the node's `/ouster/imu` and first clouds recorded next to the robot's `/ouster/imu`, compared field by field |
| `tools/fastlio_acceptance.sh` | FAST-LIO fed by this node on the first N s of a bag, with the robot's FAST-LIO launch and config |
| `tools/compare_odometry.py` | `/Odometry` against `/Odometry`, matched by identical stamps |
| `test/` | 13 unit tests (synthetic packets; the real-data fixture case is skipped if the fixture is missing) |

ouster-sdk is used for batching. It must be importable on both Pythons: 0.11.1 on Python 3.8 and 0.15.1 on Python
3.12 (≤ 0.14 pins numpy < 2). **ouster-sdk ≥ 0.13 reads the LEGACY REFLECTIVITY as 8 bits**, where 0.5.2 reads
16 bits. On these bags the high byte is always 0: 400 real scans decoded through 0.15.1 were byte-identical to the
port. If a firmware or bag sets that byte, use `backend:=numpy`.

## Run it (PC)
In a ROS Noetic environment where this package and `dev/ouster_ros_stub` are built (a development workspace, never
the robot's), on a private master:
```bash
export ROS_MASTER_URI=http://localhost:<port>         # a private port, not the default 11311
roscore -p <port> &
roslaunch husky_nav_replay play_packets.launch bag_dir:=<bag dir>
# options: rate:=0.5 start:=0 duration:=300 backend:=numpy
```
The shell tools (`fastlio_acceptance.sh`, `ros_e2e_check.sh`, and lidar_localization's `replay_eval.sh`) source a
fixed development workspace and check that `fast_lio` resolves to its own FAST-LIO build (see the Gotchas); they use
private masters (:11421, :11441). `fastlio_acceptance.sh` reads the robot's FAST-LIO config (`husky_os1_128.yaml`, PCD
saving off) from a fixed copy as well.

Tests: `python -m unittest discover -s husky_nav_replay/test`, on Python 3.8 and 3.12. The SDK cases are skipped
without ouster-sdk; the real-data case reads `HUSKY_REPLAY_FIXTURE` (a `fixture_packets.npz` written by
`validate_offline.py --fixture-s S`).

Offline check of a bag (Python 3.8 or 3.12):
`tools/validate_offline.py <bag dir> <out dir> [--max-s S] [--backend sdk|numpy] [--crosscheck-scans N] [--check-every K] [--fixture-s S]`.

## Validation (2026-11-30 bags)

**IMU**: every decoded `/ouster/imu_packets` message is **bit-identical** to the robot's recorded `/ouster/imu`
(stamp, 6 values, frame `os_imu`, orientation (0, 0, 0, 0), covariances). The maximum absolute difference is 0 on
every component.
| run | messages |
|---|---|
| 16h40m bag, offline, Python 3.12 / ouster-sdk 0.15.1, whole bag | 14717 / 14717 |
| first 30 s, offline, Python 3.8 / ouster-sdk 0.11.1 | 3000 / 3000 |
| first 30 s, through ROS (`tools/ros_e2e_check.sh`: node → rosbag record, compared with the robot's messages replayed in the same run) | 3000 / 3000 |

**Decoding**: ouster-sdk batching (0.15.1 on Python 3.12, 0.11.1 on Python 3.8) against the numpy port of
ouster_ros 0.5.2 / sdk a12011a:
- 400 + 300 real scans gave identical field images and byte-identical 48-byte points.
- The SDK's XYZ LUT agrees with the port to < 1e-6 m (unit test).
- Synthetic frames with a missing packet, an invalid column and late packets from the previous frame are handled
  identically (unit tests).

**Clouds** (500 scans over the first 100 s of the 16h40m bag; ROS check on 30 clouds):
- frame `os_sensor`, 1024 × 128, point_step 48, row_step 49152, `is_dense`, field names, offsets and types exactly
  as listed above.
- Stamps every 100 ms (99.5–100.5 ms on the sensor clock). The only scan with missing columns is the bag's partial
  first scan.
- `t`: 0 at the first column, monotonic, last column at 99.87 ms median (p1–p99: 99.47–100.38 ms).
- Ring order: the per-ring median elevation of far returns (> 15 m, seen from the os_lidar origin) is monotonic in
  every scan and matches `beam_altitude_angles` within 0.014° (median 0.005°).
- Ground plane: the densest level of returns 2–10 m away is at z = −0.93 m in os_sensor (10th percentile −0.95 m).
  Flat ground is expected at −0.957 m (URDF os_sensor 0.825 m above base_link, base_link 0.132 m above the ground),
  so this agrees within a few centimeters. This also confirms the 180° yaw + 36.18 mm `lidar_to_sensor_transform`
  (z up).
- Decoding cost: ~40–45 ms per scan on one core, enough for 1× replay.

**FAST-LIO acceptance**: **passed**. `tools/fastlio_acceptance.sh` ran on the first 300 s of the day bag
(`slam_2026-11-30_16h58m`), with the robot's FAST-LIO config and launch, a separate FAST-LIO build, backend `sdk` and
rate 0.5.
- The node turned 191959 packets into 2999 clouds and 29991 IMU messages, with no empty scans. The `/ouster/imu`
  it published is bit-identical to the robot's (29991/29991, against the `small.npz` extract of the day bag).
- Every `/Odometry` stamp of the replay exists in both robot runs, so the cloud stamps are identical.
- Over 0–300 s (203 m of path):

| pair | matched stamps | position diff max / RMS / end | RMS after rigid alignment | yaw diff max |
|---|---|---|---|---|
| replay against robot run B | 2996 | 0.095 / 0.047 / 0.079 m (0.04 % of path) | 0.025 m | 0.17° |
| replay against robot run A | 2993 | 0.40 / 0.21 / 0.40 m (0.20 %) | 0.037 m | 0.24° |
| robot A against robot B (tolerance) | 3000 | 0.47 / 0.19 / 0.47 m (0.23 %) | 0.055 m | 0.24° |

The replay is closer to each robot run than the two robot runs are to each other.

Reference variability: two FAST-LIO runs on the robot with identical inputs (runs A and B of the day bag) differ, so
FAST-LIO is not run-to-run deterministic. Over 0–300 s, all 3000 stamps match, but positions differ by up to 0.47 m
(RMS 0.19 m, end 0.47 m = 0.23 % of the 204 m path, 0.055 m RMS after rigid alignment) and yaw by up to 0.24°. Over
0–1000 s: max 1.1 m, RMS 0.62 m.

## Gotchas
- `play_packets.sh` plays with `--queue 20000`. With rosbag play's default outgoing queue (100 messages), packets are
  dropped whenever the subscriber falls behind (low priority, bursts after disk stalls): ~2 % in one test, and the
  clouds then lose columns. On the robot the nodelets share memory, so this does not arise there.
- FAST-LIO compiles its source path in (`ROOT_DIR`) and truncates `Log/*.txt` there at start, so two concurrent runs
  of one build clobber each other. A replay next to another FAST-LIO job needs a build of its own.
- `rosbag play` without a TTY needs `-q` and stdin from /dev/null, otherwise it crawls.
  `--wait-for-subscribers` avoids losing the first packets.
- The node drops nothing as long as its `~lidar_queue` (default 20000 packets ≈ 31 s) never fills. It logs its
  packet and cloud counts every 30 s; compare them with the bag.
- The first scan of a bag is partial (the recording starts mid-frame) and is stamped at its first received column.
  The robot does the same.
- Scan periods measured on the sensor clock are 99.5–100.5 ms, and t reaches ~100.4 ms. Both are real sensor
  timing, not decoding errors.
