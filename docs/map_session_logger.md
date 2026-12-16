# map_session_logger

Per-run keyframe recorder for the UMH map. Every run of the robot leaves one compact **session** (tens of MB per
run instead of ~55 GB/h of rosbag) that [umh_map_builder](umh_map_builder.md) merges into the versioned map. The same
session format is produced offline from recorded bags (`scripts/session_from_bag.py`) and from the multispectral
captures (`scripts/session_from_mult.py`), by the same recorder code.

## Layout

| path | what |
|---|---|
| `src/map_session_logger/geometry.py` | SE(3) helpers, trajectory interpolation (lerp + slerp), voxel filter, per-point deskew |
| `src/map_session_logger/keyframes.py` | keyframe policy, range image, novelty filter, time buffers, GNSS fix record |
| `src/map_session_logger/recorder.py` | `SessionRecorder`: the ROS-agnostic core shared by the node and the offline generators |
| `src/map_session_logger/session_format.py` | format `map_session/1`: append-only writer, reader (`Session`) shared with the builder |
| `src/map_session_logger/pointcloud2.py` | `sensor_msgs/PointCloud2` -> numpy without ROS imports (including per-point time; shared by the node and the generator) |
| `src/map_session_logger/sensor.py` | Ouster metadata digest (calibration hash), URDF fixed-joint chain |
| `src/map_session_logger/surface.py` | close-range surface cues per 0.2 m ground cell (one implementation for the recorder, the map builder and the live layer): `scan_cells`, `SurfaceAccumulator`, `RangeCurve` g(r), stream codec |
| `src/map_session_logger/zones.py` | fine-map zones (`ZoneSet`: polygons / circles in the map frame), odometry -> map alignment (`OdomToMap`), `zone_test` |
| `src/map_session_logger/offline.py` | offline generation: Ouster packets (ouster-sdk) or PointCloud2 scans + TUM / `nav_msgs/Odometry` trajectory |
| `src/map_session_logger/bagstream.py` | sequential reader of a ROS1 bag inside a zip (no extraction) |
| `src/map_session_logger/mult.py`, `sparse_lo.py` | multispectral capture sessions -> map sessions: folder reader, motion prior, LiDAR odometry of the 1 Hz camera-FOV clouds |
| `nodes/map_session_logger_node` | rospy node (Python 3.8 on the robot, 3.12 also works) |
| `scripts/session_from_bag.py` | offline generator CLI (Python 3.8+, no ROS) |
| `scripts/session_from_mult.py` | offline generator from a multispectral capture session (`mult_*` folder) |
| `scripts/session_tool.py` | `info` (size, MB/km, coverage) and `compact` (re-apply a stricter range cap / novelty filter) |
| `config/logger.yaml`, `launch/map_session_logger.launch` | node parameters / launch |
| `test/` | unit tests (stdlib `unittest`, no ROS) |

## Keyframes

A keyframe is taken when the pose moved ≥ 1 m, turned ≥ 10 deg, or 10 s passed while moving (moved ≥ 0.1 m or
2 deg since the last keyframe, so odometry jitter of a parked robot creates nothing). For each keyframe:

- pose `T_odom_scan` and stamp. The stamp is the time the pose refers to (FAST-LIO: the `/odometry/fastlio` stamp of the
  scan; offline: the last column time of the scan, see [Time conventions](#time-conventions-verified));
- the deskewed scan in the **scan frame**, cropped to 1-40 m, centroid voxel filter 0.2 m (mean intensity and
  reflectivity per voxel), then the **novelty filter**: only voxels (0.2 m, odometry frame) that this session did not
  store during the last 60 m of path, or that are now seen from less than 0.3 × the range they were stored from;
- a coarse **range image** of the full deskewed scan up to 80 m (64 × 360, 0.75 × 1 deg, minimum range per pixel,
  sqrt-coded uint8: 0.07 m resolution at 1 m, 0.6 m at 80 m). It keeps the visibility information that the novelty
  filter drops: the builder uses it for free-space (dynamic object) tests and Scan Context descriptors;
- the nearest GNSS fix within 1 s (status, service, lat/lon/alt, ENU variances, covariance type; the keyframe waits up
  to 1.5 s for the next fix), the mean accelerometer vector over the last 1 s in the scan frame (gravity prior for
  the builder; the Ouster IMU has a horizontal bias of ~0.24 m/s², which the builder estimates per session), and the
  wheel odometry pose (x, y, yaw) within 0.2 s if `/odometry/wheel_fixed` exists;
- path length along the keyframes;
- optional (recorder `fine.enable`): **fine voxels** `fine_xyz` of the close points (≤ 12 m, 0.1 m centroid voxels,
  own novelty filter, int16 at 5 mm) when the keyframe lies in a fine-map zone: the map's `products/zones.yaml`
  (covered areas + annotated doors / home / handover points; live: tested with TF `map -> os_sensor`, offline:
  `--fine-zones` + `--zones-map-traj`) or under a ceiling (`keyframes.covered_fraction` of its range image ≥ 0.5:
  flat overhead surface 2.2-4.6 m above the ground in the informative azimuth sectors).

Why the novelty filter: a full 0.2 m-voxelized OS1-128 scan is 5-7 k points indoors and 15-30 k outdoors (30-180 kB);
at one keyframe per meter that is 40-180 MB/km. Storing each voxel once per pass (plus refinements from closer) and
the range image brings it to the [sizes below](#sizes-2026-11-30-bags). Consequence for readers: a single keyframe does
not hold its whole surroundings; `umh_map_builder.sessions.SessionData.submap()` reassembles them (keyframes within
±(radius + 50 m) of path, points within the radius, closest observation per voxel). Set `novelty_window_m: 0` to store
full scans.

## Close-range surface stream

Optional (recorder `surface.enable`, `session_from_bag.py --surface`; needs organized scans: Ouster packets or an
organized `/ouster/points`): the ground-cover cues of the map's surface layer. Every 3rd scan while moving (0.1 m /
2 deg since the last processed one), only the beams that reach the ground within 6.5 m are decoded and deskewed. Per
0.2 m cell (odometry-frame lattice, heights leveled with the accelerometer) and scan, the ground points at 2.5-6 m
(≥ 0.4 m below the sensor, within 0.15 m of the cell's lowest point) give the mean range, log(mean reflectivity + 1)
and the RMS of the ring second difference of z (three consecutive columns of one beam, ranges within 0.1 m: one beam,
one scan, no pose error). `SurfaceAccumulator` keeps the observations until the robot has traveled 4 m without seeing
the cell, then emits per cell the median range-normalized reflectivity (`RangeCurve`: log(refl + 1) = cell + g(r);
default g = the fit on the 2026-11-30 OS1-128 runs, reference 5.25 m), the median texture, the counts, the median
range (the builder re-normalizes with its per-session refit of g) and, for the cells under the robot's own path
(base_link within 0.25 m), up to 24 raw (range, log reflectivity) observations, on which the builder refits g(r).
Cells next to the path get a median of ~24 observations (keyframes alone would give ~7, too few).

## Session format `map_session/1`

```
<out_root>/<robot>_<YYYY-mm-dd_HHhMMmSSs>[_N]/      (offline: <robot>_<bag folder without "slam_">_<trajectory name>, or --name)
  session.yaml        metadata (atomic write at start; rewritten atomically at close with closed: true + stats)
  keyframes.csv       index / commit log, one line per keyframe
  scans/chunk_NNNNNN.bin   append-only keyframe records (rotated at 32 MB)
  gnss.csv            every GNSS fix (append-only)
  odom.csv            odometry stream decimated to 5 Hz (append-only)
  surface.bin, surface.csv   optional close-range surface stream (see above)
```

- **Record** (`chunk_*.bin`): header `<4sIIdI` = magic `KFR1`, kf_id, payload length, stamp, CRC32 of the payload;
  payload = uint32 header length + JSON header (`codec`, `shuffle`, list of arrays name/dtype/shape) + one LZMA stream
  of the byte-shuffled arrays. Arrays: `xyz` int16 (3, N) in units of `scan.xyz_scale_m` (0.01 m), scan frame;
  `intensity` uint16; `reflectivity` uint8; `rimg` uint8 (64, 360); optional `fine_xyz` int16 (3, K) in units of
  `scan.fine.xyz_scale_m` (0.005 m). Byte shuffle + LZMA: 4.4 B/point against 6.0 B/point for zlib on the plain arrays.
- **Auxiliary streams** (`surface.bin` + `surface.csv`): records `<4sIIdI` with magic `AUX1`, the id of the keyframe
  whose scan frame the arrays are expressed in, same payload codec; index `rec_id, kf_id, stamp, offset, nbytes, n`
  appended after fsync like keyframes.csv (a record whose keyframe is not indexed is ignored). Surface arrays
  (`surface.encode_cells`): `xyz` int16 (3, M) 0.01 m, `n` uint8 observations, `refl` uint8 (0.1 units),
  `tex` uint8 (0.1 mm, 255 = none), `n_tex`, `r_med` uint8 (2 cm above 2.5 m), `cal_idx` uint32 / `cal_r` / `cal_l`
  uint8 (log refl / 40): the footprint observations.
- **keyframes.csv** columns: `kf_id, stamp, reason, chunk, offset, nbytes, n_points, n_scan_points, x, y, z, qx, qy,
  qz, qw, path_m, acc_x, acc_y, acc_z, gnss_dt, gnss_status, gnss_service, lat, lon, alt, gnss_var_e, gnss_var_n,
  gnss_var_u, gnss_cov_type, wheel_x, wheel_y, wheel_yaw` (empty cell = not available).
- **gnss.csv**: `stamp, recv_stamp, status, service, lat, lon, alt, cov_type, c0..c8` (NavSatFix, row-major covariance).
- **odom.csv**: `stamp, x, y, z, qx, qy, qz, qw` (T_odom_scan).
- **session.yaml**: `format`, `session_id`, `robot`, `source` (live node or offline generator, topics, bag files,
  trajectory name / kind / file / **time offset**), `sensor.lidar` (Ouster metadata SHA-256 of the file and
  `calib_sha256` of the calibration subset: beam angles, transforms, mode, serial, firmware; the day and night
  metadata files of 2026-11-30 differ only in UDP ports and get the same calibration hash), `frames` (odom, scan,
  base), `extrinsics.T_base_scan` ([x y z qx qy qz qw]) and `extrinsics.gnss_antenna_in_base` (from tf or the URDF),
  `software` (package, version, git), `keyframe_policy`, `scan` (ranges, voxel, novelty filter, quantization, fields,
  range image model; `scan.fine` when fine voxels are recorded), `surface` (stream description, parameters, the
  range curve used), `associations`, `start/end_stamp`, `closed`, `stats` (keyframes, points, bytes, path; `surface`
  scans / records / cells / calibration observations and `bytes_surface`; `fine` keyframes / points / zone path).
  Sessions recorded without the optional parts lack those keys; readers ignore keys they do not know.

**Crash safety.** Records are appended to the chunk immediately; their index lines are appended to `keyframes.csv`
only after the chunk was fsynced (every `fsync_interval_s` = 2 s, at chunk rotation and at close). A keyframe exists
if and only if its index line exists, so a crash (power loss) loses at most the last ~2 s and never leaves an index
line pointing to missing data. The reader drops a torn last line, verifies magic, length, CRC and kf_id of a record
when it is loaded (`Session(path, verify=True)` checks all of them up front) and works on sessions that were never
closed.

**Reader** (shared with the builder):
```python
from map_session_logger.session_format import Session
s = Session("<sessions_root>/husky_a200_2026-11-30_16h58m_kiss")
s.meta, len(s), s.stamps, s.poses          # (N, 4, 4) T_odom_scan
d = s.load(i)                              # {'xyz': float32 (M, 3) scan frame, 'intensity', 'reflectivity', 'rimg',
                                           #  'fine_xyz': float32 (K, 3) or None}
s.gnss(), s.odometry(), s.T_base_scan(), s.antenna_in_scan(), s.range_image_model()
s.aux_records("surface")                   # [(kf_id, stamp, arrays)] -> surface.decode_cells(arrays)
s.array_names(i)                           # arrays of keyframe i without decompressing
```

## Sizes (2026-11-30 bags)

Sessions of the two 2026-11-30 outings with the robot defaults (stored points ≤ 40 m, novelty window 60 m, refine
0.3; generated with the first profile of the table below and re-filtered with `session_tool.py compact`).
`scripts/session_tool.py info <session>` prints these numbers for any session:

| session (trajectory) | keyframes | path | size |
|---|---|---|---|
| day 16h58m (KISS-ICP) | 1805 | 1608 m | 47.9 MB, 29.8 MB/km, 4.2 k points per keyframe |
| day 16h58m (FAST-LIO, 0-1597 s) | 1405 | 1232 m | 39.5 MB, 32.1 MB/km |
| night 18h44m (FAST-LIO) | 1497 | 1325 m | 39.5 MB, 29.8 MB/km |
| night 18h44m (KISS-ICP) | 1498 | 1349 m | 39.7 MB, 29.4 MB/km |

A raw scan has ~113 k valid points. About 6 MB/km of the total is the range images (64 × 360, ~5.7 kB per keyframe)
and the rest is new 0.2 m voxels: ~3.7 k per meter of path outdoors (ground, walls and trees within 40 m). A few MB/km
is not reachable at 0.2 m resolution; alternatives measured on the day session (same pipeline):

| profile | MB/km |
|---|---|
| 0.2 m voxels, store ≤ 80 m, window 30 m, refine 0.5, range image 64 × 360 (first profile) | 33-43 |
| 0.2 m, ≤ 40 m, window 60 m, refine 0.3, 64 × 360 (**robot default**) | 25-30 |
| 0.3 m, ≤ 40 m, window 60 m, refine 0.3, range image 32 × 180, 2 cm quantization | ~11 |
| 0.4 m, ≤ 40 m, same | ~8 |
| 0.5 m, ≤ 30 m, window 80 m, 32 × 180, 3 cm | ~5 |

The default keeps the map at 0.2 m (curbs, steps); ~40 MB per 1.3 km run is ~1/1500 of the 55 GB/h rosbag.
`session_tool.py compact <session> --out-root <dir> [--store-max-range 40] [--window 60] [--refine 0.3]` re-applies a
stricter range cap or novelty filter to an existing session (exact for a stricter filter).

**Surface stream and fine voxels**: both outings regenerated with `--surface --fine` (zones = covered areas +
annotated points of the map):

| session | total | 0.2 m keyframes | surface stream | fine voxels (0.1 m, ≤ 12 m) | zones driven |
|---|---|---|---|---|---|
| day 16h58m (KISS-ICP) | 60.8 MB, 37.8 MB/km | 49.1 MB, 30.5 MB/km | 4.2 MB, **2.6 MB/km** (496 k cells) | 5.9 MB = **17.3 MB/km in zones** (2.15 M voxels) | 341 m of 1608 |
| night 18h44m (FAST-LIO) | 49.9 MB, 37.7 MB/km | 39.2 MB, 29.6 MB/km | 3.5 MB, 2.6 MB/km | 5.9 MB = 16.4 MB/km in zones | 359 m of 1325 |

In the zones (corridors, arcades, doors) the 0.2 m keyframes cost ~17 MB/km and the fine voxels as much again. The
surface stream makes the generator decode the ground rows of ~6 k extra scans per outing.

## Robot node

```
roslaunch map_session_logger map_session_logger.launch out_root:=/media/administrator/data/map_sessions [scan_source:=...]
```
On the robot it runs inside `robot.launch` in every mode (`logger`, `sessions_root`, `session_scan_source`:
[deployment.md](deployment.md)).
- `~status` (std_msgs/String JSON, 1 Hz): recording, session, keyframes written / pending, path_m, GNSS fixes, sessions
  closed in this run (FAST-LIO restarts) and the run's total path (`run_path_m`); shown by the navigation GUI.
- `scan_source: ouster_raw` (the default of the node, of `map_session_logger.launch` and of `robot.launch`'s
  `session_scan_source`): `/ouster/points` (os_sensor,
  per-point `t`) deskewed by the node with the FAST-LIO trajectory (pose converted with `~T_body_sensor`). It keeps
  **reflectivity**, which FAST-LIO drops, and the scan frame is os_sensor like the offline sessions. It costs one
  deskew + voxel filter per keyframe (~0.1-0.2 s on a desktop CPU).
- `scan_source: fastlio_body`: `/odometry/fastlio` +
  `/fastlio/cloud_registered_body` (FAST-LIO body = os_imu frame, FAST-LIO's own deskew, intensity only). FAST-LIO
  publishes that topic only with `publish/scan_bodyframe_pub_en: true`: `fastlio.launch body_cloud:=true`, which
  `robot.launch` sets with `session_scan_source:=fastlio_body`.
- `scan_source: fastlio_world`: `/fastlio/cloud_registered` (camera_init frame) moved to the body frame with the pose of
  the same stamp. With `dense_publish_en: false` (lidar_localization's FAST-LIO config) FAST-LIO publishes it already
  downsampled, so the map gets sparser.
- A FAST-LIO restart (respawn after a crash, or lidar_localization restarting it after a divergence: the odometry
  starts again at the origin of a new camera_init frame, `geometry.is_odometry_restart`, the same test as the
  localization guard) closes the session (`end_reason` in session.yaml) and starts a new one: one session = one
  odometry frame, and the builder places each session on its own.
- `recorder.surface.enable` (ouster_raw only): every 3rd cloud while moving, the organized ground rows are decoded
  and deskewed for the surface stream (~7-10 ms per processed cloud on a desktop CPU: ~0.03 cores).
  `recorder.fine.enable` + `~fine_zones_file` (the map version's `products/zones.yaml`): fine voxels in the zones,
  tested with TF `map -> os_sensor` (lidar_localization must be running; without TF only the ceiling detector
  applies). Both on by default, like the sessions of the current map.
- The callbacks only append to buffers. A cloud waits for the odometry that covers it (up to 20 clouds, 2 s: FAST-LIO
  answers late on a busy CPU) and a worker thread takes them in order; `scans_lost` in `~status` counts the clouds
  whose odometry came later than that. The pose check runs before a cloud is decoded, so clouds that are neither a
  keyframe nor used for the surface stream cost almost nothing. A 1 Hz timer settles pending keyframes and fsyncs.
  Recording stops (error log) when the disk has less than `~min_free_gb` (2 GB) free.
- Extrinsics come from tf (`base_link -> scan frame`, `base_link -> gps_link`, waited for 5 s at start) with the URDF
  values as fallback parameters (`~T_base_scan`, `~gnss_antenna_in_base`). The Ouster metadata hash comes from the
  latched `/ouster/metadata` topic.

Status: tested with synthetic FAST-LIO / Ouster / GNSS / IMU topics in the three modes (sessions closed cleanly on
SIGINT, 15 keyframes in 15 s at 1 m/s). Not yet run on the robot, so its CPU there is not measured.

## Offline generator

```bash
python map_session_logger/scripts/session_from_bag.py <bag dir|bag file|bag zip> --out-root <sessions_root> \
    --traj kiss=tum:<kiss_poses_tum.txt>:auto  [--traj fastlio=odom_bag:<fastlio_odom.bag>] \
    [--start S] [--duration S] [--config <logger.yaml>] [--name <session> ...]
```
Python 3.8+, no ROS. `--traj name=kind:path[:offset_s|auto[:max_stamp]]` (kind `tum` or `odom_bag`); one sequential
pass over the bag writes one session per `--traj`. It reads the whole bag, so run it at low CPU and I/O priority
(`nice`, `ionice -c3`) on a shared disk. `--surface` adds the close-range surface stream, `--fine` the fine voxels
(`--fine-zones <products/zones.yaml>` + `--zones-map-traj <traj name>=<a map version's trajectories/<session>.tum of
the same run>` for the map-frame zones; without them only keyframes under a ceiling get fine voxels).

The generator decodes `/ouster/lidar_packets` with ouster-sdk (metadata from `ouster_metadata.json`; the ROS1
`PacketMsg` payload is parsed directly), checks the keyframe policy on the trajectory pose at the scan's last column
time, and only for keyframes computes XYZ, deskews every column to the end of the scan with the trajectory (lerp +
slerp) and hands the scan to `SessionRecorder`, together with `/ouster/imu`, `/gnss/fix` and `/odometry/wheel_fixed`
(if present). Extrinsics come from the bag's `robot_description.urdf` (base_link -> os_sensor, base_link -> gps_link).

### PointCloud2 bags and zipped bags (the lab's 2024 datasets O1-O3)
Bags without packets are read from a `sensor_msgs/PointCloud2` topic (default `/ouster/points`; `timed_points` drops
empty returns, per-point `t` drives the deskew; without a time field the scan is not deskewed). The scan end is
`header stamp + max(t)` (`--cloud-time-base header`, PTP-synced LiDAR) or the **bag record time** (`bag`): in the
2024 lab bags the Ouster header stamps lag ROS time by 1.80 s while `/gnss/fix`, `/imu/data` and the wheel odometry
are stamped in ROS time, and `kiss_icp_pipeline` stamps its poses with the record time, so `bag` + trajectory offset 0
keeps everything on one clock (`auto` picks `bag` when the two differ by > 0.5 s; the median record lag is stored in
`stats.cloud_record_minus_scan_end_s`). IMU axes are rotated into the scan frame with the URDF (`base_link` -> the
IMU message's frame), the Ouster metadata (`os_imu`) or `--imu-rotation`. Topics match with or without the leading
slash (the O3 bag records the UM7 as `imu/data`; O2 has no IMU at all, so that session has no gravity priors).
Extrinsics: the bag folder's URDF, `--urdf <file>` and the `--antenna-in-base` / `--T-base-scan` overrides
(`--extrinsics-note` is stored with them).
A **zipped bag** is read in place (`bagstream.ZipBagReader`: records parsed while inflating, file order = record
order, CRC checked at the end): for the lab datasets that reads the 21 GB zip once instead of writing a 55 GB bag to
disk and reading it back.
```bash
python map_session_logger/scripts/session_from_bag.py <O1 dataset folder>/O1-2024-03-06-17-30-39_bag.zip \
  --out-root <sessions_root> --name husky_a200_2024-03-06_17h30m_O1_kiss --traj kiss=tum:<kiss_poses_tum.txt>:0 \
  --cloud-time-base bag --imu-topic /imu/data --wheel-topic /husky_velocity_controller/odom \
  --urdf <a 2026-11-30 bag folder>/robot_description.urdf --antenna-in-base 0.0062,0,0.725
```
The 2024 bags have no URDF or tf: the 2026 URDF gives os_sensor and the UM7 `imu_link`. The antenna sat right below the
LiDAR until May 2024 (the datasets' `details.txt`) and is assumed 0.10 m below os_sensor. RTK fixes keep their
covariance.

### Time conventions (verified)
- KISS-ICP 1.3 deskews to the **end** of the scan (a synthetic call of its `Preprocessor` leaves the t = 1 point
  unchanged), while `husky_kiss.py` stamps each pose with the **first** column time. The pose therefore refers to
  stamp + (w - 1) / w / 10 Hz = **+0.0999 s** (`:auto`). Check on the walk-test bag: consecutive keyframes overlay with
  a median nearest-neighbor distance of 0.079 m with +0.0999 s, against 0.107 m (0 s) and 0.111 m (+0.2 s).
- FAST-LIO `/odometry/fastlio` is the pose of `body` = os_imu; the generator converts it to os_sensor with the
  metadata's `imu_to_sensor_transform` (T_imu_sensor translation (-0.006253, 0.011775, -0.007645) m) with no time
  offset: the pose refers to its own stamp (FAST-LIO's rotation against the Ouster gyro: 0.000-0.001 s on three runs).

## Sessions from the multispectral captures (`session_from_mult.py`)

The multispectral capture sessions (`mult_*` folders written by `multispectral_acquire`, February-November 2026,
~13 km) keep, per camera frame (~1 Hz), the Ouster cloud **cropped to the camera field of view** (64 × 79 points,
~36 × 22 deg looking forward, captured in ~8 ms of the sweep), the EKF odometry (`odom/`, and `odom_repaired/` where
the left-encoder fault was repaired with LiDAR pair registrations), the GNSS fix and, from 2026-11-30 on, the IMU
streams, `tf_static.yaml` and `ouster_metadata.json`. `scripts/session_from_mult.py` turns one into a
`map_session/1` session (the input folder is only read):
```bash
python map_session_logger/scripts/session_from_mult.py <capture folder>/mult_<date>_<time> --out-root <sessions_root> \
  [--interval N|all] [--odom auto|odom|odom_repaired] [--yaw auto|gyro|odom] [--steps <frame,step_m[,dyaw_rad] csv>] \
  [--lo <sparse_lo param>=<value>] [--max-frames N] [--name NAME] [--info]
```
- Trajectory: `sparse_lo.SparseLidarOdometry`, scan-to-local-map point-to-plane ICP (60 m / 120 frames of path,
  0.15 m map voxels, newest observation per voxel) regularized by the frame-to-frame motion prior (a MAP estimate):
  the directions a 36 deg wedge cannot observe fall back to the prior instead of drifting. Corrections beyond
  3 sigma of the prior with < 80 % inliers are rejected (`gated`), and < 30 % inliers keeps the prediction. Prior:
  distance from the odometry (`odom_repaired/` when present) or `--steps`; yaw from the Ouster gyro (bias = median
  while standing still) when `imu_ouster/samples.csv` exists, else the stored EKF yaw (UM7 magnetometer, disturbed
  near buildings, so a wider sigma). No deskew (8 ms of sweep: < 1 cm at 1 m/s).
- Time: the odometry header stamp pairs the frames; when the LiDAR clock is unix (PTP; captures from 2026-11-30 on)
  the frame time is the LiDAR timestamp + camera-FOV time, else the odometry stamp. Recording pauses (gaps > 10 s)
  split a capture into intervals: one session each with `--interval all`, by default the longest.
- Extrinsics: `tf_static.yaml` when present, else the 2026-11-30 URDF (`--T-base-scan`, `--antenna-in-base`,
  `--extrinsics-note`). Keyframes: every moving frame (≥ 0.5 m or 5 deg). Name `husky_a200_<date>_<time>_mult`, with
  `_<interval>` when the capture has several intervals.
- `session.yaml` `sensor.lidar_fov_deg` (~[35, 22], measured on the first cloud) marks the session as narrow-FOV:
  the map builder then verifies its loops with the wedge as the source against the full-FOV sessions
  ([umh_map_builder.md](umh_map_builder.md), step 5).
- Cost: 0.25-0.5 s per frame on one desktop core, ~2-3 CPU-h for all ~24 k frames. Needs scipy.

Accuracy against the SLAM sessions of the same runs (2026-11-30 outings, map v0005; seg-ATE = position RMSE after a
rigid 2D fit of each window of path, median / p90; for the day run, LiDAR pair distances replaced its SLAM-derived
`odom_repaired/`):

| trajectory | 20 m | 50 m | 100 m | 200 m |
|---|---|---|---|---|
| day, gyro yaw (whole run, 2019 frames) | 0.04 / 0.13 m | 0.07 / 0.37 m | 0.15 / 0.51 m | 0.41 / 0.89 m |
| night, gyro yaw (whole run, 1746 frames) | 0.03 / 0.24 m | 0.11 / 0.41 m | 0.29 / 0.62 m | 0.59 / 1.0 m |
| day, stored EKF yaw (first 600 frames) | 0.07 / 0.44 m | 0.12 / 1.3 m | 1.2 / 3.8 m | 7.0 / 10.8 m |

Without the Ouster IMU (every capture before 2026-11-30) the trajectory is locally good but drifts in heading
(~1 % over 100 m; still far better than the stored odometry: the night capture of 9 March 2026, `03-night/mult_09-03-2026_18h48m`, against its GNSS, rigid fit over
the whole run, median 7 m against 19 m) and, with no gravity reference, in **height**: meters over a few hundred meters
(that capture: |z - DTM| p95 8 m after the map build; a tighter tilt prior halves the revisit error but does not remove it).
Such sessions place and extend the driven paths and the graph, but they spoil the elevation and traversability layers
where they overlap the map (that capture added to v0005: driven-blocked cells of O1-O3 4 % -> 9-12 %); the 2026-11-30
sessions (gyro + accelerometer) do not (their driven-blocked 1.9 %; the map's 2.0 % -> 1.5 %). Code:
`src/map_session_logger/mult.py` (reader of the capture folders: both cloud layouts, clock detection, intervals,
motion prior, `generate_session`) and `sparse_lo.py`; tests `test/test_mult.py` (synthetic capture folder: decode,
reader, gyro prior, LiDAR odometry against a biased prior, round trip through `Session`, FOV marker).

## Tests
```bash
TMPDIR=<local disk> python -m unittest discover -s map_session_logger/test     # 50 tests, ~25 s (test_offline needs rosbags)
```
Python 3.8 or 3.12. TMPDIR must be on a local disk: the writer tests fsync many small files.
