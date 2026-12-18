# lidar_localization

Localization of the Husky in the prior UMH map (`<map_root>/<version>`, built by [umh_map_builder](umh_map_builder.md)):
FAST-LIO bringup, global (re)localization, scan-to-map tracking that publishes `map -> odom` with a covariance, and a
divergence guard that publishes a status for the planner (`OK` / `DEGRADED` / `OUT_OF_MAP` / `LOST`) and restarts
FAST-LIO when it fails.

The algorithms are plain Python 3.8+ modules (`src/lidar_localization/`, no ROS); the node is a thin rospy wrapper.
They reuse `umh_map_builder` (KISS-ICP C++ registration, the loop-closure verification checks, Scan Context,
bird's-eye correlation, geodesy) and `map_session_logger` (SE(3) helpers, range images, PointCloud2 decoding).

## Method and why

Own implementation on the builder's code, with FAST-LIO as the motion prior. Alternatives considered:
- **hdl_localization** (+ hdl_global_localization): its own UKF + NDT odometry at scan rate (about the CPU of another
  FAST-LIO), it needs ndt_omp / fast_gicp / PCL builds that are not in stock Noetic, it has no divergence guard, and
  its global localization lacks the structure checks the builder already validated on these runs.
- **FAST_LIO_LOCALIZATION**: the same idea as here (FAST-LIO + periodic scan-to-map ICP publishing
  `map -> camera_init`), but it needs open3d (a large dependency), has no global localization (RViz initial pose
  only), no verification against wrong locks, no status and no guard.

Here FAST-LIO already runs, one registration of a ~3000-point local submap per second against the map tiles costs
~0.1 s of one core, and relocalization reuses the builder's verified-loop machinery. The only extra dependencies are
`kiss-icp==1.3.0` and `scipy` (cp38 wheels, the same as the builder).

## How it works

**Frames.** FAST-LIO publishes `camera_init -> body` (body = `os_imu`); camera_init is a separate TF tree. The node
estimates `T_map_ci` (camera_init in the map) and publishes **the only `map -> odom`**:
`T_map_odom = T_map_ci T_ci_body(t) T_body_base inv(T_odom_base(t))`, with the robot EKF's `odom -> base_link` (TF,
`ekf_se_odom`) at the same stamp `t` (the FAST-LIO stamp; if the EKF has not published that stamp yet, both are taken
at the EKF's latest stamp, when it is less than 0.3 s away). Like AMCL, the transform is stamped
`t + transform_tolerance` (launch default 0.1 s; `robot.launch` uses 0.3 s, which TEB needs).

**Tracking** (`localizer.py`). The deskewed FAST-LIO scans (`/fastlio/cloud_registered`, 0.5 m voxels) form a rolling
local submap: a scan every 1.5 m / 10 deg over the last 25 m of path (at most 40 scans) plus the scans of the last 1 s,
each thinned to ≤ 2500 points. The submap (0.5 m voxels, ≤ 3000 points) is registered from the prediction against the
map points within 60 m: every 1 s while `OK`, every 0.5 s while the lock is tentative, a registration failed or the
status is not `OK`, and every 5 s while a confirmed lock stands still (< 0.3 m since the last registration). The
registration is a coarse-to-fine robust point-to-point ICP (KISS-ICP core, correspondence distance 1.0 then 0.5 m) on a
KISS voxel map of 0.3 m voxels with up to 20 points each (`track_target_voxel_m`, `track_target_max_points`), rebuilt
every 15 m. This target is denser than KISS-ICP's usual 1 m / 8 points, which keeps about one point per 0.35-0.5 m of
surface: on the night-in-day evaluation the median error drops from 7.0 to 2.6 cm at the same tracking CPU
([Validation](#validation-2026-11-30-outings)). A registration passes with overlap ≥ 0.3, inliers ≥ 0.5,
RMSE ≤ 0.12 m and, on the vertical structure alone, ≥ 80 points with overlap ≥ 0.25 and inliers ≥ 0.5. While the
covariance is wide (σxy > 0.6 m or σyaw > 3 deg, for example after a stretch outside the map), the ICP is replaced by a
verified bird's-eye search around the prediction, as in relocalization but without Scan Context.

**Fine-map zones** (`fine_enable`, default false). Near the version's fine tiles (`tiles_fine/`: fine voxels recorded
in the fine-map zones, that is corridors, arcades, doors and the lab; ≥ 2000 fine points within `fine_radius_m`), the
tracking target takes the fine voxels within `fine_radius_m` (20 m) and the 0.2 m tiles beyond, in a 0.3 m / 20-point
voxel map rebuilt every 5 m. `zone_dense_target` (default false) is a control: the same voxel map built from the
0.2 m tiles inside the zones of `products/zones.yaml`; with the default target density it differs from the default
only in the 5 m rebuild distance. Registrations log the target mode (`target`: coarse / fine / dense). Both stay off:
at the query's 0.5 m FAST-LIO downsampling the fine voxels add no accuracy over the dense target.

**Filter** (`filter.py`). `T_map_ci` is smoothed by a 6-DoF Kalman filter whose covariance refers to the robot's
current position: moving re-centers it (a yaw error becomes a lateral error) and adds FAST-LIO drift per meter
(0.08 m/√m horizontal, 0.03 m/√m vertical, 0.0015 rad/√m yaw; a small drift per second while standing still). Each
registration measures the correction directly. Its covariance comes from the point-to-plane information matrix
(scaled to 30 effective residuals of std max(RMSE, 3 cm), plus floors of 5 cm / 0.25 deg), so in corridors
registrations only correct across. Innovations beyond χ²(6) 99.9 % are rejected; three in a row widen the covariance
(1 m / 3 deg), so the next registration becomes a verified search. The published `~pose` covariance is this
covariance at base_link (ROS order x y z rx ry rz).

**Global (re)localization** (`relocalization.py`) runs while there is no lock: every 2 s, backing off to 20 s, and only
after 1.5 m of motion, 30 s or a new prior. A request of the operator (`/initialpose` or `~relocalize`: «Relocalizar en
el mapa» and «Relocalización global» in the GUI) tries at once, also standing still, and restarts the back-off. The query is the local submap (0.3 m voxels, ≤ 15 000 points), the gravity
direction (accelerometer averaged in the FAST-LIO frame over ~20 s, horizontal bias 0.24 m/s² removed) and a Scan
Context descriptor of the last 1 s of scans, computed exactly like the map's (64 × 360 range image -> leveled
points -> 20 × 60). Hypotheses come from at most one kind of prior (the first available in this order) and from
Scan Context:
- **Operator prior** (`/initialpose`, map frame, with its covariance, floored at 0.5 m / 5 deg): a bird's-eye search
  around it, ±min(3σ + 3 m, 25 m) in position and ±3σ in yaw (at least ±5 deg; the full circle above σ = 60 deg).
  It is propagated with the odometry and dropped after 60 s.
- **Odometry bridge** after a FAST-LIO failure: the frozen `map -> odom` composed with the EKF's `odom -> base_link`,
  σ = 1 m + 15 % of the distance driven meanwhile.
- **GNSS prior** (NavSatFix younger than 3 s with 1σ ≤ 15 m, floored at 2 m; never its altitude; lever arm from the
  TF / URDF): a bird's-eye correlation of the vertical structure (0.5 m grid, 3 deg steps over 360 deg,
  ±min(3σ + 3 m, 25 m)) around the fix; the 4 best distinct peaks.
- **Scan Context**: inside the prior region when there is a prior, else the ring-key top-25 of the whole map
  (distance ≤ 0.30); up to 6 keyframes, each refined by a bird's-eye search (±8 deg, ±10 m) around it. When its
  registration overlaps but fails on the inliers, it is verified again from its pose turned by ±6 deg (at most 4 such
  retries per attempt): in repetitive places the refinement can be ~8 deg off, and the ICP converges within ~6 deg.

Up to 10 hypotheses per attempt are verified like a builder loop closure: ICP (1.5 -> 0.8 -> 0.4 m) of the query
against the map within 50 m, then overlap ≥ 0.35, inliers ≥ 0.6, RMSE ≤ 0.10 m, the same on vertical structure only
(≥ 150 points, overlap ≥ 0.3, inliers ≥ 0.6: the ground plane matches anywhere), and a non-degenerate translation
(minimum eigenvalue ≥ 0.03). **A wrong lock is far worse than no lock**, so a lock also needs:
- no other distinct pose (≥ 3 m or ≥ 15 deg away) that *fits* (passes everything except the degeneracy check) with a
  score (structure overlap × inliers) within a factor 1.25. With an operator prior (a guess), whole-map Scan Context
  candidates are verified too, so that a prior pointing at a look-alike place cannot produce a lock; GNSS and bridge
  priors are measurements, so only alternatives inside their region compete;
- a score ≥ 0.7, a bird's-eye peak at least 1.05 times the best peak more than 2 m away (prior hypotheses), and GNSS
  consistency (antenna within 3σ + 10 m of a fix younger than 3 s; an operator prior overrides this gate). With an
  operator prior a lower peak ratio is checked by verification instead: the lock is taken when the winner is inside the
  operator's window (3σ of its pose: 9 m / 60 deg with the GUI's 3 m / 20 deg), nothing else fits, and each distinct
  bird's-eye peak inside the window within 1.05 of the winner's (at most 8; more is refused) was verified and does not
  fit. Peaks outside the window do not count: the operator ruled them out. GNSS, bridge and tracking priors keep the
  peak test;
- **confirmation**: the lock is tentative (`DEGRADED`) until 3 tracking registrations agree over 5 m of motion (or
  8 s standing still if no other place fitted at all); a failed or contradicting registration drops it.

**Divergence guard** (`guard.py`) on the FAST-LIO odometry. A **failure** is a jump (displacement > 2.5 m/s × dt +
0.3 m, or a turn > 150 deg/s × dt + 5 deg), a horizontal speed > 2.5 m/s or a vertical speed > 0.5 m/s held 0.3 s
(0.5 s windows), a LiDAR speed > 1.6 × wheel speed (`/odometry/wheel_fixed`) + 0.6 m/s for 1.5 s, lost data (more than 1 s between the
stamps of two IMU messages, 2 s between two odometries) or silence (`silence_fail_s`: nothing received for 4 s). Late
messages are not a failure: after a long step of the localization, or when the computer stalls, they arrive with
continuous stamps, and silence counts from the end of that step. Missions do not wait for the 4 s, they stop when the
pose is 1 s old. A **warning** (`DEGRADED`) is a vertical speed > 0.25 m/s, short silences (IMU > 0.25 s, odometry >
0.35 s), or the wheels moving (> 0.3 m/s) while the LiDAR is still for 5 s. A failure ends the odometry *segment*:
`map -> odom` is frozen at 0.2 s before the onset (the EKF odometry carries the pose on), the status becomes `LOST`,
FAST-LIO is killed (`~restart_fastlio`, its launch respawns it; at most every 30 s), and the new FAST-LIO run
(detected as a reset to the origin of a new camera_init) or the old one, once clean for 3 s, is re-anchored by a
relocalization around the bridged pose.

**Status** (`/localization/status`, `diagnostic_msgs/DiagnosticStatus`: `message` is the status, `level` 0 / 1 / 1 / 2,
`values` carry the reason, σ, lock state, map distance, registration counts and FAST-LIO health). The route manager's
reaction to each status is in [nav_bringup.md](nav_bringup.md) (route manager).

| status | meaning | planner |
|---|---|---|
| `OK` | locked and confirmed, registrations good, σxy ≤ 0.5 m, σyaw ≤ 2 deg | go |
| `DEGRADED` | tentative lock, registrations failing (4 in a row, or failing with none good for 15 s), odometry warnings, σ above the OK limits, GNSS disagreeing for 20 s | slow down, no new route |
| `OUT_OF_MAP` | locked, > 15 m from where the map was recorded (back below 10 m) and too uncertain: σxy > 1 m or σyaw > 4 deg (`outside_max_sigma_*`) | stop |
| `LOST` | not localized yet, FAST-LIO failure, lock dropped (σxy > 15 m) | stop |

**Outside the map** (> `out_of_map_m` 15 m from its keyframes, until back within `in_map_m` 10 m) the robot may go on, to explore:
- the pose follows the odometry, corrected by the RTK fixes (NavSatFix status 2 with σ ≤ `gnss_outside_sigma_m` 0.5 m; 1 Hz, the
  antenna's position with its lever arm, as a measurement of 0.3 m at best) and by the registrations that still pass against
  the edge of the map. RTK float and standalone fixes do not correct it;
- the status is `OK` or `DEGRADED` by the same limits as inside, with the reason `outside the map: RTK` or `odometry`
  (`in_map` and `map_distance` in the `values`). With RTK there is no limit of distance; on odometry alone the
  uncertainty grows and it stops after some 80 m (`OUT_OF_MAP`);
- `outside_max_sigma_xy_m: 0` brings back the former rule: always `OUT_OF_MAP` beyond 15 m.

## Interfaces

| | |
|---|---|
| in | `/odometry/fastlio`, `/fastlio/cloud_registered` (`~cloud_in_world: true`; or `~cloud_topic: /fastlio/cloud_registered_body` with `~cloud_in_world: false`), `/ouster/imu`, `/odometry/wheel_fixed`, `/gnss/fix`, `/initialpose` (map frame), TF `odom -> base_link`, static `base_link -> os_imu`, `base_link -> gps_link` (URDF values as fallback parameters `~T_base_body`, `~antenna_in_base`) |
| out | TF `map -> odom` (`~publish_tf`, default true); `/localization/pose` (`PoseWithCovarianceStamped`, base_link in map, at each FAST-LIO odometry message while locked, 10 Hz); `/odometry/global` (the same as `nav_msgs/Odometry`); `/localization/status` (latched, on every change and at least every 0.5 s); `/diagnostics` (≤ 1 Hz); `/localization/events` (`std_msgs/String`, JSON: locks, failures, restarts) |
| services | `/localization/relocalize` (`std_srvs/Trigger`): drop the lock and relocalize at once, also standing still |
| params | `~map_root`, `~map_version` (default `LATEST`), `~place_db` (default `<map_root>/cache/lidar_localization/<version>_placedb.npz`, built on first start from the builder's descriptor cache or the sessions), frames, topics (`~odometry_topic`, `~cloud_topic`, `~imu_topic`, `~wheel_topic`, `~gnss_topic`, `~initialpose_topic`), `~fastlio_node` (`/laserMapping`), `~restart_fastlio`, `~transform_tolerance`, `~icp_threads` (2), and every key of the module defaults (`LOC_DEFAULTS`, `RELOC_DEFAULTS`, `FILTER_DEFAULTS`, `GUARD_DEFAULTS`, `BUFFER_DEFAULTS`; `config/localization.yaml` repeats the ones that matter on the Husky) |

## Files

| path | |
|---|---|
| `src/lidar_localization/maps.py` | map version (tiles, georeference, keyframes, coverage), place database |
| `src/lidar_localization/relocalization.py` | hypotheses (bird's-eye search, Scan Context), verification, ambiguity |
| `src/lidar_localization/filter.py` | correction filter, registration covariance |
| `src/lidar_localization/guard.py` | divergence guard |
| `src/lidar_localization/buffers.py` | pose buffer, local submap, gravity estimator |
| `src/lidar_localization/localizer.py` | the state machine (segments, lock, tracking, status, map -> odom) |
| `src/lidar_localization/offline.py`, `evaluation.py` | offline driver with fault injection; ground truth and metrics |
| `nodes/lidar_localization_node` | rospy wrapper |
| `launch/fastlio.launch`, `config/fastlio_os1_128.yaml` | FAST-LIO with the robot's config (respawn; arg `body_cloud` adds `/fastlio/cloud_registered_body`) |
| `launch/localization.launch`, `config/localization.yaml` | the node (arg `transform_tolerance`, default 0.1 s; 0.3 s for navigation) |
| `launch/bringup.launch` | FAST-LIO + wheel_odom_fix + localization |
| `tools/build_place_db.py` | place database of a map version ahead of time |
| `tools/replay_eval.sh`, `record_fastlio.py`, `cpu_monitor.py`, `imu_fault_relay.py` | DEV: live bag replay with CPU per node, FAST-LIO recording, IMU fault injection |
| `tools/eval_offline.py`, `eval_suite.py`, `eval_live.py` | DEV: offline evaluation of one scenario / of the whole validation suite; evaluation of a live replay (status, errors, TF check, CPU) |
| `test/` | unit tests (`sim.py`: synthetic ray-cast world on `umh_map_builder/test/sim_world.py`) |

## Run it

On the robot, `robot.launch mode:=localize` is the normal way ([deployment.md](deployment.md)); it sets
`transform_tolerance` to 0.3 s. The layer alone, and a forced relocalization:
```bash
roslaunch lidar_localization bringup.launch map_root:=/home/administrator/maps/umh   # FAST-LIO + wheel_odom_fix + node
rosservice call /localization/relocalize
```
The node needs the robot's EKF publishing `odom -> base_link` and must be the only `map -> odom` publisher. Only one
FAST-LIO may feed it: `~fastlio_node` is the one it restarts.

Place database of a version ahead of time (Python 3.8 or 3.12, no ROS; `deploy/push_to_robot.sh --map <version>`
does it before pushing a map):
```bash
python lidar_localization/tools/build_place_db.py --map-root <map_root> --version <version> --out <placedb.npz>
```

**Offline evaluation (dev only).** `tools/replay_eval.sh` replays a bag of raw Ouster packets live through
[husky_nav_replay](husky_nav_replay.md) and FAST-LIO (private master :11441, bag clock), with a CPU monitor per node.
Mode `record` only records FAST-LIO's `/odometry/fastlio` and deskewed scans (`record_fastlio.py`); mode `localize` adds
wheel_odom_fix and this node (arguments after `--` go to `localization.launch`) and plays the bag's `/tf`, `/gnss/fix`,
`/joint_states` and `/imu/data`. `IMU_FAULT="<start s> <duration s>"` drops FAST-LIO's IMU in that window. The script
sources the development workspace (the replay package and a FAST-LIO build of its own) by fixed paths.
```bash
lidar_localization/tools/replay_eval.sh <bag dir> <out dir> record|localize [rate] [start] [duration] -- \
  map_root:=<map_root> map_version:=<version> place_db:=<placedb.npz>
```
`tools/eval_offline.py` feeds such a FAST-LIO recording and the bag's light topics (`small.npz`: Ouster IMU, wheels,
GNSS, the robot's `odom -> base_link`, extracted by the KISS-ICP evaluation script `husky_kiss.py`, which is not in
this repo) through the same `Localizer`, without ROS; `eval_suite.py` runs the scenarios of the
[validation](#validation-2026-11-30-outings) on the 2026-11-30 inputs (paths in the script) and writes `suite.md`.
```bash
python lidar_localization/tools/eval_offline.py --rec <run>/fastlio_rec --small <small.npz> --map-root <map_root> \
  --version <version> --db <placedb.npz> --gt <trajectory.tum> [--gt-version <version>] --out <dir> \
  [--start S --duration S] [--no-gnss] [--gnss-offset DX DY] [--prior T:X:Y:YAW:SXY:SYAW] \
  [--fault diverge:T|jump:T:DX:DY:DYAW|gap:T:DUR] [--odom-from <another FAST-LIO run.bag>] [--set key=value]
python lidar_localization/tools/eval_suite.py --out <dir> [--jobs 3] [--only <prefix>]
```

**Tests**: 24 unit tests (filter, guard, buffers, evaluation; fine tiles, zones and target modes; on the synthetic
ray-cast world: GNSS-prior and global relocalization, wrong operator prior and inconsistent GNSS refused, periodic
corridor refused, the full state machine with drifting odometry, divergence -> LOST -> restart -> re-anchored). They
pass on Python 3.8 and 3.12 and take a few minutes:
`OMP_NUM_THREADS=1 python -m unittest discover -s lidar_localization/test`.

## Validation (2026-11-30 outings)

**Setup.** Each bag was replayed once at 1× (`replay_eval.sh record`, with the robot's FAST-LIO config), and the
recordings fed the same `Localizer` offline for 44 scenarios (`eval_suite.py`). End-to-end ROS runs
(`replay_eval.sh localize`: the node, wheel_odom_fix, the bag's TF) give the CPU, the TF check and a real FAST-LIO
restart. Map **v0001 = the day outing only** (place database of 1805 keyframes), so the night outing is localized in a
map it did not build.

**Ground truth.** For the night outing, its corrected trajectory in v0002 (keyframes, ~1 per meter), re-expressed in
v0001 through the day keyframes within 20 m (`evaluation.reexpress`; spread of the 5 estimates median 1 mm, p95 1 cm;
defined for 94 % of the night keyframes). For the day (a sanity check in its own map), v0001's KISS-ICP-based day
trajectory, which has a KISS glitch of up to 0.5 m at t = 451-490 s. The map pose of os_sensor is compared at the
ground-truth stamps.

### Night localized in the day-only map (main result)

| run | OK | DEGRADED | OUT_OF_MAP | LOST | first lock / confirmed | xy error when OK, median / p95 / max |
|---|---|---|---|---|---|---|
| offline, default target (0.3 m / 20 points) | 91.0 % | 0.5 % | 8.5 % | 0.1 % | 1.0 s / 9.1 s | 0.026 / 0.117 / 0.31 m |
| offline, 1 m / 8-point target | 91.0 % | 0.5 % | 8.5 % | 0.1 % | 1.0 s / 9.1 s | 0.070 / 0.141 / 0.37 m (yaw 0.08 / 0.44 / 1.08 deg) |
| live ROS replay, 1 m / 8-point target | 91.4 % | 0.5 % | 8.1 % | 0.06 % | 0.4 s / 8.9 s | 0.070 / 0.148 / 0.37 m (yaw 0.08 / 0.49 / 1.09 deg) |
| day in v0001 (sanity), 1 m / 8-point target | 99.6 % | 0.4 % | 0 | 0.1 % | 1.0 s / 9.0 s | 0.070 / 0.150 / 0.61 m without the ground-truth glitch |

- The live replay and the offline run of the same core agree, so the offline suite stands for the node.
- The night starts indoors with no GNSS fix (first fix at 293 s): the first lock is global (Scan Context), 0.4-1 s.
- All 1629 registrations were accepted, with every target; the published σxy had a median of 5.4 cm.
- Out of the map (night > 15 m from the day keyframes at t = 752-852 s and 1261-1308 s): status `OUT_OF_MAP`, errors
  median 0.08 m, p95 0.22 m (registrations against the visible map edge kept passing). With registrations disabled
  outside (odometry only), the error grew to 2.1 m after 90 m (σxy 0.95 m at re-entry); back within 10 m the first
  registration was a verified bird's-eye search around the prediction, it corrected 2.1 m, and the status was `OK`
  again 0.1 s after re-entering.
- The day's largest yaw errors are at fast pivot turns, where a few tens of ms of stamp mismatch between FAST-LIO and
  the KISS-based ground truth show up.

**Tracking target.** The default 0.3 m / 20-point voxel map halves the error of the 1 m / 8-point one in the lab
corridor (ground-truth keyframes in the first and last 55 m of the night run: median 2.9 against 5.8 cm, p95 4.5
against 7.9 cm) and outside it (2.6 against 7.3 cm median), with the same statuses and less tracking CPU (21.7 against
23.5 s over the night run). Fine tiles within 20 m (`fine_enable`) and the dense target inside the zones only
(`zone_dense_target`), both measured with the 1 m / 8-point target elsewhere, reached the same 2.9 cm in the corridor. On map
v0005, where both outings are in the map, the median in-map error went from 10.9 to 2.2 cm (night) and from 9.4 to
2.9 cm (day).

### Cold starts (night, 150 s from T; offline)

Nine start times (0-1550 s) with four variants each: GNSS, no GNSS, a wrong operator prior (30 m off, heading 90 deg
off, σ 3 m / 10 deg, no GNSS) and GNSS biased by 40 m. **No wrong lock in 36 cold starts**: the largest xy error
while holding any lock, tentative included, was 0.37 m.
- With a GNSS fix (293 s to ~1500 s of the outing), the first lock takes ~2 s and is confirmed in 7.7-10.5 s.
- Without GNSS, the lock takes 1-26 s (~2 s in most starts), except in a long passage with columns every ~6 m (start
  at 300 s): positions 6 m apart verify alike, so the lock is refused as ambiguous until the robot leaves it (82 s).
  The same happened on the day bag at t ≈ 100 s, where the best-scoring hypothesis was the wrong one, 6 m off, so
  refusing was right.
- With the wrong operator prior there is no lock inside its region (nothing fits there; the true place fits outside it
  and is refused), then a correct global lock once the prior expires (60 s), after 16-82 s; in 3 of 9 starts earlier,
  when the prior, propagated with the odometry along its wrong heading, came to contain the true pose.
- With GNSS biased by 40 m (its usual σ 3.6-5.6 m), the six starts with fixes available got no lock within the 150 s
  (four) or a late one (122-142 s, two): every place near the fix fails, and the true place fails the GNSS gate. In
  the two late ones the fixes dropped out for a while and the lock came from Scan Context; the biased GNSS then
  disagreed, which is reported (`DEGRADED` after 20 s). An operator prior overrides the GNSS gate.

### Divergence guard and FAST-LIO restart

| scenario | detection | LOST | re-lock after restart | confirmed |
|---|---|---|---|---|
| **real**: the robot's FAST-LIO run that diverged on the day bag (z to -74 m), used as the odometry (offline, restart simulated in 4 s) | t = 1033.05 s, the first diverged sample ("jump 1.57 m in 0.16 s"); `map -> odom` frozen at 1032.7 s | 5.1 s | 1.1 s (bridge prior) | 5.3 s later |
| injected divergence (night, 500 s: sinking + sliding, accelerating) | 1.45 s after the onset ("speed 4.3 m/s") | 5.0 s | 1.0 s | 5.9 s later |
| injected jump 3.6 m / 10 deg (night, 1000 s) | at the jump | 5.1 s | 1.1 s | 5.8 s later |
| injected 3 s IMU / odometry outage (night, 1200 s) | 1.1 s after the last IMU sample | 4.0 s | 1.1 s | 6.0 s later |
| **live ROS**: IMU to FAST-LIO dropped for 3 s at 1030 s of the day bag | 0.7 s after the drop ("imu_gap 1.0 s"), FAST-LIO killed, respawned and reset 2.3 s later | 3.4 s | 1.1 s (bridge prior, 0.6 s of computation) | 5.6 s later |

In every fault scenario the largest error while locked stayed below 0.6 m (most below 0.4 m), and no `OK` sample had
an error above 2 m.

### CPU and TF

Live replays on a desktop i7-11700 (cores = CPU time / wall time, `cpu_monitor.py`), with the 1 m / 8-point target:
- `lidar_localization` (2 ICP threads): 0.157 cores on average over the 29 min night run (p95 0.30, max 0.48), RSS
  395 MB; 0.129 on the 4 min fault run (max 0.84 during relocalizations).
- FAST-LIO (`laserMapping`) 0.54 cores on average (p95 1.00); `wheel_odom_fix` 0.016.
- The algorithm alone (offline, one ICP thread) takes 0.09-0.14 cores while tracking; a registration costs ~0.1 s of
  CPU, a relocalization attempt 0.5-5 s. While not localized and retrying with a GNSS prior that never verifies, it
  averages up to ~0.3 cores (attempts back off to every 20 s).

On the robot's i7-9700TE (lower clocks), roughly 1.5-2× that is expected: ~0.25-0.3 cores on average for the node,
inside the one-core budget next to FAST-LIO. This is an estimate; the robot has not been measured.

In the live night run, `map -> odom` came only from `/lidar_localization` (10 Hz) and `odom -> base_link` only from the
EKF (the bag); composing them reproduces `/localization/pose` (median 1e-10 m; max 1.6 cm in the few messages where
the EKF's stamp was not available yet and its latest stamp was used for both).

## Robot deployment

`deploy/` installs the package with the overlay ([deployment.md](deployment.md): packages, FAST-LIO build, pinned
Python wheels). This package needs on the robot:
- the map: `<map_root>/<version>/` (tiles, georef, graph, manifest; tiles 116 MB for v0001) and the place database in
  `<map_root>/cache/lidar_localization/` (4.2 MB for v0001). `push_to_robot.sh --map <version>` builds it on the PC and
  pushes it with the builder's descriptor cache (`<map_root>/cache/<fingerprint>/`), from which the node can also
  rebuild it at start-up; without either, only GNSS and operator priors relocalize.
- Start-up: the map loads in ~1 s from an SSD (4.8 M points, ~400 MB RSS for the node).

**husky_manager.** On the robot nothing else publishes `map -> odom` (`ekf_se_map` runs with `world_frame: odom` and
its TF remapped to `/tf_redundant`; checked in the 2026-11-30 bags), so the node runs next to the robot's localization
unchanged. After a FAST-LIO failure the map pose is carried by the EKF's `odom -> base_link` until the relocalization,
so its drift matters here: ~3 % of the distance with `ekf_se_odom` on `/odometry/wheel_fixed`, ~30 % with the
controller's odometry ([wheel_odom_fix.md](wheel_odom_fix.md)).

## Open issues

- Not yet run on the robot: TF timing with the live EKF, FAST-LIO respawn under the robot's launch, the node's CPU
  and RSS with the 0.3 m / 20-point target and the multispectral capture running.
- Periodic places (colonnades, rows of identical posts) delay the lock without GNSS until the robot leaves them
  (82 s in one cold start); a longer query submap along the passage would resolve some earlier.
- A GNSS receiver biased beyond its reported σ prevents any lock while it stays consistent with itself; an operator
  prior overrides it. Multipath beyond 3σ + 10 m was not seen on these runs.
- Outside the map on odometry alone the covariance grows with the drift model
  tuned on these runs (0.95 m reported against 2.1 m actual after 90 m without registrations: ~2σ).
- A relocalization holds the GIL and the node lock for up to a few seconds (only while not localized; the frozen
  `map -> odom` keeps being published).
- The divergence guard catches jumps, speed and vertical runaways, wheel disagreement and gaps immediately, but a slow
  drift below those thresholds is only caught by the registrations (inside the map).
- Absolute accuracy includes ground-truth and timing effects (the FAST-LIO against KISS-ICP stamp offset is ±0.05 s
  uncertain; at 1 m/s that is 5 cm).
- Scan Context needs the map sessions' range images (builder cache or sessions) for the place database; without it,
  only GNSS and operator priors relocalize.
- The robot's FAST-LIO divergence on the day bag is not explained: its odometry stamps leave the 10 Hz cloud grid right
  at the divergence (shorter scans), and an offline replay of the same bag did not diverge (FAST-LIO is not
  run-to-run deterministic).
