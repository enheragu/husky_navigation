# wheel_odom_fix

`/odometry/wheel_fixed` (nav_msgs/Odometry, `odom` → `base_link`, **no TF** by default) from the wheels
(`/joint_states`: encoders when slow, command when fast) and the UM7 heading (`/imu/data`), published at the
`/joint_states` rate. It replaces `/husky_velocity_controller/odom`, which needs both encoders, while they are faulty.

## The problem
Both encoders lose counts when their motor is warm **and** the robot goes faster than about 0.7 m/s: the left one from
~31 °C of motor temperature, the right one from ~48 °C (half an hour at 1 m/s). The diff-drive controller builds its pose
and its twist from both, so `/husky_velocity_controller/odom` then reports about half the speed and a fake turn. There is
one encoder per side (FL == RL, FR == RR).

Count / command with the motors hot, 2026-12-04 day outing:

| commanded speed | left | right |
|---|---|---|
| up to 0.6 m/s | 1.00 | 1.00 |
| 0.7–0.8 m/s (few data) | 0.76 | 0.99 |
| 0.8–0.9 m/s | 0.58 | 0.92 |
| 0.9–1.0 m/s | 0.06 | 0.69 |

Bench test, robot on stands (2026-12-16; data in `slam_eval/bench_encoder_20261216`):

| motors | speed | left count / command |
|---|---|---|
| 19–29 °C (first 10 min) | 0.1–1.0 m/s | 1.00 |
| 29 → 36 °C | 1.0 m/s | falls steadily from 1.00 to 0 in 6 min |
| 36–39 °C | 1.0 m/s | −0.1 to 0 |
| 40 °C | 0.3 and 0.5 m/s | 1.00 |
| 33 °C | 0.60–0.95 m/s, in steps | 1.00 |
| 33 °C | 1.0 m/s | 0.6, then 0.26 |

- The wrong count is already in the raw data of the robot's controller board (`husky_base` at debug level, «Received
  travel information»): it is not `husky_base`'s limit of 1 rad per cycle, the recording or the load of the computer.
  It points to the signal of the encoder (sensor, cable or connector), which no longer keeps up at a high rate.
- It is not the board's travel counter either, which wraps every 860 m: at night on 2026-11-30, after a pause with the
  robot on, the encoder was right again and failed after 6 min, far from a wrap.
- The outings of 2026-11-30 agree: with the fault present, 1.00 at 0.2–0.6 m/s and 0.00 at 0.95–1.0 m/s.
- Cool weather does not avoid it: the motors reached 50 °C in both outings, with 16–25 °C outside.

**The velocities of `/joint_states` are not a measurement.** They are the command, sent back by the board one cycle later:
equal to it within 0.001 m/s in both outings, and zero at a stop while the right encoder still sees the wheel turn. The
motors follow the command within about 2 cm/s, so integrating it works until a wheel is held or the motors do not
respond.

## What it computes (`src/wheel_odom_fix/core.py`, pure Python 3.8+, no ROS)
- Advance: `speed_scale · wheel_radius ·` the turn of the wheels (`WheelSpeed`); x, y are integrated with the mid-interval
  heading.
  - **Faster than `trust_speed`** (0.6 m/s commanded): the command. The motors follow it within 1 % (below), and an
    encoder that counts less there is losing counts. Every `low_check_m` (5 m) each encoder is compared with it, only to
    report it: `left_encoder_low`, `right_encoder_low`, `encoders_low`.
  - **Up to `trust_speed`**, where they have never failed: the encoders. Both (`ok`) while over `check_window` (2 s) the
    difference between the sides is the commanded one, or the one the IMU's turn needs (a wheel that is really blocked
    makes the robot turn; tolerance `check_tol`). Otherwise the side that follows its own command (`left_encoder_only`,
    `right_encoder_only`), until both agree for `trust_after_m` (20 m). If neither does, or a message has no positions,
    the command, with a larger variance (`no_encoder`).
  - Emergency stop pressed (`/status`): the command is ignored, only the encoders count.
  - Not seen: a robot held by an obstacle while commanded faster than `trust_speed`. The autonomy never goes over 0.5 m/s.
- Speed `v`: the commanded one, which has no noise, plus (up to `trust_speed`) the mean difference with the measured one
  over `speed_window`.
- Heading `yaw_source`. It starts at 0 wherever the robot points: this odometry knows how much it turns, not where north
  is. The UM7 yaw does not know it either ([below](#the-um7-yaw-is-no-compass)).
  - `fused` (default): integrated gyro z minus its bias, which a Kalman filter (`Heading`) learns from the standstills
    and from the slow drift against the UM7 yaw. The difference between both headings is a state that wanders
    (`um7_yaw_walk`), so the UM7 yaw never sets the direction.
  - `gyro`: the same without the UM7 yaw.
  - `um7`: the UM7 yaw as is, plus `yaw_offset` (in use until 2026-12-16).
- Yaw rate `wz = gyro_scale · (gyro z − bias)`.
- Covariances:
  - pose x, y: `(0.01 + xy_std_per_m · distance)²`; yaw: the filter's, which grows with time (`um7`: `um7_yaw_std²`).
  - twist vx: `(a + b|v|)²` (`speed_std`); vy: 1e-3 (skid-steer constraint); vyaw: `wz_std²`.
  - unmeasured z, roll, pitch: 1e6.
- Stale or bad inputs:
  - wheel sample with a missing joint, a non-finite value, |ω| > `max_wheel_speed`, or a non-increasing stamp:
    rejected.
  - gap > `max_dt`: not integrated across.
  - no `/joint_states` for `joint_timeout`: nothing is published (warning).
  - IMU older than `imu_timeout`: heading from the wheel speed difference, `(vr − vl) / track_width_eff`, with yaw
    and yaw-rate variances inflated and status `imu_stale` (warning).
  - IMU never seen: starts at yaw 0 after `imu_timeout`.

## Files
| path | |
|---|---|
| `nodes/wheel_odom_fix_node` | rospy wrapper; params = `Config` fields + `odom_frame`, `base_frame`, `publish_tf`, `joint_topic`, `imu_topic`, `odom_topic`; `status_topic`; logs status changes (`ok`, `left_encoder_low`, `imu_stale`...) |
| `config/wheel_odom_fix.yaml`, `launch/wheel_odom_fix.launch` | measured parameters; `roslaunch wheel_odom_fix wheel_odom_fix.launch [publish_tf:=true]` |
| `test/test_core.py` | 27 unit tests: `python -m unittest discover -s wheel_odom_fix/test` (Python 3.8 and 3.12) |
| `tools/encoder_check.py` | left-encoder fault check on `/joint_states`, live or from bags: per window and side, encoder advance / commanded advance and frozen samples (`core.encoder_windows`; bench test in [robot_runbook.md](robot_runbook.md)) |
| `tools/eval_offline.py` | offline evaluation from a `small.npz` extract against KISS-ICP / FAST-LIO trajectories, plus the gyro analysis |
| `tools/make_ekf_inputs.py`, `tools/ekf_compare.launch`, `tools/ekf_compare.sh` | offline EKF comparison (robot_localization, private master :11421, sim time) |

## Offline evaluation (2026-11-30 outings, `tools/eval_offline.py`)
Method:
- Input: the `small.npz` extracts of the bags (`/joint_states`, `/imu/data` and the robot's own odometries).
- References: KISS-ICP (LiDAR only, whole outing) and FAST-LIO (robot runs; day trusted up to 1597 s, night complete,
  loop closed to 0.13 m). Both are moved to base_link.
- ATE: after a 2D rigid alignment.
- Drift per 100 m: KITTI-style windows over 100 m of reference path. The median and p95 of translation error are
  given in %, and the median yaw error in degrees.
- Parameters were fitted on the day outing and applied unchanged to the night one.

Day (1.2 km, 34 min), against FAST-LIO (0–1597 s) | against KISS-ICP (whole outing):

| odometry | ATE m | drift /100 m (median, p95) | yaw /100 m |
|---|---|---|---|
| `/husky_velocity_controller/odom` (robot) | 122 \| 131 | 80 %, 99 % | 56° |
| `/odometry/dead_reckoning` (robot EKF) | 52 \| 63 | 29 %, 43 % | 2.8° |
| `/odometry/combined` (robot EKF + GNSS) | 18 \| 22 | — | 2.8° |
| **wheel_fixed `um7`, scale 0.944** | **7.4 \| 9.8** | **3.0 %, 24 %** | **2.8°** |
| wheel_fixed `um7`, scale 1.0 | 11.6 \| 12.2 | 6.2 %, 24 % | 2.8° |
| wheel_fixed `fused` τ 20 s / 60 s / 120 s | 9.5 / 9.4 / 12.9 \| 11.6 / 13.0 / 23.1 | 3.5–5.3 %, p95 19 / 16 / 12 % | 3.0–6.1° |
| wheel_fixed `gyro` with / without standstill bias | 187 / 176 \| 212 / 240 | 9–14 % | 14–18° |
| wheels only (no IMU, track 1.20 m) | 142 \| 198 | 12 % | 18° |

Night (1.3 km, 29 min, day parameters), against FAST-LIO (whole outing) | KISS-ICP:

| odometry | ATE m | drift /100 m (median, p95) | yaw /100 m |
|---|---|---|---|
| `/husky_velocity_controller/odom` (robot) | 103 \| 102 | 81 %, 101 % | 74° |
| `/odometry/dead_reckoning` (robot EKF) | 44 \| 43 | 29 %, 45 % | 2.8° |
| `/odometry/combined` (robot EKF + GNSS) | 18 \| 18 | — | 2.7° |
| **wheel_fixed `um7`, scale 0.944** | **6.8 \| 7.1** | **3.4 %, 24 %** | **2.8°** |
| wheel_fixed `fused` τ 20 s | 7.2 \| 7.3 | 3.2 %, 15 % | 2.6° |
| wheel_fixed `gyro` with / without standstill bias | 46 / 140 \| 46 / 140 | 6–13 % | 9–19° |
| wheels only (no IMU, track 1.27 m) | 93 \| 93 | 11 % | 12° |

The wheel_fixed rows above integrate the commanded speed, as this package did until 2026-12-16. The version in use gives the
same on the day outing (7.4 m). Distance against FAST-LIO: +0.1 % (2026-11-30 day, 1.2 km) and +0.2 % (2026-12-04 day,
2.4 km, the second half with both encoders failing). Choosing the encoder that follows its command, at any speed, lost
7 % there: the right one fades too slowly to notice.

Declared sigma of `v` against the real error (1 s means, both outings, FAST-LIO):

| case | real rms | declared | inside 1 sigma |
|---|---|---|---|
| slow, encoders | 0.014 m/s | 0.030 | 97 % |
| fast, encoders healthy | 0.014 | 0.048 | 99 % |
| fast, one or both encoders failing | 0.012–0.014 | 0.048 | 99–100 % |
| turning | 0.017–0.033 | 0.027–0.042 | 78–95 % |
| speeding up or braking | 0.030 | 0.038 | 82 % |

The margin when fast covers the rolling radius, which changes with the tyres (3–11 % over the year). The cases with one
encoder, with none and without IMU have not happened in an outing: only the unit tests cover them.

Read-out:
- The fix removes the fault: wheels plus UM7 heading go from 122–131 m ATE to 7–10 m, about 3 % per 100 m.
- The remaining error is the UM7 heading itself. Against LiDAR, UM7 yaw − LiDAR yaw has a std of 6.5–9.8° and peaks
  of 45°: magnetic disturbances near buildings and indoors, lasting tens of seconds to minutes. The day outing's first
  250 s are the worst.
- `fused` lowers the worst local drift (p95 per 100 m: 24 % → 12–16 %) but raises the ATE. Hence `um7` is the default.
- `speed_scale`: the wheels over-read speed by about 6 %. Fits on straight segments give 0.944 (KISS-ICP, day),
  0.9425 (FAST-LIO, day), 0.942 (FAST-LIO, night) and 0.934 (KISS-ICP, night); the config uses 0.944.
- The skid-steer effective track is 1.20–1.27 m (geometric 0.57 m). It is only used when the IMU is stale (heading and
  yaw rate from the wheel speed difference).

## The UM7 yaw is no compass
Data audit of 2026-12-16, against the FAST-LIO track of four outings placed on the GNSS fixes:
- It is 0 when its driver starts, whatever the robot points at, and then keeps the direction of the magnetic field that it
  had there, inside the laboratory. Leaving it, the yaw turns 20–40° in 2–4 min with the robot going straight.
- So it was 34°, 22°, 39° and 40° away from the true heading: another offset in each outing, that no fixed `yaw_offset`
  corrects. Near buildings it moves ±10° more.

RMS error of the heading change, and ATE with the wheel speed of this package (the two night outings were not used to
choose the parameters):

| heading | in 60 s, 4 outings | in 900 s | ATE, 30-11 day / night | 04-12 day / night |
|---|---|---|---|---|
| UM7 yaw as is | 9–14° | 10–14° | 7.3 / 6.9 m | 25.1 / 18.2 m |
| gyro, bias only from the stops | 2–9° | 6–35° | 48.5 / 40.0 m | 15.3 / 24.4 m |
| **`fused`** | **2–3°** | **5–7°** | **6.7 / 8.7 m** | **18.8 / 18.9 m** |

The direction over the ground comes from the GNSS, in husky_manager (`docs/localization.md`), or from the map
([lidar_localization](lidar_localization.md)).

## Why integrating the gyro gave hundreds of degrees
`tools/eval_offline.py` writes this analysis to `eval.json` → `fit.gyro_analysis_vs_kiss`.
- Time bases are fine. `/imu/data` header − record time is −0.2 ms (median), dt is 40–65 ms, and there are no gaps or
  reversals. Integrating with header or record time gives the same 273°.
- Frames and axis are fine. With `orientation_in_robot_frame: true` and `tf_ned_to_enu: false`, gyro z has the sign
  of the yaw rate. Fit against the LiDAR yaw rate while moving: scale 0.975 (day) and 0.983 (night).
- The cause is that the **UM7 gyro z bias warms up**. Measured at true standstills (both wheel sides still, LiDAR rate
  ≈ 0):

  | when | day | night |
  |---|---|---|
  | first minute | +0.0001 rad/s | −0.0002 rad/s |
  | later stops (t ≈ 1240–1284 s / 2014 s day; 1518–1736 s night) | +0.0023…0.0036 rad/s | +0.0024…0.0032 rad/s |

  While moving, the error averages +0.0025 rad/s (day) and +0.0023 rad/s (night). That integrates to about 0.15°/s:
  +275° over the day outing and +234° over the night one. Even the start-up 0.001 rad/s would integrate to 116° in
  34 min.
- The UM7 orientation does not drift, because its internal filter is magnetometer-referenced.
- Its reported gyro variance, 1.1e-6 (σ 0.001 rad/s), is overconfident by about 3×.
- The Ouster IMU gyro z is worse: a bias of −0.0067…−0.0089 rad/s at every standstill (−0.43°/s), integrating to
  −860° (day) and −717° (night). The robot's `ekf_se_odom` fuses it as vyaw (`imu1`, `differential: true`, which
  has no effect on velocities). FAST-LIO estimates this bias online; a plain EKF velocity input does not.

## robot_localization: before and after (offline)
husky_manager's `config/localization1.yaml` runs as `ekf_se_odom` and publishes `/odometry/dead_reckoning`. Up to its
version 1.0.2 it fused three sources:
- `husky_velocity_controller/odom`: all 12 pose and twist components, `differential: true`. Both its positions and
  its twist carry the encoder fault.
- UM7: roll, pitch, yaw absolute, plus the angular rates.
- `/ouster/imu`: angular rates, including the biased yaw rate.

It now takes the wheels from this package. Everything else is unchanged (frames, 2D mode, 20 Hz, noise matrices, remap
to `odometry/dead_reckoning`, TF). It changes three inputs:
1. `odom0: odometry/wheel_fixed`, fusing **vx, vy, vyaw** only (absolute, not differential). The vyaw is the
   bias- and scale-corrected UM7 rate.
2. `imu0: imu/data`, fusing **yaw** only (absolute). Roll and pitch are ignored in 2D mode anyway, and the UM7 rate is
   left out because its reported σ is 3× too small for its drift.
3. `imu1` (`/ouster/imu`) removed.

`ekf_se_map` and `navsat_transform` need no change. They take yaw, vx, vy and vyaw from `/odometry/dead_reckoning`,
so they inherit the fix.

How the comparison was run:
- robot_localization 2.7.7, `tools/ekf_compare.sh` with a private master on :11421 and sim time at 4×. The tool
  compares husky_manager's current file (`$NAV_HUSKY_MANAGER`) with the one of its tag v1.0.2.
- Inputs: `tools/make_ekf_inputs.py` rebuilds `/joint_states`, `/imu/data`, `/ouster/imu` and the controller odom from
  `small.npz`, with the robot's frames and covariances. Static TFs come from the URDF.
- Every variant runs side by side on one playback, without TF.
- Check of the method: the old config re-run offline reproduces the robot's recorded `/odometry/dead_reckoning`
  to the centimeter (same ATE to 0.01 m).

Day outing, against FAST-LIO (0–1597 s) | KISS-ICP (whole outing):

| ekf_se_odom variant | ATE m | drift /100 m (median, p95) | yaw /100 m |
|---|---|---|---|
| robot `/odometry/dead_reckoning` (recorded) | 51.6 \| 62.7 | 28.8 %, 42.8 % | 2.8° |
| A: old config, re-run offline | 51.6 \| 62.7 | 28.8 %, 42.8 % | 2.7° |
| B: old config, only `odom0` → `odometry/wheel_fixed` | 7.4 \| 9.7 | 2.9 %, 24.2 % | 2.7° |
| **C: the config in use** | **7.4 \| 9.7** | **3.0 %, 24.2 %** | **2.8°** |
| D: C + UM7 vyaw instead of wheel_fixed vyaw | 7.4 \| 9.7 | 3.0 %, 24.2 % | 2.7° |
| `/odometry/wheel_fixed` itself (ROS node, offline) | 7.4 \| 9.8 | 3.0 %, 24.2 % | 2.7° |

Night outing (same configs), against FAST-LIO | KISS-ICP:

| ekf_se_odom variant | ATE m | drift /100 m (median, p95) |
|---|---|---|
| robot `/odometry/dead_reckoning` (recorded) | 43.9 \| 42.9 | 28.8 %, 44.6 % |
| A: old config, re-run offline | 43.9 \| 42.9 | 28.8 %, 44.6 % |
| B / C (in use) / D | 6.7 \| 7.0 | 3.4–3.5 %, 24 % |
| `/odometry/wheel_fixed` itself | 6.8 \| 7.1 | 3.4 %, 24 % |

- Replacing the wheel odometry input removes 85 % of the dead-reckoning error on both outings.
- B, C and D are equivalent in ATE because the UM7 absolute yaw dominates the heading.
- C is the one in use: it does not depend on two gyros with known biases, and it fuses only what each sensor
  measures well.
- The remaining error is the UM7 heading (magnetic disturbances). It is the job of the LiDAR layer
  ([lidar_localization](lidar_localization.md)), not of this odometry.
- Not run: the GNSS chain (`ekf_se_map` + `navsat_transform`). Its fix inputs have no usable covariance in the
  extract.

## Deployment
- Robot side: Python 3.8, rospy, nav_msgs, sensor_msgs, tf2_ros; no compiled code. It is linked into the robot's base
  workspace (`husky_noetic_ws`), not into this repository's overlay, and started by husky_manager's
  `localization_manager.launch` together with the EKF that reads it ([deployment.md](deployment.md)).
- Checked through that launch file on the inputs of the 2026-11-30 day outing: ATE 7.4 m against FAST-LIO, as C above.
- Not yet done on the robot: an outing with it; the selection of encoders live; a check of the UM7 yaw sign and
  convention (expected unchanged: same driver settings). `tools/encoder_check.py` shows the fault live.
