# wheel_odom_fix

`/odometry/wheel_fixed` (nav_msgs/Odometry, `odom` → `base_link`, **no TF** by default) from the `/joint_states` wheel
VELOCITIES and the UM7 heading (`/imu/data`), published at the `/joint_states` rate. It replaces
`/husky_velocity_controller/odom` while the left encoder POSITION fault is active.

## The problem
At ~1 m/s, husky_base intermittently drops the left encoder position: it treats a per-cycle delta above 1 rad as an
overflow. The diff-drive controller builds both its pose and its twist from the positions, so
`/husky_velocity_controller/odom` reports about half the speed and a fake yaw rate. The `/joint_states` velocities
stay correct; on these bags FL == RL and FR == RR, one encoder per side. Seen on both 2026-11-30 outings.

Evidence (day outing, samples at > 0.8 m/s): the controller's twist vx divided by the speed from the joint
velocities is 0.99 over 0–300 s and 0.96 over 300–600 s. After that it drops to 0.50 (600–1200 s) and 0.49
(1200–2000 s), tracking the speed differentiated from the joint positions (0.53, 0.51).

## What it computes (`src/wheel_odom_fix/core.py`, pure Python 3.8+, no ROS)
- `v = speed_scale · wheel_radius · mean(left, right)`, with left = FL/RL and right = FR/RR angular velocities.
  Speed is averaged trapezoidally between samples, and x, y are integrated with the mid-interval heading.
- Heading `yaw_source`:
  - `um7` (default): the UM7 absolute yaw (magnetometer-referenced, ENU with the robot's driver settings), unwrapped
    and interpolated to the wheel stamps, plus `yaw_offset`. Absolute by default, like the odom frame of the robot's
    `ekf_se_odom`; `zero_initial_yaw: true` starts at 0 instead.
  - `fused`: integrated gyro z, pulled towards the UM7 yaw by a critically damped PI complementary filter (`fused_tau`).
    The filter also tracks the gyro bias, and gates UM7 jumps larger than `fused_gate` (restarting after
    `fused_reset_after`).
  - `gyro`: integrated gyro z; the bias is re-estimated only at standstill.
- Yaw rate `wz = gyro_scale · (gyro z − bias)`. The bias is re-estimated whenever both wheel sides are still for
  `zupt_min_time` (pivot turns do not count).
- Covariances:
  - pose x, y: `(0.01 + xy_std_per_m · distance)²`; yaw: `um7_yaw_std²` (`gyro`: grows with `gyro_yaw_drift`).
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
| `nodes/wheel_odom_fix_node` | rospy wrapper; params = `Config` fields + `odom_frame`, `base_frame`, `publish_tf`, `joint_topic`, `imu_topic`, `odom_topic`; logs status changes (`ok`, `imu_stale`) |
| `config/wheel_odom_fix.yaml`, `launch/wheel_odom_fix.launch` | measured parameters; `roslaunch wheel_odom_fix wheel_odom_fix.launch [publish_tf:=true]` |
| `launch/live_compare.launch` | live test on the robot: wheel_odom_fix + proposed EKF on `/ekf_proposed/odometry`, no TF |
| `config/proposed_ekf_se_odom.yaml` | PROPOSED replacement for husky_manager `config/localization1.yaml` (below) |
| `test/test_core.py` | 16 unit tests: `python -m unittest discover -s wheel_odom_fix/test` (Python 3.8 and 3.12) |
| `tools/encoder_check.py` | left-encoder fault check on `/joint_states`, live or from bags: per window and side, position advance / integrated velocity and frozen samples (`core.encoder_windows`; bench test in [robot_runbook.md](robot_runbook.md)) |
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

Read-out:
- The fix removes the fault: wheel velocities plus UM7 heading go from 122–131 m ATE to 7–10 m, about 3 % per 100 m.
- The remaining error is the UM7 heading itself. Against LiDAR, UM7 yaw − LiDAR yaw has a std of 6.5–9.8° and peaks
  of 45°: magnetic disturbances near buildings and indoors, lasting tens of seconds to minutes. The day outing's first
  250 s are the worst.
- `fused` lowers the worst local drift (p95 per 100 m: 24 % → 12–16 %) but raises the ATE. Its gyro has a 2–4 %
  asymmetric scale error (≈0.98 on left turns, ≈0.94 on right turns), which the filter cannot model. Hence `um7` is
  the default.
- `speed_scale`: the wheels over-read speed by about 6 %. Fits on straight segments give 0.944 (KISS-ICP, day),
  0.9425 (FAST-LIO, day), 0.942 (FAST-LIO, night) and 0.934 (KISS-ICP, night); the config uses 0.944.
- The skid-steer effective track is 1.20–1.27 m (geometric 0.57 m). It is only used when the IMU is stale (heading and
  yaw rate from the wheel speed difference).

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
- The UM7 orientation is unaffected, because its internal filter is magnetometer-referenced.
- Its reported gyro variance, 1.1e-6 (σ 0.001 rad/s), is overconfident by about 3×.
- The Ouster IMU gyro z is worse: a bias of −0.0067…−0.0089 rad/s at every standstill (−0.43°/s), integrating to
  −860° (day) and −717° (night). The robot's `ekf_se_odom` fuses it as vyaw (`imu1`, `differential: true`, which
  has no effect on velocities). FAST-LIO estimates this bias online; a plain EKF velocity input does not.

## robot_localization: current vs proposed (offline)
The robot's configuration is husky_manager `config/localization1.yaml` (read only here), which runs as `ekf_se_odom`
and publishes `/odometry/dead_reckoning`. It fuses three sources:
- `husky_velocity_controller/odom`: all 12 pose and twist components, `differential: true`. Both its positions and
  its twist carry the encoder fault.
- UM7: roll, pitch, yaw absolute, plus the angular rates.
- `/ouster/imu`: angular rates, including the biased yaw rate.

The proposal is [`wheel_odom_fix/config/proposed_ekf_se_odom.yaml`](../wheel_odom_fix/config/proposed_ekf_se_odom.yaml).
Everything else stays as in `localization1.yaml` (frames, 2D mode, 20 Hz, noise matrices, remap to
`odometry/dead_reckoning`, TF). It changes three inputs:
1. `odom0: odometry/wheel_fixed`, fusing **vx, vy, vyaw** only (absolute, not differential). The vyaw is the
   bias- and scale-corrected UM7 rate.
2. `imu0: imu/data`, fusing **yaw** only (absolute). Roll and pitch are ignored in 2D mode anyway, and the UM7 rate is
   left out because its reported σ is 3× too small for its drift.
3. `imu1` (`/ouster/imu`) removed.

`ekf_se_map` and `navsat_transform` need no change. They take yaw, vx, vy and vyaw from `/odometry/dead_reckoning`,
so they inherit the fix.

How the comparison was run:
- robot_localization 2.7.7, `tools/ekf_compare.sh` with a private master on :11421 and sim time at 4×; the current
  configuration is read from husky_manager (`$NAV_HUSKY_MANAGER/config/localization1.yaml`, or the launch argument
  `current:=<file>`).
- Inputs: `tools/make_ekf_inputs.py` rebuilds `/joint_states`, `/imu/data`, `/ouster/imu` and the controller odom from
  `small.npz`, with the robot's frames and covariances. Static TFs come from the URDF.
- Every variant runs side by side on one playback, without TF.
- Check of the method: the current config re-run offline reproduces the robot's recorded `/odometry/dead_reckoning`
  to the centimeter (same ATE to 0.01 m).

Day outing, against FAST-LIO (0–1597 s) | KISS-ICP (whole outing):

| ekf_se_odom variant | ATE m | drift /100 m (median, p95) | yaw /100 m |
|---|---|---|---|
| robot `/odometry/dead_reckoning` (recorded) | 51.6 \| 62.7 | 28.8 %, 42.8 % | 2.8° |
| A: current config, re-run offline | 51.6 \| 62.7 | 28.8 %, 42.8 % | 2.7° |
| B: current config, only `odom0` → `odometry/wheel_fixed` | 7.4 \| 9.7 | 2.9 %, 24.2 % | 2.7° |
| **C: proposed** | **7.4 \| 9.7** | **3.0 %, 24.2 %** | **2.8°** |
| D: proposed + UM7 vyaw instead of wheel_fixed vyaw | 7.4 \| 9.7 | 3.0 %, 24.2 % | 2.7° |
| `/odometry/wheel_fixed` itself (ROS node, offline) | 7.4 \| 9.8 | 3.0 %, 24.2 % | 2.7° |

Night outing (same configs), against FAST-LIO | KISS-ICP:

| ekf_se_odom variant | ATE m | drift /100 m (median, p95) |
|---|---|---|
| robot `/odometry/dead_reckoning` (recorded) | 43.9 \| 42.9 | 28.8 %, 44.6 % |
| A: current config, re-run offline | 43.9 \| 42.9 | 28.8 %, 44.6 % |
| B / C (proposed) / D | 6.7 \| 7.0 | 3.4–3.5 %, 24 % |
| `/odometry/wheel_fixed` itself | 6.8 \| 7.1 | 3.4 %, 24 % |

- Replacing the wheel odometry input removes 85 % of the dead-reckoning error on both outings.
- B, C and D are equivalent in ATE because the UM7 absolute yaw dominates the heading.
- C is the recommendation: it does not depend on two gyros with known biases, and it fuses only what each sensor
  measures well.
- The remaining error is the UM7 heading (magnetic disturbances). It is the job of the LiDAR layer
  ([lidar_localization](lidar_localization.md)), not of this odometry.
- Not run: the GNSS chain (`ekf_se_map` + `navsat_transform`). Its fix inputs have no usable covariance in the
  extract.

## Deployment
- Robot side: Python 3.8, rospy, nav_msgs, sensor_msgs, tf2_ros; no compiled code. It is installed with the overlay
  ([deployment.md](deployment.md)).
- Live test without touching the running system: `robot.launch` (every mode, with its default `ekf_proposed:=true`) or
  `roslaunch wheel_odom_fix live_compare.launch` starts `wheel_odom_fix` and the proposed EKF as a second node
  (`/ekf_proposed/odometry`, no TF). Drive ~15 min at ~1 m/s (long enough for the encoder fault to show) while
  recording `/odometry/wheel_fixed`, `/ekf_proposed/odometry`, `/odometry/dead_reckoning` and `/odometry/combined` (or
  the full SLAM bag), and compare against FAST-LIO ([robot_runbook.md](robot_runbook.md), outing 1).
- Permanent switch of `ekf_se_odom` to the proposal, with the checks after applying it:
  [husky_manager_integration.md](husky_manager_integration.md), item 3.
- Not yet done on the robot: the live test; the bench test of the left encoder with the wheels off the ground
  ([robot_runbook.md](robot_runbook.md), outing 1), which checks that the `/joint_states` velocities stay correct
  when the fault shows; a check of the UM7 yaw sign and convention (expected unchanged: same driver settings).
  `tools/encoder_check.py` shows the fault live: on the day outing's extract (120 s windows) the left ratio
  position / velocity is 1.00 up to 480 s, 0.87 at 480 s, then 0.02-0.43 with up to 1143 frozen samples per window,
  while the right side stays at 0.96-1.00.
