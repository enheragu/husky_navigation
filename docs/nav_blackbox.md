# nav_blackbox: the robot's black box

Enough data on the robot to debug any navigation incident afterwards, at a cost the robot can carry all day. Started by
`roslaunch husky_nav_robot robot.launch mode:=localize|nav` (argument `blackbox:=false` leaves it out); logic in
`src/nav_blackbox/core.py` (ROS-free, Python 3.8+), the rospy wrapper `nodes/blackbox_node`, the topic list once in
`launch/blackbox.launch`, parameters in `config/blackbox.yaml`. Tested with bag replays and in simulation; not yet run
on the robot.

## What is recorded

| layer | what | where | cost (measured) |
|---|---|---|---|
| light bag, always on | the navigation topics below, `rosbag record --split --duration=300 --lz4` (`scripts/record_light.sh`) | `<root>/light/nav_<date>_<n>.bag`, capped at `light_max_gb` 15 GB (oldest file first) | ~1.5 MB/min (~90 MB/h) estimated: robot topics 0.72 MB/min (lz4, 110 s replay of the 2026-11-30 night bag) + navigation topics 0.39 MB/min (lz4, shadow run of the same night, grid at 1 Hz) + `/odometry/fastlio`, costmap, rosout; 0.02 core |
| heavy ring, RAM only | `/ouster/lidar_packets` (640 Hz x 24.4 kB) + `/ouster/imu_packets`, the last `heavy_max_age_s` 100 s (at most `heavy_max_mb` 2200 MB), raw (never deserialized) | RAM of `blackbox_node` | 1.59 GB of packets, node RSS 1.67 GB stable; 0.12 core on the development PC (i7-11700) at 740 messages/s, expect ~0.2-0.25 on the robot |
| light ring, RAM | the same light topics, the last `light_ring_s` 300 s (at most `light_max_mb` 300 MB), so an incident does not depend on the bag files | RAM | ~4 MB / 100 s |
| incident folder | on a trigger, after `post_s` 15 s: `heavy.bag` [T-80 s, T+15 s] (`heavy_pre_s`) + `ouster_metadata.json`, `light.bag` [T-180 s, T+15 s] (`light_pre_s`) + the last message of each latched topic (route GeoJSON, `/tf_static`, STOP latch, corridor), `rosout.txt`, `gui_api.jsonl` (the GUI's API log lines of the window), `summary.md` / `summary.json` | `<root>/incidents/<date>_<time>_<kind>/`, capped at `incidents_max_gb` 30 GB (oldest folder first) | heavy.bag 1.15 GB (lz4) for 95 s; writing ~15 s at ~1 core, the folder complete ~30 s after the trigger |

`<root>` = `/media/administrator/data/blackbox` (robot.launch `blackbox_root`). For comparison the SLAM recorder
(`deploy/record_slam_bag.sh`) writes 968 MB/min (58 GB/h, 99 % Ouster packets).

**Light topics** (`launch/blackbox.launch`, rates from the 2026-11-30 bags and the shadow runs): route manager
`status` / `events` / `route_geojson` / `corridor` / `follow_route/{goal,result,cancel}`; gate `state` /
`stop_latched`; every cmd_vel stage: `/nav/cmd_vel_raw` (move_base_flex) -> `/cmd_vel` or `/nav/cmd_vel`
(gate armed; `/nav/cmd_vel_dryrun`, `/nav/cmd_vel_shadow`) -> `/husky_velocity_controller/cmd_vel` (twist_mux output)
-> `cmd_vel_out` (controller), `/joy_teleop/cmd_vel`, `/e_stop`; joystick `/joy_teleop/joy` (52 Hz: the dead-man
evidence); `/localization/{status,pose,events}`; FAST-LIO `/odometry/fastlio`; wheel odometry `/odometry/wheel_fixed`,
`/husky_velocity_controller/odom`, `/joint_states`, `/imu/data`; `/tf`, `/tf_static`; the Husky's `/status`
(battery, e-stop), `/diagnostics_agg`, `/gnss/fix`, `/ouster/ptp_guard/status`; `/nav/live_traversability/stats`;
`/move_base_flex/exe_path/{goal,result}`; `/blackbox/live_grid` (the live traversability grid at `grid_hz` 1 Hz,
republished by the node), `/blackbox/local_costmap` (`costmap_hz` 0.5 Hz) and `/blackbox/local_plan` (TEB's local
trajectory of the running controller, `local_plan_hz` 2 Hz); `/rosout_agg`.

**Why an own RAM ring, not rosbag_snapshot.** `ros-noetic-rosbag-snapshot` (C++) would buffer the packets with less
CPU, but it adds an apt package on the robot and its trigger writes synchronously from the node that buffers; the
Python ring (rospy.AnyMsg, raw bytes) costs 0.12 core, keeps buffering while a background thread writes the incident,
and is unit-tested. If the robot's CPU turns out short, rosbag_snapshot is the drop-in replacement for the heavy ring
only.

## Incidents (triggers)

| kind | when | config (`config/blackbox.yaml` `triggers`) |
|---|---|---|
| `stop` | the gate's autonomy STOP latched (rising edge of `/nav/cmd_gate/stop_latched`) | `stop` |
| `takeover` | the mission enters OVERRIDE (joystick takeover during a route) | `takeover` |
| `failed` | the mission ends FAILED | `failed` |
| `blocked` | BLOCKED for more than `blocked_s` (30 s; once per episode; 0 = off) | `blocked_s` |
| `loc_lost` | `/localization/status` OK / DEGRADED -> LOST | `loc_lost` |
| `fastlio` | lidar_localization event `odometry_failure` / `restart_request` (FAST-LIO divergence) | `fastlio` |
| `button` | a `/joy_teleop/joy` button held 1 s (off by default; robot.launch `incident_button:=8` = PS after checking the layout) | `button`, `button_hold_s` |
| `manual` | service `/blackbox/save_incident` (std_srvs/Trigger) or a std_msgs/String on `/blackbox/mark` (the note goes into the summary); the GUI's «⚑ Incidencia» button uses them ([nav_gui.md](nav_gui.md)) | never debounced |

The same kind within `min_interval_s` (30 s) is ignored (counted in the status); triggers within the post window of an
open incident join it. At most `max_per_hour` (12) heavy dumps per rolling hour and none below `min_free_gb` (15 GB)
free: such incidents are written without `heavy.bag` (the reason is in the summary). `/blackbox/status` (JSON,
latched, every 5 s): ring spans and sizes, incident count, last and open folder, last write time, free GB, Ouster
metadata present, ignored triggers; `/blackbox/incident` (JSON: folder, triggers, files) when one is written. The
Ouster metadata (for replays) comes from the driver's `/ouster/get_metadata` service, else `ouster_metadata_file`,
else the newest `ouster_metadata.json` under `/media/administrator/data/rosbags` (retried every 30 s until found;
also kept as `<root>/ouster_metadata.json`). If the data disk is not mounted the rings keep running and incidents
fail until the folder exists.

`summary.md`: the triggers, the mission (state, message, code, progress, edge, speed limit, re-routes, excluded edges,
paused_by, hold, no_alternative, localization), the gate (reason, limit, armed, output, STOP, dead-man), the last 10 s
of each cmd_vel stage (samples, max |vx|, last value), the mission state transitions and route manager events of the
window, localization events, the robot's battery / e-stop / temperatures, the file list. `summary.json` holds the same
plus the pose and a few more status fields.

## On the PC (`tools/incident_tool.py`)

```bash
rsync -a administrator@10.1.85.107:/media/administrator/data/blackbox/incidents/ <incidents dir>/
python nav_blackbox/tools/incident_tool.py list <incidents dir>
python nav_blackbox/tools/incident_tool.py show <incident> [--every 1.0]       # summary + timeline (states, gate, cmd_vel stages)
python nav_blackbox/tools/incident_tool.py sim <incident> <out> [--lead 40] [--rate 0.5] [--port 11501] [--map-root R]
python nav_blackbox/tools/incident_tool.py shadow <incident> <out> [--version V] [--traj CSV] [--port 11501] [--map-root R]
```
- `sim`: closed-loop re-run in the simulator. A `nav_sim` scenario from the incident (start = the robot's pose `lead` s
  before the trigger, the incident's route GeoJSON, the live grid's obstacles at the trigger that the static map does
  not explain as standing discs, the dead-man / STOP / takeover / LOST / DEGRADED windows at their times) run by
  `nav_bringup/tools/sim_campaign.py` (`one`) with its automatic checks; exit 0 clean, 1 failing, 75 starved of CPU
  (INCONC: re-run later or at a lower `--rate`).
- `shadow`: open-loop replay of the recorded sensors through the real stack. `heavy.bag` + `light.bag` +
  `ouster_metadata.json` go through `nav_bringup/tools/shadow_eval.sh` (husky_nav_replay -> FAST-LIO ->
  lidar_localization -> nav_bringup shadow) on a scratch map root that links the real version and holds the robot's
  recorded path (`/localization/pose` of light.bag, or `--traj` when light.bag has no poses) as the driver's
  trajectory; it runs a copy of the script on `--port` (the script's own master port is fixed).
- Both need the RoboStack Noetic environment and the development catkin workspace; `--map-root` defaults to
  `NAV_MAP_ROOT`, and `shadow` needs the other `NAV_*` paths of [dev/dev_env.sh](../dev/dev_env.sh).

## Validation

- `test/test_blackbox.py` (6 tests: rings, triggers and debounce, hour cap, disk caps, GUI log excerpt, summary):
  Python 3.8 and 3.12.
- Bag replay: blackbox_node + light recorder on a private master, 110 s of the 2026-11-30 night bag (packets + robot
  topics) at 1x: the heavy ring filled to 100 s / 1594 MB (no drops for size), RSS 1.67 GB flat after filling and after
  the dump; a STOP latch + a service call 5 s later = one incident (`stop`, `manual`) with heavy.bag (70 290 packets,
  95 s, 1.15 GB), light.bag, metadata, rosout and summary, written 30 s after the trigger; `incident_tool list / show`
  read it.
- Simulation: `sim_campaign.py --blackbox` runs the node inside the simulated stack (no packets) and leaves the
  incidents of STOPs, takeovers, LOST and long BLOCKED episodes in each run's folder. `incident_tool.py sim` on a
  BLOCKED incident of a simulated run (start 60 s before the trigger, the route GeoJSON) reproduced it: BLOCKED with no
  alternative at the same dead end, the robot moved 0.9 m.
- `incident_tool.py shadow --traj` on that incident: the recorded data went through husky_nav_replay -> FAST-LIO ->
  lidar_localization -> nav_bringup shadow; the localization locked tentatively after 13 s (Scan Context, GNSS prior)
  but did not reach OK within the 95 s clip, so the shadow driver sent no route. **Limit**: a cold-start localization
  needs more than the default heavy window. If incidents are to be replayed through the sensors, raise `heavy_pre_s` /
  `heavy_max_age_s` (120 / 140 s: ~2.2 GB RAM, with `heavy_max_mb` above that) or seed the localization with the incident's recorded pose.

**To verify on the robot**: CPU and RSS with the real driver (and the multispectral capture) running; that a 1.6 GB
RSS fits next to everything else (31 GB); `/ouster/get_metadata` service name / type of the robot's ouster_ros;
write speed of the data disk (a heavy dump is ~1.2 GB); the light bag's real MB/min with the navigation running;
`rosservice call /blackbox/save_incident "{}"` and the GUI's «⚑ Incidencia» button; the joystick button index before
enabling it.
