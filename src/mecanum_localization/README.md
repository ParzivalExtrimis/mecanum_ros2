# mecanum_localization

This package holds the perception and localization for the mecanum base:
- **Built:** the L2 self-filter, the cloud-to-scan conversion, LIO (rko_lio) and its planar
  odometry adapter, the EKF (plan Phase 3), plus `gt_compare` and `odom_eval.launch.py` to
  measure drift in simulation; slam_toolbox mapping on the 2D lidar and `map_compare`, the
  geometry behind `tools/map_check.py` (plan Phase 5); slam_toolbox localization mode on a
  saved pose graph (plan Phase 6). AMCL, the default localization, is configured in
  `mecanum_navigation` ([docs/plan.md](../../docs/plan.md)).

It uses upstream nodes where they exist. Topics are identical with the real L2 driver,
`mecanum_lidar`, and the simulated L2 in `mecanum_simulation`.

## Data flow

```
/l2/points            PointCloud2, l2_lidar       real driver or Gazebo
  -> self_filter      pcl_ros CropBox (negative): drop points on the robot
/l2/points_filtered   PointCloud2, l2_lidar       -> LIO, costmaps (plan Phase 6)
  -> cloud_to_scan    pointcloud_to_laserscan: fold a height band into a 2D scan, optional
/l2/scan              LaserScan, base_footprint   use_l2_scan:=true, for comparison only

/l2/points_filtered + /l2/imu
  -> rko_lio          lidar-inertial odometry, 3D, frame lio_odom; its TF goes to /lio/tf_unused
/lio/raw_odom         Odometry, lio_odom -> base_footprint
  -> lio_odom_adapter keep x, y, yaw; start at the origin
/lio/odom (sim)       Odometry, odom -> base_footprint, no TF
/odom (hardware)      Odometry, plus the TF odom -> base_footprint

/wheel/odometry + /l2/imu (sim) or /wheel/odometry alone (the robot)
  -> ekf              robot_localization
/odom                 Odometry, plus the TF odom -> base_footprint

/scan + TF odom -> base_footprint
  -> slam_toolbox     online async mapping (slam_mapping.launch.py)
/map                  OccupancyGrid, map, transient local; plus the TF map -> odom
```

TF ownership: in simulation the EKF publishes `odom -> base_footprint`, and `robot.launch.py`
runs the adapter with `publish_tf:=false` on `/lio/odom`. On hardware, where the open-loop
driver reads no encoders, the adapter publishes `/odom` and the TF (the `lio.launch.py`
defaults). rko_lio has no switch to turn its TF off, so
`lio.launch.py` remaps its `/tf` to `/lio/tf_unused`; `lio_odom` never appears in the TF tree.
Wheel commands are never odometry.

## Self-filter: `config/self_filter.yaml`

The filter drops every point inside a box in `base_footprint` that covers the whole robot:
x −0.43 to 0.45 m, y ±0.29 m, z −0.05 to 0.86 m. That is the robot's extent from
`mecanum_description` plus about 2.5 cm (a stand-in margin):
- x from −0.404 m at the rear bumper to 0.420 m at the 2D lidar;
- y ±0.258 m at the wheels;
- z up to 0.832 m at the top of the L2.

The upright L2 sits above everything else on the robot, so it sees little of it: only the top
of the tall box, at grazing angles in wide mode.

The filter transforms the cloud into `base_footprint`, crops it, and publishes it back in
`l2_lidar`. LIO therefore sees sensor-frame points.

This one node is the place to swap in a URDF-based self-filter once the arm is mounted.

## Cloud to scan: `config/cloud_to_scan.yaml`

- **Band.** Points between 0.10 and 0.50 m above the floor, a stand-in, become a 360° scan in
  `base_footprint` at 0.5° resolution.
- **The L2 covers the band only far away.** The L2 stands upright with its mounting face
  0.767 m above the floor, and sees the hemisphere above its own horizon, plus 6° below it in
  wide mode. A point at horizontal distance r from the L2 is in view only if its height z
  satisfies, in every direction:
  ```
  z ≥ 0.767 − r · tan(6°)      (wide mode; z ≥ 0.767 in standard mode)
  ```
  The top of the band (0.50 m) comes into view about 2.5 m out, and the floor about 7.3 m out.
  **Near the robot this scan is empty.** The 2D lidar provides `/scan`. This node stays for
  comparison, off by default (`use_l2_scan:=true`), on `/l2/scan`. It goes in plan Phase 8.
  `hardware_sensors.launch.py` still runs it on `/scan`, because there is no 2D lidar driver yet.
- **Upper structure.** Above 0.77 m the L2 sees all around, with no shadow from the robot: the
  walls, partitions, door frames, counters and the ceiling. That is its role in the costmaps
  (plan Phase 6).

## LIO: `config/rko_lio.yaml`, `launch/lio.launch.py`

rko_lio 0.4.0 from apt, `online_node`, started directly: its own launch file takes a flat
config and no remappings.

- **Inputs.** `/l2/points_filtered` (frame `l2_lidar`) and `/l2/imu` (frame `l2_imu`). The
  extrinsics come from `/tf_static`: rko_lio reads the frames from the message headers and looks
  them up against `base_frame: base_footprint`. All of these joints are fixed.
- **Output.** `/lio/raw_odom` in `lio_odom`. The pose is 3D; the twist is in `base_footprint`.
- **Simulation settings.**
  - `deskew: false`. The simulated cloud has no per-point time field and no motion distortion.
  - `initialization_phase: false`. The initialization estimates IMU bias and gravity from the
    first two scans and assumes the robot is still. LIO starts with Gazebo while the robot is
    still settling after the spawn, which gave an accelerometer bias of 4.3 m/s² (0.007 when
    started at rest). The simulated IMU has no bias, so starting from identity is right.
  - `min_range` 0.3 m, `max_range` 30 m, `voxel_size` 0.25 m: stand-ins for indoors. The
    upstream defaults (1.0, 100, 1.0) are outdoor values.
- **Hardware: `config/rko_lio_hardware.yaml`.** Loaded by `mecanum_bringup
  hardware_sensors.launch.py lio:=true`. It differs only in `deskew: true` with the driver's
  `time` field (float32 seconds after the header stamp, which the SDK sets to the cloud's
  start; rko_lio recognises `t`, `time`, `timestamp`, `timestamps` and `stamps`),
  `lidar_timestamps.force_relative: true`, and `initialization_phase: true`, with the robot
  standing still at start-up. Keep the other values of the two files in step. A sim dry run
  with a synthetic `time` field loaded it with deskewing on, and the at-rest initialization
  found an accelerometer bias of 0.01 m/s². The procedure is `docs/hardware_lio_test.md`.
- rko_lio sometimes crashes on shutdown (exit code -11). It is harmless.
- At start-up rko_lio logs a few "TF lookup error ... from_frame" warnings until the first
  messages arrive. They are harmless.

## EKF: `config/ekf.yaml`

`ekf.launch.py` runs robot_localization's `ekf_node`, which `robot.launch.py` starts in
simulation (`ekf:=false` turns it off, and then nothing publishes `odom -> base_footprint`).
On the robot, `mecanum_bringup hardware.launch.py` starts it with `config/ekf_hardware.yaml`:
this file without the gyro, because the L2 is off the robot for now (hardware shortcut H1 in
`docs/hardware_transition.md`).

| Input | Fields used | Why |
|---|---|---|
| `/wheel/odometry` | vx, vy, wz | The wheels' pose is the integral of the same data, so it is not used |
| `/l2/imu` | yaw rate | Variance 4e-6 against the wheels' 0.002, so it sets the yaw rate. The wheels' yaw rate is what remains if the gyro stops |

Because vx and vy come only from the wheels, the filter's position is wheel integration with
the gyro's heading.

The real L2 driver publishes zero IMU covariance (unknown, REP 145). robot_localization would
take that as 1e-9, which gives the same weighting. The real gyro's mean was about 1e-6 rad/s
over 47 minutes at rest, so the firmware appears to remove the bias; how it behaves during slow
rotation is not known.

**E1 is the default** ([decision 0003](../../docs/decisions/0003-default-odometry-wheels-and-l2-gyro.md),
D1): LIO is not an EKF input, and `robot.launch.py` runs it only with `lio:=true` in
simulation. On hardware the wheel state is the motor encoder count read through the encoder
tap ([decision 0006](../../docs/decisions/0006-wheel-state-from-tapped-encoders.md), which
replaced 0003's echoed step pulses); the wheel covariances are not reduced for it, since the
encoders cannot see slip.

`config/ekf_e2.yaml`, `ekf_e3a.yaml` and `ekf_e3b.yaml` are the candidates of plan Phase 3: this
file plus the D435i gyro, LIO's twist or LIO's pose as a differential, each with no TF.
`odom_eval.launch.py` runs them beside `robot.launch.py` and measures them all on one motion:

```bash
ros2 launch mecanum_bringup robot.launch.py gui:=false lio:=true   # LIO is off by default
ros2 launch mecanum_localization odom_eval.launch.py output_dir:=/tmp/eval \
  pattern:=loop laps:=2
```

It writes `e0`, `e1`, `e2`, `e3a`, `e3b` and `lio` CSV files to `output_dir`, which must exist,
and each `gt_compare` prints its final report when the motion ends. The launch reports
`gt_compare` as died for any candidate that failed its targets: that is its exit code 1.
The results are in `docs/plan.md`, Phase 3.

## Odometry adapter: `lio_odom_adapter`

Flattens rko_lio's 3D pose to x, y and yaw, makes the first pose the origin, and publishes
`nav_msgs/Odometry` plus the TF. The math is in `planar_math.py`, with unit tests.

| Parameter | Default | Meaning |
|---|---|---|
| `input_topic` | `/lio/raw_odom` | rko_lio odometry |
| `odom_topic` | `/odom` | Output; `/lio/odom` in simulation |
| `publish_tf` | `true` | Publish `odom -> base_footprint`; `false` hands the TF to the EKF |
| `odom_frame`, `base_frame` | `odom`, `base_footprint` | Output frames |
| `pose_covariance_diagonal` | x, y 0.0025; yaw 0.0012; z, roll, pitch 1e6 | Stand-in |
| `twist_covariance_diagonal` | vx, vy 0.0025; wz 0.0025; others 1e6 | Stand-in |

The twist is passed through as vx, vy and wz. If rko_lio ever reset, the pose would jump;
`reset_on_registration_error` is off.

## Mapping: `config/slam_mapping.yaml`, `launch/slam_mapping.launch.py`

slam_toolbox 2.8.5 from apt, online async, on the RPLIDAR C1's `/scan` alone (decision D3-a in
[docs/plan.md](../../docs/plan.md)). The launch file includes the upstream
`online_async_launch.py`, which starts a lifecycle node and activates it. It publishes `/map`
and `map -> odom`; `odom -> base_footprint` stays the EKF's. The config is the upstream
`mapper_params_online_async.yaml` with seven values changed, each marked `CHANGED` with its
reason: the C1's range (0.05–12 m), a new scan every 0.25 m or 0.25 rad (STAND-IN, for a small
room), map updates every 2 s, no interactive mode, and a correlation smear of 0.03 m (Karto's
default) instead of 0.1 m, for sharper walls.

**Mapping with a lidar that sees only the front.** The C1 covers about 200° ahead (179° in
simulation) and nothing behind. So:
- drive forward passes, and turn in place at the end of each pass to look back along it;
- never reverse into an area not yet seen;
- strafe past side openings, such as doorways, or stop and turn to face them;
- go slowly near walls and while turning (0.2 m/s and 0.5 rad/s were used): scan matching is
  least accurate when the robot turns in place close to a wall;
- end where you started, so that the pose graph can close the loop.

`tools/map_route.py` drives such a route through the restroom world.

**What the map misses.** The scan plane is 0.13 m above the floor, so the map shows as free:
- the stall partitions, whose floor gap reaches 0.15 m (only their post is in the map);
- low objects under the plane, such as the 5 cm threshold;
- glass, which the lidar does not see (shortcut S4);
- overhangs, such as the toilet tank above the open space behind the pedestal.

Phase 6 covers these with a keepout mask and the 3D costmap layers.

**Save, then check:**
```bash
tools/save_map.py restroom     # src/mecanum_navigation/maps/restroom.{pgm,yaml,posegraph,data}
tools/map_check.py src/mecanum_navigation/maps/restroom.yaml
```
`tools/save_map.py` calls `/slam_toolbox/save_map` (the image and YAML, through map_server's
map saver) and `/slam_toolbox/serialize_map` (the pose graph, for localization mode or to
continue the map; about 12 MB, kept out of git). `tools/map_check.py` reads the map and the
world SDF, with no ROS running. It places the map frame at the spawn pose, because slam_toolbox
starts the map where the robot starts. It judges each wall face at least 1 m long: the median
offset of its cells must be within 5 cm. It also reports the cells' distance to the nearest
shape, a best-fit alignment of the whole map, and the fixtures the map does not contain.

Results (plan Phase 5): every wall face within 2.3 cm, residual 0.8 cm after the best fit,
slam_toolbox at about 7% of a core. Against ground truth, slam_toolbox's pose was off by up to
8 cm and 0.75°, mostly right after turns in place near walls, although the odometry it starts
from was within 1 cm.

## Localization mode: `config/slam_localization.yaml`, `launch/slam_localization.launch.py`

The alternative to AMCL, chosen with `localization:=slam_toolbox` in
`mecanum_navigation/launch/localization.launch.py`. slam_toolbox loads a saved pose graph
(`map` argument: the path without `.posegraph`, required), starts at the map frame's origin
(`map_start_pose` [0, 0, 0], the robot's spawn pose and home) and keeps matching scans against
it. It publishes `/map` and `map -> odom` itself; AMCL and map_server then do not run. The
config is `slam_mapping.yaml` with the localization values marked `LOCALIZATION`: mode
`localization`, a short scan buffer (3) and a short loop chain (3), so that it corrects
quickly without growing the graph. The launch file includes the upstream
`localization_launch.py`, with `map_file_name` set in a scoped group.

```bash
ros2 launch mecanum_localization slam_localization.launch.py use_sim_time:=true \
  map:=$(ros2 pkg prefix mecanum_navigation)/share/mecanum_navigation/maps/restroom
```

The pose graph is not in git. Make it under its own name with its own keepout mask, as in
`mecanum_navigation/README.md`, "Localization": `tools/save_map.py restroom` would replace the
committed map. In Phase 6 this mode lost the robot in the corridor (errors of 30 to 95 cm);
AMCL is the default and the one measured.

## Drift against ground truth: `gt_compare` (simulation only)

Pairs an odometry topic (`odom_topic`, default `/odom`) with `/sim/ground_truth/odom`, interpolated at each estimate's stamp, both taken
relative to the first estimate. It reports the path length, final and maximum position error
(also as a percentage of the path), yaw error, RMS error, mean twist error and jumps, every
`report_period` seconds and on exit (`duration`, or Ctrl-C / SIGTERM). The run passes when the
final and the maximum position error are under `max_drift_percent` (2%) of the path, the yaw
error is under `max_yaw_error_deg` (2°), and there are no jumps. Both targets are stand-ins.
`csv_path` writes the paired trajectory and twists.

```bash
ros2 launch mecanum_bringup robot.launch.py gui:=false
ros2 run mecanum_localization gt_compare --ros-args -p use_sim_time:=true \
  -p odom_topic:=/wheel/odometry     # or /lio/odom; a second instance needs -r __node:=<name>
ros2 launch mecanum_base motion_test.launch.py use_sim_time:=true pattern:=loop laps:=2 \
  measure_odom_topic:=/sim/ground_truth/odom
```

With the model v2 on ros2_control (2026-10-28, restroom `loop`, 2 laps, 24.6 m): wheel
odometry final 0.03 m, max 0.096 m (0.39%), yaw max 0.73°; LIO on the upright L2 final
0.005 m, max 0.056 m (0.23%), yaw max 1.35°. Both pass. On the 40 m run in the corridor world
LIO reports no motion (max error 20 m); see `docs/plan.md`, Phase 3.

## LIO results with the previous robot model (2026-10-15): targets not met

These runs used the previous model, whose L2 hung inverted on a mast and saw mostly the floor.
They are kept as a reference. Plan Phase 3 re-evaluates LIO on the upright L2, as an optional
input to the EKF.

| Run | Path | Result |
|---|---|---|
| `loop`, 2 laps, restroom world | 24.2 m, 720° | Final error 4.48 m (18.5%), max yaw error 9.3°. FAIL. |
| `corridor`, 4 m out and back, facing +x | 8.0 m | LIO saw almost no motion: max error 4.0 m (50%). FAIL. |
| `corridor`, 3 m out and back, facing +x | 6.0 m | 0.03 m read at the 3 m point, 0.05 m at 2 m (the 4H stage 2 reference). FAIL. |

- **Where it fails.** Driving along the corridor toward +x, forward or backward, LIO reports
  almost no motion. About 3.9 m of the loop's error comes from the first 4 m segment, and most
  of the rest from the same segment in lap 2. Facing −x, where the end wall is close, while
  strafing in the lobby and while rotating, it tracks.
- **Likely cause: the simulated scan pattern.** The simulated L2 is a fixed 360 × 32 grid,
  identical in every sweep. On flat surfaces, such as the floor (about 55% of the filtered
  points), the walls and the ceiling, its scan lines stay at the same place relative to the
  sensor while the robot moves. rko_lio's point-to-point matching then aligns them with the
  lines already in its map, which reads as "no motion". The only true constraint along the
  corridor is the far end wall, about 150 points per scan.
- **Evidence.** On the out-and-back run, removing the floor points before LIO recovered about
  80% of the motion (max error 0.89 m, 11%). Changing `voxel_size` did not help: 0.1 m gave
  42%, 0.5 m 50%.
- **Not yet known.** Whether the real L2 behaves the same. Its pattern shifts between
  revolutions, so it should suffer less. Stage 2 of `docs/hardware_lio_test.md` tests exactly
  this.
- **What works.** TF ownership as designed (`/tf` publishers: robot_state_publisher and
  lio_odom_adapter; rko_lio only on `/lio/tf_unused`). `publish_tf:=false` publishes no TF.
  When LIO tracks, its twist matches ground truth (0.149 against 0.150 m/s).
- **CPU.** rko_lio used 9–15% of one laptop core and about 29 MB.

## Usage

```bash
# Normally started by the bringup:
ros2 launch mecanum_bringup robot.launch.py rviz:=true

# On their own:
ros2 launch mecanum_localization perception.launch.py use_sim_time:=true
ros2 launch mecanum_localization lio.launch.py use_sim_time:=true
ros2 launch mecanum_localization slam_mapping.launch.py use_sim_time:=true
ros2 launch mecanum_localization slam_localization.launch.py use_sim_time:=true map:=<graph>
```

| `perception.launch.py` argument | Default |
|---|---|
| `use_sim_time` | `false` |
| `cloud_topic` | `/l2/points` |
| `filtered_cloud_topic` | `/l2/points_filtered` |
| `use_l2_scan` | `false` |
| `scan_topic` | `/l2/scan` |

| `lio.launch.py` argument | Default |
|---|---|
| `use_sim_time` | `false` |
| `config` | `config/rko_lio.yaml` |
| `odom_topic` | `/odom` |
| `publish_tf` | `true` |

| `slam_mapping.launch.py` argument | Default |
|---|---|
| `use_sim_time` | `false` |
| `slam_params_file` | `config/slam_mapping.yaml` |
