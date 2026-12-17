# mecanum_bringup

Top-level launch files and RViz configurations for the mecanum base.

| Launch file | Phase | Starts |
|---|---|---|
| `robot.launch.py` | 1 | Simulation (ros2_control drive) or hardware base (open-loop driver), L2 perception and LIO odometry |
| `hardware_sensors.launch.py` | paused hardware stages 3H, 4H | Real L2: driver, URDF TF, self-filter, scan and the sensors RViz view; LIO with `lio:=true`. No drive node. |
| `mapping.launch.py` | 5 | Simulation: `robot.launch.py`, slam_toolbox mapping and RViz on `rviz/mapping.rviz` |
| `navigation.launch.py` | 6 | Simulation: `robot.launch.py`, localization (AMCL or slam_toolbox) and Nav2, with RViz on `rviz/navigation.rviz` |
| `mission.launch.py` | 7, planned | Navigation plus docking and the mission executive |
| `drive_test.launch.py` | hardware stage 5H | The real drive: `mecanum_controllers` on the ESP32 (`hardware:=esp32`), the safety gate watching `/joint_states`, RViz on `rviz/drive_test.rviz` (`rviz:=true`). For teleop and tuning; `docs/hardware_drive_test.md` |
| `hardware.launch.py` | stage CH | The robot's base on the Jetson: the drive (`Esp32System`), both sensor boards (`mecanum_sensors`), the C1, the EKF (`ekf:=true`, `ekf_hardware.yaml`) and the safety gate. The container starts it at power-up; `jetson/README.md` |
| `hardware_apps.launch.py` | stage CH | Beside the base: `mode:=mapping`, `navigation` (Nav2 with `nav2_hardware.yaml`), `washroom` (docking, sequence off by default), `booth` (the demo and its pages) or `none`, and `teleop:=ps5` with mapping or none only. `--show-args` lists the rest |
| `joy_teleop.launch.py` | any | The PS5 pad on `/cmd_vel` (`config/ps5_teleop.yaml`), no deadman |
| `teleop.launch.py` | any | `teleop_twist_keyboard` with the drive-test defaults (stamped, `base_footprint`, 0.1 m/s, 0.3 rad/s) in its own terminal window; `speed:=`, `turn:=`, `terminal:=` |

## `robot.launch.py`

```bash
ros2 launch mecanum_bringup robot.launch.py              # Gazebo + robot + controllers (sim)
ros2 launch mecanum_bringup robot.launch.py gui:=false   # headless
ros2 launch mecanum_bringup robot.launch.py rviz:=true   # also RViz
```

| Argument | Default | Meaning |
|---|---|---|
| `sim` | `true` | `true` for the Gazebo simulation, `false` for real hardware |
| `rviz` | `false` | Start RViz |
| `rviz_config` | `rviz/sensors.rviz` | Robot model, L2 clouds, `/scan`, D435i cloud and image, the ultrasonic and cliff ranges. `rviz/robot.rviz` shows only the model and TF. The bumpers have no RViz display: `ros2 topic echo /bumper/front`. |
| `gui` | `true` | Gazebo GUI; sim only |
| `world` | restroom | Gazebo world; sim only |
| `use_l2` | `true` | Include the Unitree L2 in the model |
| `use_d435i`, `use_lidar_2d`, `use_ultrasonics`, `use_cliff_tof`, `use_bumpers` | `true` | Include that sensor in the model; sim only |
| `use_l2_scan` | `false` | Also make a 2D scan from the L2 cloud, on `/l2/scan`, for comparison |
| `lio` | `false` in sim, `true` on hardware | Run LIO odometry; needs `use_l2`. In sim it is not an EKF input ([decision 0003](../../docs/decisions/0003-default-odometry-wheels-and-l2-gyro.md)), so it runs only for evaluation |
| `ekf` | `true` | Run the EKF, sim only. With `false`, nothing publishes `odom -> base_footprint`, and the safety gate does not watch `/odom` |
| `safety` | `true` | Run the safety gate (`mecanum_safety`), sim only. With `false`, nothing feeds the drive controller |

With `sim:=true`, the launch starts:
- the simulation from `mecanum_simulation/sim.launch.py`, including the controllers:
  `mecanum_drive_controller` takes `TwistStamped` on `/cmd_vel_safe` and publishes
  `/wheel/odometry`;
- the safety gate from `mecanum_safety/safety.launch.py`, from `/cmd_vel` (every source) to
  `/cmd_vel_safe`, with `/safety/state`. It watches the fitted sensors (the `use_*` arguments)
  and blocks motion toward a cliff or a pressed bumper, on the e-stop, and on a lost sensor; `joint_state_broadcaster` publishes `/joint_states`;
- the simulated sensors, on the plan's contract topics; `/scan` is the 2D lidar's;
- the L2 perception from `mecanum_localization/perception.launch.py`: the self-filter, from
  `/l2/points` to `/l2/points_filtered`;
- the EKF from `mecanum_localization/ekf.launch.py`, on `/wheel/odometry` and `/l2/imu`, which
  publishes `/odom` and the `odom -> base_footprint` TF;
- with `lio:=true`, LIO odometry from `mecanum_localization/lio.launch.py`: rko_lio and the
  odometry adapter, which publish `/lio/odom` only, with no TF;
- everything on `use_sim_time:=true`.

With `sim:=false`, it starts robot_state_publisher, joint_state_publisher and the open-loop
`esp32_driver` with `transport:=esp32`, and LIO publishes `/odom` and the TF. The real
transport does not exist until the ESP32 firmware rewrite defines its protocol, so the driver
exits with an explanation.

Drive the robot with the keyboard, stamped. Hold shift for holonomic, strafing keys:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

The wheel odometry provides the `odom` frame. RViz starts with `base_footprint` as its fixed
frame, so that the same view also works on hardware without odometry. To watch the robot move
in RViz, set Global Options > Fixed Frame to `odom`.

The LIO configuration here is the simulation one: deskewing and the start-up initialization
are off. On hardware, use `hardware_sensors.launch.py lio:=true`, which loads
`rko_lio_hardware.yaml`.

## `mapping.launch.py`

Maps a world in simulation (plan Phase 5): `robot.launch.py` (Gazebo, the drive, the EKF, the
safety gate) and `mecanum_localization/slam_mapping.launch.py` (slam_toolbox on `/scan`, which
publishes `/map` and `map -> odom`). RViz starts by default with `rviz/mapping.rviz`: a top-down
view in the `map` frame with the map, the scan, the robot and the TF frames. Every
`robot.launch.py` argument can be given too (`world`, `gui`, `use_*`).

```bash
ros2 launch mecanum_bringup mapping.launch.py                          # Gazebo GUI + RViz
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p speed:=0.2 -p turn:=0.5                         # second terminal
tools/save_map.py restroom                                            # from the workspace root
tools/map_check.py src/mecanum_navigation/maps/restroom.yaml
```

For a repeatable map, `tools/map_route.py` drives a fixed route through the restroom world
instead of teleop. How to map with a lidar that sees only the front, and what the map misses:
`src/mecanum_localization/README.md`, "Mapping".

## `navigation.launch.py`

Navigates in simulation (plan Phase 6): `robot.launch.py` (Gazebo, the drive, the EKF, the
safety gate), `mecanum_navigation/localization.launch.py` and
`mecanum_navigation/nav2.launch.py`. RViz starts with `rviz/navigation.rviz`: the map, the
keepout mask, both costmaps, the voxels, the plans, the AMCL particles, the collision
monitor's polygons and the Nav2 panel. Give goals with the "Nav2 Goal" tool and a start pose
with "2D Pose Estimate".

```bash
ros2 launch mecanum_bringup navigation.launch.py                              # Gazebo GUI + RViz
ros2 launch mecanum_bringup navigation.launch.py gui:=false rviz:=false       # headless
ros2 launch mecanum_bringup navigation.launch.py localization:=slam_toolbox   # needs the pose graph
tools/nav_check.py                                                            # the Phase 6 checks
```

| Argument | Default | Meaning |
|---|---|---|
| `localization` | `amcl` | `amcl` (map_server + AMCL) or `slam_toolbox` (localization mode on the pose graph). Only one publishes `map -> odom` |
| `map` | `mecanum_navigation/maps/restroom.yaml` | The map for map_server (AMCL) |
| `posegraph` | `mecanum_navigation/maps/restroom` | The pose graph for slam_toolbox, without `.posegraph`. It is not in git: make it with `tools/map_route.py` and `tools/save_map.py restroom`, then rebuild |
| `keepout` | `true` | Use the keepout mask |
| `keepout_mask` | `mecanum_navigation/maps/restroom_keepout.yaml` | The mask, from `tools/make_keepout_mask.py` |
| `mark_max_range` | `0.4` | The largest ultrasonic range the local costmap may mark (decision 0005); 0 is the sensor's maximum. 0.4 m is the D6-a fallback, on since Phase 6 measured phantom obstacles in the doorway |
| `rviz`, `rviz_config` | `true`, `rviz/navigation.rviz` | RViz |

Every `robot.launch.py` argument can be given too. The map matches `restroom.sdf` only.

Velocity commands: Nav2's go through the velocity smoother and the collision monitor to
`/cmd_vel`, and from there through the safety gate. Teleop and the test tools publish on
`/cmd_vel` directly, so they pass the safety gate but not the collision monitor.

## `drive_test.launch.py`

Drives the real base on the ESP32 drive (hardware stage 5H; procedure, protocol and results in
`docs/hardware_drive_test.md`). It starts `mecanum_controllers/controllers.launch.py
hardware:=esp32` (robot_state_publisher, `ros2_control_node` on `mecanum_hardware/Esp32System`,
the spawners, with `config/controllers_hardware.yaml`), the safety gate watching `/joint_states`
only (no sensor is fitted for this stage), and RViz with `rviz:=true`. There is no EKF: the
drive controller publishes `odom → base_footprint`. Every ESP32 argument passes through
(`port`, `pulses_per_rev`, `counts_per_wheel_rev`, `motor_for_wheel`, `dir_invert`,
`enc_invert`, `watchdog_ms`, `accel_backstop`, `max_wheel_speed`, `following_error_limit`). Left
out, each takes its default from `mecanum_controllers/urdf/mecanum_esp32.urdf.xacro` (the
measured values; `docs/drive_firmware.md`, section 5).

```bash
ros2 launch mecanum_bringup drive_test.launch.py rviz:=true   # the xacro defaults
ros2 launch mecanum_bringup drive_test.launch.py following_error_limit:=0.05   # one override
ros2 launch mecanum_bringup teleop.launch.py   # opens a teleop window: type there
tools/drive_monitor.py      # per-wheel state; tools/drive_tune.py for the ladders
```

`robot.launch.py sim:=false` still starts the open-loop `esp32_driver`; it moves to this drive
once stage 5H passes.

## `hardware_sensors.launch.py`

This launch shows the real L2 the way `robot.launch.py rviz:=true` shows the simulated one. It
starts:
- the L2 driver from `mecanum_lidar`;
- robot_state_publisher and joint_state_publisher, for the URDF TF including the L2 mount;
- the self-filter and the cloud-to-scan conversion;
- RViz with `rviz/sensors.rviz`, showing the robot model, the raw and filtered clouds and `/scan`.

It does not start the drive node, so the robot does not move.

```bash
ros2 launch mecanum_bringup hardware_sensors.launch.py                                 # Ethernet (default)
ros2 launch mecanum_bringup hardware_sensors.launch.py connection:=serial serial_port:=/dev/ttyACM0  # USB-UART
```

Arguments: `connection`, `serial_port`, `lidar_ip`, `local_ip`, `params_file` (driver config,
default `mecanum_lidar/config/l2.yaml`), `rviz` and `rviz_config`, plus:

| Argument | Default | Meaning |
|---|---|---|
| `lio` | `false` | Also run LIO with the hardware config, for `/odom` and `odom -> base_footprint`. Start it with the robot standing still. Used by `docs/hardware_lio_test.md`. |
| `lio_config` | `mecanum_localization/config/rko_lio_hardware.yaml` | rko_lio parameters |
| `replay` | `false` | Leave out the driver and run on the bag's clock, to replay a recording: `ros2 bag play <bag> --clock --topics /l2/points /l2/imu` |

```bash
ros2 launch mecanum_bringup hardware_sensors.launch.py lio:=true     # push the robot by hand
```

Only one L2 driver can own the serial port. Stop any other `l2.launch.py` first.
