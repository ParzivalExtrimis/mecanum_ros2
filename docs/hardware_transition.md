# Hardware transition plan

This is the plan for taking the stack from simulation to the real robot, and the register of
hardware facts, assumptions and shortcuts that the plan depends on.

**Current phase (2026-12-17): containerization, the workspace on the Jetson.** Stage
[CH](#ch-the-workspace-on-the-jetson). Everything the robot needs, except the simulation and
the L2, moves from the development laptop to the Jetson Orin Nano. It runs there in one Docker
container (`jetson/`):
- the **base** (drive, sensor boards, C1, EKF, safety gate) starts by itself at every power-up;
- the **applications** start beside it with `hardware_apps.launch.py mode:=…`: mapping,
  navigation, washroom docking, the booth demo and PS5 teleop.

From this phase on, every hardware stage (6H to 8H) runs on the Jetson, not on the laptop. The
laptop keeps RViz, development and the simulation. The verification procedure is
`jetson/AGENT_SETUP.md`; operation is `jetson/README.md`.

**Earlier phases.**
- **The drive (2026-11-11 to 2026-12-14).** Stage
  [5H](#5h-esp32-drive-on-the-tapped-encoders), with the encoder tap
  ([decision 0006](decisions/0006-wheel-state-from-tapped-encoders.md)): firmware, the
  `Esp32System` plugin, the on-blocks checks; WiFi firmware 0.2 for the laptop.
- **Sensor installation (2026-11-16).** The front and rear sensor boards, their udev names, the
  first container (drive, sensors and gate only).
- **3H and 4H (paused since 2026-10-16).** The L2 and LIO. Their progress, data and findings are
  kept in [section 6](#6-paused-work-3h-and-4h) and in the procedure documents. They wait for
  the L2's return to the robot.

**Superseded strategy (2026-10-27).** The robot model was replaced (model v2: the L2 upright on
the robot's top, plus a D435i, a 2D lidar, ultrasonics, cliff sensors and bumpers), and the new
motors have encoders. `docs/plan.md` was rewritten as an end-to-end simulation build with a new
odometry, mapping and navigation strategy, and it no longer keeps this register up to date.
This file is kept for its hardware facts, measurements and paused work. The stages in
section 5 follow the previous plan's phases; rewrite them from the new plan's sensor contract
and sim-only shortcuts when hardware is planned again. Assumptions that the new model or the
encoders made obsolete are marked "Superseded" in section 3.

The stages here are a starting point, not a commitment. The sim track will make branching
decisions, for example on the LIO method, and some of them will change these stages. The
document is built so that such a change stays local:

- **Assumptions are numbered** (A1, A2, ...) and each stage lists the ones it depends on. When
  an assumption changes, only those stages need review.
- **Sim-only shortcuts are numbered** (S1, S2, ...) with the stage that removes each one.
- **Stable contracts** (topics, frames, launch arguments) are listed once. Hardware procedures
  and tools are written against them, not against a particular implementation, so they survive
  a component swap.
- **Each stage separates kept progress from open work,** and states its confidence.

## How to keep this file current

At the end of each sim phase, and whenever a sim-only shortcut is taken:

1. **Shortcuts.** Add any new sim-only shortcut to [section 4](#4-sim-only-shortcuts), with the
   stage that must remove it.
2. **Assumptions.** Re-score the assumptions that `docs/plan.md` lists for that phase under
   "Hardware register". Add new ones.
3. **Contracts.** If the phase changed a contract in [section 2](#2-contracts), update every
   stage that names it.
4. **Stages.** Adjust the confidence and the open work of the affected stages only. Keep their
   "progress kept" lists.
5. **Change log.** Add a line to [section 7](#7-change-log).

### Confidence scale

| Level | Meaning |
|---|---|
| **High** | Expected to work as planned. Only parameters or stand-ins should change. |
| **Medium** | May need a component swapped or redesigned behind an unchanged contract, such as another LIO behind the same `/odom`. |
| **Low** | May change the architecture: contracts, packages, sensors or the drive design. |

## 1. Hardware facts

### Available

- **Unitree L2,** over Ethernet: L2 at 192.168.1.62, host 192.168.1.2 on `enp2s0`,
  `connection:=udp`, work mode 0 (the new mount wants work mode 1, wide FOV). USB-UART crashed
  the laptop's USB controller and is a fallback only. The robot model v2 puts it upright on a
  30 mm standoff on the top of the tall box, bottom face 0.767 m above the floor. The 3H/4H data
  below were recorded on the previous model's mast (810 mm pole, 30° bracket, inverted).
- **RealSense D435i** (owned) and **Jetson Orin Nano Super** (owned), per the sensor placement
  and BOM document (`docs/Washroom_Robot_Prototype_Sensors_and_BOM.pdf`).
- **The robot base,** pushable by hand with unpowered motors. Whether it slides sideways on its
  rollers is not yet checked.
- **The drive:** Leadshine CS-M234120 closed-loop steppers with CS-D808 drivers (pulse and
  direction in, a fault output). The drivers close the position loop on the motor encoders.
- **The encoder tap (2026-11-11).** Each motor's A and B encoder outputs at its driver go
  through a 6N137 optocoupler (8 in all) and a 5 V to 3.3 V logic level converter into the
  ESP32, read as square waves ([decision 0006](decisions/0006-wheel-state-from-tapped-encoders.md)).
  Built by the owner; **its electrics are not verified and are out of this project's scope**
  (see stage 5H, "Not verified").
- **The development laptop.** Since stage CH it runs RViz, development and the simulation; the
  robot's software runs on the Jetson.
- **Electronics layout (owner, 2026-11-16).** The Jetson is the central computer. Into it go:
  the drive ESP32 (USB serial, CH340); a **front sensor ESP32** and a **rear sensor ESP32**
  (USB serial), each reading the two ultrasonics and the two cliff ToF sensors at its end; the
  L2 (Ethernet); the RPLIDAR C1 (USB); the D435i (USB 3).
- **The Jetson runs the workspace in a Jazzy container (2026-12-17).** The workspace is Jazzy
  (Ubuntu 24.04) and JetPack 6 is Ubuntu 22.04, so ROS lives in a `ros:jazzy-ros-base` image
  (`jetson/Dockerfile`). The host keeps only the kernel, USB, Bluetooth, Docker and the udev
  names. The image holds every package except `mecanum_simulation` and `mecanum_lidar`; its
  dependencies come from rosdep, with the simulation, L2 and GUI keys skipped. Stage CH.
- **The drive link on the robot is USB (2026-12-17).** Drive firmware 0.2 serves USB (921600)
  and WiFi (TCP 3333) at once; the first host to send a valid frame owns the drive until 2 s of
  silence or a TCP close. On the robot the Jetson drives it over USB (`/dev/mecanum_drive`, a
  200 ms watchdog). WiFi (500 ms watchdog, 300 ms host stale limit) is a laptop option only: it
  stalled for seconds with the board on the robot (2026-12-15). Opening the USB port resets the
  board, which drops a WiFi host.
- **The L2 is off the robot in the containerization phase (owner, 2026-12-17).** No L2 driver,
  no LIO and no L2 perception in the image; the EKF runs without its gyro (H1) and Nav2 without
  its cloud (H2). Its udev name (`/dev/mecanum_l2`) stays for its return.
- **No bumpers (owner, 2026-11-16).** The robot has no bumper switches. On hardware the gate
  runs with `watch_bumpers` off, and nothing publishes `/bumper/*`. Decision D2 (bumper
  protrusion) no longer applies to this robot.
- **The e-stop cuts the power supply (owner, 2026-11-16).** A press is a total power loss,
  the Jetson included. ROS cannot see an "e-stop pressed" state, and every restart is a cold
  boot. On hardware `/estop` is published once as `false` at bringup.
- **Front sensor board (flashed 2026-11-16).** A classic ESP32 with a CP2102N USB bridge, so it
  has a unique `/dev/serial/by-id` name, unlike the drive's CH340. The wiring was found by a
  probe:
  - ultrasonic TX lines on GPIO 18 and 25;
  - I2C on SDA 21 / SCL 22;
  - the cliff sensors' XSHUT on 33 (left) and 32 (right).

  Left and right were checked by the owner's cover test: the ultrasonics were right as probed
  (left 18, right 25), and the cliff pair was swapped and then fixed. Firmware `firmware/mecanum_sensor_esp32` (protocol in
  its README). At rest it read the cliff floor at about 150 mm (left) and 122 to 128 mm (right), against the URDF's 119 mm
  (STAND-IN).
- **Rear sensor board (flashed 2026-11-16).** A classic ESP32 with a **CH340**, the same bridge
  as the drive board, so the two have identical USB names. They are told apart by asking each
  board for its HELLO when it is plugged in (`jetson/udev/`: `/dev/mecanum_drive`,
  `/dev/mecanum_front`, `/dev/mecanum_rear`). The wiring is the same as the front board's,
  except that the cliff pair is the other way round: left XSHUT is 32 and right is 33 (the
  owner's cover test). At rest its cliff sensors read **about 180 mm (left)** and 123 mm
  (right). The left reading is above the gate's 169 mm drop threshold, so the gate would block
  until the mount is checked or `floor_distance` is set per sensor.
- **No camera (owner, 2026-11-16).** The robot has no D435i fitted. Open item: on 2026-11-16 a
  D435i (8086:0b3a, declaring 496 mA) was found plugged into the sensor hub on the laptop's
  bench; whether it stays out of the hub on the robot is to be confirmed (it would load the
  hub's power, A17). Nothing in front sees low
  obstacles below the C1's 0.13 m plane, or overhangs between the C1 and the L2's view. Only
  the ultrasonics at 0.30 m with their wide cone are left for those. The gate runs with
  `watch_d435i` off, and the D435i sources leave the costmaps and the collision monitor. The
  EKF E1 never used its IMU.
- **The L2 and the C1 connect over USB (owner, 2026-11-16).** (The L2 is off the robot for now,
  see above.) The L2 runs serial (work mode
  bit 3 set, at 4 Mbaud) instead of Ethernet. USB serial crashed the laptop's AMD xHCI; the
  Jetson has another controller, which is untested with it. USB names: see `jetson/udev/`
  (`/dev/mecanum_lidar_2d`, `/dev/mecanum_l2`).
- **One 1-to-7 USB hub (owner, 2026-11-16)** carries the sensors to one Jetson USB port. Its
  risks and checks are assumption A17.
- **The cliff ToF modules are VL53L0X, not the BOM's VL53L1X** (found 2026-11-16 by their ID
  register). They range to about 2 m with a 25° cone; the sim models a VL53L1X (27°, 4 m).
  This makes no difference to the drop check.

### Not available yet

| Item | Blocks |
|---|---|
| The image built and verified on the Jetson (`jetson/AGENT_SETUP.md`; written 2026-12-17, never built: the laptop has no Docker) | Stage CH, and every later stage |
| The real map of the site, and the dock poses and keepout mask on it (H3) | 7H, 8H, the booth (S11) |
| The L2 on the robot, and with it LIO and the EKF's gyro (H1) | 3H, 4H; the L2 sources of Nav2 (H2) |
| Physical dock and its design | 8H |
| Arm specification | The dock accuracy target, the arm self-filter |
| Real site floor plan | The site map and mission poses (`STANDINS.md`) |

### Measured so far (provisional)

From one static recording (`lio_4h_stage2_start`, 2026-10-15), before the mount check, with
the previous model's mast. The rows that depend on the mount (floor and IMU gravity through the
URDF, points outside the self-filter box) do not apply to the new mount; the sensor's own values
(rates, noise, points) do.

| Quantity | Measured | Sim assumption | Confidence in the value |
|---|---|---|---|
| IMU rate | 250 Hz | 250 Hz | High |
| Accelerometer noise σ | 0.09 to 0.16 m/s² | 0.02 | Medium: one session, robot still |
| Gyro noise σ | 0.004 to 0.007 rad/s | 0.002 | Medium |
| Accelerometer magnitude at rest | 9.47 m/s², 3.5% low | 9.81 | Medium |
| Scan line rate | about 216 Hz: 18 lines in 81 to 91 ms | n/a | High |
| Points | about 5,200 per 18-line cloud at 12 Hz, about 62,000 points/s | 11,520 per sweep at 5.55 Hz | High |
| Floor scatter per cloud | 3.2 cm rms | about 1 cm | Medium: includes floor flatness |
| Floor through the URDF | 8 cm below z = 0, tilted 1.9° forward | 0, level | Low: mount not yet checked |
| IMU gravity through the URDF | Tilted 3.8° forward | Level | Low: mount not yet checked |
| Points just outside the self-filter box | About 75 per cloud | None | Low: cause unknown |
| L2 stream | Stopped after 15.5 min for 23 min, then resumed | Never stops | Low: one occurrence |

## 2. Contracts

The hardware stages, procedures and tools depend on these. Changing one is a review trigger.

| Contract | Value | Used by |
|---|---|---|
| L2 topics | `/l2/points` (PointCloud2 in `l2_lidar`: x y z intensity time ring; `time` = float32 s after the stamp), `/l2/imu` (`l2_imu`); reliable QoS | 3H, 4H, all later |
| Filtered cloud and scan | `/l2/points_filtered` in `l2_lidar`; `/scan` in `base_footprint` | 3H, 4H, 6H, 7H |
| Odometry | `/odom` (`nav_msgs/Odometry`, `odom → base_footprint`, planar) | 4H to 8H, `tools/lio_marks.py` |
| TF ownership | `map → odom`: slam_toolbox or AMCL. `odom → base_footprint`: the EKF, in sim and on the robot (`hardware.launch.py ekf:=true`; without it, the drive controller, as in `drive_test.launch.py`). The rest: robot_state_publisher. | All |
| Drive input | Every source publishes `TwistStamped` on `/cmd_vel`; the safety gate forwards `/cmd_vel_safe` to `mecanum_drive_controller` (ros2_control), on hardware through `mecanum_hardware/Esp32System`. The open-loop `esp32_driver` (`robot.launch.py sim:=false`) is no longer on the robot's path. | 5H, 7H-b, 8H |
| Wheel state | ros2_control position and velocity state per wheel joint, from tapped encoder counts through `mecanum_hardware`'s `WheelEncoder` (decision 0006); `/joint_states`, `/wheel/odometry` | 5H onward |
| Hardware launch | The base: `mecanum_bringup hardware.launch.py` (drive, sensor boards, C1, EKF, gate; started at boot by `jetson/start_base.sh`). The applications: `hardware_apps.launch.py mode:=mapping\|navigation\|washroom\|booth\|none teleop:=ps5\|none`. On the laptop with the L2: `hardware_sensors.launch.py` with `lio:=`, `lio_config:=`, `replay:=` | CH, 6H to 8H; 3H, 4H |
| Device names | `/dev/mecanum_drive`, `/dev/mecanum_front`, `/dev/mecanum_rear`, `/dev/mecanum_lidar_2d`, `/dev/mecanum_l2`, from the firmware HELLO and the C1's serial (`jetson/udev/`) | The base, `hardware_check.py`, `AGENT_SETUP.md` |
| Robot data | `/data` in the container, `jetson/data/` on the Jetson: maps in `/data/maps` (`tools/save_map.py --dir /data/maps`) | Mapping, navigation, docking |
| Recording | `ros2 bag record /l2/points /l2/imu /odom /lio/raw_odom /tf_static`, started before LIO | 4H onward; replayable through `replay:=true` |
| Mount | The properties `l2_mount_x/y/z` and `l2_cable_yaw` in `mecanum_description/urdf/sensors/unitree_l2.xacro`: upright, (−0.100, 0, 0.767) m in `base_footprint`, cable to the rear (stand-in) | 3H; frames, self-filter and sim follow |
| Other sensors | The sensor contract in `docs/plan.md` (topics and frames of the D435i, 2D lidar, ultrasonics, cliff ToF, bumpers, E-stop) | Their future drivers |

## 3. Assumptions and risks

Each row: what the architecture assumes, the evidence so far, the confidence, what changes if
it is wrong, and when to re-score it.

| ID | Assumption | Evidence so far | Confidence | If wrong | Stages | Re-score at |
|---|---|---|---|---|---|---|
| A1 | **Superseded (2026-10-27):** odometry is now wheel odometry fused with the IMUs in an EKF, with LIO optional (plan Phase 3). Previously: **LIO from the L2 alone gives usable odometry, with rko_lio.** | Sim: rko_lio misses motion along a corridor (fixed scan grid). Real, still: diverges with 18-line clouds, holds with 36 (0.014 m after 5 min). Real motion untested. rko_lio matches points to points and is sensitive to the scan pattern in both cases. | **Low** for rko_lio specifically; **Medium** for "some LIO behind `/odom`". | Swap the LIO behind the adapter (for example a point-to-plane LIO), or feed it differently (full sweeps, floor removal). The `/odom` contract, procedures, tools and recordings survive. | 4H, 5H, 6H, 7H, 8H | Phase 4 decision; 4H |
| A2 | **Superseded (2026-10-27):** wheel odometry and the EKF run at 50 Hz. Previously: **LIO-only odometry is enough for control:** about 5 to 12 Hz, without wheel odometry. | MPPI and the velocity smoother not yet run on it. | Medium | Raise the LIO rate (IMU-rate output), or bring the encoder upgrade forward (EKF, ros2_control). | 5H, 7H-b, 8H | Phase 7 |
| A3 | **The simulated L2 represents the real one well enough** for LIO, costmaps and the blind zone. | Real pattern: about 39 meridian lines per revolution, precessing; sim: a fixed 360 × 32 grid. Noise 5 to 8 times lower in sim. | Low (as of now) | Sim results for LIO and costmaps do not transfer; re-tune on hardware. | 4H, 6H, 7H | Phase 4 decision |
| A4 | **The real mount matches the URDF** closely enough that only xacro properties change. | New mount (upright on a standoff) unmeasured. Its height is a stand-in: the STEP and the PDF disagree by 40 mm. The previous mast's provisional errors (floor 8 cm low, 1.9° tilt) do not carry over. | Medium | Re-measure with the ceiling check, then shim the standoff or change `l2_mount_*` / `l2_cable_yaw`. Self-filter and costmap heights re-tuned. Architecture unaffected. | 3H, then all | 3H stage 2 |
| A5 | **The rear ultrasonics cover rear safety** in the near field, with the L2 beyond about 3 m. | The upright L2 sees nothing low within about 3 m in any direction, and the 2D lidar sees only the front 200°. Simulated (plan Phase 2): the rear ultrasonics hold their range, but in a 6° high beam at 0.30 m, so low objects pass under them (the 5 cm threshold and the 9 cm wall do), and a real beam may hear the floor. Stopping on them is plan Phase 6. | Medium | Reverse motion restricted further, or another rear sensor. | 7H-b, 8H | Plan Phase 6 |
| A6 | **Re-scored (2026-11-11):** the motor encoders are read through the encoder tap (decision 0006) and the drive moves to ros2_control on hardware with `mecanum_hardware/Esp32System` (stage 5H). Confidence **Medium**: the firmware and the tap's electrics are unverified. Earlier (2026-10-27) superseded; originally: **Open-loop drive through the ESP32,** no ros2_control (decision 0001); the firmware takes wheel commands and stops on link loss. | Firmware protocol unknown. | Medium | If the firmware runs closed-loop wheel speeds or reports encoders, move to ros2_control earlier (`docs/encoder_upgrade.md`). The `/cmd_vel` contract survives. | 5H, 7H-b, 8H | When the protocol is known |
| A7 | **Superseded (2026-10-27):** wheel speed is closed-loop with encoders; no open-loop calibration phase. Previously: **Open-loop calibration from LIO odometry** gives commanded and achieved velocity within tolerance on the real floor. | Sim only, with an ideal plant and dry friction. Restroom floors can be wet. | Low | Closed-loop speed control (encoders) or online velocity correction. | 5H, 7H-b, 8H | Phase 5 |
| A8 | **The Jetson Orin Nano can run the stack.** Re-scored 2026-12-17: in the containerization phase it runs the base, slam_toolbox or AMCL, and Nav2 with MPPI and 2D costmaps (no voxel layer, no L2, no LIO). | rko_lio used 6 to 15% of one laptop core. Nothing measured on the Jetson yet: `AGENT_SETUP.md` records the load with the base alone (8.4) and with Nav2 (11.3). | Medium | Lighter settings (MPPI batch size and rate, costmap rates), or move the voxel layer and LIO off the default when the L2 returns. The vendored L2 SDK supports aarch64. | CH, all untethered work | Stage CH, step 11.3 |
| A9 | **The L2 link is reliable for a full mission,** and the stack survives a dropout. | Ethernet stream stopped once for 23 min after 15.5 min. LIO did not recover. Serial stopped after about 7 s. | Low | Driver reconnect logic; LIO reset and the adapter re-zeroing; mission abort on sensor loss. Possibly a hardware cause: cable, power, network config. | 4H onward | Before 4H resumes |
| A10 | **Host-clock stamping is accurate enough** (`use_system_timestamp: true`; the cloud stamp is the sweep start, IMU stamped on receipt). | Replay with stamps moved to the sweep end changed nothing while still. Motion untested. | Medium | Hardware time sync, or a measured offset. | 4H | 4H stage 2 |
| A11 | **2D mapping on the 0.10 to 0.50 m band of the cloud** gives a good restroom map. Superseded (2026-10-27): the map comes from the 2D lidar (plan Phase 5); the same glass, mirror and tile risk applies to it. | Sim only. Restrooms have mirrors, glass and shiny tiles, which the sim does not model. | Medium | Different band, filters for reflections, or 3D mapping. | 6H, 7H | Phase 6 |
| A12 | **Pose-only docking** (opennav_docking with `SimpleNonChargingDock`, no dock perception) is precise enough for the arm. | Dock design and the arm's tolerance unknown. | Low | A dock detector (a tag or a shape), a new perception input. | 8H | Phase 8 |
| A13 | **A CropBox self-filter is enough** until the arm arrives. | Sim, new mount: 0.6% of the points hit the robot (the top of the tall box), all removed. The previous mast's 75 real points per cloud outside the box do not carry over. | High until the arm arrives | URDF-based self-filter earlier. | 3H, 4H, 7H | 3H stage 2 |
| A14 | **The laptop and later the onboard computer can share the L2 subnet** (192.168.1.0/24) with site Wi-Fi. | NetworkManager profile with a /32 route works on the laptop. | High | Re-address the L2 (needs a one-time serial write). | All | Onboard computer choice |
| A15 | **Booth demo inputs on the robot:** something publishes `/estop` (`std_msgs/Bool`, transient local) from the hardware e-stop's state, the controller's STOP is button 1 on `/joy`, and the panel is a browser on an 800 × 480 touchscreen pointed at `http://<sbc>:8080/panel/`. | Sim: the sim controls publish `/estop`; no real e-stop reader, controller or display exists yet. | Medium | Add an e-stop reader node (the e-stop still cuts motor power on its own); change `joy_stop_button`; the panel scales to other screen sizes, but the layout was drawn for 800 × 480. | Booth demo | Before the show |
| A17 | **One 1-to-7 USB hub to one Jetson port carries the sensors** (the L2, the C1 and the two sensor boards; the drive board is preferably on its own Jetson port). | Data rate: below 1 MB/s in all, so USB 2.0 is ample. The L2's 4 Mbaud stream is the largest. On a single-TT hub, all full-speed devices share one 12 Mb/s translator; the load is about 5 to 6 Mb/s. Power: the C1 and the three boards draw roughly 0.5 to 0.8 A at 5 V, more at the C1's motor start, which is over a 0.5 A USB 2.0 port and close to 0.9 A on USB 3. Failure: the hub dropping takes out every sensor at once. The gate's lost-sensor watchdogs stop the robot within 0.25 to 1 s, except in Manual, where they are bypassed (A16). | Medium | A powered hub (its own 5 V from the robot's buck), the drive board on its own port, and a multi-TT hub if the soak test loses data. The nodes must reconnect after a re-enumeration (respawn). | Booth demo, all driving | Bench soak test before the floor tests |
| A18 | **The container on JetPack is transparent to the robot** (stage CH): the base runs on the host's network and `/dev`, privileged, with the device names from the host's udev; USB re-enumeration reaches it live; DDS reaches the laptop's RViz; the base starts by itself after a power cut; the host clock is synchronized. | Written 2026-12-17; nothing run on the Jetson. On the laptop, the same launches pass on fake boards. | Medium | Per item: wait longer for the devices (`start_base.sh`), a CycloneDDS peer list for the laptop, a systemd unit instead of the restart policy, chrony. The architecture is unaffected. | CH and later | Stage CH |
| A16 | **In Manual, the booth staff are the safety system.** Manual starts with its safety checks off (owner, 2026-11-16): the visitor hold, the cliff sensors, the bumpers and the lost-sensor watchdogs do not stop the base (`/safety/bypass`), and the booth controller on `/manual/cmd_vel` has no deadman of its own. Only the hardware e-stop and the drive's 0.25 s command timeout stop it. | Sim: the bypass, its 0.5 s expiry and the e-stop over it are tested (`test_safety_logic.py`, `tools/demo_check.py` stage 5). Nothing on the robot. | High | Staff must know this before driving: the e-stop within reach, the Manual screen's "Safety checks" switch on near a step or a crowd. If that is not enough, give the controller an enable button that the bypass needs, or keep the cliff block in force. | Booth demo | Before the show |

## 4. Sim-only shortcuts

Things the sim track does that hardware must replace or re-check. Each sim phase adds its own.

| ID | Shortcut | Introduced | Removed or re-checked by |
|---|---|---|---|
| S1 | Ground truth (`/sim/ground_truth/odom`) for evaluation (`gt_compare`) and for ending `motion_test` segments | Phase 4 | 4H: tape marks and `tools/lio_marks.py` |
| S2 | LIO sim config: deskew off (no time field), start-up initialization off (spawn settling) | Phase 4 | 4H: `rko_lio_hardware.yaml` (deskew and initialization on) |
| S3 | Simulated L2: fixed 360 × 32 grid, one full sweep per message, instant render, low noise | Phase 3 | 3H stage 3 (compare), 4H |
| S4 | Simulated drive. Since the new plan's Phase 1: ros2_control on Gazebo, anisotropic friction; since 2026-11-11 the wheel state through the encoder tap model (`SimEncoderSystem`: 4000 counts per revolution, count-difference velocity, one-cycle delay, following-error fault). Still ideal: exact velocity tracking (no stepper dynamics or driver alarm), no tap glitches. Previously `sim_motor_plant` and JointController. | Phase 2 | 5H |
| S5 | Perfect extrinsics; the robot starts level and still; no people or moving objects | Phases 3, 4 | 3H stage 2, 4H, 7H |
| S6 | World: primitive restroom; no mirrors or wet floor, and glass only as a visibility mask | Phase 2 | 6H, 7H |
| S7 | Dock and mission poses known exactly from the world file | Phase 8 (planned) | 8H: `record_pose.py` on the real map |
| S8 | Simulated 2D lidar, D435i, ultrasonics, cliff ToF and bumpers: Gaussian noise only, ultrasonic beams 6° high, scan ±89.5°, camera cloud from the depth image (new plan S3, S4, S7, S8, S9) | New plan Phase 2 | Each sensor's bring-up on the robot |
| S11 | Booth map rasterized from the world (`tools/make_booth_map.py` → `maps/booth.pgm`, outlines occupied and insides unknown, as a lidar map would be), not mapped; the map frame is the world frame, and the booth poses in `mecanum_demo/config/booth_demo.yaml` were fitted to the world file | Booth demo | Before the show: map the real booth with `mapping.launch.py`, then re-measure every named pose on that map (drive there in Manual, read `/supervisor/state` `pose`) and re-run `test_booth_layout.py` with the real shapes |
| S12 | Scripted visitor: a cylinder moved by `booth_visitor` (`/sim/visitor`) | Booth demo | The hold on real people in the real booth: legs, bags, a person half behind the counter |
| S13 | The arm: every arm step a timed placeholder; the teleop gate's arm checks fail unless the development switch `/supervisor/dev/arm_checks_pass` is set | Booth demo | Arm integration: replace the placeholders and the three gate checks in `mecanum_demo`; never set the switch on the robot |

### Hardware-only shortcuts

Things the robot does differently from the simulation, for now, because a part is missing on
the robot. Each one names what restores the simulation's behaviour.

| ID | Shortcut | Introduced | Removed by |
|---|---|---|---|
| H1 | The EKF on the robot takes wheel odometry only (`mecanum_localization config/ekf_hardware.yaml`: E1 without `imu0`), because the L2's gyro is off the robot. The heading drifts with wheel slip. | Stage CH | The L2's return: restore `imu0` from `ekf.yaml`, and set the gyro's covariance (its driver publishes zero) |
| H2 | Nav2 on the robot without the D435i and L2 sources (`mecanum_navigation config/nav2_hardware.yaml`): no voxel layer in either costmap; the collision monitor reads `/scan` and the four ultrasonics. Nothing low in front is seen below the C1's 0.13 m plane except by the ultrasonics. The image leaves out `spatio_temporal_voxel_layer`. | Stage CH | The L2's return: its `l2_mark` source and the voxel layer, and the package back in the image |
| H3 | Stand-in poses on the robot: the washroom docks (`mecanum_washroom_demo config/docks.yaml`) are the simulated world's; there is no keepout mask for a real map (`keepout:=false` by default); AMCL starts at the map's origin unless `initial_*` is given. | Stage CH | 7H/8H: the real map, its keepout mask (`tools/make_keepout_mask.py`) and the dock poses recorded on it |

## 5. Stages

The stages follow the sim phases. A stage starts only when its sim phase is done and its
prerequisites exist. Since stage CH, every stage runs on the Jetson. The robot cannot be pushed
by hand while the drive is powered (the closed-loop steppers hold), so 6H and 7H-a drive it
with the pad, at low speed. Every stage writes or extends a procedure in
`docs/hardware_<topic>_test.md` (prerequisites, numbered stages, acceptance, results log),
replaces measured stand-ins in `STANDINS.md`, and stops for the owner's review.

### CH: the workspace on the Jetson

The containerization phase (2026-12-17). It comes after 5H's on-blocks work, and before every
stage that drives on the floor.

- **Confidence: Medium.** Everything runs on fake boards on the laptop, but nothing has been
  built or run on the Jetson yet (A8, A17, A18).
- **Depends on.** 5H's on-blocks checks (done 2026-11-14); the sensor boards (flashed
  2026-11-16); contracts: hardware launch, device names, robot data, TF ownership; A8, A17, A18.
- **What it consists of.**
  1. **The image** (`jetson/Dockerfile`): `ros:jazzy-ros-base`, then rosdep on every
     `package.xml` except the simulation's and the L2's, with the simulation, L2 and GUI keys
     skipped. The workspace is built in a second layer, so that a code change does not
     reinstall the dependencies.
  2. **The container** (`jetson/compose.yaml`): host network and IPC, privileged, `/dev` and
     `/run/udev`, `/data` for maps, `restart: unless-stopped`.
     - Its default command, `jetson/start_base.sh`, waits for `/dev/mecanum_drive` (the drive's
       plugin cannot retry a missing port), and for at most 30 s for the others.
     - Then it runs the base.
  3. **The base** (`hardware.launch.py`):
     - the drive (`Esp32System` on USB) and both sensor boards (`sensor_hub`);
     - the C1, cut to the front ±100°;
     - the EKF (H1), which owns `odom → base_footprint`, as in simulation;
     - the safety gate on the steady clock, watching the joint states, `/odom`, the scan, the
       ultrasonics and the cliffs.
  4. **The applications** (`hardware_apps.launch.py`):
     - `mapping`: slam_toolbox;
     - `navigation`: AMCL or slam_toolbox localization on a saved map, and Nav2 with H2;
     - `washroom`: navigation, the docking server and the sequence (`start:=false` by default,
       H3);
     - `booth`: AMCL on the booth map and the demo stack with its pages;
     - `teleop:=ps5` with `mapping` or `none` only (no deadman).

     All of them run on the wall clock, without RViz.
  5. **Verification:** `jetson/AGENT_SETUP.md`, for an agent on the Jetson, with the owner at
     the robot.
     - `tools/hardware_check.py`: `topics`, `sensors`, `lidar`, `motors` on blocks, and `apps`
       per mode.
     - The start at power-up after a reboot and an e-stop power cycle.
     - No motion on the floor.
- **Progress kept.** On the laptop (2026-12-17), on fake boards and a fake drive: the base with
  the EKF, and every application mode launching. The launch and config tests pass. The
  rosdep skip list resolves without Gazebo, RViz or the L2.
- **Open work.** Build the image on the Jetson and run `AGENT_SETUP.md` steps 1 to 12, then
  re-score A8, A17 and A18 from its results.
- **Acceptance.**
  - `AGENT_SETUP.md` steps 4 to 11 pass, except FAILs the owner accepts with a cause, such as
    the rear-left cliff's floor distance.
  - The base comes back by itself after a power cycle.
  - The Jetson's load with Nav2 leaves headroom (A8).

### 3H: the L2 on the robot

- **Waiting (2026-12-17)** for the L2's return to the robot. When it returns, it runs on the
  Jetson: `mecanum_lidar` and the L2 keys go back into the image (`jetson/Dockerfile`), and its
  driver starts from the base or a new application mode, over USB serial (`/dev/mecanum_l2`).
- **Confidence: High** for the procedure and tools. **Medium** overall, because of A4, A5 and
  A13.
- **Depends on.** Phase 3; contracts: L2 topics, filtered cloud, mount; A4, A5, A13, A9.
- **Procedure.** `docs/hardware_l2_test.md`.
- **Progress kept.** The procedure, `tools/l2_mount_check.py` (validated against the sim),
  `hardware_sensors.launch.py`, the Ethernet setup, and the provisional measurements in
  [section 1](#measured-so-far-provisional).
- **Open work.**
  1. Stage 1: set `cloud_scan_num` for full sweeps (about 39) and the 0.05 to 30 m range in
     `l2.yaml`; confirm one revolution per cloud at about 5.5 Hz. **4H depends on this.**
  2. Stage 2: the mount check on the new mount (ceiling plane, wall heading).
  3. Stage 3: sim against real, including the edge of the field of view.
- **Acceptance.** The mount check within its tolerances; no points on the robot.

### 4H: LIO with the robot pushed by hand

- **Waiting (2026-12-17)** for 3H. Since the EKF on wheel odometry owns `/odom` (decision
  0003), LIO is an optional EKF input or an evaluation tool, not the robot's odometry.
- **Confidence: Low.** The LIO method is an open decision (A1), and real motion is untested.
  The procedure, tools and recordings do not depend on which LIO runs behind `/odom`.
- **Depends on.** Phase 4 (and its LIO decision), 3H stage 1; contracts: odometry, hardware
  launch, recording; A1, A3, A9, A10.
- **Procedure.** `docs/hardware_lio_test.md`, sized for the current test area: a static test,
  one 2 m push away from a wall (the sim comparison), and a loop of three laps of a 2 m × 1 m
  rectangle.
- **Progress kept.** `rko_lio_hardware.yaml`, `hardware_sensors.launch.py lio:=true` and
  `replay:=true`, `tools/lio_marks.py`, the first static recording and its analysis
  ([section 6](#6-paused-work-3h-and-4h)).
- **Open work.**
  1. Re-run the static test with full-sweep clouds.
  2. The 2 m push: does the real L2 see motion where the sim's does not?
  3. The loop, then CPU load.
- **If the Phase 4 decision changes the LIO:** add its hardware config next to
  `rko_lio_hardware.yaml`, select it with `lio_config:=`, and replay the existing recordings
  through it first.
- **Acceptance.** Drift within the Phase 4 targets (1% of the path, 2° of yaw).

### 5H: ESP32 drive on the tapped encoders

Rewritten 2026-11-11 for the encoder tap ([decision 0006](decisions/0006-wheel-state-from-tapped-encoders.md)).
The open-loop calibration of the old plan is gone: the wheel state is measured.

**The drive part runs from [`hardware_drive_test.md`](hardware_drive_test.md)** (2026-11-12):
the serial protocol, the test stages T0 to T5 (T0, the fake ESP32, passed), the limit rule and
the results log. Steps 1 to 4 below map onto it: step 1 is the sketch, step 2 is T0 and T1,
step 3 is T2, step 4 is T3 to T5.

- **Confidence: Medium.** The firmware is written but not yet on the board; the tap's
  electrics are unverified; there is no E-stop or drive relay (stops: the power lead and the
  software).
- **Depends on.** The ESP32 firmware (`docs/encoder_upgrade.md` section 0); a way to stop the
  robot; contracts: drive input, wheel state, odometry; A6, A8.
- **Progress kept.**
  - `mecanum_hardware`'s `WheelEncoder` (counts to position, velocity from count differences,
    report delay, following-error fault), unit tested and running in simulation through
    `SimEncoderSystem`.
  - `mecanum_controllers` (the controller, its limits and the `/cmd_vel_safe` reference), the
    safety gate with its `joint_states` watchdog, the EKF E1, `motion_test`, `gt_compare`.
  - The fault path, checked in simulation: a frozen wheel count trips the following error, the
    wheels stop, `/joint_states` stops and the gate blocks.
- **Not verified (out of scope, revisit only on failure).** The tap's electrics: the 6N137
  optocouplers, the level converter, their edge timing, and any loading of the drivers' encoder
  lines. No electrical test is part of this stage. If a step below fails, these are the first
  suspects:
  - counts drift from the emitted pulses while no driver alarm shows;
  - a wheel counts only one way, or at half or a quarter of the expected rate (one channel
    dead or stuck);
  - the drivers alarm, or behave differently, with the tap connected;
  - counts are lost only at the highest speeds.
- **Steps.**
  1. **Firmware** (section 0 of `docs/encoder_upgrade.md`): counting on the pulse counter units,
     emitted pulses, following error, the state report and the watchdog. **Written
     2026-11-12** as one sketch, `firmware/mecanum_drive_esp32/`; the owner builds and uploads
     it (its README has the steps). The protocol is in `hardware_drive_test.md`, section 1.
  2. **`mecanum_hardware/Esp32System`:** the serial link, the same `WheelEncoder` per wheel,
     faults to `ERROR`. **Written and tested on a fake ESP32 2026-11-12** (T0).
     `hardware:=esp32` in `mecanum.ros2_control.xacro`; `drive_test.launch.py` runs it with the
     safety gate. `robot.launch.py sim:=false` still runs `esp32_driver` until 5H passes. Found
     on the fake: the installed `mecanum_drive_controller` does not stop on a reference timeout
     when acceleration limits are set, so the ESP32's backstop is the only ramp for now
     (`hardware_drive_test.md`, section 8).
  3. **On blocks, wheels in the air** (functional checks only):
     - each wheel's sign: `motion_test` forward, strafe and rotate turn the right wheels the
       right way, and the counts agree in sign with the step direction;
     - counts per wheel revolution: a mark on the wheel, 10 turns, against 4000 per turn;
       replaces the STAND-IN;
     - emitted pulses and counts agree over minutes of back-and-forth at several speeds (the
       following error stays small and returns to near zero);
     - the following-error limit: hold a wheel by hand at low speed and check the fault trips,
       all wheels stop and the gate blocks; set the limit from the largest error seen in normal
       running, with margin;
     - link loss stops the motors (the watchdog).
  4. **On the floor, at low speed,** after confirming how to stop the robot: measured straight
     lines, strafes and squares on real tiles; fit the wheel radius and the centre-to-wheel
     distance; set the wheel covariances and the AMCL `alpha*` values from what is left.
  5. **Hand over the TF:** the EKF E1 owns `odom → base_footprint` on hardware; the L2 gyro's
     covariance is set (its driver publishes zero); LIO's default on hardware is reconsidered.
  6. **Retire** the open-loop `esp32_driver`, `drive_core.py`, `transport.py` and
     `wheel_calibration.yaml` in `mecanum_base` (`docs/encoder_upgrade.md` section 7).
- **Acceptance.** Counts per revolution confirmed; signs right; following error bounded in
  normal running and tripping when a wheel is held; wheel odometry on the floor within the plan
  Phase 3 targets (2% of the path, 2°) before slip is fitted (STAND-IN targets).

### 6H: map the real restroom

- **Confidence: Medium.** Depends on the wheel odometry on the floor (5H step 4) and on A11.
  It no longer depends on 4H: the map comes from the C1 with the EKF's odometry.
- **Depends on.** CH, 5H step 4 (the robot driven on the floor at low speed); contracts: scan,
  odometry, robot data; A11.
- **Steps.**
  1. On the Jetson: `hardware_apps.launch.py mode:=mapping teleop:=ps5`. Drive the room slowly
     with the pad, with someone at the e-stop.
  2. Save with `tools/save_map.py <name> --dir /data/maps`, and copy the map to the laptop.
  3. Check tape-measured distances, and look for ghost walls from the robot itself, glass and
     mirrors.
  4. Keep the real map separate from the sim maps.
  5. Draw its keepout mask (H3).
- **Acceptance.** Distances within about 5 cm (stand-in).

### 7H: real localization, then autonomous driving

Both run on the Jetson: `hardware_apps.launch.py mode:=navigation map:=/data/maps/<name>.yaml`,
with goals from RViz on the laptop.

- **7H-a, driven by the pad. Confidence: Medium.** The pad cannot run beside Nav2. So localization
  is checked with `mode:=navigation` while the pad runs in a separate `mode:=none teleop:=ps5`,
  with no Nav2 goal active. Localization must track, and must recover from a wrong start.
- **7H-b, driving. Confidence: Low-Medium.** A2, A5, A7 and A8 all meet here.
  - Needs 5H and a navigation speed cap.
  - Stages: short goals in open space; a box in the path must stop the robot; a rear-stop
    test; goals across the room. Someone stays ready to stop the robot.
- **Depends on.** Phase 7, 6H; for 7H-b also 5H.
- **Acceptance.** Goals reached within tolerance; every obstacle test stops with margin.

### 8H: the mission in the real restroom

- **Confidence: Low.** The dock design and the arm's tolerance are unknown (A12).
- **Depends on.** Phase 8, 7H-b, a physical dock.
- **Steps.** All on the Jetson, with `hardware_apps.launch.py mode:=washroom`.
  1. Record the station and urinal dock poses on the 6H map into a dock database on `/data`
     (H3), and pass it with `docks:=`.
  2. Set dock tolerances from what can be measured.
  3. Dock about 10 times and measure repeatability.
  4. Run the sequence (`start:=true`) under supervision.
- **Acceptance.** The dock pose repeats within what the arm needs (a stand-in until the arm is
  specified).

### Cross-stage items

| Item | Confidence | Notes |
|---|---|---|
| Onboard computer | Medium (A8) | Chosen: the Jetson Orin Nano, JetPack 6 with Jazzy in a container (stage CH). The load is measured in `AGENT_SETUP.md` 8.4 and 11.3. |
| Encoders | High for the plan; the timing is open | Follow `docs/encoder_upgrade.md`: `mecanum_controllers`, `mecanum_hardware`, an EKF. `publish_tf:=false` on the adapter hands `odom → base_footprint` to the EKF. |
| Arm | Low | Needs a URDF-based self-filter that replaces the CropBox; moving arm points must not reach LIO. |
| L2 link reliability | Low (A9) | Before 4H resumes: a long static run with the stream monitored. Then driver reconnect and LIO recovery if dropouts repeat. |
| Booth demo on the Jetson | Medium (A15) | `hardware_apps.launch.py mode:=booth` beside the base: AMCL with `booth_amcl.yaml` from the booth's home pose, and `demo.launch.py` on the wall clock. Pass the real booth map with `map:=`. Before the show: S11, the booth AMCL tuning on the real C1, the drive caps, and the hold radius with real people. |

## 6. Paused work: 3H and 4H

Kept so that the work resumes where it stopped.

- **3H.** Not run. The procedure and tools are ready. The provisional values in
  [section 1](#measured-so-far-provisional) came from the 4H recording, not from 3H.
- **4H, first static run (2026-10-15).**
  - Recording: `lio_4h_stage2_start/` (2.1 GB, mcap) and `lio_4h_stage2_start.csv` in the
    repo root, untracked. The recording started after LIO was already running.
  - Result: with `cloud_scan_num` 18, `/odom` wandered by up to 4.3 m and 120° while still.
  - The sensor data itself is consistent: a plain point-matching check holds within about
    1 cm and 0.5°.
- **4H, offline replay of that recording (2026-10-16).**
  - Every one of these still diverged: deskew off, more threads, a noise-free IMU, an IMU
    agreeing with the floor, shifted stamps, a 0.1 m map, the raw cloud, initialization off.
  - Two clouds merged per scan (36 lines) held still: 0.014 m and 0.01° after 5 min, with the
    largest excursion 0.067 m and 2.2° in the first seconds. rko_lio used about 6% of a core.
  - Cause: half-revolution clouds give each scan different line positions, and rko_lio's
    point-to-point matching follows them.
  - The replay scripts are in `build/scratch_4h/` (not tracked): `replay.sh`, relays that
    merge clouds or replace the IMU, and `summarize.py`.
- **To resume.** 3H stage 1 (`cloud_scan_num`, work mode 1), then the 4H static test, then
  the 2 m push. Check the L2 link first (A9). The recording above is from the previous mast;
  its LIO findings on scan lines still apply to the sensor, but its mount numbers do not.

## 7. Change log

| Date | Change |
|---|---|
| 2026-10-16 | Created from the hardware steps in `docs/plan.md`. 3H and 4H paused, with the first 4H results. Assumptions A1 to A14 and shortcuts S1 to S7 recorded. |
| 2026-10-27 | Branch `feature/model-v2`: the robot model is being replaced (new meshes, geometry and additional sensors). The previous model's meshes, dimensions and L2 mast were removed from the URDF and the dependent configs. The Mount contract, A4 and A5 need re-scoring for the new model, and the 3H/4H mount data describe the previous mast. |
| 2026-10-30 | Plan Phase 2 done: every sensor is simulated, on the plan's sensor contract. A5 gained its first simulation data. For hardware: the 2D lidar's slot is not modelled (sim ±89.5°, real ±100°), `/scan` on `hardware_sensors.launch.py` stays the L2 band until a 2D lidar driver exists, and large best-effort messages need bigger socket buffers (D435i images and clouds; `src/mecanum_simulation/README.md`, "Known issues"). |
| 2026-10-27 | Model v2 written from the reference URDF (`mecanum_description/refs/washroom_robot.urdf`): the L2 upright at 0.767 m, the D435i, 2D lidar, ultrasonics, cliff ToF and bumpers. The motors have encoders. `docs/plan.md` rewritten as an end-to-end simulation build; this register is no longer updated per phase. Updated: hardware facts, the Mount contract (and a new Other sensors contract), A4, A5, A13. Superseded: A1, A2, A6, A7, A11. `docs/hardware_l2_test.md` and `docs/hardware_lio_test.md` updated for the upright mount. |
| 2026-11-11 | Encoder tap (decision 0006): the motor encoders reach the ESP32 through 6N137 optocouplers and a level converter. Hardware facts, the Drive input contract and a new Wheel state contract, A6 re-scored, S4 updated, stage 5H rewritten as the drive transition plan. The tap's electrics are recorded as not verified and out of scope. Other stages are not yet rewritten for the new plan. |
| 2026-11-12 | Stage 5H drive work: the ESP32 sketch (owner uploads), `mecanum_hardware/Esp32System`, the fake ESP32, `drive_test.launch.py`, the tuning tools and `docs/hardware_drive_test.md` (protocol, T0 to T5, limit rule). T0 passed. `mecanum_drive_controller` 4.42.1 found to leave three wheels running after a reference timeout when acceleration limits are set: no controller acceleration limits on the hardware. |
| 2026-11-15 | Booth demo (`docs/demo_app.md`): shortcuts S11 to S13, assumption A15, and the SBC launch list under cross-stage items. |
| 2026-11-16 | Booth demo round 2: assumption A16 (Manual with the safety checks off). |
| 2026-11-16 | Sensor installation: the electronics layout (Jetson as the hub, front and rear sensor ESP32s), no bumpers, the e-stop as a power cut, no ROS on the Jetson yet, the cliff modules are VL53L0X. Both sensor boards were probed and flashed (`firmware/mecanum_sensor_esp32`), and udev names the three ESP32s by their HELLO (`jetson/udev/`). No camera; the L2 and C1 go over USB; one USB hub carries the sensors (A17). |
| 2026-11-16 | Jetson bringup without the L2: `mecanum_sensors` (`sensor_hub`, fake board), `mecanum_bringup hardware.launch.py` (drive, both sensor boards, the C1 cut to ±100°, the gate on the steady clock), `tools/hardware_check.py` (topics, sensors, lidar, motors), the container (`jetson/Dockerfile`, `compose.yaml`) and `jetson/AGENT_SETUP.md` for an agent on a fresh Jetson. Dry-run on fake boards and a fake drive on the laptop: all checks pass. The image has not been built yet (no Docker on the laptop). |
| 2026-12-17 | Containerization phase: the workspace on the Jetson (stage CH). The image now holds every package except the simulation and the L2 driver, with its dependencies from rosdep, and the container starts the base at power-up. The base gained the EKF (`ekf_hardware.yaml`, H1), and the new `hardware_apps.launch.py` runs mapping, navigation (with the overlay `nav2_hardware.yaml`, H2), washroom docking (the docking layer split out of the sim launch, H3), the booth demo and PS5 teleop on the robot. Also: `hardware_check.py apps`, `jetson/README.md`, and `jetson/AGENT_SETUP.md` rewritten for the full transition. Facts: the drive link is USB on the robot, the L2 is off it for now, and a D435i was seen on the hub. Contracts: hardware launch, device names, robot data, drive input, TF ownership. A8 re-scored, A18 added. 6H to 8H now run on the Jetson; 3H and 4H wait for the L2. |
