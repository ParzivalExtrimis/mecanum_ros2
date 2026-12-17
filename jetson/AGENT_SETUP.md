# Jetson setup and verification: instructions for an agent

You are moving the robot's workspace onto its onboard computer, a **Jetson Orin Nano**, starting
from a fresh boot. The workspace is everything in this repository except the simulation:
- the drive, the two sensor boards and the 2D lidar;
- the safety gate and the EKF;
- mapping, localization and Nav2;
- washroom docking, the booth demo with its web pages, and PS5 teleop.

It runs in one Docker container. The **base** (drive, sensors, EKF, gate) starts by itself
whenever the Jetson powers up. The **applications** start beside it by hand. `jetson/README.md`
describes the result. This document is how to get there and how to prove that it works.

You verify, one at a time, every sensor, every motor, the start at power-up, and that every
application comes up. **The Unitree L2 is not on the robot in this phase**: it has no driver
in the image, and nothing here checks it.

The owner is logged in over SSH and is standing at the robot. Every physical action is theirs:
unplugging, holding a hand in front of a sensor, putting the robot on blocks, a power cycle. Ask
them, and wait for their answer.

Work through the steps in order. Each step says what to run, what to expect, and what to do
when it differs. Record every result in the results file (step 0.3) as you go.

## Rules

1. **Never move the robot on the floor.**
   - The motors are driven only in step 9, only with the robot on blocks (every wheel off the
     ground), and only after the owner has typed `blocks` into the check tool. PS5 teleop is
     tried only on blocks (step 11.6).
   - The applications are checked standing still: no Nav2 goals, no docking actions, never
     `start:=true` in `mode:=washroom`, and no mode buttons on the booth panel.
   - Any other command on `/cmd_vel` is out of scope. Mapping a whole room and driving to goals
     are the owner's, in the stages of `docs/hardware_transition.md`.
2. **Never flash or reconfigure firmware.** That includes the ESP32 boards and the C1. The three
   ESP32s are already flashed; if one does not answer, report it.
3. **Do not change tolerances, thresholds or code to make a check pass.** A FAIL is a result.
   Record it with its output, say what you think the cause is, and ask the owner how to go on.
   Code changes belong on the development laptop, which pushes them; the Jetson only pulls.
4. **Stop processes by name or PID with SIGINT or SIGTERM.** Never use `kill -9`, and never
   `pkill -f` with a pattern that also matches your own shell command.
5. **Only one program may hold a serial port.** Steps 6 and 9 need the base stopped:
   `docker compose -f jetson/compose.yaml down`. Bring it back with
   `docker compose -f jetson/compose.yaml up -d robot` (without `MECANUM_LAUNCH`).
6. `sudo` may ask for a password. If it does, ask the owner to type it, or to run the command
   themselves.
7. **The robot has no bumpers, no camera, and no L2 in this phase. The e-stop cuts all power,
   the Jetson's included.**
   - Do not look for `/bumper/*`, `/d435i/*` or `/l2/*`.
   - Do not test the e-stop from software. Step 10 uses it only as a power switch, done by the
     owner.

## What is on the robot

| Device | Connects | Stable name (from `jetson/udev/`) | ROS topics |
|---|---|---|---|
| Drive ESP32 (CH340 USB bridge), 4 stepper drivers, 4 encoders | USB, own Jetson port (preferred) | `/dev/mecanum_drive` | `/joint_states`, `/wheel/odometry`, `/drive/state` |
| Front sensor ESP32 (CP2102N): 2 ultrasonics, 2 cliff ToF (VL53L0X) | USB hub | `/dev/mecanum_front` | `/ultrasonic/front_{left,right}`, `/cliff/front_{left,right}` |
| Rear sensor ESP32 (CH340): the same | USB hub | `/dev/mecanum_rear` | `/ultrasonic/rear_{left,right}`, `/cliff/rear_{left,right}` |
| RPLIDAR C1 (CP2102N) | USB hub | `/dev/mecanum_lidar_2d` | `/scan` (front ±100°), `/scan_raw` |
| PS5 DualSense pad | Bluetooth (or USB) | `/dev/input/js*` | `/joy` (only with `teleop:=ps5`) |

The drive and rear boards both use a CH340 bridge, which has no serial number, so the USB
names alone cannot tell them apart. The udev helper asks each board for its firmware HELLO when
it is plugged in, and names it from the answer.

The drive firmware (0.2) also serves a WiFi link for the laptop. On the robot it is driven over
USB, and the first host to send it a frame owns it. **The laptop must not be driving it over
WiFi during these steps.**

Software on top of the base:

| Layer | Topics and frames |
|---|---|
| EKF (`config/ekf_hardware.yaml`, wheel odometry only) | `/odom`, TF `odom → base_footprint` |
| Safety gate | `/cmd_vel` → `/cmd_vel_safe`, `/safety/state` |
| `hardware_apps.launch.py mode:=mapping` | slam_toolbox: `/map`, TF `map → odom` |
| `mode:=navigation` / `washroom` | map_server, AMCL (`map → odom`), Nav2; plus docking_server |
| `mode:=booth` | map_server, AMCL, the demo nodes, rosbridge (:9090), the pages (:8080) |

## 0. Before you start

0.1. Read these, in the repository, once you have it (step 2):
- `jetson/README.md` and `jetson/udev/README.md`;
- `src/mecanum_sensors/README.md`;
- the docstrings of `tools/hardware_check.py`, `src/mecanum_bringup/launch/hardware.launch.py`
  and `src/mecanum_bringup/launch/hardware_apps.launch.py`.

0.2. Ask the owner:
- the repository's URL and the branch to check out;
- whether the robot is **on blocks** now, and whether they can put it on blocks for steps 9
  and 11.6, and stand it on the floor for steps 6, 7 and 11;
- whether the USB hub has **its own power supply**;
- which Jetson port the drive board is on (on the hub, or its own port);
- whether the PS5 pad is at hand, and whether it is already paired with the Jetson;
- whether a reboot (step 10) is fine now, and whether they want to try the e-stop as the power
  switch too.

0.3. Create the results file `~/mecanum_ros2/jetson/results/<YYYY-MM-DD>.md` once the
repository is there. Use the template at the end of this document.

## 1. Inspect the host

```bash
cat /etc/nv_tegra_release; lsb_release -ds; uname -mr
df -h / ; free -h; nproc
ip -br addr
docker --version; docker compose version
systemctl is-enabled docker 2>/dev/null
lsmod | grep -E 'cp210x|ch341|cdc_acm'; ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
lsusb; lsusb -t
timedatectl | grep -E 'synchronized|NTP'
```

Expected:
- `aarch64`, JetPack 6.x (Ubuntu 22.04) or newer;
- **at least 15 GB free**. The image is about 4 to 6 GB (the base image, Nav2, slam_toolbox,
  OpenCV and their libraries; measure it in step 5), and a rebuild needs room for a second copy
  of the changed layers;
- the clock synchronized: TF between the robot and RViz on the laptop needs it.

Docker may be missing (step 3). Record all of it.

- **The serial drivers.** `cp210x` and `ch341` are usually modules that load when a board is
  plugged in. If a board is plugged in but no `/dev/ttyUSB*` appears, check
  `dmesg | tail -30`.
  - A line about **brltty** means step 4.1 fixes it.
  - If the kernel has no `ch341` or `cp210x` driver at all, stop and report: building kernel
    modules is out of scope.
- **The hub.** In `lsusb -t`, note the hub, its speed (480M = USB 2.0), and the devices under
  it. If `lsusb -v` shows the hub with "TT per port" (multi-TT), note that too. Report any
  device under the hub that is not in the table above: it draws power from the same port.

## 2. Get the repository

```bash
git clone <url> ~/mecanum_ros2 && cd ~/mecanum_ros2 && git checkout <branch>
git log --oneline -3
```

Use the URL and branch from the owner. Never copy the laptop's working tree instead: it holds
multi-gigabyte recordings and build trees. Check: `ls ~/mecanum_ros2/jetson` shows `Dockerfile`,
`compose.yaml`, `start_base.sh`, `entrypoint.sh` and `udev/`. Record the commit.

## 3. Docker

If step 1 found Docker and `docker compose`, skip to 3.2.

3.1. Install it (Ubuntu's packages are enough):
```bash
sudo apt-get update
sudo apt-get install -y docker.io docker-compose-v2
```
If `docker-compose-v2` is not found, install Docker's own packages instead
(docs.docker.com, "Install Docker Engine on Ubuntu", the `docker-ce` and
`docker-compose-plugin` packages).

3.2. Run `sudo usermod -aG docker $USER`, then ask the owner to log out and back in over SSH (or
use `newgrp docker` in the current shell). Then run `sudo systemctl enable --now docker`, so
that Docker, and with it the robot's container, starts at every boot.

3.3. Check:
- `docker run --rm hello-world` prints "Hello from Docker!";
- `docker run --rm ros:jazzy-ros-base uname -m` prints `aarch64`;
- `systemctl is-enabled docker` prints `enabled`.

## 4. Serial ports and stable names (on the host, not in the container)

4.1. Remove brltty, which claims every CH340 on Ubuntu 22.04:
`sudo apt-get remove -y brltty`. It may not be installed; that is fine.

4.2. Install the udev helper and rule:
```bash
cd ~/mecanum_ros2/jetson/udev
sudo install -D -m 755 mecanum_esp32_id.py /usr/local/lib/mecanum/mecanum_esp32_id.py
sudo install -m 644 99-mecanum-esp32.rules /etc/udev/rules.d/
sudo udevadm control --reload
```

4.3. Ask the owner to **unplug and replug** the hub and the drive board. Then:
```bash
ls -l /dev/mecanum_*
```
Expected: `mecanum_drive`, `mecanum_front`, `mecanum_rear` and `mecanum_lidar_2d`, each to a
**different** `ttyUSB` device. There is no `mecanum_l2`.

If a name is missing:
- run `python3 /usr/local/lib/mecanum/mecanum_esp32_id.py --list`. It prints what each port
  answers. It is safe here because nothing else holds the ports yet;
- check `udevadm info -q property -n /dev/ttyUSBx` for `ID_VENDOR_ID`, `ID_MODEL_ID`,
  `ID_SERIAL_SHORT` and `MECANUM_BOARD`;
- the rule names the C1 by its CP2102N serial number (`50144db5…`). If the C1 gets no name,
  record its `ID_SERIAL_SHORT` and report it: the rule pins another unit.

4.4. **The replug test.** Ask the owner to unplug the hub and plug it back into a **different**
Jetson port. Run `ls -l /dev/mecanum_*` again: the names must point at the right boards again,
even though the `ttyUSB` numbers may have changed. Then run `sudo udevadm trigger`, and check
that the names are still there.

## 5. Build the image

```bash
cd ~/mecanum_ros2
docker compose -f jetson/compose.yaml build 2>&1 | tee ~/build.log
docker image ls mecanum-robot
```

The first build takes about 20 to 45 minutes on an Orin Nano:
- it installs the dependencies of every package with rosdep, without the simulation, the L2
  and RViz (the skip list is in the Dockerfile);
- then it compiles the workspace.

If it fails, record the last 40 lines of `~/build.log` and report. Do not edit the Dockerfile
to work around a missing package; tell the owner which one. Record the build time and the
image size.

Check that every layer is there, and the device names inside the container:
```bash
docker compose -f jetson/compose.yaml run --rm robot bash -c '
  ros2 pkg list | grep -c "^mecanum_";
  for p in rplidar_ros laser_filters robot_localization slam_toolbox nav2_amcl nav2_map_server \
           nav2_controller nav2_bt_navigator nav2_collision_monitor opennav_docking \
           rosbridge_server joy teleop_twist_joy mecanum_drive_controller; do
    ros2 pkg prefix $p >/dev/null 2>&1 && echo "ok      $p" || echo "MISSING $p"; done;
  ros2 launch mecanum_bringup hardware_apps.launch.py --show-args | grep -A1 "mode"
  ls -l /dev/mecanum_*'
```

Expected:
- **13** mecanum packages: every one but `mecanum_simulation` and `mecanum_lidar`;
- every listed package `ok`;
- the modes listed;
- the four `/dev/mecanum_*` names.

`docker compose run` starts a second container with the default command replaced. It does not
start the base. Do not start the base yet: step 6 needs the ports free.

## 6. Each sensor board on its own (base stopped, robot on the floor)

The base must not run (`docker compose -f jetson/compose.yaml ps` shows nothing):
```bash
docker compose -f jetson/compose.yaml run --rm robot \
  python3 /ws/tools/sensor_board_check.py --port /dev/mecanum_front --seconds 10
docker compose -f jetson/compose.yaml run --rm robot \
  python3 /ws/tools/sensor_board_check.py --port /dev/mecanum_rear --seconds 10
```

Expected for each board:
- a HELLO line with the right role (`front` or `rear`);
- every second, all with status `ok`: both ultrasonics at about 10 Hz, both cliffs at about
  20 Hz;
- frames at about 20 Hz, `bad 0`, and `i2c 0`.

A role that does not match the name means the udev naming is wrong: go back to step 4.

Record the cliff readings. With the robot standing on the floor, they are the floor distance,
and they matter: the safety gate treats anything above **0.169 m** as a drop. Known values from
the bench:

| Cliff sensor | Reading (m) |
|---|---|
| Front left | about 0.150 |
| Front right | about 0.125 |
| **Rear left** | **about 0.172 to 0.180 (above the threshold)** |
| Rear right | about 0.123 |

A cliff reading above 0.169 m on the floor makes the gate block. Record it, and expect step 7's
`topics` check to fail that sensor until the owner fixes the mount or the floor distance.

## 7. Start the base, and the passive check (robot on the floor, not moving)

```bash
docker compose -f jetson/compose.yaml up -d robot
docker compose -f jetson/compose.yaml logs -f --tail 100 robot     # Ctrl-C when settled
```

In the log, expect:
- `start_base` waiting briefly at most, then the launch;
- `ros2_control_node` loading `Esp32System`, and the controllers `joint_state_broadcaster` and
  `mecanum_drive_controller` becoming active;
- `ekf` starting, with no repeated warnings about a missing `/l2/imu` (the hardware EKF has no
  IMU input);
- `sensor_hub_front` and `sensor_hub_rear` printing "front board on /dev/mecanum_front:
  firmware 1.0" (and the rear equivalent);
- the C1 driver printing its model and health (`RPLidar health status : OK`);
- `safety_supervisor` printing "Gating /cmd_vel -> /cmd_vel_safe; watching ...", including
  `odom`.

If the C1 does not start, see the troubleshooting section.

Then the passive checks, beside it:
```bash
docker compose -f jetson/compose.yaml exec robot python3 /ws/tools/hardware_check.py topics
docker compose -f jetson/compose.yaml exec robot python3 /ws/tools/hardware_check.py apps --mode none
```

`topics` should PASS for:
- the eight range topics (rate, frame, cliff floor band);
- `/scan`: about 10 Hz, frame `lidar_2d_link`, −100..100°;
- `/joint_states` at about 50 Hz;
- `/drive/state` with no faults;
- `/safety/state` with no "lost" reasons.

`apps --mode none` should PASS `/odom` at about 50 Hz (`odom -> base_footprint`) and the TF
`odom -> base_footprint`, from the EKF.

Paste both outputs into the results file.

If **the robot is on blocks**, the cliff sensors see a long way down. Their floor checks fail and
the gate reports cliffs. That is expected on blocks: record it, and repeat `topics` once the
robot stands on the floor.

## 8. Interactive sensor checks (base running)

8.1. **The sensors, one at a time.** The tool tells the owner what to do and checks that exactly
the named sensor responded:
```bash
docker compose -f jetson/compose.yaml exec robot python3 /ws/tools/hardware_check.py sensors
```
- The owner holds a hand about 10 cm in front of each ultrasonic, then 3 to 5 cm under each
  cliff sensor.
- A sensor that does not respond, while its neighbour does, means swapped wiring or swapped
  pins: report which pair.
- **Left means the robot's left**, looking forward along +x, for the rear sensors too.

8.2. **The C1.**
```bash
docker compose -f jetson/compose.yaml exec robot python3 /ws/tools/hardware_check.py lidar
```
- The owner puts a box about 1 m straight ahead, then about 45° to the front left.
- A box seen at about 180°, or mirrored (on the right when it is on the left), means the C1 is
  mounted rotated or upside down relative to the URDF's `lidar_2d_link`. Report it; do not
  change the URDF.

8.3. **Sensor loss stops the gate** (also the USB hub check, A17 in
`docs/hardware_transition.md`). In one shell, watch the gate:
```bash
docker compose -f jetson/compose.yaml exec robot ros2 topic echo /safety/state --field reasons
```
Ask the owner to unplug the **hub's** USB cable from the Jetson for about 5 s, then plug it
back in. Expected:
- within about 1 s, the reasons list every `/ultrasonic/*`, `/cliff/*` and `/scan` as `lost`;
- after replugging, the names reappear (step 4.3), `sensor_hub` reconnects by itself (it logs
  "board on ..."), and the launch restarts the C1 driver (respawn);
- within about 10 s, the reasons are empty again.

Record the times. If the sensors do not come back without restarting the container, record
which ones.

8.4. **The soak test** (A17). Leave the base running for 10 minutes, untouched:
```bash
docker compose -f jetson/compose.yaml exec robot \
  python3 /ws/tools/hardware_check.py topics --seconds 600
dmesg | grep -iE 'usb|over-current|disconnect|reset' | tail -30
uptime; free -h
```
Expected:
- all PASS at the same rates as in step 7;
- no USB disconnects, resets or over-current lines in `dmesg` during the 10 minutes. Disconnects
  suggest the hub's power: ask the owner whether the hub has its own supply.

Record the load average and the memory in use: the base's share of the Jetson.

## 9. Motors, on blocks only

The base's gate blocks motion on blocks, because the cliff sensors see a drop. So the motors run
under `drive_test.launch.py`, whose gate watches the drive only.

9.1. Ask the owner to put the robot on blocks, with every wheel off the ground, and to keep a
hand on the drive's power lead.

9.2. Replace the base with the drive alone:
```bash
docker compose -f jetson/compose.yaml down
MECANUM_LAUNCH="ros2 launch mecanum_bringup drive_test.launch.py port:=/dev/mecanum_drive" \
  docker compose -f jetson/compose.yaml up -d robot
docker compose -f jetson/compose.yaml logs --tail 40 robot
```
Expect the controllers to become active, with no errors from `Esp32System`.

9.3. **The motor check.** The owner types `blocks` to confirm, then presses Enter before each
pattern and answers whether every wheel turned the right way:
```bash
docker compose -f jetson/compose.yaml exec robot python3 /ws/tools/hardware_check.py motors
```
It drives forward, strafe left and rotate counter-clockwise, each for 3 s and slowly
(0.08 m/s, 0.25 rad/s). It checks:
- each wheel's measured speed (from its encoder) against the commanded one, within 0.7 to 1.3
  times the command;
- the sign of each wheel;
- no drive faults;
- that all wheels stop within 2 s once the commands stop. The controller's 0.25 s timeout and
  the ESP32's ramp make this about 0.6 s.

A wheel with the wrong sign, or a speed ratio far from 1, points at the drive mapping
(`motor_for_wheel`, `dir_invert`, `enc_invert`) or the encoder tap. Report it, and stop.
`docs/hardware_drive_test.md` has the procedure, and it is the owner's to run.

9.4. **Drive link loss stops the wheels.** Ask the owner to watch the wheels. In the container,
send a slow forward command:
```bash
docker compose -f jetson/compose.yaml exec robot bash -c 'timeout 20 ros2 topic pub -r 20 \
  /cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: {stamp: now, frame_id: base_footprint}, twist: {linear: {x: 0.05}}}"'
```
The stamp must be `now`: the controller ignores a reference older than its 0.25 s timeout.
- While the wheels turn, the owner unplugs the **drive board's** USB cable.
- Expected: every wheel stops within about 0.5 s (the ESP32's 200 ms USB watchdog and its ramp).
- The `ros2 topic pub` keeps running until its 20 s timeout; that is fine.
- After the replug, `Esp32System` does not reconnect by itself. Restart the container
  (`docker compose -f jetson/compose.yaml restart robot`), then confirm that
  `hardware_check.py topics --no-front --no-rear --no-lidar` passes `/joint_states` and
  `/drive/state`.

9.5. **Back to the base**, without `MECANUM_LAUNCH`. Otherwise the drive test would start at the
next boot:
```bash
docker compose -f jetson/compose.yaml down
docker compose -f jetson/compose.yaml up -d robot
```

## 10. Start at power-up

The e-stop cuts the power, so the robot must come back on its own after every power cycle.

10.1. Ask the owner for a reboot: `sudo reboot`. If they agree, also do a real power cycle with
the e-stop or the main switch. Note the time.

10.2. Once SSH answers again:
```bash
cd ~/mecanum_ros2
docker compose -f jetson/compose.yaml ps
docker compose -f jetson/compose.yaml logs --tail 60 robot
docker compose -f jetson/compose.yaml exec robot python3 /ws/tools/hardware_check.py topics
```
Expected:
- the container `running`, started by Docker without anyone running `up`;
- `start_base` found the devices, and the base came up as in step 7;
- `topics` passes.

Record the time from power-up to the first PASS of `topics`. If the base did not start, record
`systemctl status docker` and the container's state.

## 11. The applications (base running, robot standing still)

The base runs from step 10. Start each mode in a second SSH session, check it from a third, and
stop it with Ctrl-C before the next one. Nothing in this step drives the robot. To start a mode:
```bash
docker compose -f jetson/compose.yaml exec robot \
  ros2 launch mecanum_bringup hardware_apps.launch.py mode:=<mode> [arguments]
```

11.1. **Mapping**, robot on the floor: `mode:=mapping`. Then:
```bash
docker compose -f jetson/compose.yaml exec robot python3 /ws/tools/hardware_check.py apps --mode mapping
```
Expected: `/odom`, both TFs (`map -> odom` from slam_toolbox), `/map` with a size, and
`slam_toolbox` active.

11.2. **Save a map.** The robot does not move, so the map holds only what the C1 sees from where
it stands. That is enough to prove the pipeline; a whole room is mapped later by the owner
(stage 6H). With the mapping still running:
```bash
docker compose -f jetson/compose.yaml exec robot python3 /ws/tools/save_map.py check --dir /data/maps
ls -l ~/mecanum_ros2/jetson/data/maps/
```
Expected: `check.pgm`, `.yaml`, `.posegraph` and `.data`. Stop the mapping.

11.3. **Navigation**, on that map, the robot where it stood:
`mode:=navigation map:=/data/maps/check.yaml`. Then:
```bash
docker compose -f jetson/compose.yaml exec robot python3 /ws/tools/hardware_check.py apps --mode navigation
uptime
```
Expected:
- `map_server`, `amcl` and the eight Nav2 servers `active`;
- `range_relay` running;
- `/map` and `map -> odom` present (AMCL starts at the map's origin, the mapping's start);
- no repeated "source timeout" lines from `collision_monitor` in the launch's output: on the
  robot only `/scan` and the four ultrasonics feed it.

Send no goal. Record the load with Nav2 running.

11.4. **Washroom docking**, without the sequence:
`mode:=washroom map:=/data/maps/check.yaml`. Then:
```bash
docker compose -f jetson/compose.yaml exec robot python3 /ws/tools/hardware_check.py apps --mode washroom
```
Expected: as navigation, plus `docking_server` active. **Never add `start:=true`**: it drives the
robot to the stand-in dock poses.

11.5. **The booth demo**: `mode:=booth`. Then:
```bash
docker compose -f jetson/compose.yaml exec robot python3 /ws/tools/hardware_check.py apps --mode booth
```
Expected: `map_server` and `amcl` active, and the demo nodes, `rosbridge_websocket` and
`panel_server` running. The booth map is a stand-in, so AMCL's pose means nothing here. Ask the
owner to open `http://<jetson-ip>:8080/panel/` in the laptop's browser: the panel loads and
shows the robot's state. They must not press any mode button.

11.6. **PS5 teleop, on blocks.** Ask the owner to put the robot on blocks. If the pad is not yet
paired, ask them to pair it on the host:
- run `bluetoothctl`, then `scan on`;
- hold the pad's Create and PS buttons until its light flashes;
- `pair <MAC>`, `trust <MAC>`, `connect <MAC>`.

Then start `mode:=none teleop:=ps5`, and:
```bash
docker compose -f jetson/compose.yaml exec robot python3 /ws/tools/hardware_check.py apps --mode none --teleop ps5
docker compose -f jetson/compose.yaml exec robot ros2 topic echo /cmd_vel --once
```
Expected:
- `game_controller_node` and `teleop_twist_joy_node` running;
- `/cmd_vel` changes when the owner moves a stick. On blocks the gate blocks for the cliffs, so
  the wheels stay still; that is expected.

Stop it, and ask the owner to stand the robot back on the floor.

## 12. Report

Finish the results file, then give the owner a short summary:
- what passed;
- what failed, with the exact output and your best guess at the cause;
- the measured floor distances of the four cliff sensors;
- the image size and build time, and the time from power-up to a running base;
- the hub's type and power, and anything unexpected under it;
- the load with the base alone and with Nav2;
- anything that needed a workaround.

Leave the Jetson with:
- the udev rule installed and the image built;
- the base running and enabled at boot (step 9.5's plain `up -d`);
- no application running.

## Troubleshooting

| Symptom | Likely cause | What to do |
|---|---|---|
| `/dev/ttyUSB*` appears, then vanishes | brltty | Step 4.1 |
| A `/dev/mecanum_*` name is missing | The board did not answer within 2.5 s, or brltty, or another program held the port at plug-in | `mecanum_esp32_id.py --list` with the base stopped, then replug |
| Logs repeat "start_base: waiting for /dev/mecanum_drive" | The drive board is unplugged, unpowered or unnamed | `ls -l /dev/mecanum_*`; step 4.3 |
| `sensor_hub` logs "is the rear board ..., expected the front board" | Names swapped, or a board flashed with the wrong role | Step 4.3. Do not re-flash; report |
| `sensor_hub` keeps logging "silent ... reconnecting" | The board resets or loses power (the hub?) | `dmesg`; check the hub's power |
| C1: "Error, cannot bind to the specified serial port" | Wrong port, or another program holds it | `ls -l /dev/mecanum_lidar_2d`; nothing else may hold it |
| C1: timeout, or "cannot retrieve health" | Wrong baud rate, or the motor is not spinning | `rplidar_c1.yaml` sets 460800, the C1's rate; report |
| `Esp32System` fails on configure: no HELLO | Wrong port, the board unpowered, or the laptop owns the drive over WiFi | `ls -l /dev/mecanum_drive`; stop the laptop's WiFi drive session; `restart robot` |
| No `/odom` | The EKF did not start, or `/wheel/odometry` is silent | `logs robot \| grep -i ekf`; `ros2 topic hz /wheel/odometry` |
| `hardware_apps.launch.py` stops with "needs map:=" | The map file is not in `/data/maps` | `ls jetson/data/maps`; give the path as the container sees it (`/data/...`) |
| `teleop:=ps5 cannot run with mode:=…` | On purpose: the pad has no deadman | Use `mode:=mapping` or `mode:=none` |
| No `/joy` messages | The pad is not connected | `bluetoothctl info <MAC>`; `ls /dev/input/js*`; restart the teleop launch |
| The container restarts in a loop | The launch exits at start | `logs robot`; `docker compose -f jetson/compose.yaml down` stops it for good |
| Laptop RViz sees nothing | DDS discovery over Wi-Fi | Same `ROS_DOMAIN_ID` (0) and `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` on the laptop; both on the same subnet |

## Results file template

```markdown
# Jetson verification, <date>

Host: <nv_tegra_release> / <Ubuntu> / <kernel>; Docker <version>; free disk <GB>
Repository: <branch> @ <commit>
Image: <size> GB, first build <min> min
Hub: <model if known>, <USB speed>, <single/multi TT>, own power: <yes/no>, other devices: <...>
Drive board port: <hub / own Jetson port>

| Step | Item | Result | Notes |
|---|---|---|---|
| 3.3 | Docker works, enabled at boot | PASS/FAIL | |
| 4.3 | /dev/mecanum_drive, front, rear, lidar_2d | | ttyUSB numbers |
| 4.4 | Names after re-plug into another port | | |
| 5 | Image build, 13 packages, every layer's packages | | |
| 6 | Front board alone (rates, errors, role) | | cliff floor L/R |
| 6 | Rear board alone | | cliff floor L/R |
| 7 | topics, and apps --mode none (/odom, TF) | | |
| 8.1 | sensors: each of 8 responds alone | | |
| 8.2 | lidar: box ahead and to the left | | |
| 8.3 | hub unplug: lost within 1 s, recovery time | | |
| 8.4 | 10 min soak, dmesg, load | | |
| 9.3 | motors: 3 patterns x 4 wheels, stop | | |
| 9.4 | drive USB unplug stops the wheels | | |
| 10 | Base back by itself after reboot / power cycle | | time to ready |
| 11.1 | mapping: slam_toolbox, /map, map -> odom | | |
| 11.2 | map saved to /data/maps | | |
| 11.3 | navigation: localization + Nav2 active | | load |
| 11.4 | washroom: + docking_server active | | |
| 11.5 | booth: nodes, panel page loads | | |
| 11.6 | PS5 teleop on blocks: /joy, /cmd_vel | | |

Cliff floor distances (m): FL <..> FR <..> RL <..> RR <..>

## Outputs
<paste each tool's output>
```
