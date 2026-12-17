# The robot's computer: the Jetson Orin Nano

The Jetson runs the whole workspace except the simulation, in one Docker container
(`Dockerfile`, `compose.yaml`). This page is for running the robot. The first setup of a fresh
Jetson, and the checks of every sensor, motor and application, are in
[`AGENT_SETUP.md`](AGENT_SETUP.md). The plan behind it is the containerization phase in
[`docs/hardware_transition.md`](../docs/hardware_transition.md).

All commands run on the Jetson, over SSH, from `~/mecanum_ros2`.

## What runs where

| Layer | What | Started by |
|---|---|---|
| Host (JetPack) | Kernel, USB, Bluetooth (the PS5 pad), the udev names `/dev/mecanum_*` (`udev/`), Docker | Boot |
| Base | `hardware.launch.py`: the drive, both sensor boards, the C1, the EKF, the safety gate | The container, **at every power-up** (`start_base.sh`) |
| Applications | `hardware_apps.launch.py mode:=…`: mapping, navigation, washroom docking, the booth demo, PS5 teleop | By hand, beside the base |
| Laptop | RViz, the browser for the panel, development and the simulation | By hand |

Not on the robot in this phase: the Unitree L2 (no L2 driver, no LIO), the D435i and the bumpers
(not fitted). The e-stop cuts all power, the Jetson included.

## Power-up and stop

The e-stop and the main switch cut the power, so every start is a cold boot. Docker starts the
container by itself (`restart: unless-stopped`). `start_base.sh` waits for the drive board's name
before it starts the base, and for at most 30 s for the others. From power-up to a running base
takes about a minute. Check it with:

```bash
docker compose -f jetson/compose.yaml ps
docker compose -f jetson/compose.yaml logs --tail 40 robot
docker compose -f jetson/compose.yaml exec robot python3 /ws/tools/hardware_check.py topics
```

| To | Run |
|---|---|
| Stop the base, and keep it stopped at the next boot | `docker compose -f jetson/compose.yaml down` |
| Start it again, and at every boot from then on | `docker compose -f jetson/compose.yaml up -d robot` |
| Restart it, for example after a drive USB replug (`Esp32System` does not reconnect) | `docker compose -f jetson/compose.yaml restart robot` |
| Open a shell beside it | `docker compose -f jetson/compose.yaml exec robot bash` |

The sensor boards and the C1 reconnect by themselves after a USB replug. The drive does not.

## Applications

Start one mode beside the base, in its own SSH session. Ctrl-C stops it, and the base keeps
running:

```bash
docker compose -f jetson/compose.yaml exec robot \
    ros2 launch mecanum_bringup hardware_apps.launch.py mode:=<mode> [arguments]
```

| Mode | What it does | Typical use |
|---|---|---|
| `mapping` | slam_toolbox on `/scan` | Drive the robot slowly around the room with `teleop:=ps5`, then save the map (below) |
| `navigation` | AMCL on a saved map, and Nav2 | `map:=/data/maps/<name>.yaml`. Send goals from RViz on the laptop |
| `washroom` | navigation, the docking server and the washroom sequence | `map:=… docks:=/data/docks.yaml`. `start:=true` runs the sequence and **drives the robot** |
| `booth` | AMCL on the booth map, and the booth demo (supervisor, pages, bridge) | Panel at `http://<jetson>:8080/panel/`, TV at `/tv/` |
| `none` | Nothing but teleop | `teleop:=ps5` |

- **Teleop.** `teleop:=ps5` works with `mapping` and `none` only. The pad has no deadman and
  publishes zeros at rest, which would fight Nav2.
- **Arguments.** `ros2 launch mecanum_bringup hardware_apps.launch.py --show-args` lists them all:
  the AMCL start pose, slam_toolbox localization, a keepout mask, the booth's ports and its
  controller.
- **Maps.** Save the map while `mapping` runs, from a second session:
  ```bash
  docker compose -f jetson/compose.yaml exec robot \
      python3 /ws/tools/save_map.py <name> --dir /data/maps
  ```
  `/data` is `jetson/data/` on the Jetson. It survives rebuilds and is not in git; copy maps to
  the laptop with `scp` or `rsync`.
- **Dock poses and the booth map are stand-ins.** The default `docks.yaml` holds the simulated
  world's poses, and `booth.yaml` is rasterized from the booth's world file. Record the real
  ones on the real map before driving to them: hardware shortcuts H3 and S11 in
  `docs/hardware_transition.md`.

Every velocity command, from Nav2, docking, the booth or the pad, reaches the wheels only
through the base's safety gate.

## RViz on the laptop

Use the same `ROS_DOMAIN_ID` (0 by default) and `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` on the
laptop, on the same network as the Jetson. Then for example
`rviz2 -d src/mecanum_bringup/rviz/navigation.rviz`. Keep the two clocks in sync (NTP on both),
or TF in RViz lags.

## Updating

```bash
git pull
docker compose -f jetson/compose.yaml build      # only the changed layers; a few minutes
docker compose -f jetson/compose.yaml up -d robot
```

A change to a `package.xml` reinstalls the dependencies, which takes longer. The image is
several GB (see `AGENT_SETUP.md`, step 1); `docker image prune` removes the old ones.

## Files here

| File | What |
|---|---|
| `Dockerfile` | The image: `ros:jazzy-ros-base`, the dependencies of every non-simulation package (rosdep, skip list inside), the workspace |
| `compose.yaml` | How the container runs: host network, `/dev`, `/data`, restart at boot |
| `start_base.sh` | The default command: waits for the devices, then starts the base |
| `entrypoint.sh` | Sources ROS and the workspace |
| `udev/` | The stable names `/dev/mecanum_*`, installed on the host |
| `AGENT_SETUP.md` | First setup and verification, step by step |
| `data/`, `logs/`, `results/` | Maps and recordings, ROS logs, verification results (the first two not in git) |
