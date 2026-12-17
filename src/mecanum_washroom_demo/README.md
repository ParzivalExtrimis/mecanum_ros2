# mecanum_washroom_demo

The washroom Nav2 docking demo: the robot docks at its station, at four urinals in turn, and at
the station again.

| File | What |
|---|---|
| `launch/washroom_demo.launch.py` | The simulation: `mecanum_bringup navigation.launch.py` in `washroom.sdf` on the washroom map, plus the layer below on sim time |
| `launch/washroom_layer.launch.py` | The demo's own layer on a running navigation: opennav_docking's `docking_server` (velocity on `/cmd_vel_nav`, into Nav2's smoother and collision monitor) with its lifecycle manager, and with `start:=true` the `washroom_mission` node. Arguments: `use_sim_time`, `docks`, `sequence`, `start` |
| `config/docks.yaml` | The dock database: the robot's docked poses in the map frame, from `washroom.sdf` |
| `config/docking.yaml` | The docking server's parameters |
| `config/sequence.yaml` | The dock order |

```bash
ros2 launch mecanum_washroom_demo washroom_demo.launch.py                 # simulation
ros2 launch mecanum_washroom_demo washroom_demo.launch.py start:=false    # no sequence
```

On the robot, `mecanum_bringup hardware_apps.launch.py mode:=washroom map:=... docks:=...` runs
the layer on the wall clock, with `start:=false` by default. The default dock poses are the
simulated world's: stand-ins until recorded on the real map (hardware shortcut H3 in
`docs/hardware_transition.md`).
