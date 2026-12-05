# Washroom Nav2 demo: design

Date: 2026-12-05. Branch: `feature/washroom-demo` (from `feature/demo-panel` at 3cb29c1).

## Intent

A visually attractive simulation demo of the base navigating on its own with Nav2 and
docking. It is separate from the booth demo and shares none of its code. One launch command
brings up Gazebo with a new washroom world, RViz, the controllers, localization, Nav2 and the
docking server. A script then runs the sequence once: leave the station, dock at each urinal in
turn, and dock back at the station.

## Goals

- A new world: a corridor, a washroom off it with a row of urinals, and a clearly marked
  docking station in the corridor where the robot starts and ends.
- Spacious and easy for the sensors. Nothing in the world is there to challenge navigation.
- Visually detailed, but cheap. The world must not lower the real-time factor (RTF) below
  that of the existing `restroom.sdf` with the same robot and sensors on this laptop
  (measured).
- Real docking with Nav2's docking server (opennav_docking 1.3.14, installed).
- One launch for everything. The sequence runs once and then the robot stays docked at the
  station.

## Non-goals

- Booth demo, panel, supervisor, TV: untouched.
- Phase 7's mission package, task action interfaces and dock detection from the camera (D4).
  This demo docks on map poses only, which is Phase 7's first step anyway.
- Hardware. Sim only.
- Changes to the shared Nav2, localization or safety parameters. The demo adds its own files.

## Anti-goals (a failure even if it runs)

- A robot that hesitates, weaves, or gives up at a doorway or between urinals.
- Sensor tricks: glass, partitions with a floor gap, door sills, fixtures that float above
  the 2D lidar's 0.13 m plane, anything the map does not show.
- A world that slows the simulation down.

## Owner decisions (2026-12-05)

- Docking approach A: Nav2's docking server (not two plain goals per urinal).
- 4 urinals in a row along the far wall, 1.2 m apart, no dividers.
- At each urinal the robot's front edge stops 0.25 m from the urinal face.
- Docking accuracy: within 5 cm and 3° of the dock pose (against Gazebo ground truth).
- 5 s pause at each urinal (a stand-in for a future cleaning task).
- Runs once. 5 s at the station before the run starts. (Owner said "cut the rest time down
  to 5 s"; with a single run the station rest only applies at the start: **Claude's reading**.)
- Speed: the existing 0.3 m/s limit.
- The map is generated from the world's geometry; no keepout mask for this world.

## Approaches considered

- **A. opennav_docking (picked).** The urinals and the station are docks in a static
  database. Nav2 drives to each dock's staging pose, then the docking server makes a slow
  straight final approach and stops on the dock pose. Undocking backs out to the staging pose.
  Reads as real docking; it is the component Phase 7 planned. Risk: untuned on this robot, and
  its final approach runs close to fixtures, where the collision monitor and the safety gate
  may hold it (see Risks).
- **B. Two goals per urinal** (staging, then a close goal with the `precise` goal checker).
  Proven on the restroom's stall goal, but the robot weaves in and Nav2 resists getting close
  because of the 0.55 m inflation. Kept as the fallback if A cannot be made to work.

## Robot facts the design rests on

- Footprint 0.83 × 0.52 m: front edge +0.421 m, rear edge −0.405 m, sides ±0.258 m from
  `base_footprint`. Circumscribed radius 0.494 m; costmap inflation 0.55 m.
- C1 2D lidar plane at 0.13 m (map and AMCL). L2 on top (0.80 m), D435i front (0.26 m),
  ultrasonics at 0.30 m. Costmap obstacle band 0.04 to 0.90 m.
- Simulated lidars and the depth camera render **visual** geometry; the map tool reads
  **collision** geometry. So in the 0.04 to 0.90 m band, every visual must stay inside its
  collision (or within 1 cm of a wall face).

## The world: `mecanum_simulation/worlds/washroom.sdf`

Map frame = world frame. Metres, z up. Walls 0.1 m thick, 2.4 m high. Outer walls translucent
in the GUI, with an invisible ceiling that the sensors still see, as in `restroom.sdf`. The
inner walls are opaque.

```
 y
 9.0 +-----------------------------------------+
     |   U1     U2     U3     U4               |   washroom x 3.5..11.5, y 2.6..9.0
     |  (5.6)  (6.8)  (8.0)  (9.2)        sink |   urinals on the north wall
     |                                    sink |   vanity on the east wall, mirror above
     | stall                              sink |   stall doors on the west wall (flush,
     | doors                                   |     decorative only)
     |                                         |
 2.6 +-----------+   1.6 m opening  +----------+---------------+
     |                                                         |
     | [DOCK]  ====== floor guide line ======>                 |  corridor x 0..13, y 0..2.6
     |  station                                        plant   |
 0.0 +---------------------------------------------------------+
     x=0        3.5        6.0    7.6           11.5          13
```

- **Corridor:** x 0 to 13, y 0 to 2.6.
- **Washroom opening:** in the corridor's north wall at x 6.0 to 7.6 (1.6 m, no door, no
  sill). Header above 2.1 m.
- **Washroom:** x 3.5 to 11.5, y 2.6 to 9.0. Plenty of open floor: the closest fixtures to
  the routes are the urinals themselves.
- **Urinals U1 to U4** at x = 5.6, 6.8, 8.0, 9.2 on the north wall (inner face y = 8.95).
  Floor-standing, so solid from the floor up and seen by the C1:
  - collision: one box 0.40 wide × 0.35 deep × 1.10 high, against the wall (face at
    y = 8.60);
  - visuals inside that box: a white ceramic body, a rounded front (cylinder/ellipsoid parts
    kept inside the box), a dark inner bowl, a chrome flush valve and pipe above 1.1 m, a small
    sensor box, a darker tile panel on the wall behind each one (1 cm proud).
- **Vanity** on the east wall: x 10.95 to 11.45, y 4.2 to 7.0, 0.85 high, solid to the floor
  (cabinet front, no knee space). Visuals: three basins inset in the top, chrome taps, a
  mirror panel above (pale blue, high specular, flush with the wall), soap dispensers above
  0.9 m. It is off every route.
- **West wall of the washroom:** three stall doors as flush panels on the wall (2 cm proud,
  no partitions, no floor gap), with handles and an occupancy indicator, purely visual.
- **Docking station** at the corridor's west end. The robot drives in forwards and sits facing
  the charging tower (−x). opennav_docking 1.3.14 has one `dock_backwards` switch for the
  whole server, so every dock is docked the same way: forwards, backing out to undock.
  (**Build finding, 2026-12-05**; the design first had the robot reversing into the station.)
  - Dock pose (`base_footprint` when docked): (0.821, 1.3), yaw π: the front edge 0.25 m from
    the tower's face at x = 0.15, the same stand-off as at the urinals.
  - A charging tower on the west wall: 0.6 wide × 0.15 deep × 1.2 high, solid to the floor,
    with an emissive green light bar and a status lamp.
  - A floor pad 1.1 × 0.8 m in a bright accent colour with a border, an outline of the
    robot's footprint and chevrons pointing in. Visual only, 1 mm above the floor, below the
    0.04 m costmap band.
  - Station staging pose: (1.821, 1.3), yaw π (1 m back from the dock pose).
- **Floor:** two-tone tiles as a few large visual-only planes (the corridor in one tone, the
  washroom in a checker of a few big squares, not hundreds of tiles). A yellow guide line from
  the station to the washroom opening, visual only.
- **Decor, all flush with walls or above 0.9 m:** a tiled wainscot band, a men's room sign
  by the opening (a figure built from a circle and a rectangle), wall art panels in the
  corridor, a hand dryer and a paper towel dispenser at 1.2 m, emissive ceiling light panels
  (visual, in the invisible ceiling plane). One potted plant in the corridor's east corner,
  away from any route.
- **Cost control:** one static model holds the building and fixtures (plus the separate
  ceiling as in the restroom). Primitives only, no meshes, no downloads. One directional
  light with shadows and at most two point lights without. Physics as in the restroom world
  (2 ms step, same plugins).
- **Ground friction:** as in `restroom.sdf` (mu 50, STAND-IN).

## Docks and poses

Urinal dock pose (`base_footprint` when docked): the front edge 0.25 m from the face at
y = 8.60 gives y = 8.60 − 0.25 − 0.421 = **7.929**, yaw +π/2, x as the urinal. Staging pose 1 m
back: y = 6.929.

| Dock | Type | Pose (x, y, yaw) | Staging |
|---|---|---|---|
| station | front_dock | 0.821, 1.3, π | 1.821, 1.3, π |
| urinal_1 | front_dock | 5.6, 7.929, π/2 | 5.6, 6.929, π/2 |
| urinal_2 | front_dock | 6.8, 7.929, π/2 | 6.8, 6.929, π/2 |
| urinal_3 | front_dock | 8.0, 7.929, π/2 | 8.0, 6.929, π/2 |
| urinal_4 | front_dock | 9.2, 7.929, π/2 | 9.2, 6.929, π/2 |

Convention (checked in the 1.3.14 source): the database pose is the robot's
`base_footprint` pose when docked, yaw = the robot's heading. Staging = dock pose +
`staging_x_offset` along that heading, so `staging_x_offset: -1.0`. Docked means the base is
within `docking_threshold` of the dock pose (position only); the yaw is checked by the
mission's ground-truth report.

Docked side clearance between the robot and the next urinal: 1.2 − 0.258 − 0.20 = 0.74 m.

## The map

`mecanum_navigation/maps/washroom.{pgm,yaml}`, written by the existing
`tools/make_booth_map.py` with `--world` and `--out` and bounds around the building (it
already takes these). It is outline-only, as for the booth (AMCL slid into solid walls there).

## New package: `mecanum_washroom_demo` (ament_python)

- `launch/washroom_demo.launch.py`: includes `mecanum_bringup/navigation.launch.py` with
  `world:=washroom.sdf`, the spawn pose on the station, `map:=washroom.yaml`,
  `keepout:=false`, AMCL's initial pose on the station, and RViz. It adds a `docking_server`
  with its own lifecycle manager, then the mission node. Arguments: `gui`, `rviz`, `start`
  (run the sequence, default true).
- `config/docking.yaml`: docking_server parameters. `base_frame` base_footprint, `fixed_frame` odom,
  `use_external_detection_pose` false (dock on the database pose), docking threshold and
  final-approach speed tuned to reach 5 cm / 3°. One `SimpleNonChargingDock` plugin instance,
  `front_dock`, serves all five docks (same geometry). Its velocity output goes into the same chain
  as Nav2's (`cmd_vel_nav` → smoother → collision monitor → safety gate).
- `config/docks.yaml`: the dock database above.
- `config/sequence.yaml`: the order of docks, the 5 s pauses.
- `washroom_demo/mission.py` (node `washroom_mission`), on nav2_simple_commander's
  `BasicNavigator`:
  1. Wait for Nav2, AMCL and the docking server to be active. Wait 5 s.
  2. Undock from the station.
  3. For each urinal: dock (navigating to its staging pose first), wait 5 s, undock.
  4. Dock at the station. Log a summary and exit; the stack stays up.
  - A failed dock or undock is retried once. If it still fails, skip that urinal and go on;
    a failed station dock is reported as such.
  - It logs each step's result and duration and, when the Gazebo ground-truth topic is
    present, the docked pose error (evaluation only, shortcut S1).
- Tests in the package's `test/`: the dock poses match the world file's urinal positions and
  the footprint arithmetic, the docks and staging poses are free in the generated map with
  the inflation, the sequence logic (retry and skip) with a fake navigator, plus the usual
  flake8/pep257/copyright tests.

## Verification

- Headless run (`gui:=false rviz:=false`) in the background, never a blocking wait: every
  dock succeeds, each docked pose within 5 cm / 3° of ground truth, no contacts, the whole
  run's time recorded.
- RTF measured on the washroom world and on `restroom.sdf` under the same launch: washroom
  not lower.
- A hand-off with per-terminal GUI test instructions (the owner's phase workflow).

## Risks and what's left to the builder

- **Collision monitor and safety gate near the urinal.** At 0.25 m from the urinal, the
  collision monitor's `FrontStop` polygon or the safety gate's hold may stop the final
  approach. The builder measures this first. Any change to the stop zones (for example
  disabling a polygon while docking) is a safety decision and comes back to the owner before
  it is made.
- **Undocking reverses 1 m:** only the rear ultrasonics see behind. Each reverse is back
  along the path just driven, into known free floor, at the docking controller's slow speed;
  the collision monitor's `RearStop` stays on.
- **Collision monitor (checked in config):** `FrontStop` reaches 0.15 m ahead and the dock
  stand-off is 0.25 m, so it should not trigger; `FrontSlowdown` (0.5 m, ×0.4) will slow the
  last part of each approach. The safety gate has no proximity stop.
- **opennav_docking's dock-pose convention** (robot pose vs dock pose, and how the staging
  offset is signed for a backward dock) must be checked in the 1.3.14 source before poses are
  written.
- Exact colours, decor placement, light positions and material values: the builder's call,
  within the cost and sensor rules above.
- Package name and file layout as above unless the build finds a conflict.
