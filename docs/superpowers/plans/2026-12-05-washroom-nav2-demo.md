# Washroom Nav2 Demo Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A washroom Gazebo world plus one launch that runs Nav2 + opennav_docking through station → urinals 1–4 → station, once.

**Architecture:** A primitives-only static world in `mecanum_simulation`, its outline map from
the existing `tools/make_booth_map.py`, and a new ament_python package `mecanum_washroom_demo`
holding the launch (wrapping `mecanum_bringup/navigation.launch.py` and adding a
`docking_server`), the dock database and docking parameters, and a `washroom_mission` node on
nav2_simple_commander. The sequencing logic is a pure class with an injected navigator so it is
unit-testable without ROS.

**Tech Stack:** ROS 2 Jazzy, Gazebo Harmonic (SDF 1.9), Nav2 1.3.x, opennav_docking 1.3.14,
nav2_simple_commander, pytest.

**Spec:** `docs/superpowers/specs/2026-12-05-washroom-nav2-demo-design.md`

## Global Constraints

- Footprint `[[0.421, 0.258], [0.421, -0.258], [-0.405, -0.258], [-0.405, 0.258]]`; inflation 0.55 m.
- In the 0.04–0.90 m band every visual stays inside its collision (or ≤1 cm proud of a wall face).
- Collisions are boxes and cylinders only (the map tool reads only those).
- Primitives only; one static model for building + fixtures, plus a separate ceiling model; one shadowed directional light, ≤2 point lights without shadows; physics 2 ms as in `restroom.sdf`.
- Docks (base_footprint when docked): station (0.821, 1.3, π); urinal_i (5.6/6.8/8.0/9.2, 7.929, π/2). `staging_x_offset: -1.0`.
- Docking accuracy target: 5 cm / 3° against `/sim/ground_truth/odom`.
- 5 s at the station before the run, 5 s at each urinal, run once, 0.3 m/s limit unchanged.
- No changes to shared Nav2/localization/safety parameter files. Any stop-zone change goes back to the owner first.
- Long sims run in the background; never a blocking foreground wait loop.
- Files carry the repo's Apache-2.0 header; flake8/pep257/copyright tests as in other packages.

## Review Focus

- AMCL starting pose: the robot spawns on the station; AMCL must start there too, or the first undock drives from a wrong pose → mission sets the initial pose itself (Task 4 test: initial pose published before waiting for Nav2).
- A dock that fails twice must not abort the run: skip it and continue; the station is still attempted (Task 4 tests).
- Visual geometry the sensors see but the map lacks (a decoration protruding into the band) → phantom obstacles near urinals (Task 1 test: visuals inside collisions in the band).
- Docking server and Nav2 both publishing velocity: docking output must go through `cmd_vel_nav` → smoother → collision monitor (Task 3 test: remap present in the launch).
- Staging poses inside inflation, so Nav2 refuses them (Task 2 test: staging and dock poses free in the map's inflated cost).

---

### Task 1: The world

**Files:**
- Create: `src/mecanum_simulation/worlds/washroom.sdf`
- Create: `src/mecanum_simulation/test/test_washroom_world.py`

**Interfaces:**
- Produces: world `washroom` with static model `building` (links named `urinal_<i>` for the
  urinal collision boxes, `station_tower` for the charger) and model `ceiling`.

- [ ] **Step 1: Write the failing tests** in `test_washroom_world.py` (parse with `mecanum_localization.map_compare.load_world_shapes` and ElementTree):
  - `test_urinals_where_the_docks_expect`: shapes named `building/urinal_1..4` exist, centred at x = 5.6, 6.8, 8.0, 9.2 (±1 mm), front face at y = 8.60 (±1 mm), bottom at z = 0.
  - `test_station_tower_face`: `building/station_tower` front face at x = 0.15 (±1 mm), crosses z = 0.13.
  - `test_visuals_inside_collisions_in_band`: for every link, every box/cylinder visual whose z-range overlaps 0.04–0.90 lies inside some collision of the same link grown by 0.01 m, or the link has no collision and the visual is ≤ 0.002 m tall or ≤ 0.012 m thick against a wall face (decals/flush panels). Ellipsoids/spheres are checked by their bounding box.
  - `test_routes_clear`: sweeping the footprint along straight segments station staging → (6.8, 1.3) → (6.8, 6.929) → each urinal staging, and each staging → dock, keeps ≥ 0.05 m from every shape with z-range below 0.75 m, except the dock target itself at the final 0.25 m stand-off.
  - `test_one_shadowed_light`: exactly one light has `cast_shadows` true; ≤ 3 lights in total.

- [ ] **Step 2: Run** `colcon build --packages-select mecanum_simulation --symlink-install && colcon test --packages-select mecanum_simulation --pytest-args -k washroom` — expect FAIL (no world).

- [ ] **Step 3: Write `washroom.sdf`** to the spec's layout (corridor x 0–13, y 0–2.6; opening x 6.0–7.6; washroom x 3.5–11.5, y 2.6–9.0; vanity x 10.95–11.45, y 4.2–7.0; station pad and tower; decor flush or above 0.9 m). Header comment in the `restroom.sdf` style with the layout table.

- [ ] **Step 4: Run the tests** — expect PASS. Load it headless for 10 s (`gz sim -s -r --iterations 5000 washroom.sdf` in the background) and check no SDF errors.

- [ ] **Step 5: Commit** `Add the washroom demo world`.

### Task 2: The map

**Files:**
- Create: `src/mecanum_navigation/maps/washroom.pgm`, `src/mecanum_navigation/maps/washroom.yaml`
- Create: `src/mecanum_navigation/test/test_washroom_map.py`

**Interfaces:**
- Consumes: `washroom.sdf` (Task 1).
- Produces: map frame = world frame; `maps/washroom.yaml`.

- [ ] **Step 1: Failing test** `test_washroom_map.py`:
  - `test_map_matches_world`: occupied cells lie within 0.04 m of the world's lidar-plane shape outlines (reuse `map_compare` helpers as `tools/map_check.py` does).
  - `test_docks_and_staging_free`: for each dock and staging pose in the spec, the footprint's cells hold no occupied cell; for staging poses, no occupied cell within the footprint grown by 0.05 m.

- [ ] **Step 2: Run** — FAIL (no map).

- [ ] **Step 3: Generate** `tools/make_booth_map.py --world src/mecanum_simulation/worlds/washroom.sdf --out src/mecanum_navigation/maps/washroom --bounds -0.4 -0.4 13.4 9.4`.

- [ ] **Step 4: Run** — PASS.

- [ ] **Step 5: Commit** `Add the washroom map`.

### Task 3: Package, docking configuration and launch

**Files:**
- Create: `src/mecanum_washroom_demo/{package.xml,setup.py,setup.cfg,README.md,resource/mecanum_washroom_demo,mecanum_washroom_demo/__init__.py}`
- Create: `src/mecanum_washroom_demo/config/docks.yaml`, `config/docking.yaml`, `config/sequence.yaml`
- Create: `src/mecanum_washroom_demo/launch/washroom_demo.launch.py`
- Create: `src/mecanum_washroom_demo/test/{test_config.py,test_copyright.py,test_flake8.py,test_pep257.py}`

**Interfaces:**
- Produces: dock ids `station`, `urinal_1`..`urinal_4`, dock type `front_dock`;
  `sequence.yaml` → `washroom_mission: ros__parameters: {start_wait: 5.0, dwell: 5.0, station: station, urinals: [urinal_1, urinal_2, urinal_3, urinal_4], dock_type: front_dock, retries: 1}`;
  launch arguments `gui` (true), `rviz` (true), `start` (true).

- [ ] **Step 1: Failing tests** `test_config.py`:
  - `test_dock_database_matches_spec`: the five docks, frame `map`, poses as in Global Constraints (±1 mm, yaw ±1e-3).
  - `test_dock_stand_off`: each urinal dock's front edge (y + 0.421) is 0.25 m (±1 mm) from the world's urinal face; station front edge (x − 0.421) is 0.25 m from the tower face.
  - `test_docking_params`: `base_frame` base_footprint, `fixed_frame` odom, `dock_backwards` false, `front_dock.plugin` `opennav_docking::SimpleNonChargingDock`, `use_external_detection_pose` false, `staging_x_offset` −1.0, `docking_threshold` ≤ 0.05, `controller.v_linear_max` ≤ 0.3.
  - `test_launch_routes_docking_velocity`: parsing the launch file's source, the docking_server Node has remapping `('cmd_vel', 'cmd_vel_nav')`.

- [ ] **Step 2: Run** — FAIL.

- [ ] **Step 3: Write the configs and launch.** `docking.yaml` holds `docking_server` (controller_frequency 20, dock_approach_timeout 60, undock tolerances 0.05, max_retries 2, `dock_plugins: [front_dock]`, `docks` loaded from `dock_database` param pointing at docks.yaml via the launch) and the graceful controller (`v_linear_min 0.05`, `v_linear_max 0.15`, `v_angular_max 0.5`, `slowdown_radius 0.4`, `use_collision_detection true`, `dock_collision_threshold 0.3`). The launch includes `navigation.launch.py` with `world`, `x 0.821 y 1.3 yaw 3.14159`, `map`, `keepout false`, `initial_x/y/yaw` on the station; adds `docking_server` (use_sim_time, remap) and `lifecycle_manager_docking` (autostart, `[docking_server]`), and `washroom_mission` when `start`.

- [ ] **Step 4: Run** — PASS. Launch headless in the background (`start:=false gui:=false rviz:=false`) and confirm `docking_server` reaches `active`.

- [ ] **Step 5: Commit** `Add the washroom demo package: docks, docking server and launch`.

### Task 4: The mission node

**Files:**
- Create: `src/mecanum_washroom_demo/mecanum_washroom_demo/sequence.py`, `mission.py`
- Create: `src/mecanum_washroom_demo/test/test_sequence.py`
- Modify: `src/mecanum_washroom_demo/setup.py` (console script `washroom_mission = mecanum_washroom_demo.mission:main`)

**Interfaces:**
- Produces:
  - `class Sequence(nav, sleep, log)` in `sequence.py`; `nav` provides `dock(dock_id) -> bool`, `undock(dock_type) -> bool`; `Sequence.run(station: str, urinals: list[str], dock_type: str, start_wait: float, dwell: float, retries: int) -> list[StepResult]`.
  - `StepResult(name: str, ok: bool, attempts: int, seconds: float)` dataclass.
  - `mission.py`: `WashroomMission(Node)` adapting BasicNavigator (`dockRobotByID`, `undockRobot`, `isTaskComplete`, `getResult`) to the `nav` interface; sets AMCL's initial pose on the station, waits for `amcl`, `bt_navigator`, `docking_server` active, runs `Sequence`, logs each result and the ground-truth docked error (from `/sim/ground_truth/odom`, transformed with the world = map frame), prints a summary, exits 0 if all ok else 1.

- [ ] **Step 1: Failing tests** `test_sequence.py` with a fake nav recording calls:
  - `test_order`: calls are `undock(front_dock)`, then for each urinal `dock(u)`, `undock(front_dock)`, then `dock(station)`; sleeps are `[5.0, 5.0, 5.0, 5.0, 5.0]` (start + 4 dwells).
  - `test_retry_once_then_skip`: `dock('urinal_2')` always False → attempted 2 times, no dwell/undock for urinal_2, urinal_3 still docked, station still attempted, its result ok.
  - `test_retry_succeeds`: first `dock('urinal_1')` False, second True → `attempts == 2`, ok.
  - `test_station_failure_reported`: station dock fails twice → last result `ok False`.
  - `test_failed_undock_from_urinal_still_moves_on`: a failed undock is retried once; if it still fails, the next dock is attempted (docking server navigates from wherever the robot is).

- [ ] **Step 2: Run** — FAIL.

- [ ] **Step 3: Implement `Sequence.run`** then `mission.py`. Retries = `retries` extra attempts per dock/undock.

- [ ] **Step 4: Run** — PASS; flake8/pep257 PASS.

- [ ] **Step 5: Commit** `Run the washroom sequence: station, four urinals, station`.

### Task 5: Integration run, RTF, docs, hand-off

**Files:**
- Modify: `src/mecanum_washroom_demo/README.md` (how to run, what it does, tuning notes, measured results)
- Modify: memory notes (project state)

- [ ] **Step 1:** Headless full run in the background (`gui:=false rviz:=false`), log to the scratchpad; end the turn and resume on completion. PASS = mission exits 0, every docked error ≤ 5 cm / 3°, no bumper contact.
- [ ] **Step 2:** If an approach stalls, read `/collision_monitor_state` and the docking server log; tune only `docking.yaml`. A stop-zone change goes to the owner.
- [ ] **Step 3:** RTF: run the same launch with `restroom.sdf` (`start:=false`) and with `washroom.sdf`, sample `gz topic -e -t /stats` RTF for 60 s each; washroom ≥ restroom.
- [ ] **Step 4:** Write the README results and the per-terminal GUI test instructions.
- [ ] **Step 5: Commit** `Measure the washroom demo and document it`.
