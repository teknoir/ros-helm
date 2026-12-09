# NVIROS Humanoid Teleop Example

Isaac Sim (5.1) humanoid demo: a Unitree H1 driven by the shipped
`H1FlatTerrainPolicy` locomotion policy, a 130° FOV head camera publishing
JPEG `sensor_msgs/CompressedImage`, `cmd_vel` teleop and a waypoint patrol mode.

Files in `nviros-humanoid/`:

| File | Purpose |
|---|---|
| `warehouse_humanoid_ros2_teleop.py` | Main script: scene, robot, camera, ROS 2 node, control loop |
| `humanoid_control.py` | Command clamp/deadband/slew filter, watchdog, fall detector, pacer, frame clock |
| `path_follower.py` | Route loading/validation and the pure-pursuit follower |
| `sim_metrics.py` | Platform metrics: MQTT publisher, route geometry and the telemetry/energy model |
| `scene_cameras.py` | Route `cameras` parsing/validation and the fixed-camera pose math |
| `scenes.py` | Scene USD path helper shared by the main script and the map exporter |
| `export_occupancy_map.py` | Offline 2D occupancy map export (for planning patrol routes) |
| `routes/example_patrol.yaml` | Example patrol route for `--scene flat_grid` |

## Example: HelmChart to deploy Isaac Sim with NVIROS Humanoid Teleop

```yaml
---
apiVersion: helm.cattle.io/v1
kind: HelmChart
metadata:
  name: ros
  namespace: default
spec:
  repo: https://teknoir.github.io/ros-helm
  chart: ros
  targetNamespace: default
  valuesContent: |-
    instances:
      - name: isaac-sim
        image:
          repository: us-docker.pkg.dev/teknoir/gcr.io/nviros
          tag: jazzy-20260129-141956
        nviros: true
        artifacts:
          - name: nviros-humanoid
            image: us-docker.pkg.dev/teknoir/gcr.io/nviros-humanoid
            tag: jazzy-20260130-080259
        commands:
          - ./python.sh /ros_ws/teknoir-artifacts/nviros-humanoid/warehouse_humanoid_ros2_teleop.py
```

For patrol, add `--mode patrol --route routes/example_patrol.yaml --scene flat_grid`
(or leave `--mode` out: it defaults to patrol when `--route` is given) and point the
route at a file shipped in the artifact.

## Running

The artifact folder is copied to `/ros_ws/teknoir-artifacts/nviros-humanoid/`, which is
also the working directory for the script, so relative paths resolve there:

```sh
./python.sh /ros_ws/teknoir-artifacts/nviros-humanoid/warehouse_humanoid_ros2_teleop.py \
    --mode patrol --scene flat_grid --route routes/example_patrol.yaml
```

### Arguments

| Argument | Default | Meaning |
|---|---|---|
| `--mode teleop\|patrol` | patrol if `--route` is given, else teleop | Control source |
| `--route PATH` | none | Patrol route YAML/JSON (relative paths resolve against the script directory) |
| `--scene full_warehouse\|flat_grid` | `full_warehouse` | Scene USD to load |
| `--start-x`, `--start-y` | `-5.0`, `-5.0` | H1 spawn position (z stays 1.05 m) |
| `--start-yaw-deg` | `0.0` | H1 spawn heading |
| `--render-preset fast\|quality` | `fast` | Renderer settings |
| `--camera-pitch-deg` | `20.0` | Camera mount pitch in degrees, positive looks down |
| `--cmd-vel-topic` | `/humanoid/cmd_vel` | Twist input |
| `--image-topic` | `/humanoid/camera/image/compressed` | CompressedImage output |
| `--odom-topic` | `/humanoid/odom` | Odometry output |
| `--path-topic` | `/humanoid/path` | nav_msgs/Path input (replaces patrol waypoints) |
| `--frame-id` | `humanoid_camera_optical` | Image frame_id |
| `--width`, `--height` | 960, 540 | Camera resolution |
| `--publish-hz` | 10 | Image publish rate (sim time) |
| `--jpeg-quality` | 75 | JPEG quality |
| `--teleop-hold-s` | 3.0 | How long any Twist (zero included) keeps teleop in control over patrol |
| `--no-people` | off | Do not spawn the route's static people |
| `--no-scene-cameras` | off | Do not create the route's fixed scene cameras |
| `--metrics-mqtt-host` | empty (metrics off) | MQTT broker that receives the platform metrics |
| `--metrics-mqtt-port` | 1883 | Metrics MQTT broker port |
| `--metrics-topic` | `toe/state/sim/humanoid` | MQTT topic for the `Metrics` document |
| `--metrics-interval` | 5.0 | Republish interval in wall seconds |
| `--metrics-robot` | empty | Metrics label `robot=<name>` (empty: omitted) |
| `--metrics-node` | empty | Metrics label `node=<name>` (empty: omitted) |
| `--metrics-node-role` | empty | Metrics label `node_role=<role>` (empty: omitted) |

### Topics

| Topic | Type | Direction |
|---|---|---|
| `--image-topic` (`/humanoid/camera/image/compressed`) | `sensor_msgs/CompressedImage` | head camera, published |
| route `cameras[].topic` (`/scene/<name>/image/compressed`) | `sensor_msgs/CompressedImage` | one per scene camera, published |
| `--odom-topic` (`/humanoid/odom`) | `nav_msgs/Odometry` | published |
| `/tf` (`odom -> base_link`) | `tf2_msgs/TFMessage` | published |
| `--cmd-vel-topic` (`/humanoid/cmd_vel`) | `geometry_msgs/Twist` | subscribed |
| `--path-topic` (`/humanoid/path`) | `nav_msgs/Path` | subscribed |

## Control model

- Raw commands are clamped (`vx` 0..0.8 m/s, `vy` ±0, `wz` ±0.6 rad/s), small values
  are deadbanded to zero, and the output is slew-limited (0.5 m/s², 1.0 rad/s²),
  updated every physics step (200 Hz) so starts and stops are smooth. A non-finite
  (`nan`/`inf`) field is treated as 0.
- The watchdog runs on the age of the last received message: a target stamped
  more than 0.5 s ago decays to zero, so the robot stops 0.5 s after the last Twist
  even though teleop keeps authority for `--teleop-hold-s`.
- Teleop has authority for **any** Twist received within `--teleop-hold-s`, including
  all-zero (which pauses patrol without stopping and starting the route over);
  otherwise patrol mode follows the route with pure pursuit (1 m lookahead, turn in
  place above 45° heading error, 0.5 m waypoint reach radius). When teleop hands
  back, patrol rejoins at the nearest waypoint instead of resuming an old segment.
- A fall (base below 0.6 m, a non-finite pose or more than 45° tilt) resets the robot
  to its spawn pose: base and joint pose, zero velocities, cleared policy state, zero
  command, and no fall checks for 1 s of sim time. In patrol it rejoins the route at
  the nearest waypoint. `world.reset()` does not restore the H1 (it is not in the
  World scene), so the reset happens in the main loop via the articulation API. A
  sixth fall within 60 s of sim time logs "[fall] repeated falls; check the
  route/terrain" once and then only every 10th fall.
- The pacer keeps sim time from outrunning wall time; if a stalled frame leaves the
  sim more than 0.25 s behind, it re-anchors instead of bursting frames to catch up.

### Teleop

`teleop_twist_keyboard` publishes only on key press, so the command goes stale
after `--teleop-hold-s` (3 s) and the robot stops (a target older than the 0.5 s
watchdog decays to zero). Run it with a repeat rate so the last command is resent
at 10 Hz:

```sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
    -r cmd_vel:=/humanoid/cmd_vel -p repeat_rate:=10.0
```

### Odometry, tf and Path input

When `nav_msgs` and `tf2_msgs` are importable the script publishes
`nav_msgs/Odometry` (frame `odom`, child `base_link`) and the matching
`odom -> base_link` transform on `/tf` at 20 Hz sim time. The odometry twist is the
**measured** base velocity from the articulation, rotated into the body frame
(`linear.x`, `linear.y`, `angular.z`), not the commanded velocity (zeros with a
one-time warning if it cannot be read). It also accepts a `nav_msgs/Path` on
`--path-topic` whose poses replace the patrol waypoints (coordinates are taken as
world/odom x, y); a Path counts as a loop only when its first and last points are
within the 0.5 m reach radius. Paths with fewer than 2 poses or non-finite
coordinates are dropped with a throttled warning, and Path input without `--route`
logs a throttled warning that it needs a route. If those packages are missing the
script logs once and runs without them; camera, cmd_vel and patrol still work.

## Route file

YAML (or JSON — JSON is used automatically when PyYAML is missing):

```yaml
frame: world            # only "world" is supported
loop: true
speed: 0.7              # 0.1 .. 0.8 m/s
waypoints:
  - {x: -5.0, y: -5.0}
  - {x: 0.0, y: -5.0}
  - {x: 0.0, y: 0.0}
  - {x: -5.0, y: 0.0}
people:                 # optional, static characters
  - {name: F_Business_02, x: -2.5, y: -6.5, yaw_deg: 90}
cameras:                # optional, static fixed cameras
  - {name: warehouse_wall, x: 5.0, y: -3.0, z: 4.5, yaw_deg: 168, pitch_deg: 18, fov_deg: 90}
```

- At least 2 waypoints; numbers only; `speed` in 0.1..0.8; only `frame: world`.
- `people` names must be one of the characters shipped in the asset pack:
  `male_adult_construction_05_new`, `F_Business_02`, `female_adult_police_01_new`,
  `male_adult_construction_01_new`, `M_Medical_01`. They are added as static
  references under `/World/People/<name>_<i>` (no animation).

### Scene cameras

Fixed cameras (a surveillance camera on a warehouse wall) declared under `cameras`;
each is rendered and published on its own `CompressedImage` topic. They need a route
(they are declared in the route file) and are created unless `--no-scene-cameras` is
given. Every field except `name`, `x`, `y` and `z` is optional:

| Field | Default | Meaning |
|---|---|---|
| `name` | required | `^[a-z][a-z0-9_]{0,31}$` (ROS topic-safe, no `-`); unique |
| `x`, `y`, `z` | required | World position in meters; `z > 0` (the camera is mounted above the floor) |
| `yaw_deg` | 0 | Heading in the world XY plane: 0 looks along +X, 90 along +Y; any value, normalised to (-180, 180] |
| `pitch_deg` | 20 | Positive looks down, range -89..89 |
| `fov_deg` | 90 | Horizontal field of view, range 20..150 |
| `topic` | `/scene/<name>/image/compressed` | Absolute topic over `[A-Za-z0-9_/]`, no `//`, no trailing `/`, no token starting with a digit; unique, and not one of the script's own topics (head camera, odometry, path, cmd_vel, `/tf`) |
| `frame_id` | `<name>_optical` | Non-empty `CompressedImage.header.frame_id` |
| `width`, `height` | `--width`, `--height` | Per-camera resolution: 64..3840 and 64..2160 |
| `publish_hz` | `--publish-hz` | Per-camera publish rate in (0, 30] Hz |

Each camera is created under `/World/SceneCameras/<name>`; a camera that cannot be
created, or whose topic is one of the script's own, is skipped with a warning, never fatal. The head camera and all scene
cameras share one `world.render()` per loop iteration, so every extra camera costs
GPU time on every render even when its `publish_hz` is lower than the head camera's.

- Routes for the warehouse must be planned from the occupancy map (below), not
  hand-placed. `routes/example_patrol.yaml` is a flat-grid demo route.

## Telemetry (platform metrics)

With `--metrics-mqtt-host` set, the simulation publishes its own state as `teknoir.org/v1`
`Metrics` documents (MQTT 3.1.1, QoS 0, not retained) every `--metrics-interval` wall
seconds to `--metrics-topic` (`toe/state/sim/humanoid` by default) on the robot's edge
broker — `mqtt.kube-system.svc.cluster.local:1883`, anonymous, plain TCP. The platform
keeps 90 s of history, so the document is republished well within that window. Without
`--metrics-mqtt-host` metrics are off and the script behaves exactly as before.

`--metrics-robot`, `--metrics-node` and `--metrics-node-role` become the `robot`, `node`
and `node_role` labels on every metric.

| Metric | Meaning |
|---|---|
| `robot_pose_x`, `robot_pose_y`, `robot_pose_theta` (`frame=world`) | Base position (m) and heading (rad) from Isaac Sim |
| `robot_speed_mps` | Measured planar base speed |
| `robot_mode` (`mode=PATROL\|TELEOP\|RECOVERING\|DONE\|IDLE`) | 1 for the current mode and 0 for the others |
| `robot_task_progress_percent` (`task=patrol-warehouse`) | Progress along the patrol loop |
| `robot_task_quality_percent` | 100 less path-tracking error and recent falls (amber on the platform below 80) |
| `robot_faults_active` | Number of active faults |
| `robot_fault_active` (`fault=FALL\|REPEATED_FALLS\|SIM_SLOW`) | A fall in the last 30 s sim time; more than 5 falls in 60 s; real-time factor below 0.8 |
| `robot_battery_soc_percent` | State of charge from the energy model (see below) |
| `robot_battery_voltage_volts` | `54.4 + 12.8 * soc / 100` (16S Li-ion) |
| `robot_battery_charging` | Always 0: the sim never charges |
| `robot_falls_total`, `robot_resets_total`, `robot_battery_swaps_total` | Counters |
| `robot_distance_travelled_meters_total` | Planar distance travelled (a jump over 2 m after a reset is not travel) |
| `robot_route_loops_total` | Completed patrol loops |
| `robot_waypoint_index` | Current pure-pursuit segment |
| `robot_tracking_error_meters` | Distance from the planned path |
| `robot_base_height_meters`, `robot_base_tilt_degrees` | Fall detection inputs (fall below 0.6 m, above 45°) |
| `robot_cmd_speed_mps` | Commanded forward speed |
| `robot_sim_real_time_factor` | Sim seconds per wall second (1.0 = real time); omitted until known |
| `robot_sim_image_fps` | Head camera frames published per second |

**The battery values come from a model, not from a measurement:** the H1's 864 Wh pack
drawn at `120 W + 300 W * |speed|` over sim time (about 2.6 h at 0.7 m/s). Below 20 %
state of charge the pack is swapped at the next completed loop.

Example for `vision-station-01` on the `teknoir-master` node:

```sh
./python.sh /ros_ws/teknoir-artifacts/nviros-humanoid/warehouse_humanoid_ros2_teleop.py \
    --mode patrol --route routes/warehouse_patrol.yaml --scene full_warehouse \
    --metrics-mqtt-host mqtt.kube-system.svc.cluster.local --metrics-mqtt-port 1883 \
    --metrics-robot vision-station-01 --metrics-node teknoir-master --metrics-node-role vision
```

Metrics never stop or slow the physics loop: the 20 Hz sampling and the snapshot are
each wrapped so a failure is printed once and then only counted, and the publisher
reconnects in its own daemon thread with a backoff.

## Render presets

- `fast` (default): `RaytracedLighting` renderer; disables reflections, indirect
  diffuse (GI), ambient occlusion and translucency on top of the common settings.
- `quality`: keeps the extra effects, only fixes the render mode.

Both keep denoising and DLSS (max quality), disable VRS, foveated rendering and dynamic
resolution. Unknown settings keys only log a warning.

## Occupancy map export

Plan warehouse routes from a top-down occupancy map (run in the Isaac Sim container,
headless):

```sh
./python.sh /ros_ws/teknoir-artifacts/nviros-humanoid/export_occupancy_map.py \
    --scene full_warehouse --out /ros_ws/maps/warehouse --cell 0.1 \
    --z-min 0.1 --z-max 2.0 --bounds -30 -30 30 30
```

Outputs in `--out`:

- `map.pgm` — P5 map (occupied 0, free 254, unknown 205, north up)
- `map.yaml` — ROS `map_server` metadata (`origin` is the map's lower-left corner)
- `map.png` — colour preview with the robot start marked

Then plan a path in that map (e.g. `nav2_map_server` + any planner, or by hand on the
image) and write the waypoints into a route YAML.

> **API note:** `export_occupancy_map.py` uses the Isaac occupancy map generator
> (`isaacsim.asset.gen.omap.bindings._omap`). Its calls (`Generator(...)`,
> `update_settings(cell, 4, 5, 6)`, `set_transform(..., min, max)`) and the
> buffer/value convention printed at startup ("raw occupancy values") were verified
> on Isaac Sim 5.1. The script fails with a message naming the call if the API
> differs on another build.

## Tests

```sh
cd docker/src/nviros-humanoid-example
uvx --with pyyaml pytest -q tests
python3 -m py_compile nviros-humanoid/*.py
```

The tests cover `humanoid_control.py`, `path_follower.py`, `scene_cameras.py` and
`sim_metrics.py` only (no Isaac Sim, no ROS; the MQTT publisher is tested against a
local socket server).
