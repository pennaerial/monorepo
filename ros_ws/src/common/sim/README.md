# `sim` Package

Gazebo Harmonic simulation backend — world generation, multi-vehicle spawning, and stage configuration.

## Extra Dependency
```bash
sudo apt install ros-jazzy-tf-transformations
python3 -m pip install "pydantic>=2,<3"
```

## Current SAE Sim Launch Behavior
Simulation now defaults to launching Gazebo with the GUI enabled.

Notes:
- Gazebo is launched directly with `gz sim`.
- The render engine is forced to `ogre`.
- A workspace-owned Gazebo `server.config` is used.
- GUI startup scrubs OpenCV Qt plugin env vars before launching Gazebo.

## IARC Mission 10 minefield

The existing `gz-models/worlds/iarc.sdf` was a grass flight-test world with a
grid, circle markers and poles; there was no mine generator or IARC stage
configuration. It now has an arena outline instead of those reference markers.
Ground, lighting, physics and geographic reference are unchanged. The magnetic
field matches PX4's WMM lookup at this geographic reference, keeping estimated
heading aligned with world north for camera-to-ground mine mapping.

The [2027 Mission 10 rules, v3.1.3](http://www.aerialroboticscompetition.org/assets/downloads/2027mission10rules_3.1.3.pdf)
specify a maximum 100-yard by 80-foot arena (page 8), at least one nonlinear
clear crossing (page 4), one-foot mine clearance (page 2), and PFM-1 replicas
without AprilTags (pages 3–4). This simulation uses that maximum size:

| Coordinate | Gazebo world ENU, metres |
| --- | --- |
| Width, east/west X | -12.192 to +12.192 (24.384 m) |
| Start edge, north Y | 5 |
| Finish edge, north Y | 96.44 (91.44 m from start) |
| Ground Z | 0 |

The five-metre offset leaves the default UAV spawn at (0, 0) outside the field.
These are **Gazebo ENU coordinates**, not PX4 local NED: world +Y is north,
world +X is east. With aligned origins, PX4 north/east correspond to Gazebo
Y/X, and NED height has the opposite sign. Spawning a vehicle elsewhere also
shifts its local origin. Existing flight missions are not resized or replanned
by the world generator; the current 15 m survey mission covers only part of
the competition field.

### Build and run

Inside the ROS environment, from `ros_ws`:

```bash
colcon build --packages-select sim
source install/setup.bash
# World only:
ros2 launch sim sim2.launch.py world:=iarc
# Or use the existing integrated UAV launch (starts the world as well):
ros2 launch uav uav_sitl.launch.py airframe:=pennair_quad_5in world:=iarc \
  mission_package:=iarc_flight mission:=iarc_full_sequence
```

Use either launch, rather than starting a second copy of the same world.
`sim2.launch.py` already loads `simulations/<world>/base.yaml`, starts the
configured world node, bridges Gazebo's create service, and requests generation.
Adding the IARC stage and console entry point uses that existing mechanism;
neither launch file needs changes.

### Placement settings

Edit `ros_ws/src/common/sim/simulations/iarc/base.yaml`, rebuild `sim`, and
restart Gazebo to apply a new layout:

| Setting | Effect |
| --- | --- |
| `seed` | `null` chooses and logs a fresh seed; use that integer to reproduce positions and yaw. |
| `num_mines` | Default 250; a training choice because the rules leave the count unknown. Zero is allowed. |
| `min_spacing` | Centre-to-centre separation in metres; default 0.3, minimum 0.14 to avoid overlap. |
| `path_width` | Reserved walking width; default 1.2 m, minimum 0.6096 m. |
| `safe_path` | Polyline of world XY points connecting y=5 to y=96.44. Interior points make it wind. |

Placement samples uniformly inside the arena, with random yaw. It rejects
overlaps and mines near the reserved route. The exclusion distance from its
centreline is `path_width / 2 + 0.3048 + 0.07` metres: walking half-width,
one-foot clearance, and a conservative radius enclosing the whole mine at any
orientation. This guarantees a clear route even around bends. The route is not
rendered or published to the flight controller. It is a generator constraint,
not a path-planning solution supplied to the UAVs.

`sample_position()` in `sim/world_gen/iarc_world_node.py` is the isolated
placement-policy function for adding clustered or weighted sampling later.
Bounds, spacing and corridor checks remain in `generate_layout()`, so a future
sampler cannot bypass them. Invalid config raises an error. Impossible packing
fails after a bounded number of attempts instead of silently reducing the count.
Generation requests are accepted once per node lifetime to avoid duplicate
mines; restart the simulation to regenerate. The shared `WorldNode` queues
asynchronous spawn requests and logs each Gazebo response.

### Mine appearance and current scope

The `iarc_mine` model uses the official competition STL, scaled from millimetres
to metres and centred in XY: 120 × 66 × 21.2 mm, in muted green, without a tag.
It sits 1 mm above the plane to avoid visual overlap. A simple bounding-box
collision keeps physics inexpensive. See the [model source notes](../../../../gz-models/models/iarc_mine/README.md)
for the original download and scale details.

This is the minefield foundation for the integrated sequence. It includes the
arena, mine geometry, randomized placement and a guaranteed crossing. The rules'
surveyed starting-box mine pattern is not specified dimensionally in the PDF;
that pattern is not implemented here. Decoys, natural/cultural obstacles,
person movement, mine activation, map registration, boundary/path scoring,
gesture/voice control and swarm coordination remain future work. White outline
strips are simulation aids, not a claim that the real arena has painted edges.
No scorer yet prevents a vehicle or proposed route from bypassing the sides.
