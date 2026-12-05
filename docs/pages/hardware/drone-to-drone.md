# Drone-to-drone topics

Each drone's namespace is its Pi's number: `air-06` is `uav_6`. `ns_id:=` at launch
overrides it.

PX4's topics are under the same namespace, `/uav_6/fmu/...`, as in SITL, and in the
drone's ROS domain. Nothing needs setting by hand on the Pixhawk: at launch,
`px4_dds_params.py` sets `UXRCE_DDS_NS_IDX` and `UXRCE_DDS_DOM_ID` to the drone's
number over MAVLink. When they change, which only happens after moving a Pixhawk to
another drone, the script reboots the Pixhawk. It never does that while armed.

If the script can't set them, the launch stops, because our nodes wouldn't find
PX4's topics.

On a Pi, `uav_hardware.launch.py` also puts the drone in its own ROS domain, taken from
the hostname (`air-06` is domain 6), and starts `zenoh-bridge-ros2dds`.

Topics under `/uav_<n>/shared/` reach the laptop and the other drones. Everything else
stays on the drone.

```python
# in a node running in the uav_6 namespace
self.create_publisher(DroneState, "shared/state", qos)       # /uav_6/shared/state
self.create_subscription(DroneState, "/uav_4/shared/state", callback, qos)
```

Use best-effort QoS with depth 1 for state that is sent often, and reliable for
things that must arrive, like a map.

## Starting a mission from another machine

Service calls don't pass through the bridge. Join the drone's domain instead
(6 for `air-06`):

```bash
ROS_DOMAIN_ID=6 ros2 service call /uav_6/mode_manager/start_mission std_srvs/srv/Trigger
```

## Shells on the Pi

The image's `.bashrc` sets `ROS_DOMAIN_ID` to the drone's number, so `ros2 topic`
sees the drone's nodes. On a Pi flashed before that, add this to `~/.bashrc`:

```bash
export ROS_DOMAIN_ID=$((10#$(hostname | cut -d- -f2)))
```

## Installing the bridge

`zenoh-bridge-ros2dds` comes from Eclipse's apt repo, which `monorepo.toml` lists for
prod. `pennair push` checks for it, and a Pi that doesn't have it yet gets the repo, its
key and the package with:

```bash
pennair deps sync --prod --host penn@air-06.local
```

A laptop needs the same version (`zenoh-bridge-ros2dds=1.9.0`), or the bridges may not
connect. Install it from the same repo, using the URL and key listed under
`[apt.repositories.zenoh]` in `monorepo.toml`.

## Options

| Launch argument | |
| --- | --- |
| `peers` | Other drones' Pi numbers, e.g. `peers:=4,6`. Only needed if the drones don't find each other. |

## Watching from a laptop

Over Ethernet to any drone:

```bash
zenoh-bridge-ros2dds -c ros_ws/src/common/uav/config/zenoh_bridge.json5 -e tcp/192.168.50.6:7447
ros2 topic echo /uav_6/shared/state
```
