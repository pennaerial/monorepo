# Drone-to-drone topics

On a Pi, `uav_hardware.launch.py` uses the Pi number for the ROS domain and the
default namespace. For example, `air-06` uses domain `6` and namespace `uav_6`.
With `ns_id:=9`, the namespace is `uav_9` and the domain is still `6`.

The PX4 parameter check defaults to off. Use `check_dds:=true` to verify and update
PX4's DDS namespace index, domain ID and MAVLink system ID before launch.
`MAV_SYS_ID` follows the Pi number even when you override `ns_id`. The script
reboots PX4 if needed. If PX4 is armed and the settings need changing, or if
the check fails, the launch stops.

The Pi launch starts `zenoh-bridge-ros2dds` when installed. The
`zenoh_bridge.json5` config defines which ROS 2 publishers, subscribers,
service clients, and service servers can use the bridge.

## Starting a mission from another machine

ROS 2 service calls pass through Zenoh when both the service client and server
use Cyclone DDS. Set `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` when launching ROS
on the drone and when running the service client on the laptop or another drone.

The bridge config allows `start_mission` and `failsafe` under
`/uav_<n>/mode_manager/` for namespace IDs 0 through 9. For example, from a
laptop with its bridge connected to `air-04`, run the client in ROS domain 0:

```bash
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0 \
  ros2 service call /uav_4/mode_manager/start_mission std_srvs/srv/Trigger
```

## Shells on the Pi

The image's `.bashrc` sets `ROS_DOMAIN_ID` to the drone's number, so `ros2 topic`
sees the drone's nodes. On a Pi flashed before that, add this to `~/.bashrc`:

```bash
export ROS_DOMAIN_ID=$((10#$(hostname | cut -d- -f2)))
```

## Installing the bridge

`zenoh-bridge-ros2dds` comes from Eclipse's apt repo, which `monorepo.toml` lists for
both dev and prod. `pennair deps sync --dev` installs it on a laptop, and a Pi gets it
with:

```bash
pennair deps sync --prod --host penn@air-06.local
```

Use the same Zenoh bridge version on every machine. See
[`monorepo.toml`](../../../monorepo.toml) for the pinned version.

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
