# Laptop Setup

Do these once on every laptop that works with the drones, and check them again
after pulling `main`.

## 1. Install the dependencies

```bash
pennair deps sync --dev
```

This installs everything in `monorepo.toml` for development, including ROS and the
Zenoh bridge. Run it again whenever `monorepo.toml` changes. `pennair deps check --dev`
lists anything missing without installing it.

Drones need their own dependencies, which a laptop installs over SSH:

```bash
pennair deps sync --prod --host penn@air-09.local
```

`pennair push` stops and says so if a drone is missing something.

Pis have no hardware clock, and a wrong clock breaks HTTPS, apt and rebuilds. So
`pennair push` sets the drone's clock from the laptop's every time, and `deps sync`
sets it before installing anything if it's more than two minutes off.

## 2. Join the mesh

Use the [documented `mesh-up.sh` script](ethernet.md#mesh) to join the drones on
**5 GHz, channel 149 (5745 MHz)**. If the script reports `0 drone(s) in range`,
run `iw dev` and check the channel listed under your USB mesh adapter:

```bash
iw dev
```

If your adapter shows a different channel, replace your local `~/mesh-up.sh`
with the documented script and run it again.

## 3. Use the drone's ROS domain

Each drone runs ROS in its own domain, numbered like the drone: `air-06` is domain 6.
A laptop is in domain 0 unless you set `ROS_DOMAIN_ID`. With the Zenoh bridge,
the laptop can access the topics and services allowed by the bridge config.
For service calls over the bridge, set `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`
on both the laptop client and the drone server. See
[Drone-to-drone topics](drone-to-drone.md#starting-a-mission-from-another-machine).

To see everything on one drone, including PX4's topics and services, join its domain:

```bash
ROS_DOMAIN_ID=6 ros2 topic list
ROS_DOMAIN_ID=6 ros2 service call /uav_6/mode_manager/start_mission std_srvs/srv/Trigger
```

Set it per command like this rather than exporting it in your `.bashrc`, so a terminal
never talks to the wrong drone by accident.

## 4. QGC

QGC doesn't use ROS, so ROS domains don't affect it. Launch the drone with
`mavproxy:=true`, and it sends MAVLink to `10.10.0.254:14550`, the laptop's mesh
address. Only one laptop can have that address, so only one laptop gets QGC at a time.
