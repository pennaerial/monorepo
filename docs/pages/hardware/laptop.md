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

## 2. Keep the mesh script up to date

The mesh is on **5 GHz, channel 149 (5745 MHz)**. An older copy of `~/mesh-up.sh` on
2.4 GHz joins the mesh name but finds no drones. If the script says
`0 drone(s) in range`, check the channel:

```bash
iw dev | grep channel    # should say channel 149 (5745 MHz)
```

If it doesn't, copy the script from the Mesh section of [Ethernet, Mesh, and SSH](ethernet.md) again.
Copy it again whenever that page changes.

## 3. Use the drone's ROS domain

Each drone runs ROS in its own domain, numbered like the drone: `air-06` is domain 6.
A laptop is in domain 0 unless you set `ROS_DOMAIN_ID`. There it sees nothing from the
drones, except the topics they share (`/uav_<n>/shared/...`) if it runs the Zenoh
bridge. See [Drone-to-drone topics](drone-to-drone.md).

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
