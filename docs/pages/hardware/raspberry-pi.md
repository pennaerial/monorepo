# Raspberry Pi Setup

You need:

- a Raspberry Pi 4, Pi 5, CM4 Lite or CM5 Lite and a 32 GB or larger SD card
- a Linux laptop with a card reader, the `pennair` CLI installed (see `rust/cli/README.md`), and set up as in [Laptop Setup](laptop.md)
- an Ethernet cable
- a MediaTek MT7612U USB Wi-Fi adapter for the mesh

On CM4 and CM5, connect Camera Module 3 (IMX708) to CAM0.

## Assigned hostnames

Update this table when you assign or retire an SD card. The hostname follows the
SD card when it moves to another Pi.

| Hostname | Mesh IP | Ethernet IP | Pi Version |
| --- | --- | --- | --- |
| `air-04` | `10.10.0.4` | `192.168.50.4` | cm4 |
| `air-05` | `10.10.0.5` | `192.168.50.5` | --- |
| `air-06` | `10.10.0.6` | `192.168.50.6` | --- |
| `air-07` | `10.10.0.7` | `192.168.50.7` | pi5 |
| `air-08` | `10.10.0.8` | `192.168.50.8` | --- |
| `air-09` | `10.10.0.9` | `192.168.50.9` | cm5 |

## 1. Flash the SD card

Insert the card and find its device name:

```bash
lsblk -o NAME,SIZE,MODEL,MOUNTPOINTS
```

Replace `/dev/sdX` below with the card's device from that list (e.g. `/dev/sda`).
Use the whole card (`/dev/sda`), not a partition (`/dev/sda1`).

Replace `ID` with an unused number from 1 to 99. Check the table above first.
**Flashing erases the card.**

```bash
pennair flash ID /dev/sdX
```

On WSL, attach the USB card reader first with `usbipd attach --wsl --busid <busid>`
in PowerShell, then run `sudo modprobe usb-storage` in WSL.

## 2. Boot and connect

Put the card in the Pi, connect Ethernet or the mesh adapter, and power it on.
Once it boots, connect using your Pi's name (e.g. `air-09`):

```bash
ssh penn@air-09.local
```

The password is `123`. See [Ethernet, Mesh, and SSH](ethernet.md) if it doesn't connect.

## 3. Push the code

Again with your Pi's name (e.g. `air-09`):

```bash
pennair push penn@air-09.local --no-restart
```

On the first push to a new card, the Pi builds `px4_msgs`.

If push says dependencies are missing, which happens when `monorepo.toml` changed
after the card was flashed, install them and push again:

```bash
pennair deps sync --prod --host penn@air-09.local
```

### Install a prebuilt bundle already on the Pi

Run this on the Pi with an ARM64 bundle from the ARM Fallback workflow:

```bash
ros_ws/scripts/deploy.sh --archive /path/to/ros2-build-abc123f.tar.gz
```

This uses the same Pi-side installer as `push-deploy.sh` and selects the
unpacked workspace under `~/pennair-deploy/current`.
It leaves the archive on disk and the running service alone. Bootstrap using
the current `ros_ws/scripts/hardware/bootstrap-pi.sh` so the service loads
that workspace when it starts. Once the unit is configured, restart it to use
the selected release:

```bash
sudo systemctl restart pennair-autonomy.service
```

### Upload a prebuilt bundle from Mission Control

Download the ARM Fallback artifact and extract the `.tar.gz` from the GitHub
Actions download. Run the updated Pi agent as the account that owns the deploy
root. Set `PENNAIR_AGENT_TOKEN` in the agent's environment to a randomly
generated secret of at least 32 characters. The agent looks for
`~/monorepo/ros_ws/scripts/deploy.sh` and uses `~/pennair-deploy` by default.
Set `PENNAIR_AGENT_INSTALLER` and `PENNAIR_AGENT_ROOT` for custom paths. Use the
same deploy root in the agent and the autonomy unit.

In Mission Control, enter the Pi agent WebSocket URL, enter the token, and select
the `.tar.gz` file (up to 256 MiB). **Upload and install** sends it to the agent,
which runs the same installer as `deploy.sh --archive`. Restart autonomy when
ready to load the selected release. For an HTTPS-hosted GCS, configure a trusted
`wss://` endpoint in front of the agent.

## 4. Check the mesh

Plug in the USB Wi-Fi adapter. On the Pi, run:

```bash
ip -br address show bat0
```

The address ends in the Pi's number (e.g. `10.10.0.9/24` for `air-09`). Then ping
another Pi that's powered on and on the mesh (e.g. `air-06`):

```bash
ping -c 4 10.10.0.6
```

## Wi-Fi

The image has no saved Wi-Fi networks. To add one:

```bash
sudo nmcli device wifi connect "<network>" password "<password>"
```
