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

| Hostname | Mesh IP | Ethernet IP | USB-C IP | Pi Version |
| --- | --- | --- | --- | --- |
| `air-04` | `10.10.0.4` | `192.168.50.4` | `192.168.51.4` | cm4 |
| `air-05` | `10.10.0.5` | `192.168.50.5` | `192.168.51.5` | --- |
| `air-06` | `10.10.0.6` | `192.168.50.6` | `192.168.51.6` | --- |
| `air-07` | `10.10.0.7` | `192.168.50.7` | `192.168.51.7` | pi5 |
| `air-08` | `10.10.0.8` | `192.168.50.8` | `192.168.51.8` | --- |
| `air-09` | `10.10.0.9` | `192.168.50.9` | `192.168.51.9` | cm5 |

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

Insert the card, connect Ethernet, and power on the Pi. After [SSH setup](ethernet.md#ssh-setup),
connect using your Pi's name.

```bash
ssh penn@air-09.local
```

Once you see the Pi's shell prompt, run `exit` to return to your laptop before pushing code.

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

## Wi-Fi on the Pi

For internet access, run this on the Pi with your Wi-Fi network name.
NetworkManager prompts for the password.

```bash
sudo nmcli --ask device wifi connect "<network>"
```

## Test a mission on the Pi in simulation

`hitl:=<pi>` runs PX4 and Gazebo on your laptop, and `uav_mission` and
`MicroXRCEAgent` on the Pi. It uses the aliases from `pennair ssh-config`. PX4
reaches the Pi over the network, so a flight controller wired to the Pi isn't used.

```bash
pennair push 9usb --no-restart  # the Pi runs the code from its last push
ros2 launch uav uav_sitl.launch.py mission:=basic hitl:=9usb
```

The mission file comes from your laptop, but its modes must be installed on the Pi.
Camera images aren't sent to the Pi.

To check that the Pi arms, takes off, and lands, run this from the monorepo root:

```bash
HITL_PI=9usb launch_test ros_ws/src/common/uav/test/sim_test_basic_quad.py
```
