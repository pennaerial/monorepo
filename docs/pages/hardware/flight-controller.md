# Flight Controller and Pi

This guide covers the **Raspberry Pi 4B, Compute Module 4 (CM4) and Pi 5**. Our
[CM4 base board](https://www.waveshare.com/wiki/CM4-NANO-B) exposes the same
**40-pin GPIO layout as the Pi 4B**, and so does the Pi 5, so the wiring below
applies to all three.

Both setups use two UART connections to the flight controller. Use your flight
controller's pinout to find TX, RX, and ground on two separate serial ports.

## Connections

MicroXRCEAgent connects the flight controller to ROS 2 on the Pi. MAVLink Router
forwards telemetry to QGC over Wi-Fi and carries commands and RTK corrections
back to PX4. It can also pass flight logs to a logger on the Pi.

| Connection | Pi device in our Ubuntu 24.04 setup | Pi process | Launch baud rate |
| --- | --- | --- | --- |
| ROS 2 messages over XRCE-DDS | UART0: `/dev/ttyAMA0` | `MicroXRCEAgent` | 921600 |
| MAVLink for QGC and optional ULog collection | Pi 4/CM4: UART5, `/dev/ttyAMA5`. Pi 5/CM5: UART4, `/dev/ttyAMA4` | `mavlink-routerd` | 921600 |

Both ends of each UART must use the same baud rate and protocol.

## Flight controller settings

Set these in QGC, then reboot the flight controller. `TELx` is the port each
connection is wired to, e.g. on an ARK FPV the TELEM connector is TELEM1 and the VTX
connector is TELEM2.

| Parameter | Value | Why |
| --- | --- | --- |
| `UXRCE_DDS_CFG` | the DDS port, e.g. `TELEM 2` | runs the DDS client on that port |
| `MAV_0_CONFIG` | the MAVLink port, e.g. `TELEM 1` | runs MAVLink on that port |
| `SER_TELx_BAUD` for both ports | 921600 | PX4's default is 57600, and the Pi uses 921600 |
| `MAV_0_RATE` | 0 | PX4 picks the rate from the baud. The default, 1200 B/s, is too slow for log streaming |

The launch skips the PX4 parameter check by default. Use `check_dds:=true` to set
`UXRCE_DDS_DOM_ID` and `MAV_SYS_ID` to the Pi number (e.g. `6` on `air-06`).
`UXRCE_DDS_NS_IDX` also uses the Pi number unless you override it with `ns_id`.
The check reboots PX4 if needed and verifies the system ID in its heartbeat.

## Pi pin connections

**Physical pin numbers are positions on the header, not GPIO numbers.**
For example, physical pin 32 is GPIO12.

```{figure} ../../_static/raspberry-pi-40-pin-pinout.png
:alt: 40-pin GPIO layout shared by the Pi 4B and our CM4 base board, showing physical pin numbers, GPIO labels, power, and ground.
:width: 100%

40-pin GPIO layout used by the Pi 4B and our CM4 base board. Image: [Raspberry Pi](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#gpio), [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/).
```

| Connection | Pi physical pin | Pi signal | Connect to flight controller |
| --- | --- | --- | --- |
| XRCE-DDS | **8** | GPIO14 / UART0 TX | RX on the XRCE-DDS port |
| XRCE-DDS | **10** | GPIO15 / UART0 RX | TX on the XRCE-DDS port |
| XRCE-DDS | **9** | Ground | Ground |
| MAVLink | **32** | GPIO12 / UART5 TX (UART4 on a Pi 5) | RX on the MAVLink port |
| MAVLink | **33** | GPIO13 / UART5 RX (UART4 on a Pi 5) | TX on the MAVLink port |
| MAVLink | **34** | Ground | Ground |

The image labels GPIO12/13 as PWM. In our setup, enabling UART5 uses these
pins for serial TX/RX, as shown in the table.

For each UART, cross **TX to RX**, connect a common ground, and use **3.3 V
signals**. Leave the flight controller's UART power and CTS/RTS pins unconnected.

`/dev/ttyAMA0` and `/dev/ttyAMA5` are Linux device names for the Pi's UARTs, not
names assigned to the attached flight controller.

## Power

Power the Pi from the **LiPo battery through a 5 V step-down regulator**:

- Regulator **+5 V output → Pi physical pin 4**.
- Regulator **ground output → Pi physical pin 6**.

Check the regulator's output voltage and polarity before connecting it. Never
connect the LiPo directly to the Pi.

## Enabling the UARTs

Our image enables both UARTs in `/boot/firmware/config.txt`, with a section for
each Pi model:

```ini
[pi4]
enable_uart=1
dtoverlay=disable-bt
dtoverlay=uart5

[pi5]
dtoverlay=uart0-pi5
dtoverlay=uart4-pi5
```

A `dtoverlay` line turns on optional hardware when the Pi boots. On a Pi 4,
`disable-bt` frees UART0 from Bluetooth, and `uart5` turns on UART5 on GPIO12/13
(physical pins 32/33). The Pi 5 has different UARTs on the same pins: UART0 on
GPIO14/15 and UART4 on GPIO12/13. The image's udev rules select the right UART
for each model through `/dev/pennair-dds` and `/dev/pennair-mavlink`. See the
[Raspberry Pi overlay reference](https://github.com/raspberrypi/linux/blob/rpi-6.6.y/arch/arm/boot/dts/overlays/README).

A Pi set up before the image had these lines needs them added by hand, followed
by a reboot. To check:

```bash
ls -l /dev/pennair-dds /dev/pennair-mavlink
```

Expect `ttyAMA0` for DDS, plus `ttyAMA5` on a Pi 4/CM4 or `ttyAMA4` on a Pi 5/CM5
for MAVLink. With the hardware launch running, check for telemetry in QGC
and confirm QGC can read parameters from PX4 to verify both directions.
