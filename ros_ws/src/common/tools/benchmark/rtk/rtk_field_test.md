# RTK ground test with USB Wi-Fi and measured movements

On November 18, 2026, the team tested a u-blox ZED-F9P (mounted on fully integrated QAV drone with powered pi 4b) outdoors receiving RTK corrections from a base station via 915 mhz telemetry radio. We wanted to test how precise our RTK setup was and if the GPS signal would be affected by our 2.4ghz wifi adapter. The receiver held RTK fixed during all three one-minute stationary trials, including both active Wi-Fi configurations (usb 2.0 vs usb 3.0). It resolved horizontal moves as small as 20 cm. A separate five-minute recording captured a brief loss of fix.

## Stationary position with and without Wi-Fi

The drone stayed still while the Raspberry Pi ran with its ALFA AWUS036ACM adapter unplugged, then with the adapter transferring data over USB 2.0 and USB 3.0. The laptop was about 10 m away. A fourth, longer stationary run checked fix continuity.

| PX4 run | Wi-Fi condition | GNSS duration (s) | Horizontal spread, p95 (cm) | RTK-fixed samples | TCP received (Mbps) | Longest TCP stall (s) |
|---|---|---:|---:|---:|---:|---:|
| 0 | Adapter unplugged | 70.9 | 1.05 | 100% | — | — |
| 1 | USB 2.0, active | 65.8 | 1.10 | 100% | 3.35 | ~8 |
| 2 | USB 3.0, active | 64.2 | 1.58 | 100% | 12.5 | ~6 |
| 9 | Wi-Fi condition unrecorded | 325.5 | 1.43 | 99.8% | — | — |

Horizontal spread is the radius around each run’s median position containing 95% of its fixes. TCP throughput is the receiver’s average across four simultaneous `iperf3` streams from Pi to laptop over the mesh. Each transfer lasted about 70 s. A stall counts consecutive one-second intervals with zero aggregate TCP throughput.

USB 3.0 had the largest spread, 0.53 cm above the unplugged baseline. Each configuration was tested once and the two transfers delivered different loads, so the spread difference cannot be attributed to USB mode alone. In run 9, four consecutive samples reported no fix (about 0.8 s) before RTK fixed returned. The cause is unknown.

## Displacement against a tape measure

The team moved the receiver between two resting positions. Each GNSS estimate compares the median position over the first and last 10 s of the run. Horizontal distance combines east and north displacement. The vertical test uses the change in GNSS altitude.

| PX4 run | Movement | Tape (cm) | GNSS (cm) | GNSS minus tape (cm) |
|---|---|---:|---:|---:|
| 7 | Horizontal | 20 | 22.0 | +2.0 |
| 3 | Horizontal | 50 | 50.1 | +0.1 |
| 4 | Horizontal | 100 | 99.9 | −0.1 |
| 5 | Horizontal | 300 | 299.8 | −0.2 |
| 8 | Vertical, upward | 74 | 71.2 | −2.8 |

All four horizontal runs stayed RTK fixed. The largest horizontal difference occurred on the shortest move. The vertical run began with 29.4 s of RTK float and ended fixed, so its endpoints had different fix quality. The tape distances were approximate and each move was tested once. Absolute position accuracy would require a surveyed reference.

**Data sources.** Run numbers correspond to the ten PX4 files named `log_<run>_2026-11-18-*.ulg`. Positions and fix states come from `vehicle_gps_position`, the selected GNSS solution, sampled at about 5 Hz. Run 6 was excluded because its reference movement was unrecorded. Network results come from the outdoor USB 2.0 and USB 3.0 `iperf3` captures.
