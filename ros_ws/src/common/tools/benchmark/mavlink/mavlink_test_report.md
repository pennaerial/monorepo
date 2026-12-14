# MAVProxy and MAVLink Router on a Raspberry Pi 5

**December 14, 2026 · air-07 · PX4 over UART · QGroundControl over bat0**

**Use the PennAiR build of MAVLink Router for QGroundControl (QGC) forwarding.**
In matched live tests, Router used **94.2% less process CPU** and **63.5 MiB less
resident memory** than MAVProxy with logging. On this lightly loaded four-core
Pi, the CPU saving amounted to **0.65 percentage points of total capacity**.
Both programs delivered every test ping. Their 95th-percentile round trips
differed by only 0.024 ms.

The live tests carried no RTK corrections. In a separate replay of December 12
flight 11, each configuration delivered **1,872 of 1,872 RTCM fragments in order**.
The results support switching for efficiency. They leave open whether a switch
reduces RTK dropouts during image collection.

## Test setup

The bench link ran from a laptop with QGC 5.1.5 over the `bat0` mesh to
`air-07` (Raspberry Pi 5 Model B), then over `/dev/pennair-mavlink`
(`/dev/ttyAMA4`) at 921,600 baud to a disarmed PX4 controller. PX4 used system
ID 1 and component ID 1. QGC used system ID 255. One forwarder owned the
physical UART at a time.

| Configuration | Software and settings |
|---|---|
| MAVProxy | MAVProxy 1.8.74, pymavlink 2.4.50, normal state and telemetry logging |
| MAVProxy without logs | Same executable and arguments, plus `--no-state` |
| Router | `pennair-mavlink-router` 4.0-1, Router revision `42529d55`, MAVLink C headers `d1beb068` |

Both MAVProxy cases used `--non-interactive --default-modules=output --heartbeat-rate=0 --nowait`.
Router used an empty configuration, disabled TCP with `-t 0`, and had one UDP
endpoint. The tests ran the forwarders individually on the live link without
starting the camera, IARC mission, ULog streaming or overlapping tracing sessions.

## Live delivery and round-trip time

A UDP relay on the laptop passed traffic between QGC and the Pi and sent its
own MAVLink `PING` requests to PX4 at about 4.7 Hz. Round trips were timed on
the laptop's monotonic clock, from UDP submission to the matching PX4 reply.
This includes both mesh and UART directions. QGC's application processing is
measured [separately](#qgc-response-time-on-the-laptop).

The first three trials ran Router, MAVProxy, then MAVProxy without logs. The
next three reversed that order. Each measured 35 seconds after 10 seconds of
warm-up (15 seconds for the first trial). Each configuration therefore has
70 measured seconds. The downlink carried 28.3–28.4 frames/s, about 1.07 kB/s
including replies. Planned switches between forwarders were excluded.

| Two trials per configuration | MAVProxy | MAVProxy without logs | Router |
|---|---:|---:|---:|
| Ping replies / requests | 332/332 | 332/332 | 332/332 |
| Median round trip | 1.645 ms | 1.478 ms | 1.344 ms |
| 95th percentile | 2.424 ms | 2.745 ms | 2.448 ms |
| 99th percentile | 19.98 ms | 23.10 ms | 14.17 ms |
| Maximum | 30.54 ms | 30.59 ms | 31.73 ms |
| Round trips over 10 ms | 7 | 8 | 4 |
| Heartbeat counts, PX4 / QGC | 70 / 70 | 70 / 70 | 70 / 70 |
| Unique attitude samples matched in QGC | 472/472 | 472/472 | 472/472 |
| Missing PX4 sequence numbers | 0 | 0 | 0 |
| Duplicate / out-of-order arrivals | 1 / 0 | 2 / 1 | 3 / 2 |

QGC's log contained all 996 probe replies and all 1,416 unique attitude
sample times seen at the relay. Sequence counts account for wraparound and
late arrivals within each trial. No PX4 heartbeat gap exceeded 1.04 seconds.
Router reduced median latency by 0.30 ms, but all three had occasional slow
replies. Two short runs per configuration give little evidence about rare
disconnects or worst-case performance.

[Individual round trips](results/rtts.csv) · [Live message counts](results/messages.csv) ·
[QGC log matches](results/qgc-check.csv) · [Pooled results](results/summary.csv)

## CPU, memory and storage

| Matched live trials | MAVProxy | MAVProxy without logs | Router |
|---|---:|---:|---:|
| Mean CPU, one core | 2.781% | 1.212% | 0.161% |
| Mean CPU, whole Pi | 0.695% | 0.303% | 0.040% |
| 95th percentile of one-second CPU, one core | 3.172% | 1.417% | 0.188% |
| Peak one-second CPU, one core | 3.400% | 1.499% | 0.205% |
| Mean resident memory | 67.05 MiB | 66.86 MiB | 3.52 MiB |
| Threads | 5 | 2 | 1 |
| Scheduler dispatches/s | 810 | 187 | 85 |
| Runnable wait across threads per second | 1.19 ms | 0.61 ms | 0.28 ms |
| Storage writes charged to process | 4.0 KiB/s | 0 | 0 |
| Whole Pi busy, all tasks | 0.91% | 0.55% | 0.26% |

Disabling MAVProxy state logging saved 56.4% of its CPU and left memory use
almost unchanged. Router also used 86.7% less CPU than MAVProxy without logs.
The Pi reached 54 °C in the live trials and reported no throttling flags at
trial boundaries.

One-core CPU is the sum of the forwarder's per-thread Linux scheduler runtime
deltas divided by elapsed time, expressed as a percentage. Dividing by four
gives the process share of the whole Pi. User and system CPU ticks agreed
within 0.03 percentage points of one core per trial. Resident memory includes
shared pages. Linux storage accounting includes buffering and block rounding.
Latency percentiles pool individual requests across both trials.

[Per-trial measurements](results/trials.csv) · [One-second CPU and I/O samples](results/seconds.csv)

### Direct QGC check

To check whether the relay and extra probes changed the conclusion, each
main forwarder also sent directly to QGC at `10.10.0.254:14550`. These checks
used a five-second warm-up and 25 seconds of CPU measurement with no added
probes. QGC answered three PX4-originated pings during each 30-second check.

| Direct connection | One core | Whole Pi | Mean resident memory |
|---|---:|---:|---:|
| MAVProxy | 2.259% | 0.565% | 67.06 MiB |
| Router | 0.115% | 0.029% | 3.52 MiB |

The CPU advantage persisted. The open QGC log ended about 1.6 seconds before
the last direct check finished, so the [direct results](results/direct.csv)
should not be used for a frame-loss comparison.

## QGC response time on the laptop

PX4 also sent its own `PING` about every ten seconds. For these requests, the
relay timed the interval from arrival on the laptop until QGC's reply reached
the relay, before the return trip over the mesh. This measures local socket
scheduling and QGC processing together.

All **28 requests** across the six trials, including warm-up, received replies.
The median was **219 ms**, the maximum was **969 ms**, and 20 took over 100 ms.
**27 of 28 replies occurred within 34 ms of a QGC heartbeat**. This suggests
periodic processing on the laptop. A reply to a request 34.973 seconds into
trial 1 arrived 48.5 ms later, just outside the measurement window. That
explains the apparent one-reply deficit in the MAVProxy summary.

The [local response times](results/qgc-replies.csv) do not establish how QGC
schedules RTCM traffic. No live `GPS_RTCM_DATA` messages appeared in these
timed windows. The next check is to timestamp live base input and outgoing
QGC correction fragments together.

## Flight 11 correction replay

The second experiment isolated forwarding on the Pi. It replayed 104.11 seconds
of QGC traffic from December 12, 2026, starting at 18:45:14.485 UTC, at recorded
speed. Each configuration had a private loopback UDP endpoint and virtual UART.
All three ran concurrently with the same input twice, reversing startup order
on the second pass. The physical flight controller and QGC were outside the
replay path.

Each pass sent 1,052 frames toward the virtual aircraft, including 104 bursts
of nine RTCM fragments, and 6,659 frames toward the ground station. All
recorded upstream frames arrived. Every configuration preserved the bytes
and order of all **936 fragments per pass**. The two passes repeated the same
input, so they represent 104 distinct correction bursts.

| Per-pass results | MAVProxy | MAVProxy without logs | Router |
|---|---:|---:|---:|
| CPU, one core | 4.283–4.341% | 1.811–1.821% | 0.268–0.278% |
| CPU, whole Pi | 1.071–1.085% | 0.453–0.455% | 0.067–0.070% |
| Median fragment delay | 0.340–0.348 ms | 0.252–0.266 ms | 0.099–0.116 ms |
| 95th percentile | 1.145–1.157 ms | 0.553–0.561 ms | 0.334–0.436 ms |
| 99th percentile | 1.566–1.783 ms | 0.693–0.715 ms | 0.552–0.582 ms |
| Slowest fragment across both passes | 2.345 ms | 1.368 ms | 1.037 ms |
| Downlink frames forwarded per pass | 6,659 | 6,659 | 6,647 |
| Additional upstream frames per pass | 7 | 7 | 0 |

Ranges show the two runs. Replay CPU uses process user and system time over
104.36 seconds, including a 250 ms drain period. Fragment delay runs from UDP
submission to observation of the full frame on the virtual UART and includes
test harness scheduling. It excludes Wi-Fi, physical serialization, PX4
processing and GNSS receiver acceptance.

**Why the PX4 queue still matters.** Across the six runs, the median span
from first to ninth fragment at the output was 43.93–43.98 ms. The December 12
PX4 build (`bb41e534`) had eight `gps_inject_data` slots and a GPS driver read
timeout of up to 50 ms. If nine fragments arrive before the driver drains
the queue, the oldest unread fragment can be overwritten. Router reduced
forwarding delay while preserving that burst pattern. These tests cannot
attribute the December 12 GNSS outages to the forwarder.

[Pi replay results](results/replay.csv) · [Counts by direction and message ID](results/message-check.csv)

### Message compatibility

- **Router filtered 12 downlink frames per pass.** All were `COMMAND_LONG`
  (ID 76) from system 1 to system 1, component 0. QGC was system 255. This
  is consistent with destination filtering. The recorded ground-to-air input
  contained only heartbeats, pings and RTCM fragments, so the replay did not
  test command acknowledgements.
- **The installed Router passed all 102 `OPEN_DRONE_ID_SYSTEM` frames per
  pass.** An earlier desktop Router build with headers `92b1a434` rejected all
  102 because the expected CRC extra byte differed from PX4's (150 versus
  77). Rebuilding with matching definitions restored all 102 on the desktop.
  The Pi test confirms the fix in the PennAiR package.
- **Both MAVProxy modes generated seven `REQUEST_DATA_STREAM` frames** (ID 66)
  per pass even with their own heartbeat disabled. Router generated none.
  Check the expected PX4 stream rates when migrating a deployment.

[Desktop comparison runs](results/desktop-replay.csv) · [Desktop message checks](results/desktop-messages.csv)

## Deployment implications

The [hardware launch](../../../uav/launch/uav_hardware.launch.py) enables
QGC forwarding with `mavlink:=true`. The separate `ulog:=true` option adds a
local endpoint for ULog collection. Both default to false on this branch.
If the team needs MAVProxy's telemetry logs, arrange equivalent recording
before switching. A PX4 ULog and a MAVLink telemetry log capture different
data. This comparison did not validate simultaneous ULog streaming.

Repeat the comparison under image collection and recording load with a live
base. Match telemetry rates and compare correction timing at QGC, the Pi UART,
PX4's injection queue and the receiver. The lightly loaded Pi 5 measurements
cannot predict CPU cost on the Pi 4B during the December missions.

The linked CSVs use `standard` for MAVProxy with logs, `nolog` for
`--no-state` and `router` for MAVLink Router. Live trial IDs 0–5 follow
execution order. In the replay data, `up` runs toward the aircraft and
`down` toward the laptop. The `exact_order` field checks RTCM fragments,
while `up_exact_order` compares the entire stream including generated messages.
