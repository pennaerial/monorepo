# Wi-Fi field tests: frequency, height and range

**Laptop ↔ Raspberry Pi 5 · ALFA AWUS036ACM adapters · 802.11s + batman-adv**  

## Experiment overview

- **Frequency and height at 20 m (Experiment 1):** Compared floor/raised placement at each end on 2.4 and 5 GHz to test whether greater ground clearance and a change of band improve throughput and delivery.
- **Static 5 GHz range (Experiment 2):** Tested the elevated direct link at six distances from 18.3 to 109.7 m to test whether it sustains 5 Mbps delivery and low latency at and beyond the approximately 300 ft target.
- **Walking near 300 ft (Experiment 2):** Ran two completed walking trials to test whether movement disrupts 5 Mbps laptop → Pi delivery or produces large latency increases.
- **Tilting near 310 ft (Experiment 2):** Ran two completed tilting trials to test whether changing antenna orientation disrupts delivery or increases latency under the same UDP load.

## Main findings

- **At 20 m, 5 GHz delivered higher TCP throughput in every height configuration.** Both raised achieved 109 Mbps laptop → Pi and 107 Mbps Pi → laptop, versus 6.71 and 10.38 Mbps on 2.4 GHz. The tested 2.4 GHz channel was substantially busier, so this does not isolate frequency alone.
- **Raising the laptop helped most clearly when the Pi was already raised.** On 5 GHz, throughput increased from 77.4 to 109 Mbps toward the Pi (**+41%**) and from 77.2 to 107 Mbps toward the laptop (**+39%**).
- **The elevated 5 GHz link worked beyond the approximately 300 ft target in these tests.** At 91–110 m, TCP measured 43.8–60.3 Mbps across runs and directions. All completed static 5 Mbps UDP tests reported zero lost datagrams. Relay handover, lighter radios and actual telemetry/RTK operation remain untested.

## Experiment 1 — Frequency and height at 20 m

The laptop and Pi were 20 m apart on a concrete driveway, each with an ALFA adapter. The Pi used a 5 V, 3 A battery pack. Four configurations crossed floor placement with raised supports: **1.0 m for the laptop and 1.25 m for the Pi**. These are support heights, not antenna-center heights.

The channels were **2437 MHz (2.4 GHz)** and **5825 MHz (5 GHz)**, both **20 MHz wide**. The Pi reported transmit-power settings of 22 and 20 dBm, respectively. There were two valid runs per height on 2.4 GHz and one per height on 5 GHz. The first 2.4 GHz both-floor run was invalid and excluded.

Each run included a 10 s baseline, then 30 s each of TCP and 5 Mbps UDP in both directions, sequentially with pauses. Ping ran throughout; the Pi logged signal approximately once per second.

![TCP throughput in both directions and Pi received signal for the four height configurations at 20 m.](figures/01_height_and_band.png)

*Figure 1. Points show mean run values; whiskers span repeats, not confidence intervals. Signal values summarize each run’s median. Laptop-side received signal was not available for this experiment.*

**What this supports.** Both raised gave the highest TCP throughput on each band. Raising the laptop with the Pi already raised also improved the 2.4 GHz averages: 4.07 → 6.71 Mbps toward the Pi and 7.08 → 10.38 Mbps toward the laptop. With the Pi on the floor, the laptop-height benefit was less consistent on 2.4 GHz: reverse TCP averaged only 4.25 → 4.39 Mbps.

**What limits the comparison.** The Pi sensed a substantially busier channel before iperf started: **55.5–71.2% busy on 2.4 GHz versus 0.72–0.99% on 5 GHz** (Figure 2). Bands were tested at different times, on one channel each. This supports choosing 5 GHz for the observed conditions, but cannot isolate the effect of frequency from channel occupancy. Repeatability remains uncertain with so few runs.

![Pi channel-busy timeline for the eight valid 2.4 GHz runs and four 5 GHz runs, with a shared color scale from 0 to 100 percent.](figures/channel_busy_timeline.png)

*Figure 2. Color shows 100 × the change in channel-busy time divided by the change in active time between adjacent Pi surveys. The right column summarizes the initial 10 s baseline; it includes ping and mesh traffic. Later intervals include the benchmark traffic itself. Busy airtime measures channel occupancy, not noise power or SNR, and does not identify the source of the occupied airtime.*

All eight 5 GHz UDP transfers reported zero loss. On 2.4 GHz, Pi → laptop UDP loss was 10.4–53.9% with both on the floor versus 0.05–1.54% with both raised. The opposite-direction 2.4 GHz UDP logs had inconsistent datagram counts and many out-of-order reports, alongside duplicate ping replies; those results are not used as clean evidence of delivered throughput.

## Experiment 2 — Elevated 5 GHz range and motion

Both the pi and the laptop were **1.0 m high and facing each other**. The radios used 5825 MHz, 20 MHz width and reported 20 dBm transmit-power settings at both ends. This was a **direct two-node link**, with no intermediate relay.

### Static range

Ten complete static runs covered the distances below. The separately labeled “20 yards” and “20 m” runs remain distinct; longer distances each had two runs. Each run tested TCP for 30 s per direction and 5 Mbps UDP for 60 s per direction, sequentially, followed by recovery logging. Both receivers logged signal strength.

![Receiver TCP throughput and received signal at both ends across the six recorded distances.](figures/02_5ghz_range.png)

*Figure 3. Points show means of receiver TCP run averages or run-median RSSI values. Whiskers span the two repeats where available. These are discrete measurements, not a fitted range prediction.*

At **91.4 m (300 ft)**, mean TCP throughput was **47.1 Mbps toward the Pi and 45.4 Mbps toward the laptop**, with run-median signal around **−66 to −67 dBm** at the two receivers. At **109.7 m (360 ft)**, means were **57.9 and 54.1 Mbps**, with signal **−67 to −68 dBm**. Throughput did not decrease monotonically with distance. The farthest test is not a measured maximum range.

Across 20 static UDP transfers, receivers reported **0 lost / 625,033 datagrams**. Per-transfer 95th-percentile ping round-trip time was **1.19–2.08 ms under 5 Mbps UDP**, versus **36–88 ms during saturated TCP**; these are not maximum delays. Whole-run ping missed 12 of 9,851 replies, so zero reported UDP loss does not mean every packet or Wi-Fi transmission succeeded.

### Walking and tilting

Four additional completed runs tested motion near the target distance:

| Action | Repeats | UDP laptop → Pi | Ping RTT p95 during action | Largest observed RTT during action |
|---|---:|---:|---:|---:|
| Walking near 300 ft | 2 | 5 Mbps; 0 reported loss | 1.77–1.86 ms | 44.4 ms |
| Tilting near 310 ft | 2 | 5 Mbps; 0 reported loss | 1.59–1.80 ms | 23.4 ms |

UDP ran for approximately 125 s, including a 60 s action window. Loss covers the full transfer; latency covers the action window. Only laptop → Pi traffic was tested; trajectories and tilt angles were not measured.

## Signal strength and noise

RSSI is the driver’s `iw station` **received signal** reading, not transmit power or SNR. Less-negative dBm means stronger signal. Both receivers matter.

**No noise-floor measurements were recorded, so SNR cannot be calculated.** SNR in dB = signal in dBm − noise in dBm. Channel-busy percentage measures occupied airtime, not noise power; RSSI is not “noise-subtracted.” RSSI alone also cannot predict performance: raising the laptop with the Pi raised improved 5 GHz TCP even though Pi median RSSI changed from −54 to −55 dBm.

## Decisions and next tests

5ghz RTK seems to be more than adequate for reliable data sending at range. During past flight tests on 2.4ghz, we were experiencing drops, which I assume came from the 2.4ghz channel being crowded. If 5ghz isn't crowded, then it should be reliable enough to use for the real competition. In addition, there are many more channels that we can switch to within 5ghz compared to the 3 channels that are available for 2.4ghz.

Some thoughts for future testing. Currently we are using the 20dbm alfa adapters with 5dbi antennas. To reduce weight, I propose that we use the sparkfun 14dbm wifi adapter with the same MT chip as the alfa because it is lightweight and has ufl connectors that we can use to connect to 6dbi strip antennas for lightweight wifi. This would result in the wifi setup being a bit weaker (20db < 25db) but my idea is that we can have a very strong wifi adapter connected to the GCS phone, which can ensure a strong connection with the base station and act as a midpoint relay to the drone wifi adapters if connection is a bit spotty.

## Notes

Ping statistics count the first reply to each sequence number; RTT is round-trip delay, not one-way application latency.
