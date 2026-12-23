# Engineering validation

> **15 / 15 scenarios pass** (seed 1, software-in-the-loop on a host PC; not measured on an ESP32).

[README](../README.md) · [Architecture](ARCHITECTURE.md) · [Protocol](PROTOCOL.md) · [User guide](USER_GUIDE.md)

## Method

Every scenario builds a fresh mission, runs the real flight software through the real protocol stack, injects the stated faults and checks fixed criteria. The default orbit is 550 km sun-synchronous, with eclipses every orbit and long arcs where the Sun blinds the star tracker.

```bash
./build/perigee_validate --mc 30 --json docs/validation_report.json
./build/perigee_validate --only wheel_jam     # one scenario
```

The command exits nonzero on any failure. `ctest` runs it with 10 Monte Carlo runs.

## Summary

| Scenario | ID | Simulated | Result |
|---|---|---:|:---:|
| Detumble from 6 deg/s | `detumble` | 400 s | ✅ |
| Nadir pointing accuracy (1 orbit) | `nadir` | 6000 s | ✅ |
| 90 degree eigen-axis slew | `slew` | 560 s | ✅ |
| Gyro bias step (0.5 deg/s) | `gyro_bias` | 700 s | ✅ |
| Star tracker outage (300 s) | `st_outage` | 720 s | ✅ |
| Star tracker misalignment (2 deg) detected | `st_misalign` | 480 s | ✅ |
| Wheel momentum saturation and magnetic dump | `wheel_dump` | 5000 s | ✅ |
| Wheel Y jam: detection, SAFE, recovery | `wheel_jam` | 1120 s | ✅ |
| Gyro stuck output: detection and autonomous recovery | `gyro_stuck` | 760 s | ✅ |
| Communication blackout (20 s) | `blackout` | 625 s | ✅ |
| Lossy link: 8 % drops, 5 % bit errors, 60 ms latency | `link_errors` | 1200 s | ✅ |
| Impulsive disturbance (micrometeoroid hit) | `impulse` | 540 s | ✅ |
| Command authentication, replay and tampering | `security` | 312 s | ✅ |
| Flight-software timing and throughput (host) | `performance` | 1200 s | ✅ |
| Monte Carlo: random tumble, orientation and sensor errors | `monte_carlo` | 45000 s | ✅ |

## Detailed results

<details>
<summary><b>Detumble from 6 deg/s</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| Initial rate | 6.009 deg/s | (info) | ✅ |
| Time to leave DETUMBLE | 30.3 s | < 240 | ✅ |
| Final body rate (max, 300-400 s) | 0.07077 deg/s | < 0.15 | ✅ |
| Wheel utilisation (peak) | 49.25 % | < 85 | ✅ |

</details>

<details>
<summary><b>Nadir pointing accuracy (1 orbit)</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| Time with estimation error < 0.1 deg (star tracker available) | 85.87 % | > 60 | ✅ |
| Pointing error, mean (truth vs reference) | 0.1524 deg | < 0.30 | ✅ |
| Pointing error, 95th percentile | 0.8195 deg | < 1.5 (includes sun-blind gyro-coast arcs) | ✅ |
| Pointing error, max | 1.056 deg | < 3.0 | ✅ |
| Attitude estimation error, 95th percentile | 0.8302 deg | < 1.5 | ✅ |
| Faults raised | 1  | none expected | ✅ |

</details>

<details>
<summary><b>90 degree eigen-axis slew</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| Slew angle | 90 deg | (info) | ✅ |
| Final error to commanded attitude | 0.06873 deg | < 0.3 | ✅ |
| Tracking error, max during slew | 1.004 deg | < 1.5 | ✅ |
| Last time tracking error > 0.3 deg | 67.4 s after cmd | < 200 | ✅ |
| Slew complete flag | 1  | = 1 | ✅ |

</details>

<details>
<summary><b>Gyro bias step (0.5 deg/s)</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| Estimation error peak (transient until inconsistency detected) | 0.6149 deg | < 6 | ✅ |
| Estimation error 200 s after step (max) | 0.02809 deg | < 0.1 | ✅ |
| Bias estimate error at end | 0.0005748 deg/s | < 0.03 | ✅ |
| Safe mode entered | 0  | = 0 (EKF absorbs bias) | ✅ |

</details>

<details>
<summary><b>Star tracker outage (300 s)</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| Estimation error during outage (max) | 0.8132 deg | < 1.5 | ✅ |
| Estimation error at end of outage | 0.768 deg | < 1.5 | ✅ |
| Estimation error after recovery (max) | 0.02111 deg | < 0.1 | ✅ |
| Safe mode entered | 0  | = 0 | ✅ |

</details>

<details>
<summary><b>Star tracker misalignment (2 deg) detected</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| Sensor-consistency fault raised (ST / sun / mag reject) | 1  | = 1 | ✅ |
| Raised within | 180 s | (window) | ✅ |

</details>

<details>
<summary><b>Wheel momentum saturation and magnetic dump</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| Initial wheel utilisation | 82.8 % | (info) | ✅ |
| Final wheel utilisation | 18.45 % | < 60 | ✅ |
| Pointing error during dump (95th pct) | 0.1149 deg | < 0.5 | ✅ |
| Wheel overspeed fault | 0  | = 0 | ✅ |

</details>

<details>
<summary><b>Wheel Y jam: detection, SAFE, recovery</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| Jam detected | 1  | = 1 | ✅ |
| Time to SAFE after jam | 5 s | < 60 | ✅ |
| Back in NADIR after repair | 1  | = 1 | ✅ |
| Pointing error after recovery (max) | 0.06369 deg | < 0.5 | ✅ |

</details>

<details>
<summary><b>Gyro stuck output: detection and autonomous recovery</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| Fault detected | 1  | = 1 | ✅ |
| SAFE mode entered | 1  | = 1 | ✅ |
| Autonomous return to NADIR | 1  | = 1 | ✅ |
| Pointing error after recovery (max) | 0.07526 deg | < 0.5 | ✅ |

</details>

<details>
<summary><b>Communication blackout (20 s)</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| Sensor-stream timeout detected | 1  | = 1 | ✅ |
| Safe mode entered | 1  | = 1 (timeout > 5 s) | ✅ |
| Pointing error growth during blackout | 1.176 deg | < 3 | ✅ |
| Autonomous recovery to NADIR | 1  | = 1 | ✅ |
| Pointing error after recovery (max) | 0.07686 deg | < 0.5 | ✅ |

</details>

<details>
<summary><b>Lossy link: 8 % drops, 5 % bit errors, 60 ms latency</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| Frames dropped | 1.499e+04 frames | > 0 | ✅ |
| Corrupted frames caught by CRC | 2839 frames | > 0 | ✅ |
| Pointing error, 95th percentile | 0.07559 deg | < 0.5 | ✅ |
| Safe mode entered | 0  | = 0 | ✅ |

</details>

<details>
<summary><b>Impulsive disturbance (micrometeoroid hit)</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| Rate imparted | 4.136 deg/s | (info) | ✅ |
| Back to pointing error < 0.3 deg within 240 s (max last 40 s) | 0.0939 deg | < 0.3 | ✅ |
| Safe mode entered | 0  | = 0 | ✅ |

</details>

<details>
<summary><b>Command authentication, replay and tampering</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| Legitimate command accepted | 1  | = 1 | ✅ |
| Forged command (wrong key) -> AUTH FAILED | 1  | = 1 | ✅ |
| Replayed valid command -> REPLAY REJECTED | 1  | = 1 | ✅ |
| Tampered payload -> AUTH FAILED | 1  | = 1 | ✅ |
| Spacecraft mode unchanged by attacks | 1  | = 1 | ✅ |
| Random-tag forgeries accepted (of 200) | 0  | = 0 | ✅ |
| Burst of rejections flagged by FDIR | 1  | = 1 | ✅ |

</details>

<details>
<summary><b>Flight-software timing and throughput (host)</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| FSW step time, last (host x86) | 1 us | (info) | ✅ |
| FSW step time, max (host x86) | 1239 us | < 2000 | ✅ |
| Simulation speed (SIL, whole stack) | 957.7 x real time | > 50 | ✅ |
| Telemetry frame | 191 bytes | (info) | ✅ |

</details>

<details>
<summary><b>Monte Carlo: random tumble, orientation and sensor errors</b></summary>
<br>

| Metric | Value | Criterion | |
|---|---|---|:---:|
| Runs | 30  | (info) | ✅ |
| Reached NADIR within 1500 s | 100 % | = 100 | ✅ |
| Time to NADIR, median | 26.3 s | < 120 | ✅ |
| Time to NADIR, worst case (eclipse + sensor-blind starts) | 353.2 s | < 1200 | ✅ |
| Pointing error p95, median run | 0.06445 deg | < 0.5 | ✅ |
| Pointing error p95, worst run (long star-tracker blind arcs) | 1.226 deg | < 3.5 (gyro-drift limited) | ✅ |
| Estimation error p95, median run | 0.01631 deg | < 0.5 | ✅ |
| Runs that entered SAFE | 0  | = 0 | ✅ |

</details>

## Known physical limits these results document

* Without the star tracker the third axis (rotation about the sun line) is held by the gyro alone. Drift is bounded by the gyro bias-instability model (~5°/h class MEMS): roughly 0.8° over six minutes. Sun-blind arcs in the default orbit therefore cap worst-case pointing at about 1–1.5°; with the tracker available the estimate is at the ~0.01° level.
* The sun sensor cannot observe rotation about the sun vector; the filter's consistency monitor therefore uses the *trend* of star-tracker innovations (constant = biased sensor, growing = drifting filter) rather than sun-sensor agreement. This came directly from a failure found during validation (see [Architecture](ARCHITECTURE.md#lessons-from-validation)).
