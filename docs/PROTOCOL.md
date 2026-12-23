# Telemetry and command protocol

> Binary, allocation-free and identical on both ends.

[README](../README.md) · [Architecture](ARCHITECTURE.md) · [Validation](VALIDATION.md) · [User guide](USER_GUIDE.md)

**Contents:** [Framing](#framing) · [Messages](#messages) · [Authentication](#command-authentication) · [Commands](#commands)

Shared by the laptop (simulator + ground station) and the flight computer (ESP32 or the in-process twin).
Implementation: `src/core/protocol.h` (allocation-free, identical on both ends).

## Framing

```
frame  = 0x00 | COBS( type:u8 | len:u8 | payload[len] | crc16:u16le ) | 0x00
crc16  = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over type, len and payload
```

* COBS guarantees that 0x00 never appears inside a frame, so `0x00` is an unambiguous delimiter.
* The **leading** delimiter flushes line noise: the ESP32 boot ROM prints at 115200 baud on the same UART and
  must not corrupt the first frame. (Tested: `tests/test_hil_pty.cpp` injects boot-ROM text.)
* A corrupt frame is counted and dropped; the parser resynchronises on the next delimiter. All 1-bit errors
  are detected (exhaustively tested in `tests/test_core.cpp`).
* All multi-byte values are little-endian; floats are IEEE-754 binary32 (the epoch is a double).

## Messages

```mermaid
sequenceDiagram
  participant L as Laptop
  participant F as Flight computer
  L->>F: SENSOR
  F->>L: ACTUATOR
  F->>L: TELEMETRY / EVENT
  L->>F: COMMAND
  F->>L: ACK
```

| type | name | direction | rate | payload |
|---|---|---|---|---|
| 1 | SENSOR | laptop → FC | 50 Hz | seq, t_ms, UTC Julian date (f64), gyro[3] rad/s, magnetometer[3] µT, sun[3] unit, flags, star-tracker quaternion[4], wheel speeds[3] rad/s, GPS position[3] m and velocity[3] m/s (ECI). 105 bytes |
| 2 | ACTUATOR | FC → laptop | reply to each SENSOR | seq (echo, gives round-trip latency), step time µs, wheel torque[3] N·m, magnetorquer dipole[3] A·m², mode, flags |
| 3 | TELEMETRY | FC → ground | 10 Hz (sim time) | mode, controller, flags, fault bitmaps (active + latched), estimated attitude/rate/bias, reference, errors, wheel state, EKF σ and innovations, loop time, CPU, heap, command/link counters. 188 bytes |
| 4 | COMMAND | ground → FC | on demand | counter u32, id u8, len u8, payload ≤24 B, tag[8] |
| 5 | ACK | FC → ground | per command | counter, id, result |
| 6 | EVENT | FC → ground | on occurrence | t_ms, severity, code, arg, value |

Sensor flags mark *fresh, valid* samples: sun, magnetometer 10 Hz, star tracker 5 Hz (invalid when sun/Earth is in
its field of view or the body rate exceeds 2°/s), GPS 1 Hz, gyro and wheel tachometers every frame.

Conventions: Hamilton quaternions, scalar first, `q` rotates **body → inertial**; ECI frame; see `src/core/mathx.h`.

## Command authentication

```
tag = HMAC-SHA256(key, 0x04 | counter | id | len | payload)[0..8)
```

* The flight computer verifies the tag (constant-time compare) **before** looking at the counter, so an attacker
  cannot probe counter state. A valid tag with a counter ≤ the last accepted one is a **replay** and is rejected.
* The accepted counter is persisted in NVS on the ESP32 so replays stay rejected after a reboot.
* Three rejections within 10 s raise the `Auth failure burst` fault.
* Results: `OK, BAD AUTH, REPLAY, BAD ARGUMENT, REJECTED (STATE), UNKNOWN, MALFORMED`.
* Tested against RFC 4231 HMAC vectors; 200 random-tag forgeries, tampered payloads and wrong keys are all rejected
  (`security` validation scenario).

This protects integrity and replay-resistance, **not confidentiality** (telemetry and commands are clear text), and a
single pre-shared key has no rotation or per-session scheme. Treat it as a good teaching/prototype design, not as a
flight-qualified security architecture.

## Commands

| id | name | payload |
|---|---|---|
| 0 | NOOP | – |
| 1 | SET_MODE | mode u8 (1 SAFE, 2 DETUMBLE, 3 SUN, 4 NADIR, 5 INERTIAL, 6 TRACK) |
| 2 | POINT_INERTIAL | quaternion f32[4] (slew + hold) |
| 3 | SET_CONTROLLER | 0 PID, 1 LQR |
| 4 | SET_PID_GAINS | kp, ki, kd f32 |
| 5 | SET_LQR | q_angle, q_rate, r f32 (closed-form Riccati solved on board) |
| 6 | SET_TARGET | lat°, lon°, alt m f32 (for TRACK) |
| 7 | SET_SLEW_LIMITS | max rate °/s, max accel °/s² |
| 8 | CLEAR_FAULTS | mask u32 |
| 9 | SET_AUTO_RECOVER | u8 |
| 10 | RESET_FILTER | – |
| 11 | SET_SENSOR_MASK | bit0 gyro, bit1 star tracker, bit2 sun, bit3 magnetometer |
| 12 | MOMENTUM_DUMP | 0 auto, 1 force, 2 inhibit |
| 13 | SET_EKF_NOISE | gyro ARW, gyro RRW f32 |

Arguments are range-checked on board; invalid values return `BAD ARGUMENT` and change nothing.
