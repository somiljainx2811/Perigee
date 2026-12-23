# Architecture

> One flight-software core, two places to run it: inside the app (SIL) or on an ESP32 (HIL).

[README](../README.md) · [Protocol](PROTOCOL.md) · [Validation](VALIDATION.md) · [User guide](USER_GUIDE.md)

**Contents:** [System](#system) · [Layers](#layers) · [Stage map](#stage-map) · [Algorithms](#spacecraft-and-algorithms-defaults) · [Mode logic](#mode-logic) · [Lessons](#lessons-from-validation) · [Interface](#ui-architecture-blender-style)

## System

```mermaid
flowchart LR
  subgraph PC["Computer"]
    W["sim::World<br/>orbit, attitude, sensors, faults"]
    M["Mission<br/>50 Hz orchestration"]
    G["GroundStation<br/>telemetry, commands, log"]
    UI["Studio UI"]
    W <--> M
    M <--> G
    G <--> UI
  end
  M <--> L["link::Link<br/>framing, CRC, impairments"]
  L <--> S["Loopback (SIL)<br/>in-process FlightNode"]
  L <--> H["Serial (HIL)<br/>ESP32 FlightNode"]
```

## Layers

| Directory | Contents | Notes |
|---|---|---|
| `src/core` | `mathx.h` vectors/quaternions · `ephemeris.h` sun, field, time, frames · `estimator.h` MEKF · `fsw.h` flight software · `protocol.h` · `sha256.h` · `flight_node.h` | float, no heap, no STL, no exceptions: compiles unchanged for the ESP32 |
| `src/sim` | `orbit.h` Kepler elements, J2 secular, passes · `world.h` dynamics, sensors, faults | double precision |
| `src/link` | `link.h` transports + impairments · `serial.cpp` POSIX/Win32 serial | |
| `src/ground` | `ground_station.h` channels/log/plan · `mission.h` orchestration | single-threaded |
| `src/validation` | scenario catalogue, Monte Carlo, JSON report | used by CLI and GUI |
| `src/studio` | `layout.h` docking tree · `ui.h` widget kit · editors · `studio.cpp` shell | built on the Perigee renderer |
| `src/ui`, `src/gpu`, `src/window` | the **Perigee** immediate-mode wgpu renderer, extended with triangle / AA line / textured-triangle primitives | |
| `firmware/esp32` | PlatformIO project: FreeRTOS tasks around `FlightNode` | |

The software-in-the-loop twin and the ESP32 run **the same `FlightNode` source**; only the I/O differs. Anything that
works in SIL exercises the real flight logic, and the HIL path adds only the serial transport.

## Stage map

| Stage | Where |
|---|---|
| 1 Physics | `sim/orbit.h` (Kepler ↔ state, anomaly solver, J2 secular, passes), `sim/world.h` (RK4 two-body + J2, gravity-gradient, magnetic, aero torques, frames), unit-tested against analytic Kepler (< 0.5 m after an orbit) and the 0.9856°/day sun-synchronous nodal drift |
| 2 Attitude determination | `core/mathx.h` quaternions; `core/estimator.h` multiplicative EKF (attitude error + gyro bias) with TRIAD initialisation, Joseph-form updates, chi-square innovation gating |
| 3 Flight computer | `core/fsw.h`, `core/flight_node.h`, `firmware/esp32/src/main.cpp` (3 FreeRTOS tasks, stream buffer, NVS counter) |
| 4 Autonomous control | PID and closed-form LQR on a quaternion-error law, reaction-wheel model with torque/speed limits, back-EMF, friction, eigen-axis rate/accel-limited slews, nadir / sun / inertial / ground-track pointing, wheel-assisted detumble + B-dot, magnetic momentum dumping |
| 5 Hardware-in-the-loop | `link/serial.cpp`, `Mission` HIL flow control (≤3 outstanding frames), actuator watchdog; verified end to end over a pseudo-terminal (`tests/test_hil_pty.cpp`) |
| 6 Ground control station | `src/studio`: 3D viewport, telemetry graphs, attitude/actuator instruments, ground track, planner, command interface, console, fault reports, diagnostics, link/HIL, validation |
| 7 Validation | `src/validation`, `perigee_validate`, `docs/VALIDATION.md` |

## Spacecraft and algorithms (defaults)

* 12 kg, 550 km SSO; truth inertia has products of inertia and ~5 % error vs the on-board model; truth magnetic field is
  tilted 2.5° and 3 % stronger than the on-board dipole. Model error is deliberate.
* Actuators: 3 orthogonal reaction wheels (5×10⁻⁵ kg m², 3 mN m, 6000 rpm), 3 magnetorquers (0.4 A m²).
* Sensors: gyro (ARW 10⁻⁴ rad/s/√Hz, bias random walk, scale error), star tracker 5 Hz with sun / Earth keep-out and rate
  limit, sun sensor 10 Hz (blind in eclipse), magnetometer 10 Hz with bias, GPS 1 Hz, wheel tachometers.
* LQR: per axis double integrator, `k1 = √(q1/r)`, `k2 = √(q2/r + 2 J k1)` (closed form of the Riccati equation).
* EKF: `F = [[-[ω×], -I],[0,0]]`, `Φ = I + FΔt + (FΔt)²/2`, vector update `H = [b̂×]`, quaternion update `H = I`.
* Mode logic: BOOT → DETUMBLE → (rate < 0.5°/s for 20 s and attitude known) → operations mode. Critical faults force SAFE
  (magnetic B-dot + wheel speed hold); with auto-recovery enabled the spacecraft returns after 30 s fault-free.

## Mode logic

<img src="../assets/modes.svg" alt="Boot, detumble, operations and safe mode" width="100%">

## Lessons from validation

Validation was run against a geometry with eclipses and long star-tracker blind arcs, and it exposed real flaws that
were then fixed in the flight software:

1. *Overconfident filter locked out the star tracker.* A sun + magnetometer start is only good to ~2–5°, yet reported
   σ ≈ 0.05°; the tracker was rejected as an outlier. → covariance floor until the first tracker lock; star-tracker
   re-admission through shadow testing.
2. *Gyro bias step caused permanent lock-out* (filter too confident to learn). → adaptive covariance inflation.
3. *Frozen gyro corrupted the bias estimate.* → bias learning frozen while the gyro is untrusted; last-good bias restored.
4. *Magnetometer systematic error taught the filter a false bias* and was over-counted at 10 Hz. → magnetometer never
   updates bias and is decimated to one update per 20 s once the tracker has locked.
5. *The sun sensor cannot vouch for the filter* (blind about the sun line), so "sun agrees" was a bad discriminator for
   "sensor fault vs filter drift" and produced a 180° flip. → decision uses the *trend* of tracker innovations.
6. *SAFE mode spun the spacecraft up* via wheel bearing friction. → SAFE holds wheel speeds; the simulated drive
   electronics do the same when the link dies.
7. *False wheel-jam detection at high speed* (back-EMF reduces available torque). → detector scales by available torque.
8. *No attitude source in eclipse with the tracker blinded.* → slow search rotation to sweep the tracker over the sky.
9. *Stray bytes merged with the next frame.* → every frame starts with a delimiter.

## UI architecture (Blender-style)

* `Workspace` = tree of `Node`s; leaves are `Area`s, each hosting any of 14 editor types with private state.
* Operations: split (header buttons), resize (drag any divider; min sizes enforced), close/join (sibling absorbs space),
  maximize (header button or **Ctrl+Space** over an area), editor-type dropdown per area, and **drag-to-dock**: drag an area
  by its header onto another area's edge (split), centre (swap editors) or the window edge (full-length strip).
* Six workspaces ship as presets (Mission Control, Attitude & GNC, Orbit & Operations, Hardware-in-the-Loop, Validation,
  Engineering); layouts autosave to `perigee_layout.json` next to the executable (the "..." menu resets them).
* `ui.h` is a small immediate-mode kit (clip-aware hit testing, popup menus, Blender-style drag-number fields, text entry).
* The 3D view is software-projected: a textured, sun-lit Earth mesh and the spacecraft model are submitted as triangles
  through new `UiRenderer` primitives (`DrawTriangle`, `DrawLine` with analytic AA fringes, `DrawImageTriangles`).
