<div align="center">

<img src="assets/banner.svg" alt="Perigee: autonomous spacecraft engineering platform" width="100%">

<br>

<img src="https://img.shields.io/badge/C%2B%2B-17-5468F0?style=for-the-badge&logo=cplusplus&logoColor=white&labelColor=1A1C23" alt="C++17">
<img src="https://img.shields.io/badge/WebGPU-wgpu--native-5468F0?style=for-the-badge&logo=webgpu&logoColor=white&labelColor=1A1C23" alt="WebGPU via wgpu-native">
<img src="https://img.shields.io/badge/Firmware-ESP32-9B6BFF?style=for-the-badge&logo=espressif&logoColor=white&labelColor=1A1C23" alt="ESP32">
<img src="https://img.shields.io/badge/Validation-15%2F15_pass-3ED68C?style=for-the-badge&labelColor=1A1C23" alt="15 of 15 scenarios pass">
<img src="https://img.shields.io/badge/%C2%A9-All_rights_reserved-F5606B?style=for-the-badge&labelColor=1A1C23" alt="All rights reserved">

<br><br>

<img src="assets/typing.svg" alt="Fly a satellite from your desk. Jam a reaction wheel. Forge a command. Same flight code on laptop and ESP32." width="900">

<br>

<b>
<a href="#why">Why</a> &nbsp;·&nbsp;
<a href="#features">Features</a> &nbsp;·&nbsp;
<a href="#how-it-works">How it works</a> &nbsp;·&nbsp;
<a href="#screenshots">Screenshots</a> &nbsp;·&nbsp;
<a href="#quick-start">Quick start</a> &nbsp;·&nbsp;
<a href="#configuration">Configuration</a> &nbsp;·&nbsp;
<a href="#testing">Testing</a> &nbsp;·&nbsp;
<a href="#faq">FAQ</a>
</b>

<br><br>

<img src="assets/divider.svg" alt="" width="80%">

<br>

<img src="assets/stats.svg" alt="14 editors, 6 workspaces, 18 injectable faults, 15 of 15 scenarios pass, 50 Hz control loop, SIL and HIL" width="900">

</div>

<br>

**Perigee** is a miniature spacecraft engineering environment. Your computer simulates a small satellite in orbit and acts as
its ground station. The flight software that keeps the satellite pointed runs either inside the app
(**software-in-the-loop**) or on a real **ESP32** over USB (**hardware-in-the-loop**).

> **No hardware needed.** The same flight code runs inside the app, so you can try everything on a laptop.

It is a native C++17 application with its own GPU interface: a GLFW window and a
[wgpu-native](https://github.com/gfx-rs/wgpu-native) renderer.

<a id="why"></a>

## Why Perigee?

Attitude control is usually learnt from equations or scripts, where failures, noisy sensors and radio links are left out.
Perigee puts the whole loop in one place so you can watch it, break it and measure how it recovers.

<table>
<tr>
<td width="25%" valign="top">

### Closed loop
Orbit, rigid-body dynamics, sensors, estimator, controller and actuators, all connected.

</td>
<td width="25%" valign="top">

### Breakable
Inject 18 kinds of fault, hit the spacecraft, black out the link or send hostile commands.

</td>
<td width="25%" valign="top">

### Portable
The flight code uses no heap, STL or exceptions, so the laptop and the ESP32 share it.

</td>
<td width="25%" valign="top">

### Measured
Scripted scenarios and Monte Carlo runs with pass/fail criteria.

</td>
</tr>
</table>

<a id="features"></a>

## Features

| Area | What you get |
| --- | --- |
| **Physics** | RK4 two-body orbit with J2, gravity-gradient, magnetic and aerodynamic torques, eclipses |
| **Estimation** | Multiplicative extended Kalman filter for attitude and gyro bias, with outlier rejection |
| **Control** | PID or LQR, rate-limited slews, detumble, magnetic momentum dumping |
| **Fault handling** | Detection, SAFE mode and automatic recovery |
| **Commanding** | Authenticated telecommands (HMAC-SHA256) with replay protection |
| **Ground station** | 3D view, telemetry graphs, ground track, mission planner, console, fault reports |

### Modes

<div align="center">
<img src="assets/modes.svg" alt="Boot, then detumble, then operations; critical faults force safe mode" width="100%">
</div>

| Mode | What the spacecraft does |
| --- | --- |
| **Safe** | Protects itself after a critical fault |
| **Detumble** | Stops spinning |
| **Sun point** | Faces the Sun |
| **Nadir** | Faces straight down at Earth |
| **Inertial** | Holds a fixed direction in space |
| **Track target** | Keeps aiming at a place on the ground |

### A workspace you can rearrange

Six preset workspaces (Mission Control, Attitude & GNC, Orbit & Operations, Hardware-in-the-Loop, Validation, Engineering).
Every panel can show any of the 14 editors. Drag borders to resize, drag a header to dock, and the layout is saved.

<a id="how-it-works"></a>

## How it works

<div align="center">
<img src="assets/flow.svg" alt="Sensor data flows to the flight computer and actuator commands flow back" width="100%">
</div>

The simulator holds the **truth**. The flight computer never sees it: it gets only noisy sensor frames, estimates its own
attitude, and replies with actuator commands. Both directions go through the same framed protocol, in software or over serial.

```mermaid
sequenceDiagram
  autonumber
  actor O as Operator
  participant G as Ground station
  participant W as Simulated world
  participant F as Flight computer
  loop 50 Hz
    W->>F: SENSOR
    F->>F: estimate, decide, control
    F->>W: ACTUATOR
  end
  F-->>G: TELEMETRY (10 Hz)
  O->>G: change mode
  G->>F: COMMAND (signed, numbered)
  F-->>G: ACK
```

Details: [Architecture](docs/ARCHITECTURE.md) · [Protocol](docs/PROTOCOL.md) · [Validation](docs/VALIDATION.md)

<a id="screenshots"></a>

## Screenshots

<table>
<tr>
<td width="50%"><img src="docs/images/mission-control.png" alt="Mission Control workspace"><br><sub><b>Mission Control.</b> 3D view, attitude, commands, graph and console.</sub></td>
<td width="50%"><img src="docs/images/attitude-gnc.png" alt="Attitude and GNC workspace"><br><sub><b>Attitude &amp; GNC.</b> Estimation and control in detail.</sub></td>
</tr>
<tr>
<td width="50%"><img src="docs/images/orbit-operations.png" alt="Orbit and Operations workspace"><br><sub><b>Orbit &amp; Operations.</b> Ground track and planning.</sub></td>
<td width="50%"><img src="docs/images/validation.png" alt="Validation workspace"><br><sub><b>Validation.</b> Run scenarios inside the app.</sub></td>
</tr>
<tr>
<td width="50%"><img src="docs/images/console-commands.png" alt="Console commands"><br><sub><b>Console.</b> Type commands and read the log.</sub></td>
<td width="50%"><img src="docs/images/docking.png" alt="Docking panels"><br><sub><b>Docking.</b> Arrange the panels as you like.</sub></td>
</tr>
</table>

<a id="quick-start"></a>

## Quick start

**Requirements:** Linux or Windows (x86_64), CMake 3.20+, a C++17 compiler, and a GPU driver supported by wgpu. Linux is the tested path.

### 1 · Install packages

```bash
# Debian / Ubuntu
sudo apt install build-essential cmake git libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev
# Fedora
sudo dnf install gcc-c++ cmake git libX11-devel libXrandr-devel libXinerama-devel libXcursor-devel libXi-devel
```

### 2 · Build

Fonts are **not** stored in this repository. Point the build at your dependency folder:

```bash
cmake -S . -B build -DPERIGEE_DEPS_DIR="$HOME/Development/Productivity/Project_Dependency"
cmake --build build -j
```

GLFW is always downloaded by CMake. wgpu-native, stb and nlohmann/json are taken from the dependency folder if present, otherwise downloaded.

### 3 · Run

```bash
./build/perigee
```

### 4 · First flight

The window opens with a tumbling spacecraft that settles into nadir pointing. Press <kbd>Space</kbd> to pause, then try these in the console:

```text
mode sun
impulse 20
mode nadir
help
```

New here? Read the [User guide](docs/USER_GUIDE.md).

### Hardware-in-the-loop *(optional)*

```bash
cd firmware/esp32
pio run -t upload          # PlatformIO
```

Then in Perigee open **Link / HIL**, choose the serial port and press **Connect HIL**. Replace the public development key in
`include/key.h` before any real use; the ground station key must match it.

<a id="configuration"></a>

## Configuration

| Build option | Default | Effect |
| --- | --- | --- |
| `PERIGEE_DEPS_DIR` | empty | Folder holding `wgpu/`, `stb/`, `json/`, `fonts/` |
| `PERIGEE_FONT_DIR` | `<deps>/fonts` | Use a different font folder |
| `PERIGEE_BUILD_GUI` | `ON` | `OFF` builds only the simulator, flight software, tests and validator |
| `PERIGEE_BUILD_TESTS` | `ON` | Build the tests and `perigee_validate` |

| Environment variable | Effect |
| --- | --- |
| `PERIGEE_WINDOW` | Window size, e.g. `1600x940` |
| `PERIGEE_WORKSPACE` | Starting workspace, `0` to `5` |
| `PERIGEE_SPEED` | Starting simulation speed |

| Key | Action |
| --- | --- |
| <kbd>Space</kbd> | Run / pause |
| <kbd>Ctrl</kbd>+<kbd>Space</kbd> | Maximize the area under the pointer |
| <kbd>Esc</kbd> | Leave maximized view |

<details>
<summary><b>Fonts</b></summary>
<br>

| File (`.ttf` or `.otf`) | Used for |
| --- | --- |
| `Inter-Regular`, `Inter-SemiBold` | Interface text |
| `JetBrainsMono-Regular` | Numbers and console |
| `NotoSansJP-Regular`, `NotoSansSC-Regular` | Japanese and Chinese |

Only these files are copied next to the program. Use static fonts, not variable ones. Missing fonts fall back to system fonts.

</details>

<a id="testing"></a>

## Testing

```bash
ctest --test-dir build --output-on-failure
```

| Test | What it checks |
| --- | --- |
| `core_unit_tests` | Math, orbit mechanics, framing, CRC, cryptography |
| `hil_serial_path_pty` | The serial path through a pseudo-terminal (Unix) |
| `flight_computer_fuzz` | Random bytes, NaN and hostile commands |
| `engineering_validation` | All scenarios plus 10 Monte Carlo runs |

> **Not verified:** the ESP32 firmware has been compile-checked against stubs only. It has not been built with the real
> toolchain or flashed, so on-chip timing is unmeasured. Windows serial and macOS are untested.

<details>
<summary><b>Code map</b></summary>
<br>

| Path | What |
| --- | --- |
| `src/core` | Flight software shared with the ESP32 |
| `src/sim`, `src/link`, `src/ground` | World, transport, ground station |
| `src/studio` | The application interface |
| `src/ui`, `src/gpu`, `src/window` | Renderer and window |
| `src/validation`, `tests` | Scenarios and tests |
| `firmware/esp32` | PlatformIO project |

</details>

<details>
<summary><b>Troubleshooting</b></summary>
<br>

| Symptom | Remedy |
| --- | --- |
| `RandR headers not found` | Install the X11 development packages above |
| Text looks different from the screenshots | Check `PERIGEE_DEPS_DIR` contains `fonts/`, then rebuild |
| HIL will not connect | Check the port, your serial permissions and 921600 baud |
| Commands return `BAD AUTH` | The keys on the two sides differ |

</details>

## Limitations

Reaction wheels and magnetorquers are aligned with the body axes; sensor error models are simple; the magnetic field is a
tilted dipole; solar pressure and Moon/Sun gravity are not modelled. Commands are authenticated but **not encrypted**. This
is a learning and prototyping tool, not flight-qualified software.

<a id="faq"></a>

## FAQ

<details>
<summary><b>Do I need an ESP32?</b></summary>
<br>
No. The built-in software-in-the-loop twin runs the same flight code.
</details>

<details>
<summary><b>Can it control a real satellite?</b></summary>
<br>
No. It is for learning and prototyping.
</details>

<details>
<summary><b>I broke the simulation. How do I start over?</b></summary>
<br>
Press <b>Reset</b> at the top right, or type <code>reset</code>.
</details>

## Built with

[GLFW](https://www.glfw.org) · [wgpu-native](https://github.com/gfx-rs/wgpu-native) · [stb](https://github.com/nothings/stb) ·
[nlohmann/json](https://github.com/nlohmann/json) · [Inter](https://github.com/rsms/inter) ·
[JetBrains Mono](https://www.jetbrains.com/lp/mono/) · [Noto CJK](https://github.com/notofonts/noto-cjk). Each remains under its own license.

<br>

<div align="center">

<img src="assets/divider.svg" alt="" width="80%">

## © Copyright

**Copyright © 2026 Somil Jain. All rights reserved.**

No license is granted. You may not copy, modify, publish, distribute or create derivative works from this repository without
prior written permission. Third-party components remain the property of their owners.

<sub>For permissions and enquiries: jainsomil2006@gmail.com</sub>

</div>
