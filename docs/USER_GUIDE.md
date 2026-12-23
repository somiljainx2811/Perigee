# User guide

> What each part of the screen is, and what happens when you use it. Nothing is real unless you connect an ESP32.

[README](../README.md) · [Architecture](ARCHITECTURE.md) · [Protocol](PROTOCOL.md) · [Validation](VALIDATION.md)

![Mission Control](images/mission-control.png)

## The screen

| Part | What it is | What you can do |
| --- | --- | --- |
| Top tabs | Workspaces (screen layouts) | Switch views of the same mission |
| Top right | Clock, Pause, Reset, speed | **Reset restarts the mission** and leaves it paused |
| 3D Viewport | Where the satellite is | Drag to orbit the view, scroll to zoom |
| Attitude & Actuators | Orientation, spin and wheels | A small pointing error is good |
| Command Interface | Orders to the spacecraft | Choose a mode or a target |
| Telemetry Graph | Values over time | Flat and low means steady |
| Console | Log and command line | Type `help` |

## First ten minutes

1. Press **Reset**, then <kbd>Space</kbd>.
2. Wait for **NADIR** at the top right. Raise the speed if needed.
3. Type `mode sun` and watch it turn.
4. Type `impulse 20` and watch the graph jump and settle.
5. Type `fault st_outage on`, watch for a while, then `fault st_outage off`.
6. Type `attack forge` and check that the command is rejected.

## Console commands

| Command | Effect |
| --- | --- |
| `mode safe\|detumble\|sun\|nadir\|inertial\|track` | Change mode |
| `point <roll> <pitch> <yaw>` | Turn to an attitude (degrees) |
| `track <lat> <lon> [alt]` | Aim at a ground location |
| `ctrl pid\|lqr` | Choose the controller |
| `pid <kp> <ki> <kd>` · `lqr <q_ang> <q_rate> <r>` | Tune it |
| `slew <deg/s> <deg/s2>` | Limit turn speed and acceleration |
| `sensors gyro,st,sun,mag\|all` | Choose which sensors are used |
| `dump auto\|force\|inhibit` | Wheel momentum dumping |
| `clear` · `filter reset` · `recover on\|off` | Fault and filter handling |
| `faults` · `fault <name> on\|off [magnitude]` | List or inject faults |
| `impulse <mN m s>` · `blackout <s>` | Hit the spacecraft or cut the link |
| `attack forge\|replay\|tamper` | Send a hostile command |
| `run` · `pause` · `reset` · `speed <x>` · `step <s>` | Control time |
| `link sil` · `link hil <port> [baud]` | Choose the flight computer (`link sil` also resets) |

## Faults

| Name | Fault |
| --- | --- |
| `gyro_bias`, `gyro_stuck`, `gyro_dead`, `gyro_noise` | Gyro problems |
| `st_outage`, `st_bias` | Star tracker lost or misaligned |
| `sun_outage`, `sun_bias` | Sun sensor lost or biased |
| `mag_bias`, `mag_outage` | Magnetometer biased or lost |
| `gps_outage` | No GPS |
| `wheel_x_stuck`, `wheel_y_stuck`, `wheel_z_stuck` | Jammed wheel |
| `wheel_degraded`, `wheel_friction` | Weak or draggy wheels |
| `mtq_dead` | Magnetorquers lost |
| `disturbance` | Constant external torque |
