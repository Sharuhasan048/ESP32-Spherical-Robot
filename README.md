# ESP32 spherical robot firmware

I programmed an ESP32 to drive two axle motors and steer a spherical robot by moving a pendulum. The ESP32 serves its own browser controller, so a phone or laptop can drive the robot over a local Wi-Fi connection.

[Arduino sketch](firmware/Spherical_bot/Spherical_bot.ino) · [Proposed wiring](#proposed-wiring) · [Bench checks](#bench-checks)

![Offline preview of the browser controller](assets/controller.png)

## How it moves

The two motors turn the axle together. To steer, the servo swings a weight sideways, shifting the center of mass. I kept steering and drive separate so the operator can change the pendulum angle without changing motor speed.

The browser sends a direction and a servo angle over WebSocket port 81. For example, `G1,72` requests forward motion with the servo at 72°. The controller repeats active commands every 50 ms.

- **Drive** — Every 20 ms, the firmware moves the PWM command up or down by up to 10 counts. Reversals pass through zero.
- **Steering** — The default limit is 35° either side of 90°. The ESP32 clamps incoming angles even if a client sends a larger value.
- **Lost connection** — The firmware requests a stop when the last client disconnects or the command watchdog exceeds 350 ms. It pulls the driver standby pin low and commands the servo to center. The shell can still coast.

This is open-loop control. The PWM setting controls the drive command. Actual speed and turning radius depend on the mechanism and surface.

## Build and connect

1. Install **esp32 by Espressif Systems 3.3.12** and select **ESP32 Dev Module** in Arduino IDE.
2. Install **WebSockets by Markus Sattler 2.7.2**, **ESP32Servo 3.2.1** and **SparkFun TB6612FNG Motor Driver Library 1.0.0**.
3. Open [Spherical_bot.ino](firmware/Spherical_bot/Spherical_bot.ino). Verify the sketch, then upload over USB with actuator power disconnected.
4. Open Serial Monitor at **115200 baud**, reset the board and read the temporary Wi-Fi key. Join **SphereBot** and open [the controller](http://192.168.4.1/) in landscape orientation.
5. Use **W/S** to drive, **A/D** to steer and **Space** to stop. Touch controls and arrow keys also work. A new motion command can restart drive after a stop.

For Arduino CLI with the dependencies installed, run from the repository root.

```sh
arduino-cli compile --fqbn esp32:esp32:esp32 firmware/Spherical_bot
```

The SparkFun library declares AVR support, so Arduino CLI warns when targeting ESP32. Check both PWM channels and servo movement together on the bench before driving.

### Tuning and sleep

The **Tune** panel saves settings in flash. The same settings are available through Serial Monitor with a newline terminator.

| Command | Function | Range |
|---|---|---|
| `ANGLE=35` | Steering travel on each side of center | 5–65° |
| `PWM=60` | Maximum drive command | 30–255 |
| `STATUS` | Print configuration and connection state | Read only |

Standby disables drive and detaches the servo after centering. Deep sleep starts on request or after ten minutes of inactivity. The board wakes every 60 seconds for a 12-second connection window or when GPIO 34 goes high.

The temporary key changes on every reboot, including deep-sleep wake. For untethered use, create a private `secrets.h` beside the sketch defining `constexpr char AP_PASS[]` with a unique 12–63 character passphrase. This file is ignored by Git. Keep it and compiled binaries private.

Use one controller on a trusted local network. Any connected client can issue commands. Browser firmware uploads are disabled by default.

## Proposed wiring

I would use one TB6612FNG channel per motor and a separate regulated supply for the pendulum servo. These diagrams show the connections I would use with the sketch. They are a design proposal, with no physical test results claimed.

![ESP32 GPIO connections to the dual motor driver, steering servo and optional wake switch](assets/signals.svg)

GPIO 34 needs an external pull-down even if the optional switch is omitted while external wake is enabled. The switch connects GPIO 34 to 3.3 V when closed.

![Proposed battery distribution to the motor driver, ESP32 and servo with common ground](assets/power.svg)

| Part | Selection and checks |
|---|---|
| ESP32 DevKit V1 | Classic ESP32 with the GPIO assignments above |
| Two 12 V, 150 RPM geared motors | Check each motor’s stall current against the driver and board limits before selecting the TB6612FNG |
| MG995 servo | Check travel with the linkage disconnected and size the 6 V rail for peak load |
| Protected 3S Li-ion pack | Check the fully charged pack voltage against every connected input |
| LM2596 and XL4015 buck modules | Measure each output before connecting loads. Check the board’s power arrangement before combining USB and VIN |

## Bench checks

- [ ] Secure the mechanism with the shell clear of the floor. Keep a physical power disconnect within reach.
- [ ] Confirm neutral steering at 90° before fitting the linkage. Start with a narrow steering range.
- [ ] Test each motor direction at low PWM. Adjust `offsetA` or `offsetB` for mirrored mounting.
- [ ] Check release, Space, browser disconnect and interrupted command traffic separately. Verify driver standby and observe coast distance.
- [ ] Confirm settings survive reset and test both wake paths before enclosing the board.

