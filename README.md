# HexStrider

**A browser- and gamepad-driven controller for a PhantomX Hexapod MK-IV: 18 Dynamixel XL430-W250-T servos, a Raspberry Pi 4, pure Python, no ROS.**

HexStrider replaced the Interbotix ROS1 software on a hexapod with custom printed legs. It runs entirely from the Python standard library: it speaks Dynamixel protocol 2.0 itself, solves the leg kinematics itself, plans the gaits itself and serves its own web page. Open the page on a phone or laptop (or pair a PS4 controller to the Pi) and drive.

Internally the code, folder, systemd unit and settings directory are still called `pxhex` (`pxhex.service`, `~/.pxhex`). Only the visible name changed.

**Documentation (rendered):** https://mikedowney.github.io/HexStrider/pxhex/web/docs.html

## Videos

| | | | |
|---|---|---|---|
| [![HexStrider SW](https://img.youtube.com/vi/sk1HGw4mIqk/hqdefault.jpg)](https://youtu.be/sk1HGw4mIqk) | [![Tripod](https://img.youtube.com/vi/izV6dbdqX3M/hqdefault.jpg)](https://youtu.be/izV6dbdqX3M) | [![Ripple](https://img.youtube.com/vi/R2P-Eau8Tpg/hqdefault.jpg)](https://youtu.be/R2P-Eau8Tpg) | [![Wave](https://img.youtube.com/vi/puta1qM9cCA/hqdefault.jpg)](https://youtu.be/puta1qM9cCA) |
| [**HexStrider SW**](https://youtu.be/sk1HGw4mIqk): the web interface | [**Tripod**](https://youtu.be/izV6dbdqX3M) gait: fastest | [**Ripple**](https://youtu.be/R2P-Eau8Tpg) gait: three pairs of legs | [**Wave**](https://youtu.be/puta1qM9cCA) gait: one leg at a time |

## What it does

- **Web interface** on port 8080: touch joysticks, keyboard control, a live 3D model of the robot, a supply voltage and current graph with a battery estimate, a table of all 18 servos (position, error, load, temperature), an event log and a walk recorder. It fits one screen and has a phone layout.
- **Gamepad**: a Bluetooth PS4 pad paired with the Pi, read directly from `/dev/input/js0`. Buttons can be re-mapped from the page.
- **Live camera** (Raspberry Pi camera, tested with Camera Module 3 Wide) in the main area of the page, or in its own tab on a phone. It runs only while someone is watching. Zoom with pan and tilt, focus, frame rate, size, exposure, shutter, gain, color and white balance can be set on the page.
- **IMU tab** (BNO085): artificial horizon, roll, pitch and relative heading, an option to tilt the 3D robot with it, and a small horizon with the heading over the camera picture.
- **Three gaits**: tripod, ripple and wave, with adjustable speed, body height, roll, pitch and yaw.
- **Uneven terrain** mode for rugs and bumps: slow tripod steps with more foot lift, every foot feels for the floor through the servo loads, all six share the load after each step, and the IMU keeps the body level and the heading straight.
- **Poses**: Stand, Sit (belly on the floor), Curl and sleep (legs tucked in tight and servos off, for a robot on its stand or being carried), Sky (all six legs straight up) and Service (legs straight out, to reach screws and cables). From standing: Wave and four dances (Dance, Twist, Hula, Tap) with a tempo slider.
- **Scripts**: a tab for small text programs that drive everything the page can, plus single feet and joints, formulas, sensors and recordings, so new moves can be tried without installing a new version. Six examples are included.
- **Stand-up and sit-down** sequences that start from the measured joint positions, then re-plant the feet and balance the load across the six femur servos using their load readings.
- **A safety layer**: boots asleep, watchdog on every drive command, latching E-STOP, joint limits enforced three times, joint-speed limiter, servo hardware-error detection, and a clean sit-down on shutdown.
- **A built-in documentation page** (`/docs`, also in `pxhex/web/docs.html`) with the mechanics, the kinematics derivation, the gait maths, the driver rules, the HTTP API and the configuration reference. It is served by the robot itself, so it works without internet.

## How it works

```
 browser / phone ──HTTP + server-sent events──┐
 PS4 pad (/dev/input/js0) ────────────────────┤
                                              ▼
                 server.py   web server and JSON API (stdlib http.server)
                      │ commands (move, stand, sit, curl, sky, ...) 
                      ▼
                 robot.py    state machine, safety layer, 50 Hz control loop
                      │ velocity command ──► gait.py     foot targets per leg
                      │ foot targets     ──► kinematics.py   joint angles (analytic IK)
                      │ joint angles     ──► rate / speed / limit clamps
                      ▼
                 hwdriver.py + dynamixel.py   one sync read and one sync write per tick
                      │
                  U2D2 (USB) ──TTL bus, 1 Mbaud──► 18 × XL430-W250-T
```

- **Control loop.** 50 Hz (`control_hz`). Every tick: read all 18 servos (position, load, velocity, voltage, temperature) in one sync-read, update the state machine, compute foot targets, solve inverse kinematics, clamp, and sync-write the 18 goal positions. On the real robot the full read measured 8.0 ms on average (8.1 ms worst of 200 cycles), well inside the 20 ms tick.
- **Kinematics.** Each leg is a coxa (yaw) plus a femur and a tibia (a planar two-link arm). Forward and inverse kinematics are analytic. Body roll, pitch, yaw and height are applied to the foot targets before the solve. The same conventions as the old Interbotix code are used, and the tests cross-check against a transcription of the old solver.
- **Gait engine.** A velocity command in [-1, 1] for forward, sideways and turn becomes foot positions. In stance the foot is exactly stationary on the ground (derived in closed form for any mix of walking and turning, and a test measures that stance feet do not slide). In swing the foot follows a raised-cosine lift and a cubic Hermite path whose end tangents match the stance velocity, so a foot never stops dead at lift-off or touch-down. Strides are slew-limited so stick flicks do not jerk the robot. If any foot is unreachable, the controller holds the last good pose and shrinks the stride until it fits.
- **Stand-up and balancing.** The rise is staged (lift, centre, lower, push), starting from the measured pose. After standing, each foot height is trimmed from the femur currents until the six legs carry equal load. The balancing step is skipped when the robot is on blocks (it detects an unloaded femur) and aborts if a femur current gets too high.
- **Servo driver.** Dynamixel protocol 2.0 written from scratch (instruction packets, CRC-16, byte stuffing, sync read and write). Rules the driver follows: it only reads when connecting and refuses to start if any servo's model, operating mode, drive mode or homing offset is not what the angle conversion assumes; present position is copied to goal before torque is enabled; it never writes EEPROM; a silent servo or a hardware error faults the robot with torque off; stopping the program sits the robot down first.
- **Web server.** `http.server` with server-sent events (about 20 snapshots a second) and a small JSON command API. Drive commands expire after 0.5 s, so if the browser, the Wi-Fi or the phone dies, the robot stops.
- **Testing without a robot.** A simulated driver runs the whole robot as a dry run. `--simbus` goes further and runs the complete servo-bus code path (packets, CRC, torque rules) against emulated servos. The test suite has 171 tests, including a long random-command fuzz run that checks every safety invariant.

The documentation page covers all of this in depth, with equations and a worked inverse-kinematics example.

## Hardware this was built for

| Part | What the author uses |
|---|---|
| Robot | PhantomX Hexapod MK-IV (Interbotix, now discontinued) with custom printed legs. Six legs, three joints each: coxa, femur, tibia |
| Servos | 18 × [Dynamixel XL430-W250-T](https://docs.robotis.com/docs/dxl/model_reference/x_series/xl_series/xl430-w250/) (model number 1060), IDs 1-18, each with an HN11-I101 idler set (sold separately) |
| Servo adapter | [ROBOTIS U2D2](https://docs.robotis.com/docs/parts/interface/u2d2) (FTDI FT232H, USB id 0403:6014) |
| Computer | Raspberry Pi 4, Raspberry Pi OS Lite 64-bit (Debian 13 Trixie), Python 3.13 |
| Body | Printed top deck, bottom tray, camera bracket and spider shell: files, screws and notes in [`hardware/`](hardware/README.md) |
| Power | 3S LiPo (2200 mAh in the config) for the servos, and a 5 V, 3 A converter (SunFounder DC-DC Module, 6.5 to 28 V in) on the same battery for the Pi, wired to its header pins |
| Camera | [Raspberry Pi Camera Module 3](https://www.raspberrypi.com/products/camera-module-3/) Wide NoIR, SC0875 (optional). For normal daytime colors order the Wide version, SC0874 |
| IMU | [Adafruit BNO085 breakout, 4754](https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085) (optional), in UART-RVC mode |
| Controller | PS4 pad over Bluetooth (optional), or any browser |

Limits, where to buy and alternatives for the converter, camera and IMU are in [section 2.7 of the documentation](https://mikedowney.github.io/HexStrider/pxhex/web/docs.html#parts). Manuals, data sheets, drawings, CAD files and shops for every part are in [section 2.8](https://mikedowney.github.io/HexStrider/pxhex/web/docs.html#links).

Tested on a Raspberry Pi 4 with Raspberry Pi OS Lite (Trixie), and before that with Ubuntu 20.04. Any Linux computer with a USB port should work in principle. The controller needs only Python 3.7 or newer and no packages.

### Current draw

Measured on the author's robot with a bench supply at 12.2 V.

| Part | Current |
|---|---|
| Raspberry Pi 4 on Wi-Fi, IMU and converter losses | 0.31 A |
| Camera running | 0.08 A |
| Bluetooth pad connected | 0.03 A |
| Electronics of the 18 servos, torque off | 0.79 A |
| Holding the service pose | 0.25 A |
| Walking on the stand, average | 1.6 A |

| Whole robot | Current | 2200 mAh lasts at most |
|---|---|---|
| Servo switch off, camera on | 0.39 A | 5.6 h |
| Torque off, camera on | 1.18 A | 1.9 h |
| Service pose | 1.43 A | 1.5 h |
| Walking on the stand | 2.79 A | 47 min |

At rest, two thirds of the current goes to the electronics of the servos, even with their torque off. The switch on the power hub board turns them off. Details are in [section 2.4 of the documentation](https://mikedowney.github.io/HexStrider/pxhex/web/docs.html#power-draw).

## Printed parts

[![The whole robot with its legs and shell](hardware/robot.png)](hardware/README.md)

The top deck, bottom tray, camera bracket and the clip-on spider shell are in [`hardware/`](hardware/README.md) as STL and 3MF, with print settings, a screw list and assembly notes. All print in PLA. Only the shell needs supports. The legs are not included. They also need two metal brackets each that are hard to find today: [notes on replacing them](hardware/README.md#if-you-cannot-get-the-metal-leg-brackets).

Under the shell, without the legs:

[![The printed body, without legs and shell](hardware/assembly.png)](hardware/README.md)

Every part and screw by name: exploded views of the [body](hardware/exploded_body.png) and of [one leg](hardware/exploded_leg.png).

## Getting it running on your own hardware

**Read this first.** A walking robot with 18 servos can hurt itself, and you. Do each step in order, keep a hand near the power switch, and keep the robot on blocks (feet off the ground) until step 7. The limits in `config.json` are **measured on the author's robot**. They are not safe for yours until you redo step 5.

### 1. Try it with no robot (any computer)

```
git clone https://github.com/mikedowney/HexStrider.git
cd HexStrider
python3 run.py
```

Open `http://localhost:8080`. This is a **dry run**: a simulated robot, nothing is connected. Press Stand, drive around, watch the 3D view. `python3 run.py --simbus` exercises the full servo-bus code against emulated servos. `python3 -m unittest discover -s tests -q` runs the tests (a few minutes).

### 2. Prepare the servos (once, from a PC)

Use ROBOTIS Dynamixel Wizard 2.0 with the U2D2. Every servo must have:

| Setting | Value |
|---|---|
| ID | 1-18, one per servo (leg order and IDs are in `config.json`) |
| Baud rate | 1 Mbps |
| Operating mode | Position control |
| Homing offset | 0 |
| Drive mode | **Normal** on coxa servos, **Reverse** on femur and tibia servos, so that a positive angle tilts the segment down |

HexStrider checks all of this when it connects and refuses to start on any mismatch, with a message that names the servo. Mount the horns so that joint zero (servo centre, 2048 ticks) is the pose in the docs (section 2).

### 3. Set up the computer (Raspberry Pi example)

```
sudo cp deploy/99-hexstrider.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
sudo usermod -aG input,dialout $USER
```

Log out and in again, and replug the U2D2. You should see `/dev/ttyDXL`. The rule also sets the FTDI latency timer to 1 ms, which the bus speed depends on (the web page warns if it is not 1). The rule file is a standard FTDI pattern. The author's own robot uses the equivalent rule installed by the Interbotix software, so this exact file has had less testing. If you use another port name, change `hardware.port` in `config.json`.

### 4. Read-only check of the servo bus

Power the servos and run the bench tool (it only reads). Only one program may own the servo bus, so stop the HexStrider service first if it is running:

```
python3 hwtest.py status
python3 hwtest.py bench
```

`status` lists model, mode, drive mode, offset, position, voltage, current and temperature for all 18 servos. `bench` measures the bus cycle time, which must be well under 20 ms.

### 5. Adapt `config.json` to your robot

- **Geometry**: `coxa_mm`, `femur_vec_mm`, `tibia_vec_mm` (x, z in the leg plane), `bottom_clearance_mm`.
- **Legs**: per leg `hip_mm` (x, y), `yaw_deg` and `servo_ids` ([coxa, femur, tibia]). The six leg names (`left_back`, `left_middle`, `left_front`, `right_front`, `right_middle`, `right_back`) are used by the gaits, so keep them.
- **Joint limits** (`joint_limits_deg`, optionally `joint_limits_by_leg_deg`): measure your real mechanical stops with the servos limp:

  ```
  python3 hwtest.py --out stops.json stops
  ```

  Move every joint by hand to both ends while it records. Then put the limits **at least 3° inside** the measured stops.
- **Pose**: `home_height_mm`, `home_radius_mm`, `height_range_mm`.
- **Power**: `battery` (cells, capacity) and the voltage and current warnings in `safety`. The XL430 reports load, not current, so the current and the mAh are estimates: `power` holds the constants, fitted to one robot. The charge estimate assumes a LiPo. Set `"enabled": false` on a bench supply.

The full reference is section 13 of the documentation page.

### 6. Move one leg

With the robot on blocks:

```
python3 hwtest.py leg left_front
```

It moves one leg a few degrees per joint, slowly (it asks you to type MOVE first), then lets it go limp. Check that every joint moves the way the 3D model says, and check the others the same way. If a joint moves the wrong way, fix the drive mode (step 2), not the software.

### 7. First stand and walk

```
python3 run.py --hardware
```

Open `http://<computer address>:8080`. The robot boots asleep. Press **YES - enable motion**, then **Stand**. On blocks the stand-up skips the balancing step because it detects an unloaded leg. Once it behaves, put the robot on the floor, stand, and drive with the sticks. **E-STOP** (Space bar, the red button, or the pad) cuts torque at once.

### 8. Start at boot (optional)

```
sed "s|@USER@|$USER|; s|@DIR@|$PWD|" deploy/pxhex.service | sudo tee /etc/systemd/system/pxhex.service
sudo systemctl daemon-reload && sudo systemctl enable --now pxhex
echo "$USER ALL=(root) NOPASSWD: /usr/sbin/shutdown" | sudo tee /etc/sudoers.d/pxhex-shutdown && sudo chmod 440 /etc/sudoers.d/pxhex-shutdown
```

The last line lets the **Shut down** button sit the robot down and power the Pi off. Useful commands: `systemctl status pxhex`, `journalctl -u pxhex -f`, `sudo systemctl stop pxhex` (sits the robot down first). Never `kill -9` it while the robot is standing, because the servos would keep holding their last position with nothing controlling them.

### 9. Gamepad (optional)

Pair a PS4 pad with `bluetoothctl` (`scan on`, `pair`, `trust`, `connect`). It appears as `/dev/input/js0`. The defaults: left stick walks and sidesteps, right stick X turns, right stick Y pitches the body, **Share** = Stand, **Options** = enable motion, **Square** = Sit, button 2 = E-STOP. Curl and Sky have no button until you assign one. Pads differ, so use the "Set up the pad" buttons on the page. The mapping is saved in `~/.pxhex/gamepad_map.json`.

### Power for the Pi

The Pi runs from its own 5 V converter on the servo battery, wired to the header: 5 V to pins 2 and 4, ground to pins 6 and 14. These pins have no fuse and no protection, so measure the converter's output first and check the polarity twice. Never plug in USB-C while the header is powered. After fast walking on battery, `vcgencmd get_throttled` should say `0x0`.

### Camera and IMU (optional)

Both are powered by the Pi.

**Camera:** plug the ribbon into the CAMERA connector with the power off. It carries the power too. On Raspberry Pi OS, `rpicam-hello --list-cameras` should show it. The page finds it by itself.

**IMU:** bridge the **PS0** jumper on the back of the breakout (leave PS1 open), then connect:

| IMU | Pi header pin |
|---|---|
| VIN | 17 (3.3 V, not 5 V) |
| GND | 30 |
| SDA | 29 (GPIO5) |

Add `dtoverlay=uart3` under `[all]` in `/boot/firmware/config.txt` and reboot. Do not use the usual serial pins 8 and 10: the sensor sends all the time and can interrupt the boot. Mount it flat, choose its direction in the IMU tab and press **Set level** with the robot level.

Diagrams, a header pin map and checks are in [section 2.6 of the documentation](https://mikedowney.github.io/HexStrider/pxhex/web/docs.html#wiring).

### Its own Wi-Fi away from home (optional)

`sudo bash deploy/hexstrider-wifi.sh install` makes the Pi start its own network when the home Wi-Fi is out of range, and go back later. It needs NetworkManager (standard on Raspberry Pi OS). `sudo hexstrider-wifi test` tries it for five minutes; `undo` removes it.

### If your robot is different

The software assumes six legs of three joints each (a yaw coxa, then a femur and tibia that bend in one plane) and Dynamixel XL430-W250-T servos (model 1060, protocol 2.0). A different hexapod with the same layout needs only `config.json`. A different servo needs changes in `pxhex/hwdriver.py` (the control-table addresses and the angle conversion). A different leg design needs changes in `pxhex/kinematics.py`. The simulator lets you develop and test all of that without hardware.

## Safety design

- Boots asleep: nothing moves and no torque is on until Stand is pressed, and on the real robot the web page must first be given YES.
- Every motion starts from the measured joint positions and is rate-limited. Nothing snaps to a pose.
- Drive commands expire after 0.5 s.
- E-STOP cuts torque on all 18 servos and latches a fault until cleared.
- Joint limits at least 3° inside every measured mechanical stop, enforced in the solver, in the stand-up and sit planning, and in the driver. Curl folds the tibias further than the walking limits allow, still at least 3° inside the stops.
- Curl stops and returns to sitting if a joint is blocked. Use it only with the robot off the floor: the curled feet are lower than the belly.
- If the servo supply drops below 6.5 V, the walking speed is limited until you lift the limit in the Body tab.
- The femur currents tell whether a standing robot is on the floor or on its stand. Curl, Sky and Service are refused while it stands on the floor; on the stand they work straight away.
- Joint speed is limited (250 deg/s on hardware).
- Servo protection: hardware-error and silent-servo detection, a femur-current abort during balancing, and supply voltage, current and battery warnings.
- **The web page has no password.** Anyone on the network can drive the robot. Keep it on a trusted network.
- A servo that locks itself after an overload puts the robot in FAULT with the torque off. **Clear fault** restarts it. When a script has ended and a joint still has to hold more than 50 % load, the robot sits down before it comes to that.

## Repository layout

```
run.py                  entry point (dry run, --simbus, --hardware)
hwtest.py               bench tool for the servo bus (status, bench, leg, joint-stop recording)
config.json             geometry, servo IDs, limits, gait and safety settings (mm and degrees)
hardware/               printed body parts (STL, 3MF) with print settings and screw list
deploy/                 udev rule, systemd unit template, fallback Wi-Fi tool
pxhex/kinematics.py     leg and body kinematics
pxhex/gait.py           tripod, ripple and wave gaits
pxhex/terrain.py        uneven terrain walking
pxhex/robot.py          state machine, safety layer, control loop, stand-up and balancing
pxhex/hwdriver.py       real servo driver
pxhex/dynamixel.py      Dynamixel protocol 2.0 and the serial port
pxhex/simbus.py         emulated servos for tests
pxhex/drivers.py        driver interface and the simulated robot
pxhex/server.py         web server, JSON API, server-sent events
pxhex/gamepad.py        Linux joystick reader
pxhex/camera.py         live video from rpicam-vid (motion JPEG)
pxhex/imu.py            BNO085 reader, level and direction
pxhex/battery.py        supply voltage, current and charge estimate
pxhex/beep.py           ready and shutdown beeps (optional)
pxhex/web/              index.html (the interface) and docs.html (the documentation)
tests/                  171 tests
CHANGELOG.md            version history
```

## Known issues

- The balancing consistently wants the left-middle foot about 8 mm lower than the model predicts. The cause has not been found.
- A pause between step cycles was seen once while walking. The cause has not been found.
- The PS4 pad over Bluetooth sometimes drops.
- Above a speed setting of roughly 1.3 to 2 the joint-speed limiter engages and real speed does not rise in proportion. The servo's Position P gain has not been tuned.
- The IMU is used only in Uneven terrain mode (leveling, heading hold). There is no tip protection.
- Uneven terrain: on a long ramp the foot clearance gets small, because the body is kept level.
- No web authentication: anyone on the same network can drive the robot and see the camera.

The full list is section 16 of the documentation page.

## Status

In daily use on the real robot: standing, walking, current balancing, start at boot and the Shut down button. The author's robot is the only one it has run on.

## Documentation

Read it online at https://mikedowney.github.io/HexStrider/pxhex/web/docs.html, or run the program and open `/docs`, or open `pxhex/web/docs.html` in a browser.

## License

MIT, see `LICENSE`.
