# HexStrider change log

Newest entries are at the bottom. The same table is in section 17 of the documentation page (`pxhex/web/docs.html`).
The first entries below were written while the project was still called pxhex.

## Real servos (version 0.4.0)

Files: `pxhex/dynamixel.py` (protocol 2.0, CRC, serial port), `pxhex/hwdriver.py` (driver), `pxhex/simbus.py` (emulated servos), `hwtest.py` (bench tool).
Only one program may own the servo bus: stop the old `xshexapod_rpi4_boot.service` and any other pxhex first.

Staged bring-up, each step only after the one before looks right:

1. `python3 hwtest.py status`   read-only: model, mode, drive mode, offset, position, voltage, current, temperature of all 18 servos.
2. `python3 hwtest.py bench`    read-only: bus cycle time. The control loop wants the 95% figure under about 14 ms.
3. `python3 hwtest.py leg left_front`   torque on ONE leg (legs on the stand), each joint +/-8 degrees slowly; aborts if a joint does not follow or the current is high; then the leg goes limp. Add `--to-stand` if the limp leg sags: it first carries the leg slowly to the standing pose.
4. `python3 run.py --hardware`  web page; nothing moves until Stand. The web page opens LOCKED: press YES there to enable motion (no typing in the terminal). Use `--yes` to start unlocked, for a service. E-STOP cuts torque on all 18 servos.

Safety rules in the driver: connect() only reads; torque comes on only after goal := present (and nothing may jump); servo settings are checked
against what the angle conversion assumes (position mode, drive mode, zero offset) and a mismatch refuses to start; a servo with a latched
hardware error is not cleared automatically; no EEPROM register is ever written; Ctrl+C sits the robot down before releasing torque.

## Supply graph and battery estimate (version 0.4.0)
* The strip under the 3D view is a live graph of the supply voltage (blue) and total servo current (orange) for the last 3 minutes. The dashed red line is the low-voltage warning. The server keeps the last 15 minutes (`/api/history`), so reopening the page shows what happened while it was closed.
* The top-down view moved to the side panel (same size).
* Battery charge estimate for a LiPo pack (`battery` section in `config.json`: 3 cells, 2200 mAh, 0.06 ohm pack resistance). It adds the load sag back to the measured voltage, smooths it, and looks it up in a typical LiPo resting-voltage curve. It also counts the mAh the servos have drawn since start (the Pi's own draw is not included). Expect roughly +-10-15 percent. It is meaningless on a bench supply. Warnings appear at 20 percent and 10 percent.
* `voltage_warn_high_v` is now 12.8 V so a freshly charged 3S pack (12.6 V) does not warn.
* Speed slider: 0.2 to 5, default 1.0. Up to 1 it scales stride and stepping rate as before. Above 1 the strides stay as long as the legs can reach and only the stepping rate grows. On the real servos the joint-speed limiter (250 deg/s) engages above roughly 1.3, the legs then lag the gait, and walking does not get proportionally faster. Try values above 1.3 on the stand first.

## Version 0.4.0: web YES and consumed-mAh counter
* The YES confirmation moved from the terminal into the web page. With `--hardware` (or `--simbus`) the page opens with an amber **MOTION LOCKED** bar; Stand is refused until you press **YES - enable motion**. E-STOP always works. `--yes` starts already unlocked (for a service with nobody at a keyboard). A dry run (`python3 run.py`) is never locked.
* **Consumed mAh**: the servo current is integrated over time (`extra_load_a` in the `battery` section adds a constant for anything else on the battery, such as the Pi) and shown in the graph header as "consumed N mAh of 2200 (P%)". The count is saved to `~/.pxhex/battery.json` and survives restarts. Press **reset** when you fit a fresh, fully charged battery. (Servo current only unless you set `extra_load_a`; the Pi's own draw is otherwise not counted.)

## 0.4.1

- Swing path now leaves and lands with a share of the stance foot speed (`gait.swing_tangent_gain`, 0.25; set 0 for the old stop-and-go profile, `gait.swing_profile: "ease"`), which reduces the hitch at lift-off and touch-down.

## 0.4.2 - walk recorder

The **record** button in the graph header starts a recording (up to 2 minutes at 50 Hz); **stop and save** writes `walk_record.csv` (to `/mnt/HexapodShare/results` when that exists, else `~/.pxhex`). Each row has time, loop dt, state, command age, gait phase, stride, lift, limiter activity, volts, amps, and commanded and measured angle for all 18 joints. Use it to see pauses between steps and to check the standing angles against what the servos report.

## 0.4.3

- `hwtest.py reboot <id>` now works when a latched hardware error (for example overload) makes the normal connect refuse, which is exactly when it is needed.

## 0.4.4 - foot settle after standing

After every rise the robot now lifts each tripod group about 22 mm for a moment, one group at a time, and puts it down again, so no foot is left dragged out of place with its servo fighting the floor. Walking commands are ignored for the ~3 s this takes; `settle` in config.json sets `enabled`, `lift_mm`, `up_s`, `hold_s`, `gap_s`.

## 0.4.5 - staged rise

Standing up from the belly no longer blends joint angles (which slid the feet over the floor and left the servos fighting friction: ~13 A in the stand-up graph). It now (1) lifts every foot about 10 mm with the belly still down, swinging it to its landing spot, (2) puts the feet down, (3) pushes straight up so every foot stays where it landed; the foot settle from 0.4.4 still runs afterwards. `rise` in config.json: `staged`, `lift_mm` (10 is about the most the femur limit allows), `push_s`. If the staged path is unreachable it falls back to the old rise.

## 0.4.6 - 3 degree margin to the mechanical stops

Every commanded joint now stays at least 3 degrees inside the angle each leg reached when pulled to its stops (`joint_limits_by_leg_deg` in config.json; femur minimum and tibia maximum per leg). The servo driver clamps to the same per-leg limits as its last line of defence. Forward, backward and turning keep the full stride; sideways stepping automatically drops to about 55 % stride. The other ends (femur maximum, tibia minimum, coxa) have NOT been measured yet: run `python3 hwtest.py --out FILE stops` on the Pi (controller stopped, torque off) and sweep every joint by hand to both stops while it records.

The staged rise of 0.4.5 needs the legs at their stops to plant the feet at their landing spots, so with these margins it does not fit and the robot uses the old rise followed by the foot settle (`rise.staged` stays on and takes over if it ever fits).

The folded (sleep) pose moved from femur -90 / tibia 90 to -86 / 86 so that sitting down also keeps 3 degrees from the stops; the standing radius is pinned (`pose.home_radius_mm` 162.9) so the standing pose is unchanged.

### Also in 0.4.6

- **Ground speed** in the Drive card: the body speed over the floor, measured from how fast the feet in stance move backwards (mm/s and cm/s, forward and left parts).
- **Legs table view button**: click it to cycle position, position error (commanded minus measured), the servo goal, current, temperature, voltage, velocity, torque, servo ID, direction (drive mode), operating mode, model number, firmware and homing offset. These are the registers the driver already reads (every cycle: current, velocity, position, goal, voltage, temperature; once at connect: model, firmware, mode, drive mode, homing offset). In a dry run the model, firmware and mode are shown as "simulated".
- **Family check after standing**: the settle now compares the current of the same joint on all six legs (femurs with femurs, tibias with tibias, coxas with coxas). A leg more than 300 mA (or 40 %) above the median of its family is lifted and re-planted on its own, then checked again, up to 3 passes; if it is still out of family the event log says which servo and by how much. Settings under `settle`: `family_check`, `family_abs_ma`, `family_rel`, `max_passes`.

## 0.4.7

- First real stop measurement (left side, `hwtest stops`): coxa reaches +55.9 deg on left middle, so the coxa limit is now +/-52.5 (was +/-55, only 0.9 deg of margin). The belly-pose tibia reading of about +93 deg is a fold-in contact, not the servo stop (the tibia travels to +122..+129 in other poses), so the tight per-leg tibia maximum stays until it is measured against the femur angle.
- `hwtest stops` defaults to 240 s and prints every 15 s which joints have not been moved yet.

## 0.4.8

- `hwtest stops` can be ended early with Ctrl-C; it then still prints and saves what it recorded.

## 0.4.9 - all joint stops measured, limits re-checked

Two `hwtest.py stops` sweeps (all 18 joints, both ends) are now in; every software limit is checked by a test to be at least 3 degrees inside the measured stop.
Two limits were too close and changed (per-leg, in `joint_limits_by_leg_deg`): **right middle coxa** minimum -52.5 -> -41.2 (it stops at -44.2/-44.4 in both sweeps), and **right middle femur** maximum 90 -> 88.5 (reached only 91.5). Nothing else changed.

## 0.4.10 - 3D mouse no longer treated as a gamepad

The web page read the first "gamepad" the browser reported. A 3Dconnexion SpaceNavigator on the PC reports itself as one, and its twist axis sat at full deflection, so the robot got a constant turn command (0, 0, 1.00) and started walking by itself, and its buttons could trigger stand, sit and E-STOP. The page now skips 3D mice (by name or by USB id). Real pads are unaffected.

Also fixed: the Pi-side pad default for TURN was axis 2, which on a PS4 pad is the L2 trigger (rests at -1 = full turn, so the robot turned on its own). It is now axis 3, the right stick's horizontal axis. New: **body pitch on axis 4** (right stick vertical, forward = nose down, up to 10 degrees, back to level when released; sign and axis can be changed with the pad setup buttons, there is a new `pitch` button). A pad map already saved in `~/.pxhex/gamepad_map.json` overrides the default; delete it to pick up the new default.

## 0.4.11 / 0.4.12 - auto-trim of the foot heights (equal load on the six femurs)

Standing on the floor the two middle femurs drew 2-3x the current of the corner femurs (e.g. 920/729 mA vs 320-473 mA). The recording shows the same thing as joint position error (middle femurs 4-5 degrees behind their command, corners about 2), about 172 mA per degree on every servo, so the servos are alike and the middle legs genuinely carry more.
New **Auto-trim feet** button (Body card, only while standing still). With all six feet on the floor, every foot is moved at the same time at a speed proportional to how far its femur current is from the average of the six: a femur drawing more is raised (it presses less), one drawing less is lowered. It is a slow integrating loop (about 4 s time constant), so the way the body shares its weight settles by itself. When the six currents have stayed within 8 % of each other for 3 s, the trims are saved, all feet are re-planted (the tripod-group lift used after standing up) and the currents are checked again; if they have drifted apart by more than 15 %, it balances again (up to 3 passes).
(An earlier 0.4.11 version lifted each leg and lowered it until first contact. That did not work: the body sags toward a lifted leg, so the touch height depends on which leg is lifted, and it found almost no trim. Closed-loop balancing was the user's idea.)
* A foot that reaches the +/-12 mm trim limit without matching the others is put back at its starting height; if balance is not reached in 60 s the best so far is kept; a femur above 1600 mA stops everything.
* E-STOP or Sit cancels it. Pose sliders and walking are locked while it runs.
* The result is saved in `~/.pxhex/foot_trim.json` (hardware runs) and applied on every stand (slewed in at 6 mm/s). **Clear trims** removes it. `foot_trim_mm` in config.json sets hand-made starting trims per leg. The trim is added to the foot height in every pose and gait phase.
* Config section `autotrim`: gain_mm_s_per_ma, max_rate_mm_s, converge_spread, converge_hold_s, balance_timeout_s, abort_ma, max_trim_mm, max_passes, ok_spread.
* The walk recorder now also logs every servo's current (columns `<leg>_<joint>_ma`).

## 0.5.0 - new stand-up sequence

The stand-up is now (all inside the per-joint limits, which are at least 3 degrees from the measured stops):
1. **Pull femur and tibia in** to lift every foot off the floor (`rise.lift_mm`, up to 10 mm; reduced if that is what fits), 0.9 s.
2. **Centre the coxas**, 0.4 s.
3. **Put the feet on the floor**, 0.6 s. The legs are folded so far in on the belly that a foot cannot be put down at its home radius without going past a margin, so each foot is planted 5-11 mm further out, at the nearest radius where the whole sequence fits.
4. **Raise the body** with every foot planted (no sliding), 2 s.
5. **Re-plant each tripod group** (lift 22 mm and put down again): each foot is carried to its true home position while it is in the air.
6. **Equalise the femur currents** (the auto-trim loop) starting from the saved trims, normally a few seconds, and 7. keep the resulting foot trims (saved for the next stand).
Walking commands are ignored until step 6 is finished (the page shows "settling"). `rise.balance: false` skips step 6. The old "out of family" check (lift and re-plant a leg with too much current) is gone; the equaliser replaces it. If the gentle sequence ever does not fit inside the joint margins, the plain blended rise is used instead (with a note).
The **Auto-trim feet** button now does: equalise, re-plant every foot, equalise once more, and stops there (no extra checking passes).
Config: `rise` {staged, lift_mm, up_s, center_s, down_s, push_s, balance}; `settle` {enabled, lift_mm, up_s, hold_s, gap_s}; `autotrim` {gain_mm_s_per_ma, max_rate_mm_s, converge_spread, converge_hold_s (2 s), balance_timeout_s (60), stand_timeout_s (20), abort_ma, max_trim_mm}.

## 0.5.1 - defaults and Shut down button

- Default body height is now **95 mm** (`pose.home_height_mm`, the page slider starts there; the stand-up sequence is checked at that height) and the default speed is **2.0** (`gait.default_speed`; speeds above 1 step faster, the joint speed limiter still applies).
- **Shut down** button at the top left of the page (asks to confirm): sits the robot down, cuts servo torque, exits the program and powers the Pi off (real robot only; a dry run just exits). The Pi needs this one-time rule so the program may power it off without a password; the button refuses and prints it if it is missing:
  `echo "$USER ALL=(root) NOPASSWD: /usr/sbin/shutdown" | sudo tee /etc/sudoers.d/pxhex-shutdown && sudo chmod 440 /etc/sudoers.d/pxhex-shutdown`

0.5.2: the Shut down button now tests the sudo rule with a harmless `sudo -n /usr/sbin/shutdown -c` before it sits the robot down, so a missing rule is refused up front (the program stays running) instead of exiting and then failing to power off. The rule covers `/usr/sbin/shutdown` with any arguments.

## 0.5.3 - starts at boot, beeps

- `setup_boot.sh` (run once on the Pi) disables the old Interbotix service (`xshexapod_rpi4_boot.service`), makes sure Bluetooth powers up at boot (`AutoEnable=true`), and installs `pxhex.service`: `python3 -u run.py --hardware` as user pibot, started after Bluetooth and the network, restarted 5 s after a failure (e.g. the servo bus not enumerated yet), never restarted after a clean exit (the Shut down button exits cleanly). Motion is still LOCKED until YES is pressed on the page.
  `sudo systemctl status pxhex`, `journalctl -u pxhex -f` (live log), `sudo systemctl stop pxhex` (sits the robot down first), `sudo systemctl disable pxhex` (no start at boot).
- `pxhex/beep.py`: a rising three-note beep when the web page is up and ready, a falling one just before the Pi powers off. Plays through `aplay` on `beep.device` (default the 3.5 mm headphone jack, `plughw:CARD=Headphones,DEV=0`), so a speaker must be plugged in there; `"enabled": false` turns it off; volume with `alsamixer`. A missing speaker is silently ignored.

0.5.4: the version number is shown in the page header (next to the "HexStrider" title) and served by /api/info.

## 0.5.5 - pad buttons

Default pad buttons are now: **Share (8) = stand, Options (9) = "YES - enable motion"**, Square (3) = sit, X/triangle (2) = E-STOP. A new `arm` target can be learned from the pad panel ("enable motion"). A saved `~/.pxhex/gamepad_map.json` overrides these defaults, so delete it (or press "reset" in the pad panel) to get the new buttons. A pad button press never needs more than one press to enable; nothing moves until Stand is pressed.

0.5.6: the on-screen right joystick also mirrors the pad's pitch axis (up/down); `/api` pad status has `pitch`.

0.5.7: Sit is pad button 3 (square on the PS4 pad; was 1).

0.5.8: Stand, Sit, Clear fault and E-STOP moved into the top bar (always visible, the bar stays on screen when the page scrolls); warnings show in the bar too.

## 0.5.9 - documentation

New `pxhex/web/docs.html`, a self-contained page (no internet needed) served at `/docs` and linked as **Docs** in the page header: overview, mechanical design and dimensions, coordinate frames, forward and inverse kinematics with a worked example, body pose pipeline, joint limits and the measured stops, gait engine, control loop and state machine, the stand-up sequence and current balancing, the servo driver, the web API and pad mapping, installation, configuration reference, safety design, tests, open items and version history. Keep it in step with the code when things change.

## 0.5.10 - tabbed one-screen layout

The page now fits one screen with no scrolling. The two joysticks (with the ground speed) stay fixed at the top of the right column; below them a tab bar selects **1 Body** (gait, speed, height, roll/pitch/yaw, auto-trim), **2 Top** (top view), **3 Legs** (per-servo readings), **4 Pad** (gamepad status and setup) and **5 Status** (telemetry and events). Keys 1-5 switch tabs, and the last tab used is remembered in the browser. The HARDWARE badge is now green (DRY RUN stays amber).

## 0.5.11 - faster stand-up, and no balancing on noise

The stand-up took about 28 s because the femur-current balance ran into its 20 s timeout. Re-plant is now 1.7 s (was 2.8), the equaliser is faster (gain 0.008, 2.5 mm/s) and accepts a 10 % spread held for 1 s, the pause before it starts is 0.4 s, and the stand-up balance gives up after 8 s (`autotrim` section of `config.json`).

The equaliser now also refuses to work on noise: if the six femurs average less than `min_load_ma` (150 mA) the feet are not carrying the robot and the balance is skipped with a note, leaving the trims alone. If a balance ends without improving the spread, the trims are put back as they were. (An event log with femur currents of 30 to 43 mA had driven trims to the 12 mm limit chasing noise.)

## 0.5.12 - phone layout

The page detects a phone (a touch screen whose short side is under about 520 CSS px, e.g. a Galaxy S25 Ultra at about 412 x 915) and switches layout; the desktop layout is unchanged.

- **Portrait:** one screen, no scrolling. Header with Shut down, status and a full-width **Stand / Sit** row; two large joysticks; ground speed; seven tabs (Body, Top, Legs, Pad, Status, plus **3D** and **Power**, which hold the 3D view and the supply graph that sit beside the controls on a desktop); and a full-width **E-STOP** bar fixed at the bottom.
- **Landscape:** the joysticks sit at the two edges for the thumbs, the tabs fill the middle, and E-STOP is in the top bar.
- Both joysticks can be held at the same time. The 3D view rotates with one finger and zooms with a two-finger pinch. The browser's own page zoom, pull-to-refresh and long-press menus are disabled on the controls.
- If Chrome is set to "Desktop site" the page sees a wide screen and shows the desktop layout; turn that off.
- Joystick knobs are now positioned in percent, so the pads can be any size.

## 0.5.13 - full screen button, tighter phone landscape

New **full screen** button (the square-corners icon in the header, next to Docs) toggles the browser's full-screen mode, which hides the address and tool bars and gives a phone about 100 px more height. Chrome only allows it from a tap, so it cannot start by itself. Phone landscape is more compact: smaller joysticks, the ground speed under the left joystick, no panel headings, tighter sliders, so the Body tab fits without scrolling on a 915 x 412 screen.

## 0.5.14 - phone warnings no longer move the layout

On a phone, the fault text and the warning line (joint speed limit, reach limit, low supply...) now float over the top of the page just under the header, each limited to two lines, instead of wrapping inside the header and pushing everything down. They never take touches (the joysticks underneath still work), and the full text is available as the element's tooltip. The phone header is also shorter: Shut down, version and the DRY RUN / HARDWARE badge on the first row, the state, full screen and Docs on the second, Stand / Sit on the third; the "connected" label only shows when the link is lost.

## 0.5.15 - warnings at the bottom, 3D view scaling fixed

- On a phone the warning and fault text now sit at the bottom right, right-justified, just above the E-STOP bar (above the bottom edge in landscape), at most two lines each.
- The 3D view's scale was multiplied by the screen's pixel density twice, so it came out far too big on a phone (density about 3.5) and on any high-density screen. It now scales to fit the width and height of the view (the whole robot fits a portrait phone), and the zoom range is 0.12x to 3x (was 0.4x to 2.5x), for both pinch and mouse wheel. A standard-density desktop looks the same as before.

## 0.5.16 - event log in its own tab, with a Copy button

The event log moved out of **5 Status** into its own tab, **6 Log** (key 6), on desktop and phone; the phone's 3D and Power tabs are now 7 and 8. The **Copy** button puts the whole log (newest first) on the clipboard. It uses the browser clipboard when the page is a secure context and a hidden-textarea copy otherwise, so it also works over plain `http://` to the Pi. The log text can also be selected by hand, and a selection is no longer wiped when a new event arrives.

Also fixed: the gamepad set-up click handler was attached to every small button on the page (view, record, reset...), so clicking them also sent a bogus gamepad command and could flash an error toast. It is now attached only to the gamepad set-up buttons.

## 0.5.17 - the ground grid moves in the 3D view

The robot walks in place on screen (its feet stay in the footprint frame), so there was no sense of motion. The ground grid is now a world-fixed 100 mm grid (heavier line every 500 mm, drawn inside a 600 mm circle around the robot) that slides and turns under the robot as it walks, driven by the measured ground speed and a new measured turn rate (`speed.wz_dps` in the status, from the stance feet like the existing speed; + = counter-clockwise). It stops when the robot stops. The 3D view's pose is not changed, only the grid.

## 0.5.18 - renamed HexStrider

The visible name is now **HexStrider**: browser tab title, page header, documentation page and README. Internal names are unchanged on purpose (`pxhex` folder and package, `pxhex.service`, `~/.pxhex`, `/docs`), so updating is the usual install block and nothing else on the Pi needs touching.

## 0.5.19 - Curl pose

- **Curl** button next to Stand and Sit: coxa 0, femur -85, tibia 108 degrees (`pose.curl_deg`). It tucks the legs in for a robot on its stand, in the hand or in storage. The curled feet are about 62 mm below the hips and the belly only 33 mm, so do not use it on the floor; the page asks once before the first curl. Sitting is unchanged.
- Curl works only from sitting. Sit or Stand unfold the legs again. Shut down leaves them curled. No gamepad button is assigned; choose one in the Pad tab.
- If a joint draws more than 900 mA or lags more than 10 degrees for 0.15 s while curling, the legs go back to sitting and the log names the joint.
- **Fixed:** pressing Stand with the legs folded past the walking limits (for example by hand) made the driver snap the tibias to their limit in one step, more than 20 degrees. They now unfold slowly before the normal stand-up.
- Shutting down in the middle of sitting or curling now waits for the move to finish before cutting torque.

Setup files, same version: `deploy/99-hexstrider.rules` never set the FTDI latency timer, because one line matched the wrong device level. Corrected, and gamepads are now readable without extra groups. HexStrider now runs on Raspberry Pi OS Lite (Trixie).

## 0.6.0 - camera and IMU

- **Camera**: live picture beside or above the 3D view on a big screen, in its own **Camera** tab on a phone. `flip` turns it upside down, `stop` hides it. 960 x 540 at 15 frames a second from `rpicam-vid`; the camera runs only while someone is watching. Settings under `camera` in `config.json`.
- **IMU tab** (key 7): artificial horizon, roll, pitch, relative heading. `Set level` stores the present position as zero, a menu tells it which way the board faces, and a tick box tilts the 3D robot as measured. Display only: nothing here moves the robot.
- Phone tabs are now Camera, Body, Top, Legs, Pad, Status, Log, IMU, 3D, Power.
- `deploy/hexstrider-wifi.sh`: the robot starts its own Wi-Fi network when the home one is out of range, and goes back when it returns.

## 0.6.1 - camera settings, new decks

- **Camera settings** on the picture: focus (manual distance or automatic), frame rate (5 to 30), size, JPEG quality, exposure, motion mode, shutter, gain, brightness, contrast, color, sharpness, white balance, and a reset. They are remembered in `~/.pxhex/camera.json`. A new setting restarts the camera, about a second.
- **Movable bar** between the camera and the 3D view: drag it to resize both, double-click for equal halves. The browser remembers it.
- **Belly clearance** (`bottom_clearance_mm`) is now 25 mm, for the new one-piece printed bottom, and the sitting pose is 0, -85, 80 (was 0, -86, 86) so that the feet still clear the floor when the body rests on its higher belly. With the older two-plate bottom use 33 and 0, -86, 86.
- **IMU direction** defaults to the X arrow pointing to the robot's right (`imu.facing_deg` 270), as mounted on the new top deck. A direction set on the page still wins.
- **Printed parts**: STL and 3MF files of the top deck, bottom tray and camera bracket, with print settings, screws and notes, in `hardware/`.

## 0.6.2 - pitch on the page's stick, wiring docs

- **Fixed:** the right-hand stick on the page is labelled "turn / pitch" but only turned. Up and down now pitch the body by up to 10 degrees (up = nose down) and letting go levels it, as on the gamepad. A gamepad plugged into the PC does the same if the browser knows its layout.
- **Pad tab**: says when no stick is set for pitch, and why a pitch was refused.
- **Docs**: new section 2.6 on powering and wiring the Pi, camera and IMU, with a header pin map and checks. New section 2.7 lists the exact converter, camera and IMU, their limits, where to buy them and what to use if they are gone. Section 2.3 has a table of heights with the printed decks; the 25 mm belly clearance was re-checked against the drawings and a recording from the robot.

## 0.6.3 - Poses tab, Sky pose, Camera Settings tab

- **Poses** tab (key 8) with **Curl**, moved from the top bar, and the new **Sky** pose: all six legs straight up, belly on the floor. Coxa 0, femur -85, tibia -45 degrees (`pose.sky_deg`), at least 3.5 degrees inside the stops on every leg. The swing takes 4 seconds (`pose.sky_time_s`). The feet only rise on the way up, but the legs swing out wide, so keep about 40 cm clear around the robot's center. If a joint meets something, the legs go back to sitting.
- Sit or Stand brings the legs down again, and so does Shut down. E-STOP lets go of them and they fall outward.
- Stand with the legs raised by hand now brings them down gently before the normal stand-up.
- **Camera Settings** tab (key 9): stop, flip and all picture settings moved off the picture. On a phone the picture stays visible next to them.
- Both poses can be put on a gamepad button in the Pad tab.

## 0.6.4 - horizon on the camera picture

- The IMU's artificial horizon is drawn, half transparent, in the bottom right corner of the camera picture. Switch it off in the **Camera Settings** tab; the browser remembers it. The browser draws it, so the Pi has no extra work. It disappears when the IMU sends no data. The picture may lag a little behind the horizon.

## 0.6.5 - walking robot on the camera picture, heading in the horizon

- The 3D robot is also drawn over the bottom left corner of the camera picture, seen from behind so that it faces the way the camera looks. A tick box in the **Camera Settings** tab switches it off.
- The heading is shown in the middle of the artificial horizon, in the IMU tab and on the picture.
- **Hide on camera / Show on camera** button in the IMU tab for the horizon on the picture.
- The frame rate moved to the top left corner of the picture.

## 0.6.6 - the camera gets the whole area

- The 3D view moved to the **Body** tab, below the controls, and the camera picture uses the whole area. The bar between them is gone. Without a camera the 3D view keeps the big area, and on a phone it keeps its own tab.
- **Hide robot on camera / Show robot on camera** button in the Body tab.

## 0.6.7 - poses straight from standing on the stand

- **On its stand, Curl and Sky work straight from standing and the page asks nothing.** The femur currents tell whether the feet carry the robot. On the floor nothing changes: sit first, and the page asks before the first pose. After sitting or posing on the stand the answer is kept until the IMU notices that the robot was moved.
- The top view moved to the **Body** tab too, so the tabs are now numbered 1 to 8. On a phone it keeps its own tab.

## 0.6.8 - wave, dance, service pose, low-voltage speed limit

- **Wave** and **Dance** in the Poses tab, from standing. Wave leans the body away, lifts the right front leg and waves; Dance sways, circles and dips for 15 seconds with all feet planted. Pressing again, moving the stick or Sit ends them, always with the foot put down before the weight returns. Both are rehearsed in software first and made smaller, or refused, if a joint would come too close to its limit.
- **Service** pose: legs straight out to the sides at hip height, to reach screws, horns and cables. On the way the feet never go lower than in the sitting pose, so it works on the floor too.
- **Low voltage:** when the servo supply drops below 6.5 V the speed is limited to 1.0 (`safety.low_voltage_v`, `safety.low_voltage_speed`). The limit stays until you press **Lift limit** in the Body tab or reset the battery counter. It also ends a wave or dance.
- The speed slider now follows the robot, so a second screen or a restarted page shows the real setting.

## 0.6.9 - tighter curl

- **Curl** folds further in: femur -87.5, tibia 121.5 degrees (was -85 and 108), 3 degrees or more from the stops measured with all six legs folded. The weight of each leg is now about 30 % closer to its femur joint, so a curled leg is less likely to sag when the power goes off. The feet are about 68 mm below the hips.

## 0.6.10 - curl and sleep

- Curl is now called **Curl and sleep**: two seconds after the legs are folded the servos switch off (`pose.curl_sleep_s`, 0 keeps them on). Holding the curl took about 1.8 A. Sit, Stand and the other poses wake it, starting from where the legs are. If a leg has been knocked out of the curl the Poses tab says so, and pressing the button again tucks it back in.
- The feet are lifted more gently when they re-plant after standing up (`settle.up_s` 0.5, was 0.35). The old lift drew about 4.5 A for a moment and pulled a 3 A bench supply down to 9.3 V. Standing up takes about 0.6 seconds longer.
- Checked on the robot (2026-12-31): all poses, Wave and Dance on the stand; Wave and Dance also on the floor on battery. The low-voltage limit has been checked in the simulator only.

## 0.6.11 - more dances, gentler start from dropped legs

- **Dance** is 1.6 times faster, and there are three new ones: **Twist** (quick twists, level, low and leaning back), **Hula** (the tilt runs around in a circle) and **Tap** (the feet tap one after the other; five are always down). A **tempo** slider in the Poses tab goes from 0.6 to 1.5 and works while the robot dances. A dance now repeats until you press its button again, move the stick or press Sit, or for one minute.
- Standing up with a leg that has dropped (after E-STOP, for example) lifts that leg at no more than 60 degrees per second on average (`rise.up_dps`). It used to take 0.9 seconds whatever the distance, up to 265 degrees per second. Standing up from sitting is unchanged.
- Checked on the robot on the floor, on battery (2026-12-31): Dance from tempo 1.0 to 1.5, Twist, Hula and Tap at 1.5. The joints made 74 to 97 % of the commanded movement. Hula at 1.5 is the hardest: 1.39 A in one femur, where a dance is stopped at 1.6 A. The slow lift was checked on the stand after an E-STOP: a leg hanging at +61 degrees came up 152 degrees in 2.5 seconds, at no more than 90 degrees per second and 2.1 A in total.

## 0.7.0 - scripts

- New **Scripts** tab with an editor, Check, Run and Stop. Scripts are plain text: one command per line, with loops, conditions, variables, formulas and sensors. They can do what the buttons and sliders do, and also place single feet and joints and follow a formula 50 times a second. Mistakes are reported with their line before anything moves. The full reference is in the docs, section Scripts.
- Scripts are kept on the robot, can be uploaded from the computer or phone, and are also listed from the shared folder. Six examples are included.
- Joint limits, joint speed limit, E-STOP, low-voltage limit and the YES button apply to scripts too. Sit, a stick, or closing the last page stops a script.
- Recordings can have a name, may last 3 minutes, and have a new last column with the script line. A script's recording is written beside the control loop, so a slow network share does not hold up the legs.
- The record button shows the robot's real recording state on every screen.
- Checked on the robot on its stand (2026-12-31): the examples with single legs, formulas, sensors and all legs by angle.

## 0.7.1 - recordings in scripts

- `record start` while a recording is running gives a warning and the script goes on. That recording continues, and the matching `record stop` leaves it running. `record stop` without a recording is a warning too.
- Checked on the robot on its stand (2026-12-31): a 35-second script with body, feet, single joints, a formula, walking, a dance and all legs from sitting, while a recording from the page was running.

## 0.7.2 - small fixes

- Scripts tab: the line numbers stay in step with the text at the very end of a long script, and the scrollbars are dark.
- The event log says when the IMU goes silent and when its data is back.

## 0.7.3 - honest current and mAh

- **What was wrong:** the XL430 reports a load in 0.1 % of full drive at address 126. The program took it for a current of 2.69 mA per step (that is the XM430). The servo current was shown about four times too high, and the Pi, the camera and the electronics of the servos were left out.
- **Now:** the graph, the warning, the recordings (`amps`), the script word `amps` and the mAh counter use an estimate of the total current from the battery: 1.10 A idle + 0.08 A camera + 0.03 A Bluetooth pad + 0.60 A per servo-equivalent of full drive. The constants are fitted to readings of a bench supply and can be changed in `config.json` under `power`.
- **mAh counter** counts the always-on part too, and shows the split when you hold the mouse over it. Reset writes the old count to the log. A count from before 0.7.3 is dropped.
- **Legs tab** shows the load of each servo in %. New script word `load(RF, femur)`, in %. `ma(...)` still works and keeps the old scale (26.9 = 1 %).
- Checked on the robot (2027-01-01) against the display of a bench supply at 12.2 V, walking on the stand for 10 s: 2.79 A on the supply, 2.82 A from the model. Walking on the floor has not been compared yet.
- **Docs**: a breakdown of the current by part. At rest, 0.79 A of the 1.18 A goes to the electronics of the 18 servos.
- The current warning is now at 5 A total. Balancing, stand detection and blocked-leg protection are unchanged.

## 0.7.4 - recover from an overloaded servo

- **Clear fault restarts a servo that locked itself after an overload** (it flashes red). Before, only switching the servo power off or `hwtest.py reboot` helped. Overheating, encoder and electrical errors still need a look at the servo first.
- **After a script:** if a joint has to hold more than 50 % load for 1.5 s, the robot sits down. Before, nothing watched the last pose of a script. Example 06 was run on the floor, and the right back femur held about 66 % until its servo locked.
- **Example 06** now sits down at the end and says more clearly that it belongs on the stand.
- **E-STOP with silent servos:** when servos did not answer, the control loop kept the program busy and the E-STOP button and the page could wait many seconds (up to 19 s in a simulation; the torque had already been switched off by then). Now about 0.2 s.
- **Servo power switch off** is recognized: the fault says so, no old voltage is shown, the mAh counter goes on with what the Pi takes (`servo_idle_a` in `power`), and Clear fault works once the power is back.
- In FAULT the other servos are still read. E-STOP no longer hides the reason of a fault. The "no data" mark goes away when data is back.
- Checked on the robot on its stand (2027-01-01): servo power off and on, then Clear fault and Stand. The restart of an overloaded servo and the sitting down after a script are only tested with emulated servos so far.

## 0.7.5 - camera zoom

- **Zoom** in the Camera Settings tab, 1x to 3x, with the width of the view in degrees. It shows the middle of the picture, so the legs at the sides can be left out (about 1.4x). The picture stays sharp at 960 x 540 up to 2.4x. Also in scripts: `camera zoom 1.4`.

## 0.7.7 - pan and tilt the zoomed picture (includes 0.7.6)

- **Pan and tilt** sliders under Zoom, shown when zoomed in. They move the visible part inside the full picture: at 1.4x about 19 degrees left or right and 11 up or down, at 2x 32 and 18. Nothing moves on the robot. The bracket points the camera about 10 degrees down, so 1.4x with the tilt at "up 10" looks straight ahead.
- In scripts: `camera pan -100` is the left edge, `camera tilt 100` the top.
- Checked on the robot (2027-01-01): zoom, pan and tilt.

## Hardware, January 2027 - printed shell

- **Shell**: a one-piece spider shell that clips on the top deck, as STL and 3MF, with print and fitting notes, in `hardware/`. Printed and fitted on the robot: 77 g.
- **Pictures**: the whole robot with its legs and shell, in the README, `hardware/` and section 2.3 of the documentation. The picture of the open body stays. The layout drawing in section 2.1 shows the outline of the shell.
- **Exploded views** of the body with its electronics and of one leg, naming every part and screw, with a screw list for the legs.
- **Servo name** written in full: Dynamixel XL430-W250-T. The program itself is unchanged.
- **Docs**: new section 2.8 with the manuals, data sheets, drawings, CAD files and shops for the servos, idlers, U2D2, power board, feet, Pi, camera and IMU.
- **Docs**: servo cables and the metal IL-F2 leg bracket in the parts list, and why the ROBOTIS FR11-H101K frame is not the same part.
- **Notes for builders**: what to do if the metal leg brackets are no longer sold, with the sizes to keep, in `hardware/`. Ideas only, nothing of it is built.
- **Leg bracket drawing**: STEP and DXF files of the metal leg bracket, to have it cut and bent. Not made or tested yet.
- **ROBOTIS FR11-H101K frames**: what changes in the hardware and in `config.json` when they replace the metal leg brackets and the coxa shells. Simulation only.

## 0.8.0 - uneven terrain

- **Uneven terrain** button in the Body tab, for rugs, thresholds and bumps. It switches to tripod, speed 0.5 and a body height of 110 mm, and puts everything back when it is switched off.
- Each step: lift until the measured clearance is reached (30 mm, slider 20-40), swing, lower each foot until the servo loads say it presses on the floor, then share the load between all six feet for a moment. The foot trims are not changed.
- The body is kept level and the heading held with the IMU. Without an IMU the body follows the ground.
- A foot that finds no floor within 30 mm takes the step back and stops the walk until the stick is let go.
- Recordings also hold the phase, foot forces and foot heights in this mode.
- Docs: section 7.6. Stock levels are gone from the parts list.

## 0.8.1 - floor map

- In Uneven terrain mode the 3D view, the camera overlay and the top view show where each foot found the floor and how high it is, with a trail of the last steps. Display only.
- From the first recording on the robot (a 20 mm obstacle, 33 steps): a foot that lands early gives way instead of tipping the body, and a step ends only when every foot presses on something.
- The body no longer sinks and rises with each step (measured: 9 mm on average, up to 14): the weight is moved over smoothly, the sag of each leg is put in ahead of time, and the rest is corrected from the joint angles. In simulation 3-5 mm are left.
- Recordings hold the IMU: roll, pitch, heading and acceleration.

## 0.8.2 - course

- **IMU heading had the wrong sign**: + is now a left turn, as the page and the script language always said. In Uneven terrain mode this made the heading hold turn the robot by up to 3.5 degrees per step instead of keeping it straight. Seen in a recording on the robot.
- The heading hold switches itself off if the robot gets further off course three steps in a row.
- Measured on the robot with 0.8.1 over the 20 mm obstacle: body height within 4 mm per step (9 mm before), roll and pitch mostly within 1 degree.

## 0.8.3 - no more getting stuck

- Uneven terrain: a change of direction could leave three feet 47 mm from home instead of 22. With one of them on an obstacle the robot then refused every further step ("the legs cannot reach any further"). The body move is now limited by where the standing feet are, and if there is no way on, the robot centers itself first. Seen in a recording on the robot.
- Switching the mode off with feet away from home lifts them home instead of dragging them.
- Measured on the robot with 0.8.2: heading within 1.2 degrees over 33 steps, forward and sideways.
- Tested on the robot: 59 steps over a 20 mm obstacle in all directions, with changes of direction while a foot stood on it.
