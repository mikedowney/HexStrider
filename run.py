#!/usr/bin/env python3
"""Start the hexapod controller.

    python3 run.py                 dry run: simulated robot, nothing is connected or moved
    python3 run.py --simbus        dry run through the complete servo-bus code path (packets, CRC, torque rules) against emulated servos
    python3 run.py --hardware      the REAL robot on the U2D2 bus. The web page asks YES before motion is enabled, then nothing moves until you press Stand.
    python3 run.py --port 8090     use another web port
"""
import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from pxhex.camera import Camera
from pxhex.imu import Imu
from pxhex.kinematics import Geometry
from pxhex.drivers import SimDriver
from pxhex.robot import Robot, CommandError
from pxhex.server import serve
from pxhex.gamepad import Gamepad
from pxhex.beep import Beeper
from pxhex.script import ScriptStore

def build_driver(args, cfg, geo):
    if args.hardware or args.simbus:
        from pxhex.hwdriver import DynamixelDriver
        hw = cfg.get("hardware", {})
        transport = None
        if args.simbus:
            from pxhex.simbus import SimServoBus
            ids = [i for n in geo.leg_order for i in geo.servo_ids[n]]
            drive = {}
            for n in geo.leg_order:                      # as found on the real robot: coxa normal, femur/tibia reversed
                for j, i in enumerate(geo.servo_ids[n]):
                    drive[i] = 0x05 if j > 0 else 0x04
            ticks = {}
            for n in geo.leg_order:
                for j, i in enumerate(geo.servo_ids[n]):
                    ticks[i] = int(round(2048 + geo.sleep[j] * 4096 / (2 * 3.141592653589793)))
            transport = SimServoBus(ids, drive, start_ticks=ticks)
        return DynamixelDriver(geo, hw, transport=transport)
    return SimDriver(geo, cfg["sim"]["servo_lag_s"], supply_v=cfg["sim"].get("supply_v", 11.9),
                     supply_ohm=cfg["sim"].get("supply_ohm", 0.12))

POWEROFF = ["/usr/sbin/shutdown", "-h", "now"]
SUDOERS_SETUP = 'echo "$USER ALL=(root) NOPASSWD: /usr/sbin/shutdown" | sudo tee /etc/sudoers.d/pxhex-shutdown && sudo chmod 440 /etc/sudoers.d/pxhex-shutdown'

def graceful_sit(robot, timeout_s):
    """Sit the robot down before exiting so it does not collapse when torque is cut."""
    st = robot.snapshot()["state"]
    if st not in ("STANDING", "WALKING", "RISING", "SITTING", "CURLING", "RAISING", "SKY", "SPREADING", "SERVICE", "SCRIPTED"):
        return
    print("sitting the robot down first (Ctrl+C again to cut power to the legs immediately)...")
    try:
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            st = robot.snapshot()["state"]
            if st in ("SLEEP", "CURLED", "FAULT"):
                return
            if st in ("STANDING", "WALKING", "RAISING", "SKY", "SPREADING", "SERVICE", "SCRIPTED"):
                try:
                    robot.command({"type": "sit"})
                except Exception:
                    pass
            time.sleep(0.1)
        print("could not sit in time; cutting torque")
    except KeyboardInterrupt:
        print("cutting torque now")

def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(HERE, "config.json"))
    ap.add_argument("--host", default=None)
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--hardware", action="store_true", help="drive the real servos on the U2D2 bus")
    ap.add_argument("--simbus", action="store_true", help="full servo-bus code path against emulated servos (no hardware)")
    ap.add_argument("--yes", action="store_true", help="start with motion already enabled, skipping the YES button in the web page (for a service)")
    ap.add_argument("--no-gamepad", action="store_true", help="do not read a gamepad connected to this machine")
    ap.add_argument("--camera", action="store_true", help="show the Pi camera in a dry run too")
    args = ap.parse_args(argv)
    if args.hardware and args.simbus:
        print("Choose one of --hardware and --simbus.")
        return 2
    try:
        with open(args.config) as f:
            cfg = json.load(f)
    except (IOError, ValueError) as e:
        print("Cannot read config %s: %s" % (args.config, e))
        return 1
    if args.hardware:
        cfg["safety"]["max_joint_speed_dps"] = float(cfg.get("hardware", {}).get("max_joint_speed_dps", cfg["safety"]["max_joint_speed_dps"]))
    host = args.host or cfg["server"]["host"]
    port = args.port or int(cfg["server"]["port"])
    geo = Geometry(cfg)
    driver = build_driver(args, cfg, geo)
    robot = Robot(cfg, driver)
    if args.hardware or args.simbus:
        robot.set_lock(not args.yes)           # real servo path: the web page must say YES before anything can stand up
    if os.path.isdir("/mnt/HexapodShare/results"):
        robot.record_path = "/mnt/HexapodShare/results/walk_record.csv"       # so Claude can read the recording straight from the share
    robot.battery_path = os.path.join(os.path.expanduser("~"), ".pxhex", "battery.json") if (args.hardware or args.simbus) and cfg.get("battery", {}).get("persist", True) else None
    robot.load_battery()
    if args.hardware or args.simbus:
        robot.trim_path = os.path.join(os.path.expanduser("~"), ".pxhex", "foot_trim.json")      # measured foot height trims survive restarts
        robot.load_trims()
    try:
        robot.start()                          # connect(): reads only, writes nothing
    except Exception as e:
        print("Cannot start: %s" % e)
        return 1
    gcfg = cfg.get("gamepad", {})
    pad = None
    if gcfg.get("enabled", True) and not args.no_gamepad:
        pad = Gamepad(robot, gcfg)
        pad.start()
    imu = camera = None
    if args.hardware and cfg.get("imu", {}).get("enabled", True):
        imu = Imu(cfg.get("imu", {}))
        imu.start()
        robot.imu = imu
    if (args.hardware or args.camera) and cfg.get("camera", {}).get("enabled", True):
        camera = Camera(cfg.get("camera", {}))
    if imu is not None:
        robot.script.hooks["imu"] = imu.command
    if camera is not None:
        robot.script.hooks["camera"] = camera.command
    share = cfg.get("script", {}).get("shared_dir", "/mnt/HexapodShare/scripts")          # scripts that others drop on the network share
    scripts = ScriptStore(shared=share or None)
    stop = threading.Event()
    hz = float(cfg.get("hardware", {}).get("control_hz", 50)) if (args.hardware or args.simbus) else 50.0
    loop = threading.Thread(target=robot.run_loop, args=(stop, hz), daemon=True)
    loop.start()
    try:
        if camera is not None:
            robot.camera_on = lambda: camera.proc is not None
        if pad is not None:
            robot.gamepad_on = lambda: pad.fd is not None
        srv = serve(robot, host, port, pad, imu, camera, scripts)
    except OSError as e:
        stop.set()
        if pad:
            pad.stop()
        robot.stop()
        print("Cannot listen on port %d: %s" % (port, e))
        print("Something else is using it. Try:  python3 run.py --port 8090")
        return 1
    state = {"n": 0}
    def shutdown(*_):
        state["n"] += 1
        if state["n"] == 1:
            threading.Thread(target=lambda: (graceful_sit(robot, 15.0), stop.set(), srv.stopping.set(), srv.shutdown()), daemon=True).start()
        else:
            stop.set()
            srv.stopping.set()
            threading.Thread(target=srv.shutdown, daemon=True).start()
    def power_off_request():
        """The UI's Shut down button: sit, cut servo torque, exit, then power the computer off (real robot only)."""
        if args.hardware:
            # test the real thing with a harmless call: "shutdown -c" (cancel a pending shutdown) must run through sudo without a password
            if not shutil.which("sudo") or subprocess.call(["sudo", "-n", POWEROFF[0], "-c"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) != 0:
                raise CommandError("the Pi may not power itself off yet. One-time setup, on the Pi:  " + SUDOERS_SETUP)
            state["poweroff"] = True
        shutdown()
    robot.shutdown_cb = power_off_request
    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    mode = "REAL ROBOT" if args.hardware else ("DRY RUN through the servo-bus code path (emulated servos)" if args.simbus else "DRY RUN (simulated robot, no servos touched)")
    print("pxhex %s" % mode)
    if (args.hardware or args.simbus) and not args.yes:
        print("Motion is LOCKED. Open the web page and press YES to enable it. The E-STOP there cuts torque.")
    print("driver: %s" % driver.name)
    print("open http://%s:%d in a browser" % ("<this-machine>" if host in ("0.0.0.0", "") else host, port))
    beeper = Beeper(cfg) if (args.hardware or args.simbus) else None
    if beeper:
        beeper.play("ready")                   # up and listening: the web page is reachable now
    try:
        srv.serve_forever(poll_interval=0.2)
    finally:
        stop.set()
        if pad:
            pad.stop()
        if imu:
            imu.stop()
        if camera:
            camera.stop()
        loop.join(timeout=2)
        robot.stop()
        srv.server_close()
    if state.get("poweroff"):
        if beeper:
            beeper.play("bye", wait=True)
        print("powering the computer off now; wait until the Pi's green LED stops flashing before pulling the power")
        subprocess.call(["sudo", "-n"] + POWEROFF)
    return 0

if __name__ == "__main__":
    sys.exit(main())
