#!/usr/bin/env python3
"""Bench tool for the real servos. Run it on the Pi with the web controller STOPPED (only one program may own the bus).

    python3 hwtest.py status                 read-only: every servo's settings, position, voltage, current, temperature
    python3 hwtest.py bench                  read-only: how long one bus cycle takes (the control loop needs well under 20 ms)
    python3 hwtest.py leg left_front         moves ONE leg a few degrees per joint, slowly, then lets it go limp
    python3 hwtest.py --out FILE stops       read-only, torque off: you sweep every joint by hand to its stops, it records the real range
    python3 hwtest.py reboot 7               reboot one servo (clears a latched hardware error; its torque goes off)

Add --simbus to try any command against emulated servos (nothing real is touched), --out FILE to save a JSON report.
"""
import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from pxhex.kinematics import Geometry
from pxhex.hwdriver import DynamixelDriver, DriverError, describe_hw_error, R_HW_ERROR


def make_driver(args, cfg, geo):
    transport = None
    if args.simbus:
        from pxhex.simbus import SimServoBus
        ids = [i for n in geo.leg_order for i in geo.servo_ids[n]]
        drive = dict((i, 0x05 if j > 0 else 0x04) for n in geo.leg_order for j, i in enumerate(geo.servo_ids[n]))
        ticks = dict((i, int(round(2048 + geo.sleep[j] * 4096 / (2 * math.pi)))) for n in geo.leg_order for j, i in enumerate(geo.servo_ids[n]))
        transport = SimServoBus(ids, drive, start_ticks=ticks)
    return DynamixelDriver(geo, cfg.get("hardware", {}), transport=transport)


def _regs(drv, i):
    """Per-servo settings worth looking at before anything moves."""
    def rd(addr, n, signed=False):
        r = drv._read_retry(i, addr, n)
        return None if r is None else int.from_bytes(r, "little", signed=signed)
    return {"return_delay": rd(9, 1), "drive_mode": rd(10, 1), "op_mode": rd(11, 1), "homing_offset": rd(20, 4, True),
            "temp_limit": rd(31, 1), "voltage_min": rd(34, 2), "voltage_max": rd(32, 2), "velocity_limit": rd(44, 4),
            "pos_max": rd(48, 4), "pos_min": rd(52, 4), "shutdown": rd(63, 1), "torque": rd(64, 1),
            "hw_error": rd(R_HW_ERROR, 1), "p_gain": rd(84, 2), "profile_acc": rd(108, 4), "profile_vel": rd(112, 4)}


def cmd_status(args, drv, geo):
    report = {"servos": {}, "bus": {}}
    got = drv._read_block(drv.all_ids, tries=3)
    print("%-4s %-13s %-6s %9s %7s %6s %5s %5s  %s" % ("id", "leg", "joint", "pos ticks", "deg", "mA", "V", "degC", "settings"))
    import struct
    for n in geo.leg_order:
        for j, i in enumerate(drv.ids[n]):
            r = _regs(drv, i)
            err, d = got.get(i, (None, None))
            if d is None:
                print("%-4d %-13s %-6s  no answer" % (i, n, ("coxa", "femur", "tibia")[j]))
                continue
            cur = struct.unpack_from("<h", d, 0)[0] * 2.69
            pos = struct.unpack_from("<i", d, 6)[0]
            v = struct.unpack_from("<H", d, 18)[0] / 10.0
            t = d[20]
            flags = []
            if r["op_mode"] != 3: flags.append("OPMODE=%s" % r["op_mode"])
            if bool((r["drive_mode"] or 0) & 1) != (j > 0): flags.append("DRIVE=%s?" % r["drive_mode"])
            if r["homing_offset"]: flags.append("OFFSET=%s" % r["homing_offset"])
            if r["hw_error"]: flags.append("HWERR:" + describe_hw_error(r["hw_error"]))
            if err and err & 0x80: flags.append("ALERT")
            print("%-4d %-13s %-6s %9d %7.1f %6.0f %5.1f %5d  torque=%s profile=%s/%s vlim=%s delay=%s %s" %
                  (i, n, ("coxa", "femur", "tibia")[j], pos, drv.to_angle(pos) * 180 / math.pi, cur, v, t, r["torque"],
                   r["profile_vel"], r["profile_acc"], r["velocity_limit"], r["return_delay"], " ".join(flags)))
            report["servos"][i] = dict(r, leg=n, joint=j, ticks=pos, deg=round(drv.to_angle(pos) * 180 / math.pi, 2),
                                       current_ma=round(cur, 1), volts=v, temp=t)
    h = drv.health()
    print("\nsupply %.1f V   servo load sum %.0f %%   hottest %s C" % (h.get("voltage_v", 0), h.get("current_a", 0) / 0.0269, h.get("temp_max_c")))
    lat = drv.latency_ms
    print("USB latency timer: %s ms%s    low-latency flag set: %s" % (lat if lat is not None else "unknown",
          "  (16 = slow default; 1 is wanted)" if lat and lat > 2 else "", drv.low_latency))
    report["bus"] = {"health": h, "latency_timer_ms": lat, "low_latency_flag": drv.low_latency}
    return report


def cmd_bench(args, drv, geo):
    times = []
    for _ in range(args.count):
        t0 = time.monotonic()
        drv.read_joints()
        times.append((time.monotonic() - t0) * 1000.0)
    times.sort()
    res = {"cycles": len(times), "mean_ms": round(sum(times) / len(times), 2), "min_ms": round(times[0], 2),
           "p95_ms": round(times[int(len(times) * 0.95) - 1], 2), "max_ms": round(times[-1], 2),
           "timeouts": drv.bus.stats["timeouts"], "crc_errors": drv.bus.stats["crc_errors"],
           "latency_timer_ms": drv.latency_ms}
    print("full-bus read (18 servos, position+current+voltage+temperature): mean %.1f ms, min %.1f, 95%% %.1f, max %.1f over %d cycles" %
          (res["mean_ms"], res["min_ms"], res["p95_ms"], res["max_ms"], len(times)))
    print("timeouts %d, checksum errors %d, USB latency timer %s ms" % (res["timeouts"], res["crc_errors"], res["latency_timer_ms"]))
    print("verdict: %s" % ("fine for a 50 Hz control loop" if res["p95_ms"] < 14 else
                           "too slow for 50 Hz: lower hardware.control_hz in config.json or fix the USB latency timer"))
    return res


def smooth(s):
    s = max(0.0, min(1.0, s))
    return s * s * (3.0 - 2.0 * s)


def run_leg_test(drv, geo, leg, delta_deg=8.0, seg_s=2.5, max_current_a=1.2, sleep=time.sleep, dt=0.02, say=print, stand_q=None, lift_dps=20.0):
    """Torque on ONE leg only; each joint moves +delta, -delta, back to start, slowly. Returns a result dict.
    Aborts (torque off) on: tracking error > max(3 deg, half the move) for 0.5 s, servo current over the limit for 3 reads, any bus/hardware error."""
    q_start = tuple(drv.read_joints()[leg])
    delta = math.radians(delta_deg)
    drv.enable_torque(legs=[leg])
    results = {}
    aborted = None
    try:
        base = list(q_start)
        if stand_q is not None:
            # A limp leg sags, so first carry it SLOWLY to the standing pose (same tracking and current checks as the test itself).
            tgt = [min(max(a, lo + 0.03), hi - 0.03) for a, (lo, hi) in zip(stand_q, geo.limits_for(leg))]
            far = max(abs(a - b) for a, b in zip(tgt, q_start))
            lift_s = max(3.0, math.degrees(far) / lift_dps)
            say("%s: moving to the standing pose first (about %.0f s, biggest joint moves %.0f degrees)" % (leg, lift_s, math.degrees(far)))
            bad_t = 0.0; over = 0
            steps = max(1, int(lift_s / dt))
            for k in range(1, steps + 1):
                f = smooth(k / float(steps))
                cmd = tuple(a + (b - a) * f for a, b in zip(q_start, tgt))
                drv.write_joints(dict(drv.q, **{leg: cmd}))
                sleep(dt)
                meas = drv.read_joints()[leg]
                err = max(abs(m - c) for m, c in zip(meas, cmd))
                i_a = drv.tele.get("current_a", 0.0)
                bad_t = bad_t + dt if err > math.radians(12.0) else 0.0      # a leg lifting its own weight lags a little
                over = over + 1 if i_a > max_current_a else 0
                if bad_t > 0.5:
                    raise DriverError("%s is not following while moving to the standing pose (error %.0f deg): blocked?" % (leg, math.degrees(err)))
                if over >= 3:
                    raise DriverError("servo current %.2f A is over the %.2f A limit while moving %s to the standing pose" % (i_a, max_current_a, leg))
            for _ in range(int(0.5 / dt)):
                drv.write_joints(dict(drv.q, **{leg: tuple(tgt)})); sleep(dt); drv.read_joints()
            base = list(drv.q[leg])
        for j, jn in enumerate(("coxa", "femur", "tibia")):
            lo, hi = geo.limits_for(leg)[j]
            amp = min(delta, hi - base[j] - 0.02, base[j] - lo - 0.02) if (hi - base[j] > 0.02 and base[j] - lo > 0.02) else 0.0
            amp = max(0.0, amp)
            res = {"joint": jn, "amplitude_deg": round(math.degrees(amp), 1), "max_err_deg": 0.0, "peak_current_a": 0.0,
                   "moved_plus_deg": 0.0, "moved_minus_deg": 0.0}
            say("%s %s: +%.0f then -%.0f degrees" % (leg, jn, math.degrees(amp), math.degrees(amp)))
            bad_t = 0.0
            over = 0
            follow_limit = max(math.radians(3.0), 0.5 * amp)         # more than this off the command for 0.5 s = not following
            for tgt, label in ((amp, "plus"), (-amp, "minus"), (0.0, "back")):
                a0 = (drv.q[leg][j] - base[j])
                steps = max(1, int(seg_s / dt))
                for k in range(1, steps + 1):
                    off = a0 + (tgt - a0) * smooth(k / float(steps))
                    cmd = list(base)
                    cmd[j] = base[j] + off
                    q = dict(drv.q)
                    q[leg] = tuple(cmd)
                    drv.write_joints(q)
                    sleep(dt)
                    meas = drv.read_joints()[leg]
                    err = meas[j] - cmd[j]
                    res["max_err_deg"] = max(res["max_err_deg"], abs(math.degrees(err)))
                    i_a = drv.tele.get("current_a", 0.0)
                    res["peak_current_a"] = max(res["peak_current_a"], i_a)
                    bad_t = bad_t + dt if abs(err) > follow_limit else 0.0
                    over = over + 1 if i_a > max_current_a else 0
                    if bad_t > 0.5:
                        raise DriverError("%s %s is not following the command (error %.0f deg): blocked, or the direction/zero is wrong" %
                                          (leg, jn, math.degrees(err)))
                    if over >= 3:
                        raise DriverError("servo current %.2f A is over the %.2f A limit on %s %s" % (i_a, max_current_a, leg, jn))
                disp = math.degrees(drv.q[leg][j] - base[j])
                if label == "plus":
                    res["moved_plus_deg"] = round(disp, 1)
                elif label == "minus":
                    res["moved_minus_deg"] = round(disp, 1)
            res["direction_ok"] = bool(amp == 0.0 or (res["moved_plus_deg"] > 0.5 * math.degrees(amp) and res["moved_minus_deg"] < -0.5 * math.degrees(amp)))
            res["max_err_deg"] = round(res["max_err_deg"], 1)
            res["peak_current_a"] = round(res["peak_current_a"], 2)
            results[jn] = res
        for _ in range(int(1.0 / dt)):                     # hold the start pose briefly
            drv.write_joints(dict(drv.q, **{leg: tuple(base)}))
            sleep(dt)
            drv.read_joints()
    except (DriverError, KeyboardInterrupt) as e:
        aborted = str(e) or "interrupted"
    finally:
        try:
            drv.disable_torque(legs=[leg])
        except Exception as e:                              # report, but do not hide the original reason
            aborted = (aborted or "") + " | could not confirm torque off: %s" % e
    return {"leg": leg, "start_deg": [round(math.degrees(a), 1) for a in q_start], "stand_deg": None if stand_q is None else [round(math.degrees(a), 1) for a in stand_q], "joints": results, "aborted": aborted}


def cmd_leg(args, drv, geo):
    leg = args.leg
    if leg not in geo.leg_order:
        print("unknown leg %r. Choose one of: %s" % (leg, ", ".join(geo.leg_order)))
        return {"error": "unknown leg"}
    ids = drv.ids[leg]
    print("This will put torque on servos %s (%s) ONLY and move each joint about %.0f degrees, slowly, then let the leg go limp." %
          (list(ids), leg, args.delta))
    print("The leg must be free to move (robot on its stand, nothing in the way). The other 15 servos are not touched.")
    if args.to_stand:
        print("With --to-stand it FIRST swings to the standing pose (up to about 80 degrees on a joint, slowly, 4-8 seconds): keep hands and cables clear of the whole sweep.")
    if not args.confirm_move:
        if not sys.stdin.isatty():
            print("needs a person at the keyboard (or --confirm-move)")
            return {"error": "not confirmed"}
        if input("Type MOVE to go ahead: ").strip() != "MOVE":
            print("cancelled")
            return {"error": "cancelled"}
    stand_q = None
    if args.to_stand:
        from pxhex.robot import Robot
        from pxhex.drivers import SimDriver
        helper = Robot(json.load(open(args.config)), SimDriver(geo, 0.05))      # only used to compute the standing angles; touches no hardware
        stand_q = helper._home_joints(helper.pose)[leg]
        print("standing pose for %s: coxa %.1f, femur %.1f, tibia %.1f degrees" % ((leg,) + tuple(math.degrees(a) for a in stand_q)))
    res = run_leg_test(drv, geo, leg, args.delta, args.seconds, args.max_current, stand_q=stand_q)
    print("\n%-6s %9s %10s %11s %10s %9s  %s" % ("joint", "amplitude", "moved +", "moved -", "max error", "peak A", "direction"))
    for jn, r in res["joints"].items():
        print("%-6s %8.1f° %9.1f° %10.1f° %9.1f° %9.2f  %s" % (jn, r["amplitude_deg"], r["moved_plus_deg"], r["moved_minus_deg"],
                                                              r["max_err_deg"], r["peak_current_a"], ("NOT TESTED (too close to its limit - pose the leg nearer the stand position)" if r["amplitude_deg"] < 1.0 else "OK") if r["direction_ok"] else "WRONG DIRECTION / DID NOT MOVE"))
    if not res["aborted"] and any(r["amplitude_deg"] < 1.0 for r in res["joints"].values()):
        print("\nNote: at least one joint could not be tested because it started too close to a joint limit.")
    print("\n" + ("ABORTED: %s" % res["aborted"] if res["aborted"] else "finished; the leg is limp now."))
    return res


def cmd_stops(args, drv, geo):
    """Read-only, torque stays off: sweep every joint by hand to both mechanical stops while this records the extremes."""
    print("Torque is OFF. For the next %d seconds, by hand, push EVERY joint of EVERY leg gently to both of its stops\n"
          "(coxa side to side, femur up and down, tibia in and out), then let go. Starting now..." % args.seconds)
    lo = {}; hi = {}
    end = time.time() + args.seconds
    nxt = time.time() + 15.0
    print("(Press Ctrl-C when you are done to stop early; the results are still printed and saved.)")
    try:
        while time.time() < end:
            m = drv.read_joints()
            for n, q in (m or {}).items():
                for j in range(3):
                    d = math.degrees(q[j])
                    lo[(n, j)] = min(lo.get((n, j), d), d); hi[(n, j)] = max(hi.get((n, j), d), d)
            time.sleep(0.05)
            if time.time() >= nxt:                                       # every 15 s: which joints have barely been moved yet
                nxt = time.time() + 15.0
                idle = ["%s %s" % (n.replace("_", " "), ("coxa", "femur", "tibia")[j]) for n in geo.leg_order for j in range(3)
                        if hi.get((n, j), 0.0) - lo.get((n, j), 0.0) < 20.0]
                print("  %3d s left; not yet moved: %s" % (max(0, int(end - time.time())), ", ".join(idle) if idle else "none - every joint has been moved"))
                sys.stdout.flush()
    except KeyboardInterrupt:
        print("\nStopped early.")
    names = ("coxa", "femur", "tibia"); out = {}
    print("\n%-13s %-6s %9s %9s %8s   (software limit)" % ("leg", "joint", "min deg", "max deg", "range"))
    for n in geo.leg_order:
        for j in range(3):
            a, b = lo.get((n, j)), hi.get((n, j))
            if a is None: continue
            L = [math.degrees(x) for x in geo.limits_for(n)[j]]
            print("%-13s %-6s %9.1f %9.1f %8.1f   %.0f .. %.0f" % (n, names[j], a, b, b - a, L[0], L[1]))
            out["%s.%s" % (n, names[j])] = [round(a, 1), round(b, 1)]
    return {"stops": out}


def cmd_reboot(args, drv, geo):
    i = args.id
    if i not in drv.all_ids:
        print("servo id %r is not one of %s" % (i, drv.all_ids))
        return {"error": "bad id"}
    if not args.yes:
        if not sys.stdin.isatty() or input("Reboot servo %d? Its torque goes off and that leg drops. Type YES: " % i).strip() != "YES":
            print("cancelled")
            return {"error": "cancelled"}
    err = drv.bus.reboot(i)
    time.sleep(0.6)
    print("servo %d reboot: %s" % (i, "no reply" if err is None else "ok" if err == 0 else "error code %d" % err))
    bits = drv._hw_error_bits(i)
    print("hardware error status now: %s" % describe_hw_error(bits) if bits else "hardware error status now: none")
    return {"id": i, "reply": err, "hw_error_after": bits}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(HERE, "config.json"))
    ap.add_argument("--simbus", action="store_true", help="emulated servos, nothing real is touched")
    ap.add_argument("--out", help="save a JSON report here")
    sub = ap.add_subparsers(dest="cmd")
    sub.add_parser("status")
    b = sub.add_parser("bench"); b.add_argument("--count", type=int, default=200)
    l = sub.add_parser("leg"); l.add_argument("leg")
    l.add_argument("--delta", type=float, default=8.0, help="degrees each joint moves (default 8)")
    l.add_argument("--seconds", type=float, default=2.5, help="seconds per movement (default 2.5)")
    l.add_argument("--max-current", type=float, default=1.2, help="abort above this total servo current in A (default 1.2)")
    l.add_argument("--to-stand", action="store_true", help="first move the leg slowly to the standing pose (use when a limp leg sags and cannot be posed by hand)")
    l.add_argument("--confirm-move", action="store_true", help="skip the typed MOVE confirmation")
    st = sub.add_parser("stops"); st.add_argument("--seconds", type=int, default=240)
    r = sub.add_parser("reboot"); r.add_argument("id", type=int); r.add_argument("--yes", action="store_true")
    args = ap.parse_args(argv)
    if not args.cmd:
        ap.print_help()
        return 2
    with open(args.config) as f:
        cfg = json.load(f)
    geo = Geometry(cfg)
    drv = make_driver(args, cfg, geo)
    try:
        drv.connect()
    except DriverError as e:
        # A servo with a latched hardware error makes connect() refuse, but the bus is already open by then, and clearing
        # that error is exactly what "reboot" is for, so let it carry on.
        if not (args.cmd == "reboot" and drv.bus is not None and "hardware error" in str(e)):
            print("Cannot connect: %s" % e)
            return 1
        print("(connect refused: %s; carrying on to reboot)" % e)
    try:
        res = {"status": cmd_status, "bench": cmd_bench, "leg": cmd_leg, "reboot": cmd_reboot, "stops": cmd_stops}[args.cmd](args, drv, geo)
    finally:
        drv.close()
    if args.out:
        with open(args.out, "w") as f:
            json.dump({"command": args.cmd, "time": time.strftime("%Y-%m-%d %H:%M:%S"), "simulated": bool(args.simbus), "result": res}, f, indent=1)
        print("report saved to %s" % args.out)
    return 1 if isinstance(res, dict) and (res.get("aborted") or res.get("error")) else 0


if __name__ == "__main__":
    sys.exit(main())
