import json, threading, time, unittest, urllib.request
from common import CFG
from pxhex.battery import PowerModel, BatteryEstimator, soc_from_cell_voltage, CURVE
from pxhex.kinematics import Geometry
from pxhex.drivers import SimDriver
from pxhex.robot import Robot
from pxhex.server import serve

def run(robot, seconds, dt=0.02):
    for _ in range(int(seconds / dt)): robot.step(dt)

class Battery(unittest.TestCase):
    def test_curve_is_monotonic_and_clamped(self):
        vs = [v for v, _ in CURVE]; ss = [s for _, s in CURVE]
        self.assertEqual(vs, sorted(vs)); self.assertEqual(ss, sorted(ss))
        self.assertEqual(soc_from_cell_voltage(4.30), 100.0); self.assertEqual(soc_from_cell_voltage(3.0), 0.0)
        self.assertAlmostEqual(soc_from_cell_voltage(3.84), 50.0, delta=0.01)
        prev = -1.0
        for k in range(300, 430):
            s = soc_from_cell_voltage(k / 100.0); self.assertGreaterEqual(s, prev); prev = s

    def test_three_cell_pack_readings(self):
        for volts, lo, hi in ((12.6, 95, 100), (11.5, 40, 60), (10.8, 3, 15), (9.6, 0, 0)):
            b = BatteryEstimator({"cells": 3}); 
            for _ in range(500): b.update(0.02, volts, 0.0)
            p = b.status()["pct"]; self.assertTrue(lo <= p <= hi, "%.1f V -> %d%%" % (volts, p))

    def test_load_sag_is_added_back_and_mah_counted(self):
        b = BatteryEstimator({"cells": 3, "internal_resistance_ohm": 0.06})
        for _ in range(5000): b.update(0.02, 11.7, 5.0)             # 100 s at 5 A; at rest that pack would read 12.0 V
        s = b.status(); self.assertAlmostEqual(s["rest_v"], 12.0, delta=0.02)
        self.assertAlmostEqual(s["mah_used"], 5.0 * 100 / 3.6, delta=2); self.assertFalse(s["warming_up"])
        self.assertEqual(s["capacity_mah"], 2200)

    def test_garbage_and_disabled_are_safe(self):
        b = BatteryEstimator({"cells": 3}); self.assertIsNone(b.status())
        for v in (None, "x", 0.0, 1.0): b.update(0.02, v, None)
        self.assertIsNone(b.status())
        b.update(0.02, 12.0, None); self.assertEqual(b.status()["mah_used"], 0)
        b = BatteryEstimator({"enabled": False}); b.update(0.02, 12.0, 1.0); self.assertIsNone(b.status())

    def test_robot_reports_battery_history_and_warns_when_low(self):
        r = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r.start(); r.command({"type": "stand"}); run(r, 8)
        s = r.snapshot(); self.assertIn("battery", s); self.assertGreater(s["battery"]["pct"], 50); self.assertEqual(s["warnings"], [])
        h = r.supply_history(); self.assertGreater(len(h["samples"]), 20)
        self.assertEqual(len(h["samples"][0]), 3); ts = [x[0] for x in h["samples"]]; self.assertEqual(ts, sorted(ts))
        self.assertIn("supply", r.info()); self.assertTrue(r.info()["supply"]["battery"])
        r = Robot(CFG, SimDriver(Geometry(CFG), 0.08, supply_v=10.9)); r.start(); r.command({"type": "stand"}); run(r, 10)
        w = r.snapshot()["warnings"]; self.assertTrue(any("battery" in x for x in w), w)

    def test_history_is_capped(self):
        r = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r.start(); run(r, 2)
        r.history = [(float(i), 12.0, 1.0) for i in range(6000)]; r._hist_t = -1e9; run(r, 1)
        self.assertLessEqual(len(r.history), 4500)

    def test_history_endpoint(self):
        r = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r.start(); run(r, 3)
        srv = serve(r, "127.0.0.1", 0); port = srv.server_address[1]
        th = threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True); th.start()
        try:
            h = json.loads(urllib.request.urlopen("http://127.0.0.1:%d/api/history" % port, timeout=5).read())
            self.assertIn("samples", h); self.assertGreater(len(h["samples"]), 5)
            st = json.loads(urllib.request.urlopen("http://127.0.0.1:%d/api/state" % port, timeout=5).read()); self.assertIn("battery", st)
        finally:
            srv.shutdown(); srv.server_close()

class Gate(unittest.TestCase):
    def test_motion_locked_until_armed_and_lock_only_when_sitting(self):
        from pxhex.robot import CommandError
        r = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r.set_lock(True); r.start()
        self.assertFalse(r.snapshot()["armed"]); self.assertTrue(r.info()["needs_arm"])
        with self.assertRaises(CommandError): r.command({"type": "stand"})
        self.assertEqual(r.state, "SLEEP"); self.assertFalse(r.torque_on)
        r.command({"type": "estop"}); self.assertEqual(r.state, "FAULT")                  # E-STOP always works
        r.command({"type": "clear"}); r.command({"type": "arm"}); self.assertTrue(r.snapshot()["armed"])
        r.command({"type": "stand"}); run(r, 12); self.assertEqual(r.state, "STANDING")
        with self.assertRaises(CommandError): r.command({"type": "disarm"})              # not while standing
        r.command({"type": "sit"}); run(r, 10); self.assertEqual(r.state, "SLEEP")
        r.command({"type": "disarm"}); self.assertFalse(r.snapshot()["armed"])
        with self.assertRaises(CommandError): r.command({"type": "stand"})

    def test_dry_run_is_never_locked(self):
        r = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r.start()
        self.assertTrue(r.snapshot()["armed"]); self.assertFalse(r.info()["needs_arm"])
        r.command({"type": "stand"}); run(r, 12); self.assertEqual(r.state, "STANDING")

class Counter(unittest.TestCase):
    def test_power_model_matches_the_bench_supply(self):
        m = PowerModel(CFG["power"])
        for shown, cam, pad, amps, tol in ((0.0, True, False, 1.18, 0.01), (0.0, False, False, 1.10, 0.01), (0.0, True, True, 1.21, 0.01), (1.1, True, False, 1.43, 0.05), (7.3, True, False, 2.79, 0.05)):
            base, servo = m.split(shown, cam, pad); self.assertAlmostEqual(base + servo, amps, delta=tol)
        self.assertEqual(m.split(None)[1], 0.0)

    def test_idle_current_is_counted_and_old_counts_are_dropped(self):
        r = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r.camera_on = lambda: True; r.start()
        for _ in range(500): r.step(0.02)                                                       # 10 s with the torque off
        s = r.snapshot(); self.assertAlmostEqual(s["supply_a"], 1.18, places=2); self.assertEqual(s["servo_a"], 0.0)
        self.assertAlmostEqual(r.battery.mah_used, 1.18 * 10 / 3.6, delta=0.1); self.assertEqual(r.battery.mah_servo, 0.0)
        b = BatteryEstimator({}); b.load({"mah_used": 1287.0}); self.assertEqual(b.mah_used, 0.0)
        b.load({"mah_used": 500.0, "mah_servo": 200.0, "run_s": 60.0}); self.assertEqual((b.mah_used, b.mah_servo), (500.0, 200.0)); self.assertIn("300 mAh always-on", b.summary())

    def test_reset_persist_and_extra_load(self):
        import os, tempfile
        path = os.path.join(tempfile.mkdtemp(), "sub", "battery.json")
        r = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r.battery_path = path; r.start(); r.command({"type": "stand"}); run(r, 10)
        used = r.snapshot()["battery"]["mah_used"]; self.assertGreater(used, 0); self.assertGreaterEqual(r.snapshot()["battery"]["consumed_pct"], 0)
        r.save_battery(); r2 = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r2.battery_path = path; r2.load_battery(); r2.start(); run(r2, 1)
        self.assertGreaterEqual(r2.battery.mah_used, used - 1)                                  # survives a restart
        r2.command({"type": "battery_reset"}); self.assertLess(r2.battery.mah_used, 1.0)
        with open(path) as f: self.assertLess(json.load(f)["mah_used"], 1.0)                    # reset is saved too
        with open(path, "w") as f: f.write("not json")
        r3 = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r3.battery_path = path; r3.load_battery(); self.assertEqual(r3.battery.mah_used, 0.0)
        b = BatteryEstimator({"extra_load_a": 0.36}); b.update(1.0, 12.0, 0.0); b.update(9.0, 12.0, 0.0)
        self.assertAlmostEqual(b.mah_used, 0.36 * 10 / 3.6, places=3)

if __name__ == "__main__": unittest.main()


class RecordTest(unittest.TestCase):
    def test_walk_recording_is_saved(self):
        import tempfile, os
        from common import CFG
        from pxhex.kinematics import Geometry
        from pxhex.drivers import SimDriver
        from pxhex.robot import Robot
        r = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r.start()
        r.command({"type": "stand"})
        for _ in range(400): r.step(0.02)
        d = tempfile.mkdtemp(); r.record_path = os.path.join(d, "sub", "w.csv")
        r.command({"type": "record", "on": True})
        for _ in range(100):
            r.command({"type": "move", "x": 1.0, "y": 0.0, "w": 0.0}); r.step(0.02)
        self.assertTrue(r.snapshot()["recording"])
        msg = r.command({"type": "record", "on": False})
        self.assertIn("100 rows", msg)
        lines = open(r.record_path).read().splitlines()
        self.assertEqual(len(lines), 101)
        self.assertEqual(len(lines[0].split(",")), len(lines[5].split(",")))
        self.assertFalse(r.snapshot()["recording"])


class SettleTest(unittest.TestCase):
    def test_settle_lifts_each_tripod_group_then_finishes(self):
        from common import CFG
        from pxhex.kinematics import Geometry
        from pxhex.drivers import SimDriver
        from pxhex.robot import Robot
        r = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r.start()
        r.command({"type": "stand"})
        n = 0
        while r.state != "STANDING" and n < 2000: r.step(0.02); n += 1
        self.assertTrue(r.snapshot()["settling"])
        g = r.geo
        lifted = {}
        for _ in range(400):
            r.command({"type": "move", "x": 1.0, "y": 0.0, "w": 0.0})      # must be ignored while settling
            r.step(0.02)
            if r.settle is None: break
            for name in g.leg_order:
                z = g.fk_leg(r.q_cmd[name])["foot"][2]
                lifted[name] = max(lifted.get(name, -1e9), z)
        self.assertIsNone(r.settle)
        self.assertEqual(r.gait.stride, [0.0, 0.0])                         # no walking happened during the settle
        base = g.fk_leg(r.q_cmd[g.leg_order[0]])["foot"][2]               # standing height of a foot, settled again
        self.assertTrue(all(v > base + 15.0 for v in lifted.values()), lifted)   # every leg was lifted at some point
        r.command({"type": "move", "x": 1.0, "y": 0.0, "w": 0.0}); r.step(0.02)
        self.assertGreater(r.cmd[0], 0.5)                                   # and walking works afterwards


class StagedRiseTest(unittest.TestCase):
    """Stand-up: pull the legs in (feet off the floor), centre the coxas, put the feet down, raise the body, re-plant, equalise."""
    def stand(self, lag=0.08):
        from common import CFG
        from pxhex.kinematics import Geometry
        from pxhex.drivers import SimDriver
        from pxhex.robot import Robot
        r = Robot(CFG, SimDriver(Geometry(CFG), lag)); r.start(); r.command({"type": "stand"})
        return r

    def test_sequence_stays_inside_every_joint_limit_and_feet_never_slide_or_dip(self):
        import math
        r = self.stand(0.001); g = r.geo; floor = -g.bottom
        self.assertIsNotNone(r.push_plan)                                          # the gentle sequence fits inside the 3 degree margins
        stages = []; planted = {}; n = 0; low = 1e9
        while (r.state != "STANDING" or r.settle is not None or r.autotrim is not None) and n < 5000:
            r.step(0.02); n += 1
            nxt = (r.tr or {}).get("next")
            if r.state == "RISING" and (not stages or stages[-1] != nxt): stages.append(nxt)
            for leg, q in r.q_cmd.items():
                for j, (lo, hi) in enumerate(g.limits_for(leg)):
                    self.assertTrue(lo - 1e-6 <= q[j] <= hi + 1e-6, "%s joint %d at %.1f" % (leg, j, math.degrees(q[j])))
            if r.tr and r.tr.get("kind") == "push":
                for leg in g.leg_order:
                    f = g.fk_leg(r.q_cmd[leg])["foot"]; planted.setdefault(leg, []).append((f[0], f[1]))
            elif r.tr and r.state == "RISING":
                for leg in g.leg_order:
                    low = min(low, g.fk_leg(r.q_cmd[leg])["foot"][2] - floor)
        self.assertEqual(stages, ["UP", "CENTER", "DOWN", "RISING"])
        for leg, pts in planted.items():
            self.assertLess(max(math.hypot(x - pts[0][0], y - pts[0][1]) for x, y in pts), 0.5, leg)   # no sideways slide while the body rises
        self.assertGreater(low, -0.3)                                              # no foot is pushed into the floor while lifting or centring
        self.assertEqual(r.state, "STANDING")
        for leg in g.leg_order:                                                    # after the re-plant every foot is at its home position
            hx, hy, _ = g.home_foot(leg)
            f = g.fk_leg(r.q_cmd[leg])["foot"]
            self.assertLess(abs(f[0] - (g.home_radius)), 1.5, leg)
        self.assertEqual(r.plant_off, {})

    def test_feet_are_lifted_then_coxas_centred_then_planted(self):
        import math
        r = self.stand(0.001); g = r.geo
        for _ in range(60): r.step(0.02)                                           # 1.2 s: legs pulled in, coxas moving
        zs = [g.fk_leg(r.q_cmd[n])["foot"][2] + g.bottom for n in g.leg_order]
        self.assertTrue(all(z > 8.0 for z in zs), zs)                              # lifted at least 8 mm off the floor
        self.assertTrue(all(abs(r.q_cmd[n][0]) < 1e-6 for n in g.leg_order))       # coxas centred

    def test_equalising_runs_last_and_walking_is_refused_until_it_is_done(self):
        r = self.stand(0.08)
        n = 0
        while r.state != "STANDING" and n < 3000: r.step(0.02); n += 1
        seen = set()
        while (r.settle is not None or r.autotrim is not None) and n < 6000:
            seen.add("settle" if r.settle is not None else "balance"); r.step(0.02); n += 1
        self.assertEqual(seen, set(["settle", "balance"]))
        self.assertTrue(r.snapshot()["settling"] is False)
        self.assertTrue(any("ready to walk: femur loads" in str(x) for x in r.notes))
        self.assertNotIn("out of family", " | ".join(str(x) for x in r.notes))


class StopMarginTest(unittest.TestCase):
    # Closest-in value of two hwtest.py stops sweeps (2026-12-18): (coxa min, coxa max, femur min, femur max, tibia min, tibia max)
    MEASURED = {"left_back": (-63.0, 59.9, -93.0, 97.8, -49.7, 129.8), "left_middle": (-59.9, 57.2, -95.2, 99.2, -51.6, 128.6),
                "left_front": (-61.2, 58.6, -94.7, 98.8, -49.7, 126.9), "right_front": (-60.3, 55.9, -94.1, 96.9, -50.3, 126.6),
                "right_middle": (-44.2, 56.2, -94.1, 91.5, -52.1, 124.6), "right_back": (-61.1, 58.9, -92.0, 95.1, -49.8, 128.4)}

    def test_every_limit_keeps_3_degrees_from_the_measured_stops(self):
        import math
        from common import CFG
        from pxhex.kinematics import Geometry
        g = Geometry(CFG)
        for leg, m in self.MEASURED.items():
            lims = g.limits_for(leg)
            for j in range(3):
                lo, hi = (math.degrees(v) for v in lims[j])
                self.assertGreaterEqual(lo, m[2 * j] + 3.0 - 1e-6, "%s joint %d min" % (leg, j))
                self.assertLessEqual(hi, m[2 * j + 1] - 3.0 + 1e-6, "%s joint %d max" % (leg, j))

    def test_nothing_commanded_goes_past_the_limits_while_standing_and_walking(self):
        import math
        from common import CFG
        from pxhex.kinematics import Geometry
        from pxhex.drivers import SimDriver
        from pxhex.robot import Robot
        r = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r.start(); r.command({"type": "stand"}); g = r.geo
        n = 0
        for cmd in [(0, 0, 0), (1, 0, 0), (0, 1, 0), (-0.7, -0.7, 1), (0, 0, 0)]:
            for _ in range(500):
                n += 1
                if r.state == "STANDING" and not r.settle: r.command({"type": "move", "x": cmd[0], "y": cmd[1], "w": cmd[2]})
                r.step(0.02)
                for leg, q in r.q_cmd.items():
                    for j, (lo, hi) in enumerate(g.limits_for(leg)):
                        self.assertTrue(lo - 1e-6 <= q[j] <= hi + 1e-6, "%s joint %d at %.1f" % (leg, j, math.degrees(q[j])))


class AutoTrimTest(unittest.TestCase):
    """The robot stands on a simulated floor whose height differs per leg; auto-trim must find it and even the femur currents out."""
    PRESS = {"left_back": 1.5, "left_middle": 4.0, "left_front": 1.5, "right_front": 1.5, "right_middle": 4.0, "right_back": 1.5}

    def rig(self, press=None, shared=False):
        from common import CFG
        from pxhex.kinematics import Geometry
        from pxhex.drivers import SimDriver
        from pxhex.robot import Robot
        press = press or self.PRESS
        class Floor(SimDriver):
            z0 = None
            def servo_data(self):
                d = SimDriver.servo_data(self)
                for n in self.geo.leg_order:
                    z = self.geo.fk_leg(self.actual[n])["foot"][2]
                    if self.z0 is not None:
                        pressed = max(0.0, self.z0[n] + press[n] + self.rise - z)           # mm the foot is below the floor
                        d[n]["cur_ma"] = [0, round(150 + 50.0 * pressed), 0]
                return d
            rise = 0.0
            def tick(self, dt):
                SimDriver.tick(self, dt)
                if shared and self.z0 is not None:
                    # the body floats on the legs: it settles at the height where the six together carry a fixed weight
                    zs = dict((n, self.geo.fk_leg(self.actual[n])["foot"][2]) for n in self.geo.leg_order)
                    lo, hi = -40.0, 40.0
                    for _ in range(40):
                        mid = 0.5 * (lo + hi)
                        tot = sum(max(0.0, self.z0[n] + press[n] + mid - zs[n]) for n in zs)
                        lo, hi = (mid, hi) if tot < 14.0 else (lo, mid)
                    self.rise = 0.5 * (lo + hi)
        drv = Floor(Geometry(CFG), 0.08); r = Robot(CFG, drv); r.start(); r.command({"type": "stand"})
        n = 0
        while (r.state != "STANDING" or r.settle is not None or r.autotrim is not None or n < 100) and n < 6000:
            r.step(0.02); n += 1
        drv.z0 = dict((k, drv.geo.fk_leg(drv.actual[k])["foot"][2]) for k in drv.geo.leg_order)
        for _ in range(100): r.step(0.02)
        return r, drv

    def run_trim(self, r, limit=6000):
        r.command({"type": "autotrim"})
        n = 0
        while r.autotrim is not None and n < limit:
            r.step(0.02); n += 1
        for _ in range(150): r.step(0.02)
        return n

    def test_trims_make_every_foot_press_equally(self):
        r, drv = self.rig()
        before = r._spread(dict((k, v) for k, v in r._femur_ma().items()))
        self.assertGreater(before, 0.3)
        n = self.run_trim(r)
        self.assertLess(n, 6000)
        after = r._spread(r._femur_ma())
        self.assertLess(after, 0.1, "spread %.2f" % after)
        mean = sum(self.PRESS.values()) / 6
        for leg, p in self.PRESS.items():
            self.assertAlmostEqual(r.trim[leg], p - mean, delta=0.6, msg=leg)      # deeper foot -> raised more
        self.assertTrue(any("auto-trim done" in str(x) for x in r.notes))

    def test_with_the_body_floating_on_the_legs_the_currents_still_even_out(self):
        r, drv = self.rig(shared=True)
        before = r._spread(r._femur_ma())
        self.assertGreater(before, 0.2)
        self.run_trim(r, 20000)
        after = r._spread(r._femur_ma())
        self.assertLess(after, 0.15, "spread %.2f -> %.2f" % (before, after))
        self.assertGreater(r.trim["left_middle"], r.trim["left_front"] + 0.8)           # the deep middle foot is raised relative to a corner foot

    def test_refused_unless_standing_and_legs_are_never_left_lifted(self):
        from pxhex.robot import CommandError
        from common import CFG
        from pxhex.kinematics import Geometry
        from pxhex.drivers import SimDriver
        from pxhex.robot import Robot
        r = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r.start()
        with self.assertRaises(CommandError): r.command({"type": "autotrim"})
        r, drv = self.rig()
        self.run_trim(r)
        for n, v in r.trim_cur.items(): self.assertAlmostEqual(v, r.trim[n], delta=0.05)
        r.command({"type": "autotrim"})
        for _ in range(100): r.step(0.02)
        with self.assertRaises(CommandError): r.command({"type": "pose", "height": 80})      # no pose changes while measuring

    def test_estop_cancels_and_clear_zeroes_trims(self):
        r, drv = self.rig()
        r.command({"type": "autotrim"})
        for _ in range(200): r.step(0.02)
        self.assertIsNotNone(r.autotrim)
        r.command({"type": "estop"})
        self.assertIsNone(r.autotrim)
        r2, _ = self.rig()
        self.run_trim(r2)
        self.assertTrue(any(abs(v) > 0.5 for v in r2.trim.values()))
        r2.command({"type": "trim_clear"})
        self.assertTrue(all(v == 0.0 for v in r2.trim.values()))

    def test_no_load_means_no_balancing_and_trims_stay_put(self):
        """Femur currents of a few tens of mA (robot on blocks, or just noise) must never be 'equalised' into big trims."""
        from common import CFG
        from pxhex.kinematics import Geometry
        from pxhex.drivers import SimDriver
        from pxhex.robot import Robot
        class Quiet(SimDriver):
            k = 0
            def servo_data(self):
                d = SimDriver.servo_data(self)
                self.k += 1
                for i, n in enumerate(self.geo.leg_order):
                    d[n]["cur_ma"] = [0, 30 + 3 * ((self.k // 7 + i) % 5), 0]
                return d
        r = Robot(CFG, Quiet(Geometry(CFG), 0.08)); r.start()
        r.trim["left_back"] = 2.5
        r.command({"type": "stand"})
        n = 0
        while (r.state != "STANDING" or r.settle is not None or r.autotrim is not None or n < 100) and n < 6000:
            r.step(0.02); n += 1
        self.assertLess(n, 1500)
        self.assertEqual(r.trim["left_back"], 2.5)
        self.assertTrue(all(abs(v) < 1e-9 for k, v in r.trim.items() if k != "left_back"))
        self.assertTrue(any("balancing skipped" in str(x) for x in r.notes))

    def test_a_leg_that_cannot_be_evened_out_is_left_alone(self):
        r, drv = self.rig(press=dict(self.PRESS, left_front=-30.0), shared=True)   # floor is 30 mm below this foot: it can never carry load
        self.run_trim(r, 20000)
        self.assertAlmostEqual(r.trim["left_front"], 0.0, delta=0.01)
        self.assertTrue(any("trim limit" in str(x) or "could not be matched" in str(x) for x in r.notes))
