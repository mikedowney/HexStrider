import math, unittest
from common import CFG
from test_robot import new_robot, run, stand_up, joints_close, DT
from test_curl import pose, until, D
from test_hardware import make_driver, GEO
from pxhex.kinematics import Geometry, BodyPose
from pxhex.robot import CommandError, Robot, WAVE_LEG, WAVE_Q, DANCES, DANCE_S, dance_offsets, tap_lift
import test_battery

def feet_f(r, g):
    """Foot positions over the floor, from the commanded joints and the pose they were solved for."""
    p = r.pose_show or r.pose
    return dict((n, p.body_to_f(g.leg_to_body(n, g.fk_leg(r.q_cmd[n])["foot"]))) for n in g.leg_order)

def play(r, g, secs=70.0):
    """Step until the show is over. Returns (seconds, fastest joint deg/s, highest foot per leg, largest slip of a planted foot)."""
    home = feet_f(r, g); prev = dict(r.q_cmd); n = 0; fast = 0.0; top = dict((k, 0.0) for k in home); slip = 0.0
    while r.show is not None and n * DT < secs:
        r.step(DT); n += 1
        if r.show is None: break
        f = feet_f(r, g)
        for k in g.leg_order:
            fast = max([fast] + [abs(a - b) / DT for a, b in zip(prev[k], r.q_cmd[k])]); top[k] = max(top[k], f[k][2])
            if k != WAVE_LEG or f[k][2] < 1.0: slip = max(slip, math.dist(f[k][:2], home[k][:2]))
        prev = dict(r.q_cmd)
    return n * DT, D(fast), top, slip

class ShowTest(unittest.TestCase):
    def test_wave(self):
        r, d, g = new_robot(); stand_up(r); before = dict(r.q_cmd); r.command({"type": "wave"}); self.assertEqual(r.snapshot()["show"], "wave")
        secs, fast, top, slip = play(r, g)
        self.assertLess(secs, 11.0); self.assertGreater(secs, 7.0); self.assertLess(fast, 200.0); self.assertGreater(top[WAVE_LEG], 150.0)
        self.assertLess(slip, 1.0); self.assertTrue(all(v < 0.5 for k, v in top.items() if k != WAVE_LEG))
        run(r, 1.0); self.assertEqual(r.state, "STANDING"); self.assertTrue(joints_close(r.q_cmd, before, 0.1, g))
        run(r, 1.0, (0.5, 0, 0)); self.assertTrue(r.gait.moving)

    def test_dances_at_every_tempo(self):
        for name in DANCES:
            for tempo in (0.6, 1.0, 1.5):
                r, d, g = new_robot(); stand_up(r); before = dict(r.q_cmd); r.command({"type": "tempo", "value": tempo}); r.command({"type": name}); secs, fast, top, slip = play(r, g)
                self.assertLessEqual(secs, 60.6); self.assertGreater(secs, 59.0); self.assertLess(fast, 230.0, (name, tempo)); self.assertLess(slip, 0.5)
                if name == "tap": self.assertTrue(all(24.0 < v < 25.5 for v in top.values()), top)
                else: self.assertLess(max(top.values()), 0.5)
                run(r, 1.0); self.assertTrue(joints_close(r.q_cmd, before, 0.1, g)); self.assertEqual(r.state, "STANDING")

    def test_dances_are_continuous(self):
        for name in DANCES:
            prev = dance_offsets(name, 0.0); self.assertLess(max(map(abs, prev)), 1e-9)
            for i in range(1, int(DANCE_S[name] / 0.01) + 1):
                o = dance_offsets(name, i * 0.01); self.assertLess(max(abs(a - b) for a, b in zip(o, prev)), 1.6, (name, i)); prev = o
            self.assertLess(max(map(abs, prev)), 1e-6)

    def test_tempo_changes_while_dancing_and_is_limited(self):
        r, d, g = new_robot(); stand_up(r); r.command({"type": "tempo", "value": 9}); self.assertEqual(r.tempo, 1.5); self.assertRaises(CommandError, r.command, {"type": "tempo", "value": "x"})
        r.command({"type": "hula"}); run(r, 2.0); r.command({"type": "tempo", "value": 0.6}); secs, fast, top, slip = play(r, g); self.assertGreater(secs, 55.0); self.assertLess(fast, 230.0); self.assertEqual(r.snapshot()["tempo"], 0.6)

    def test_tap_keeps_five_feet_down_and_stops_with_all_six_down(self):
        for after in (0.3, 0.8, 1.13, 3.2, 7.7):
            r, d, g = new_robot(); stand_up(r); r.command({"type": "tap"}); run(r, after); r.command({"type": "tap"}); n = 0; lifted = set()
            while r.show is not None and n < 200:
                r.step(DT); n += 1; f = feet_f(r, g); up = [k for k in f if f[k][2] > 0.3]; lifted.update(up); self.assertLessEqual(len(up), 1)
            self.assertLess(n * DT, 1.6); self.assertLessEqual(len(lifted), 1); self.assertTrue(all(abs(p[2]) < 0.3 for p in feet_f(r, g).values()))

    def test_a_dropped_leg_is_lifted_slowly(self):
        import math as m
        for start, slowest in ((None, 0.95), (m.radians(54.0), 3.0)):
            r, d, g = new_robot()
            if start is not None: d.actual["left_front"] = (0.0, start, m.radians(58.0)); run(r, 0.1)
            r.command({"type": "stand"}); self.assertLess(r.tr["dur"], slowest); prev = dict(r.q_cmd); fast = 0.0; up = r.tr
            while r.tr is up:
                r.step(DT); fast = max(fast, max(abs(a - b) / DT for k in prev for a, b in zip(prev[k], r.q_cmd[k]))); prev = dict(r.q_cmd)
            self.assertLess(D(fast), 95.0)
            self.assertTrue(until(r, "STANDING", 20))

    def test_joint_limits_and_balance_of_the_wave(self):
        g = Geometry(CFG)
        for s in (-1, 0, 1):
            q = (math.radians(20 * s), WAVE_Q[1], WAVE_Q[2] + math.radians(10 * s)); self.assertIsNone(g.limit_violation(q, WAVE_LEG))
        P = [g.home_foot(n)[:2] for n in g.leg_order if n != WAVE_LEG]; P.sort(key=lambda p: math.atan2(p[1], p[0]))
        m = min(((b[0] - a[0]) * -a[1] - (b[1] - a[1]) * -a[0]) / math.dist(a, b) for a, b in zip(P, P[1:] + P[:1]))
        self.assertGreater(m, 100.0)              # body centre this far (mm) inside the five planted feet

    def test_every_height_and_tilt_fits_or_is_refused_never_faults(self):
        for z in (50, 70, 95, 110):
            for ro, pi in ((0, 0), (10, 0), (0, 10), (0, -10)):
                for name in ("wave",) + DANCES:
                    r, d, g = new_robot(); stand_up(r)
                    try: r.command({"type": "pose", "height": z, "roll": ro, "pitch": pi})
                    except CommandError: continue
                    run(r, 3.0)
                    try: r.command({"type": name})
                    except CommandError as e: self.assertIn("does not fit", str(e)); continue
                    if name in DANCES:            # once through, then stop it
                        run(r, DANCE_S[name] + 1.0); self.assertEqual(r.show["name"], name); r.command({"type": name}); self.assertLess(play(r, g)[0], 2.0)
                    else: play(r, g)
                    self.assertIsNone(r.show); self.assertEqual(r.state, "STANDING"); self.assertIsNone(r.ik_message)
                    self.assertFalse(any("unreachable" in x for x in r.notes), r.notes)

    def test_stop_puts_the_foot_down_first(self):
        for how in ("again", "stick", "sit"):
            for after in (0.5, 1.6, 4.0):
                r, d, g = new_robot(); stand_up(r); r.command({"type": "wave"}); run(r, after)
                if how == "again": r.command({"type": "wave"})
                elif how == "stick": r.command({"type": "move", "x": 1, "y": 0, "w": 0})
                else: r.command({"type": "sit"})
                bad = False; n = 0
                while r.show is not None and n < 500:
                    body0 = r.show["body"]; r.step(DT); n += 1
                    if r.show and r.show["leg"] > 0 and r.show["body"] < body0: bad = True
                    self.assertFalse(r.gait.moving)
                self.assertFalse(bad); self.assertLess(n * DT, 3.5)
                if how == "sit": self.assertTrue(until(r, "SLEEP"))

    def test_refused_and_estop(self):
        r, d, g = new_robot()
        for c in ("wave", "dance"): self.assertRaises(CommandError, r.command, {"type": c})
        stand_up(r); r.command({"type": "move", "x": 1, "y": 0, "w": 0}); run(r, 0.3); self.assertRaises(CommandError, r.command, {"type": "dance"}); run(r, 5.0)
        r.command({"type": "dance"}); run(r, 2.0)
        for m in ({"type": "pose", "height": 80}, {"type": "autotrim"}, {"type": "curl"}): self.assertRaises(CommandError, r.command, m)
        r.command({"type": "estop"}); self.assertEqual(r.state, "FAULT"); self.assertIsNone(r.show); self.assertFalse(d.torque)

class ServiceTest(unittest.TestCase):
    def test_straight_level_and_clear_of_the_floor(self):
        r, d, g = new_robot(); q = g.fk_leg(g.service); self.assertAlmostEqual(q["foot"][2], 0.0, places=6); self.assertAlmostEqual(q["knee"][2], 0.0, places=6)
        for leg, m in test_battery.StopMarginTest.MEASURED.items():
            for j in range(3): self.assertGreaterEqual(D(g.service[j]), m[2 * j] + 3.0); self.assertLessEqual(D(g.service[j]), m[2 * j + 1] - 3.0)
        r.command({"type": "service"}); self.assertEqual(r.state, "SPREADING"); low = 0.0
        while r.state == "SPREADING": r.step(DT); low = max([low] + [-g.fk_leg(r.q_cmd[n])["foot"][2] for n in g.leg_order])
        self.assertEqual(r.state, "SERVICE"); self.assertLess(low, g.bottom - 1.0); run(r, 1.0); self.assertTrue(joints_close(r.q_meas, pose(g, g.service), 0.5, g))

    def test_to_and_from_everything(self):
        r, d, g = new_robot(); there = {"curl": "CURLED", "sky": "SKY", "service": "SERVICE", "sit": "SLEEP", "stand": "STANDING"}
        for c in ("service", "sky", "service", "curl", "service", "sit", "service", "stand"):
            r.command({"type": c}); prev = dict(r.q_cmd); n = 0
            while r.state != there[c] and n < 1500:
                r.step(DT); n += 1
                for k in g.leg_order: self.assertLess(max(abs(a - b) for a, b in zip(prev[k], r.q_cmd[k])), math.radians(2.0), c)
                prev = dict(r.q_cmd)
            self.assertEqual(r.state, there[c], c)

    def test_real_driver_reaches_it_without_jumps(self):
        d, sim, fc = make_driver(); r = Robot(CFG, d); r.start(); r.command({"type": "service"}); n = 0
        while r.state != "SERVICE" and n < 900: fc.advance(DT); r.step(DT); n += 1; self.assertNotEqual(r.state, "FAULT", r.fault)
        self.assertEqual(r.state, "SERVICE")

class LowVoltageTest(unittest.TestCase):
    def rig(self):
        r, d, g = new_robot(); stand_up(r); real = d.health; r.v = None
        d.health = lambda: dict(real(), **({} if r.v is None else {"voltage_v": r.v})); return r, d, g

    def test_limits_the_speed_and_keeps_it(self):
        r, d, g = self.rig(); r.command({"type": "speed", "value": 2.0}); r.v = 6.6; run(r, 1.0); self.assertIsNone(r.lowv)
        r.v = 6.4; r.step(DT); self.assertIsNone(r.lowv); r.step(DT); self.assertEqual(r.gait.speed, 1.0)
        r.v = 5.2; run(r, 0.1); r.v = 12.0; run(r, 5.0); s = r.snapshot(); self.assertEqual(s["low_v"], {"min_v": 5.2, "speed": 1.0}); self.assertEqual(s["speed_set"], 1.0)
        self.assertTrue(any("LOW VOLTAGE" in w for w in s["warnings"]))
        r.command({"type": "speed", "value": 3.0}); self.assertEqual(r.gait.speed, 1.0); r.command({"type": "speed", "value": 0.5}); self.assertEqual(r.gait.speed, 0.5)
        r.v = 9.0; self.assertRaises(CommandError, r.command, {"type": "low_voltage_clear"})
        r.v = 12.0; r.command({"type": "low_voltage_clear"}); self.assertIsNone(r.lowv); self.assertEqual(r.gait.speed, 0.5)
        r.command({"type": "speed", "value": 2.0}); run(r, 1.0); self.assertEqual(r.gait.speed, 2.0)

    def test_one_bad_reading_or_none_does_nothing(self):
        r, d, g = self.rig()
        for v in (5.0, 12.0, 5.0, 12.0, 0.0, 0.0, 0.0): r.v = v; r.step(DT)
        self.assertIsNone(r.lowv)

    def test_ends_a_wave_and_blocks_the_next(self):
        r, d, g = self.rig(); r.command({"type": "wave"}); run(r, 4.0); r.v = 6.0; run(r, 0.1); r.v = 12.0; self.assertTrue(r.show["stop"]); run(r, 4.0)
        self.assertIsNone(r.show); self.assertEqual(r.state, "STANDING"); self.assertRaises(CommandError, r.command, {"type": "wave"})

    def test_walks_on_slower_without_a_jump(self):
        r, d, g = self.rig(); r.command({"type": "speed", "value": 2.0}); run(r, 3.0, (1, 0, 0)); fast = r.speed_mm_s; r.v = 6.0; run(r, 0.1, (1, 0, 0)); r.v = 12.0; run(r, 4.0, (1, 0, 0))
        self.assertTrue(r.gait.moving); self.assertLess(r.speed_mm_s, 0.75 * fast)

if __name__ == "__main__":
    unittest.main()
