import math, unittest
from common import CFG
from test_robot import new_robot, run, stand_up, joints_close, DT
from pxhex.kinematics import Geometry, BodyPose
from pxhex.robot import CommandError
from pxhex.drivers import SimDriver
import test_battery
from test_hardware import make_driver, GEO

D = math.degrees
R = math.radians
HAND = {"left_back": (-0.4, -84.7, 116.7), "left_middle": (-4.0, -86.4, 118.2), "left_front": (-3.5, -86.0, 113.2),
        "right_front": (0.1, -88.3, 114.3), "right_middle": (1.6, -91.1, 111.9), "right_back": (9.8, -83.3, 113.1)}   # folded by hand, 2026-12-29

STOPS = {"left_back": (-90.8, 128.4), "left_middle": (-92.2, 126.2), "left_front": (-90.9, 125.4),
         "right_front": (-93.3, 126.2), "right_middle": (-93.5, 125.5), "right_back": (-93.2, 126.7)}   # femur and tibia folded against their stops together, 2026-12-31

def pose(g, q): return dict((n, tuple(q)) for n in g.leg_order)

def until(r, state, secs=15.0):
    n = 0
    while r.state != state and n * DT < secs: r.step(DT); n += 1
    return r.state == state

class CurlTest(unittest.TestCase):
    def test_curl_pose_keeps_3_degrees_from_the_stops_of_single_joints_and_of_the_folded_leg(self):
        g = Geometry(CFG); c = [D(v) for v in g.curl]
        for leg, m in test_battery.StopMarginTest.MEASURED.items():
            for j in range(3):
                self.assertGreaterEqual(c[j], m[2 * j] + 3.0); self.assertLessEqual(c[j], m[2 * j + 1] - 3.0)
            self.assertGreaterEqual(c[1], STOPS[leg][0] + 3.0); self.assertLessEqual(c[2], STOPS[leg][1] - 3.0)

    def test_curl_from_sitting_then_sit_then_stand(self):
        r, d, g = new_robot(); r.command({"type": "curl"}); self.assertEqual(r.state, "CURLING")
        self.assertTrue(until(r, "CURLED")); run(r, 1.0)
        self.assertTrue(joints_close(r.q_meas, pose(g, g.curl), 0.5, g)); self.assertTrue(d.torque)
        r.command({"type": "sit"}); self.assertTrue(until(r, "SLEEP")); run(r, 1.0)
        self.assertTrue(joints_close(r.q_meas, pose(g, g.sleep), 0.5, g)); self.assertIsNone(d.relax)
        r.command({"type": "curl"}); self.assertTrue(until(r, "CURLED"))
        r.command({"type": "stand"}); self.assertEqual(r.state, "RISING"); self.assertTrue(until(r, "STANDING"))
        run(r, 12.0); self.assertIsNone(d.relax)
        self.assertTrue(joints_close(r.q_meas, r._home_joints(BodyPose(z=g.home_height)), 1.0, g))

    def test_sleeps_after_two_seconds_and_wakes_from_where_the_legs_are(self):
        there = {"sit": "SLEEP", "stand": "STANDING", "sky": "SKY", "service": "SERVICE", "curl": "CURLED"}
        for knocked in (False, True):
            for c in there:
                if c == "curl" and not knocked: continue
                r, d, g = new_robot(); r.command({"type": "curl"}); self.assertTrue(until(r, "CURLED")); run(r, 1.8); self.assertTrue(d.torque)
                self.assertEqual(r.command({"type": "curl"}), "already in the curl pose")
                run(r, 0.4); self.assertFalse(d.torque); self.assertEqual(r.state, "CURLED"); s = r.snapshot(); self.assertTrue(s["asleep"]); self.assertFalse(s["curl_loose"])
                w = d.writes; run(r, 5.0); self.assertEqual(d.writes, w)
                if knocked:
                    d.actual["left_front"] = (0.0, R(40), R(108)); run(r, 0.1); self.assertTrue(r.snapshot()["curl_loose"])
                r.command({"type": c}); self.assertTrue(d.torque); self.assertTrue(joints_close(r.q_cmd, d.actual, 0.5, g)); prev = dict(r.q_cmd); n = 0
                while r.state != there[c] and n < 1500:
                    r.step(DT); n += 1
                    for k in g.leg_order: self.assertLess(max(abs(x - y) for x, y in zip(prev[k], r.q_cmd[k])), R(2.0), c)
                    prev = dict(r.q_cmd)
                self.assertEqual(r.state, there[c]); self.assertFalse(r.snapshot()["asleep"])

    def test_sleep_can_be_switched_off(self):
        r, d, g = new_robot(); r.curl_sleep = 0.0; r.command({"type": "curl"}); self.assertTrue(until(r, "CURLED")); run(r, 10.0); self.assertTrue(d.torque)

    def test_real_driver_sleeps_and_wakes(self):
        from pxhex.robot import Robot
        d, sim, fc = make_driver(); r = Robot(CFG, d); r.start(); r.command({"type": "curl"})
        def go(secs=0, state=None):
            n = 0
            while (r.state != state if state else n * DT < secs) and n < 1500: fc.advance(DT); r.step(DT); n += 1; self.assertNotEqual(r.state, "FAULT", r.fault)
        go(state="CURLED"); go(3.0); self.assertFalse(d.torque); self.assertTrue(all(s._get(64, 1) == 0 for s in sim.servos.values()))
        r.command({"type": "stand"}); self.assertTrue(all(s._get(64, 1) == 1 for s in sim.servos.values())); go(state="STANDING"); self.assertEqual(r.state, "STANDING")

    def test_refused_when_standing_locked_or_faulted(self):
        r, d, g = new_robot(); stand_up(r)
        with self.assertRaises(CommandError): r.command({"type": "curl"})
        self.assertEqual(r.state, "STANDING")
        r, d, g = new_robot(); r.set_lock(True)
        with self.assertRaises(CommandError): r.command({"type": "curl"})
        self.assertEqual(d.writes, 0); self.assertFalse(d.torque)
        r.command({"type": "estop"})
        with self.assertRaises(CommandError): r.command({"type": "curl"})

    def test_cannot_walk_while_curled_and_estop_works(self):
        r, d, g = new_robot(); r.command({"type": "curl"}); run(r, 0.5)
        with self.assertRaises(CommandError): r.cmd_move(1, 0, 0)
        with self.assertRaises(CommandError): r.command({"type": "stand"})
        r.command({"type": "estop"}); self.assertEqual(r.state, "FAULT"); self.assertFalse(d.torque)

    def test_smooth_everywhere(self):
        r, d, g = new_robot(); prev = dict(r.q_cmd); worst = 0.0
        for c in ("curl", "sit", "curl", "stand"):
            r.command({"type": c}); prev = dict(r.q_cmd)
            while r.state in ("CURLING", "SITTING", "RISING"):
                r.step(DT)
                for n in g.leg_order:
                    for a, b in zip(prev[n], r.q_cmd[n]): worst = max(worst, abs(a - b) / DT)
                prev = dict(r.q_cmd)
        self.assertLess(D(worst), CFG["safety"]["rise_speed_dps"] * 1.6 + 1)

    def test_something_in_the_way_sends_it_back_to_sitting(self):
        for how in ("current", "lag"):
            r, d, g = new_robot()
            if how == "current":
                real = d.servo_data
                def fake():
                    s = real(); s["left_front"]["cur_ma"] = [0, 0, 1200]; return s
                d.servo_data = fake
            else:
                tick = d.tick
                def stuck(dt):
                    tick(dt); q = d.actual["left_front"]; d.actual["left_front"] = (q[0], q[1], min(q[2], R(90)))
                d.tick = stuck
            r.command({"type": "curl"}); self.assertTrue(until(r, "SLEEP"), how); run(r, 1.0)
            self.assertTrue(any("curl stopped: left front tibia" in x for x in r.notes), r.notes)
            self.assertTrue(joints_close(r.q_cmd, pose(g, g.sleep), 0.1, g))

    def test_real_driver_from_hand_folded_legs_never_jumps(self):
        """Power on with the legs folded past the walking limits: the goals sent to the servos must leave that pose gently."""
        from pxhex.robot import Robot
        for cmd, end in (("stand", "STANDING"), ("curl", "CURLED")):
            d, sim, fc = make_driver()
            for n in GEO.leg_order:
                for j, i in enumerate(GEO.servo_ids[n]):
                    t = d.to_ticks(R(HAND[n][j])); sim.servos[i].pos = t; sim.servos[i]._set(132, 4, t)
            r = Robot(CFG, d); r.start(); r.command({"type": cmd}); last = None; n = 0
            start = dict((i, d.to_ticks(r.q_cmd[l][j])) for l in GEO.leg_order for j, i in enumerate(GEO.servo_ids[l]))
            while r.state != end and n < 900:
                fc.advance(DT); r.step(DT); n += 1
                self.assertNotEqual(r.state, "FAULT", r.fault)
                for i, s in sim.servos.items():
                    goal = s._get(116, 4) if hasattr(s, "_get") else int.from_bytes(bytes(s.mem[116:120]), "little")
                    self.assertLessEqual(abs(goal - (last or start)[i]) * 360 / 4096.0, 2.5, "servo %d jumped at step %d" % (i, n))
                last = dict((i, (s._get(116, 4) if hasattr(s, "_get") else int.from_bytes(bytes(s.mem[116:120]), "little"))) for i, s in sim.servos.items())
            self.assertEqual(r.state, end)

    def test_shutdown_while_curled_leaves_it_curled(self):
        import os, sys
        sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
        import run as runpy_mod
        r, d, g = new_robot(); r.command({"type": "curl"}); self.assertTrue(until(r, "CURLED"))
        runpy_mod.graceful_sit(r, 1.0); self.assertEqual(r.state, "CURLED")

if __name__ == "__main__":
    unittest.main()
