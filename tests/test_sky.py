import math, os, sys, unittest
from common import CFG
from test_robot import new_robot, run, stand_up, joints_close, DT
from test_curl import pose, until, D, R
from pxhex.kinematics import Geometry, BodyPose
from pxhex.robot import CommandError, Robot
import test_battery
from test_hardware import make_driver, GEO

UP_STOPS = {"left_back": (-0.2, -91.7, -48.5), "left_middle": (0.3, -93.4, -49.5), "left_front": (0.1, -93.1, -49.7),
            "right_front": (3.0, -93.2, -49.6), "right_middle": (5.7, -93.4, -51.2), "right_back": (6.2, -88.6, -48.6)}   # raised by hand against the stops, 2026-12-31

class SkyTest(unittest.TestCase):
    def test_keeps_3_degrees_from_every_stop(self):
        g = Geometry(CFG); q = [D(v) for v in g.sky]
        for leg, m in test_battery.StopMarginTest.MEASURED.items():
            for j in range(3):
                self.assertGreaterEqual(q[j], m[2 * j] + 3.0, leg); self.assertLessEqual(q[j], m[2 * j + 1] - 3.0, leg)
            self.assertGreaterEqual(q[1], UP_STOPS[leg][1] + 3.0, leg); self.assertGreaterEqual(q[2], UP_STOPS[leg][2] + 3.0, leg)
            self.assertIsNone(g.limit_violation(g.sky, leg))
        cfg = dict(CFG); cfg["pose"] = dict(CFG["pose"], sky_deg=[0, -85, -50])
        self.assertRaises(ValueError, Geometry, cfg)

    def test_up_down_and_stand(self):
        r, d, g = new_robot(); r.command({"type": "sky"}); self.assertEqual(r.state, "RAISING")
        low = far = 0.0; n = 0
        while r.state == "RAISING" and n < 1000:
            r.step(DT); n += 1
            for leg in g.leg_order:
                p = g.leg_to_body(leg, g.fk_leg(r.q_cmd[leg])["foot"]); low = max(low, -p[2]); far = max(far, math.hypot(p[0], p[1]))
        self.assertEqual(r.state, "SKY"); self.assertLess(low, g.bottom - 1.0)                       # the feet never reach the floor
        self.assertLess(far, 380.0); self.assertGreater(n * DT, 3.9)
        run(r, 1.0); self.assertTrue(joints_close(r.q_meas, pose(g, g.sky), 0.5, g)); self.assertTrue(d.torque)
        r.command({"type": "sit"}); self.assertTrue(until(r, "SLEEP")); run(r, 1.0)
        self.assertTrue(joints_close(r.q_meas, pose(g, g.sleep), 0.5, g)); self.assertIsNone(d.relax)
        r.command({"type": "sky"}); self.assertTrue(until(r, "SKY")); r.command({"type": "stand"}); self.assertEqual(r.state, "RISING")
        self.assertTrue(until(r, "STANDING", 25)); run(r, 12.0); self.assertIsNone(d.relax)
        self.assertTrue(joints_close(r.q_meas, r._home_joints(BodyPose(z=g.home_height)), 1.0, g))

    def test_between_curl_and_sky_and_halfway_sit(self):
        r, d, g = new_robot(); r.command({"type": "curl"}); self.assertTrue(until(r, "CURLED"))
        r.command({"type": "sky"}); self.assertTrue(until(r, "SKY")); r.command({"type": "curl"}); self.assertEqual(r.state, "CURLING")
        self.assertTrue(until(r, "CURLED")); run(r, 1.0); self.assertTrue(joints_close(r.q_meas, pose(g, g.curl), 0.5, g))
        r.command({"type": "sit"}); self.assertTrue(until(r, "SLEEP"))
        r.command({"type": "sky"}); run(r, 2.0); r.command({"type": "sit"}); self.assertEqual(r.state, "SITTING"); self.assertTrue(until(r, "SLEEP"))

    def test_refused_when_it_should_be(self):
        r, d, g = new_robot(); stand_up(r); self.assertRaises(CommandError, r.command, {"type": "sky"}); self.assertEqual(r.state, "STANDING")
        r, d, g = new_robot(); r.set_lock(True); self.assertRaises(CommandError, r.command, {"type": "sky"}); self.assertFalse(d.torque)
        r, d, g = new_robot(); r.command({"type": "sky"}); run(r, 0.5)
        self.assertRaises(CommandError, r.command, {"type": "stand"}); self.assertRaises(CommandError, r.cmd_move, 1, 0, 0)
        r.command({"type": "estop"}); self.assertEqual(r.state, "FAULT"); self.assertFalse(d.torque)

    def test_an_obstacle_sends_it_back_to_sitting(self):
        r, d, g = new_robot(); tick = d.tick
        def stuck(dt):
            tick(dt); q = d.actual["right_front"]; d.actual["right_front"] = (q[0], q[1], max(q[2], R(10)))
        d.tick = stuck; r.command({"type": "sky"}); self.assertTrue(until(r, "SLEEP")); run(r, 1.0)
        self.assertTrue(any("sky stopped: right front tibia" in x for x in r.notes), r.notes)
        self.assertTrue(joints_close(r.q_cmd, pose(g, g.sleep), 0.1, g))

    def test_real_driver_never_jumps_even_from_legs_raised_by_hand(self):
        for first, cmd, end in ((UP_STOPS, "stand", "STANDING"), (UP_STOPS, "sky", "SKY"), (UP_STOPS, "curl", "CURLED"), (None, "sky", "SKY")):
            d, sim, fc = make_driver()
            for leg in GEO.leg_order:
                q = first[leg] if first else [D(v) for v in GEO.sleep]
                for j, i in enumerate(GEO.servo_ids[leg]):
                    t = d.to_ticks(R(q[j])); sim.servos[i].pos = t; sim.servos[i]._set(132, 4, t)
            r = Robot(CFG, d); r.start(); r.command({"type": cmd}); n = 0
            last = dict((i, d.to_ticks(r.q_cmd[l][j])) for l in GEO.leg_order for j, i in enumerate(GEO.servo_ids[l]))
            while r.state != end and n < 1200:
                fc.advance(DT); r.step(DT); n += 1; self.assertNotEqual(r.state, "FAULT", r.fault)
                now = dict((i, s._get(116, 4)) for i, s in sim.servos.items())
                for i in now: self.assertLessEqual(abs(now[i] - last[i]) * 360 / 4096.0, 2.5, "%s: servo %d jumped at step %d" % (cmd, i, n))
                last = now
            self.assertEqual(r.state, end)

    def test_shutdown_brings_the_legs_down_first(self):
        import threading
        sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
        import run as main
        r, d, g = new_robot(); r.command({"type": "sky"}); self.assertTrue(until(r, "SKY"))
        stop = threading.Event(); t = threading.Thread(target=r.run_loop, args=(stop,), daemon=True); t.start()
        main.graceful_sit(r, 10.0); self.assertEqual(r.state, "SLEEP"); stop.set(); t.join(2)

if __name__ == "__main__":
    unittest.main()
