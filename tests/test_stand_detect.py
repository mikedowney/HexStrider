import unittest
from test_robot import new_robot, run, stand_up, DT
from test_curl import until
from pxhex.robot import CommandError

STAND = [-38, -43, -43, -27, -59, -43]           # femur mA recorded standing on the stand, 2026-12-30
FLOOR = [274, 274, 274, 274, 245, 274]           # the same on the floor

class FakeImu(object):
    def __init__(self): self.roll = self.pitch = self.heading = 0.0; self.az = 9.8; self.ok = True
    def status(self): return {"ok": self.ok, "roll": self.roll, "pitch": self.pitch, "heading": self.heading, "accel": [0, 0, self.az]}

def rig(ma, imu=True):
    r, d, g = new_robot(); r.ma = ma; real = d.servo_data
    def data():
        s = real()
        for n, v in zip(g.leg_order, r.ma): s[n]["cur_ma"] = [0, v, 0]
        return s
    d.servo_data = data; r.imu = FakeImu() if imu else None; r.cmd_stand(); run(r, 16.0)
    assert r.state == "STANDING" and r.settle is None and r.autotrim is None
    return r, d, g

class StandDetectTest(unittest.TestCase):
    def test_poses_straight_from_standing_on_the_stand(self):
        for name, end in (("curl", "CURLED"), ("sky", "SKY")):
            r, d, g = rig(STAND); self.assertIs(r.snapshot()["feet_loaded"], False)
            r.command({"type": name}); prev = dict(r.q_cmd); worst = 0.0
            for _ in range(900):
                r.step(DT)
                for n in g.leg_order: worst = max([worst] + [abs(a - b) for a, b in zip(prev[n], r.q_cmd[n])])
                prev = dict(r.q_cmd)
            self.assertEqual(r.state, end); self.assertLess(worst, 0.045); self.assertIs(r.feet_loaded, False)
            r.command({"type": "stand"}); self.assertTrue(until(r, "STANDING", 25))

    def test_floor_keeps_the_old_rule(self):
        r, d, g = rig(FLOOR); self.assertIs(r.feet_loaded, True)
        for c in ("curl", "sky"): self.assertRaises(CommandError, r.command, {"type": c})
        self.assertEqual(r.state, "STANDING")
        r.command({"type": "sit"}); self.assertTrue(until(r, "SLEEP")); self.assertIsNone(r.feet_loaded)

    def test_one_loaded_leg_or_no_currents_is_not_the_stand(self):
        for ma in ([-38, -43, 300, -27, -59, -43], [120] * 6, [None] * 6):
            r, d, g = rig(ma); self.assertIsNot(r.feet_loaded, False); self.assertRaises(CommandError, r.command, {"type": "curl"})

    def test_put_down_while_standing_is_seen_at_once(self):
        r, d, g = rig(STAND); r.ma = FLOOR; run(r, 0.1); self.assertIs(r.feet_loaded, True)
        r.ma = STAND; run(r, 0.5); self.assertIsNot(r.feet_loaded, False); run(r, 0.8); self.assertIs(r.feet_loaded, False)

    def test_not_while_walking(self):
        r, d, g = rig(STAND); run(r, 1.0, (0.5, 0, 0)); self.assertRaises(CommandError, r.command, {"type": "sky"})

    def test_sitting_remembers_until_moved(self):
        for change in ({"roll": 4.0}, {"pitch": -4.0}, {"heading": 12.0}, {"az": 11.0}, {"ok": False}):
            r, d, g = rig(STAND); r.command({"type": "sit"}); self.assertTrue(until(r, "SLEEP")); run(r, 5.0); self.assertIs(r.feet_loaded, False)
            for k, v in change.items(): setattr(r.imu, k, v)
            run(r, 0.3); self.assertIsNone(r.feet_loaded, change)
            r.imu = FakeImu(); run(r, 3.0); self.assertIsNone(r.feet_loaded)
        r, d, g = rig(STAND, imu=False); r.command({"type": "sit"}); self.assertTrue(until(r, "SLEEP")); self.assertIsNone(r.feet_loaded)

    def test_imu_dropouts_are_logged_once(self):
        r, d, g = new_robot(); r.imu = FakeImu(); run(r, 3.0); said = lambda: [x for x in r.notes if "IMU" in x]
        self.assertEqual(said(), []); r.imu.ok = False; run(r, 5.0); self.assertEqual(len(said()), 1); r.imu.ok = True; run(r, 5.0); self.assertEqual(len(said()), 2); self.assertIn("back", said()[1])
        r, d, g = new_robot(); r.imu = FakeImu(); r.imu.ok = False; run(r, 5.0); self.assertEqual([x for x in r.notes if "IMU" in x], []); run(r, 8.0); self.assertEqual(len([x for x in r.notes if "IMU" in x]), 1)

    def test_estop_forgets(self):
        r, d, g = rig(STAND); r.command({"type": "estop"}); run(r, 0.1); self.assertIsNone(r.feet_loaded)

if __name__ == "__main__":
    unittest.main()
