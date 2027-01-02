"""Uneven terrain walking on a simulated robot with springy legs and a real floor contact."""
import csv, math, os, random, tempfile, unittest
from common import CFG
from terrainsim import TerrainSim, SimImu
from pxhex.kinematics import Geometry
from pxhex.robot import Robot, CommandError

RUG = lambda x, y: 17.0 if x > 200 else 0.0
FLAT = lambda x, y: 0.0

def make(ground, seed=1, imu=True, **k):
    g = Geometry(CFG); d = TerrainSim(g, ground, seed=seed, **k); r = Robot(CFG, d); r.start()
    if imu: r.imu = SimImu(d)
    r.command({"type": "stand"})
    for _ in range(1500):
        r.step(.02)
        if r.state == "STANDING" and r.settle is None and r.autotrim is None: break
    return r, d

def walk(r, secs, x=1.0, y=0.0, w=0.0, each=None):
    for _ in range(int(secs * 50)):
        r.command({"type": "move", "x": x, "y": y, "w": w}); r.step(.02)
        if each: each()

class TerrainTest(unittest.TestCase):
    def test_climbs_a_17_mm_rug_level_and_straight(self):
        for imu in (True, False):
            r, d = make(RUG, imu=imu, noise=1.5); r.command({"type": "terrain", "on": True})
            self.assertEqual((r.gait.name, r.gait.speed), ("tripod", 0.5)); tilt = []; low = []; least = []; last = [None]
            def see():
                t = r.terrain
                if t.phase == "over": low.append(min(d.air[n] for n in t.groups[t.g]))
                if last[0] == "balance" != t.phase:
                    tilt.append(math.degrees(math.hypot(d.att[1], d.att[2]))); least.append(min(d.F.values()))
                last[0] = t.phase
            walk(r, 22, each=see)
            self.assertEqual(r.state, "STANDING"); self.assertGreater(d.x, 400); self.assertLess(abs(d.y), 15); self.assertLess(abs(math.degrees(d.yaw)), 4)
            self.assertGreater(min(low), 4.0)                                   # no foot drags over the edge
            self.assertGreater(min(least), 1.0)                                 # after every step all six feet carry weight
            if imu: self.assertLess(max(tilt[2:]), 2.0)
            for n in r.geo.leg_order:                                          # the floor map shown on the page is close to the real floor
                if imu and n in r.terrain.groups[1 - r.terrain.g] and abs(d.true[n][0] - 200) > 12: self.assertLess(abs(r.terrain.floor[n] - RUG(*d.true[n])), 4.0, (imu, n, r.terrain.floor))

    def test_body_stays_at_its_height(self):
        for imu, k in ((True, 0.54), (False, 0.45), (False, 0.75)):
            r, d = make(FLAT, imu=imu, k=k, noise=1.5); r.command({"type": "terrain", "on": True}); walk(r, 10); z = {}; a = []
            walk(r, 14, each=lambda: (z.setdefault(r.terrain.steps, []).append(d.att[0]), a.append(math.degrees(math.hypot(d.att[1], d.att[2])))))
            swing = [max(v) - min(v) for v in z.values()]
            self.assertLess(sum(swing) / len(swing), 6.5, (imu, k)); self.assertLess(max(a), 2.0, (imu, k))

    def test_recording_holds_imu_and_forces(self):
        for imu in (True, False):
            r, d = make(FLAT, imu=imu); r.command({"type": "terrain", "on": True}); r.command({"type": "record", "on": True}); walk(r, 3)
            rows, r.rec = r.rec, None
            with tempfile.TemporaryDirectory() as t:
                p = os.path.join(t, "w.csv"); r.write_recording(rows, p); got = list(csv.DictReader(open(p)))
            self.assertTrue(all(None not in g and None not in g.values() for g in got)); g = got[-1]
            self.assertNotEqual(g["left_front_force_n"], ""); self.assertIn(g["terrain"], ("up", "over", "down", "balance"))
            if imu: self.assertAlmostEqual(float(g["imu_heading"]), math.degrees(d.yaw), 0); self.assertAlmostEqual(float(g["imu_az"]), 9.81)
            else: self.assertEqual(g["imu_roll"], "")

    def test_heading_hold(self):
        r, d = make(FLAT); r.command({"type": "terrain", "on": True}); y0 = d.yaw; d.slip = math.radians(1.5)
        walk(r, 20); self.assertLess(abs(math.degrees(d.yaw - y0)), 6)        # 30 degrees without it
        walk(r, 8, x=0, w=1.0); self.assertGreater(math.degrees(d.yaw - y0), 30)

    def test_course_correction_that_makes_it_worse_is_dropped(self):
        r, d = make(FLAT); r.imu.sign = -1.0; r.command({"type": "terrain", "on": True}); y0 = d.yaw; d.slip = math.radians(0.3)
        walk(r, 40); self.assertTrue(r.terrain.no_hold); self.assertLess(abs(math.degrees(d.yaw - y0)), 30)        # without the guard: past 40 degrees and growing
        self.assertTrue(any("made it worse" in n for n in r.notes))

    def test_drop_off_steps_back_and_waits_for_the_stick(self):
        r, d = make(lambda x, y: 0.0 if x < 300 else -150.0); r.command({"type": "terrain", "on": True})
        walk(r, 25); self.assertEqual(r.state, "STANDING"); self.assertIn("no floor", r.terrain.blocked); x = d.x
        walk(r, 4); self.assertLess(abs(d.x - x), 3); self.assertFalse(r.terrain.busy)
        self.assertTrue(any("uneven terrain stopped" in w for w in r.snapshot()["warnings"]))
        walk(r, 1, x=0); walk(r, 8, x=-1); self.assertLess(d.x, x - 80)

    def test_changing_direction_on_blocks_never_gets_stuck(self):
        def blocks(x, y):                                  # 60 mm squares, a third of them 5-22 mm high
            q = random.Random(int(x // 60) * 1009 + int(y // 60) * 9176 + 5); return q.uniform(5, 22) if q.random() < .33 else 0.0
        r, d = make(blocks, noise=1.5); r.command({"type": "terrain", "on": True}); t = r.terrain
        far = lambda: max(math.hypot(t.p[n][0] - t.home[n][0], t.p[n][1] - t.home[n][1]) for n in t.p); off = []
        for c in ((0, 1, 0), (-1, 0, 0), (1, 0, 0), (0, -1, 0), (0, 0, 1), (.7, .7, 0), (-1, 0, 0), (0, 0, -1), (1, 0, .5), (-.7, .7, 0)):
            n = t.steps; walk(r, 5, *c, each=lambda: off.append(far())); self.assertGreater(t.steps, n, c); self.assertIsNone(t.blocked)
        self.assertLess(max(off), 40.0); walk(r, 8, x=0); self.assertLess(far(), 5.0)

    def test_switching_off_far_from_home_lifts_the_feet_there(self):
        r, d = make(FLAT); r.command({"type": "terrain", "on": True}); walk(r, 6); walk(r, 6, x=0); t = r.terrain
        for n in t.p: t.p[n][0] += 30.0                    # as if no foot could be brought home
        t._plan = lambda cmd: None; walk(r, 1, x=0); r.command({"type": "terrain", "on": False}); low = []
        g = r.geo; xy = lambda: dict((n, g.leg_to_body(n, g.fk_leg(d.actual[n])["foot"])) for n in g.leg_order); last = [xy()]
        def see():
            q = xy(); low.extend(d.F[n] for n in q if math.hypot(q[n][0] - last[0][n][0], q[n][1] - last[0][n][1]) > 1.0); last[0] = q
        walk(r, 5, x=0, each=see); self.assertIsNone(r.terrain)
        self.assertLess(max(abs(xy()[n][0] - g.home_foot(n)[0]) for n in t.p), 3.0); self.assertLess(max(low or [0]), 2.0)      # no loaded foot is moved over the floor

    def test_switching_off_restores_everything(self):
        r, d = make(FLAT); trim = dict(r.trim); r.command({"type": "gait", "name": "ripple"}); r.command({"type": "speed", "value": 1.3})
        r.command({"type": "terrain", "on": True}); r.command({"type": "speed", "value": 3}); self.assertEqual(r.gait.speed, 0.5)
        walk(r, 6); r.command({"type": "terrain", "on": False}); walk(r, 6, x=0)
        self.assertIsNone(r.terrain); self.assertEqual((r.gait.name, r.gait.speed, round(r.pose.z)), ("ripple", 1.3, 95)); self.assertEqual(r.trim, trim)
        walk(r, 3); self.assertTrue(r.gait.moving)

    def test_sit_and_estop_leave_the_mode(self):
        r, d = make(FLAT); r.command({"type": "terrain", "on": True}); walk(r, 5); r.command({"type": "sit"})
        for _ in range(600): r.step(.02)
        self.assertEqual(r.state, "SLEEP"); self.assertIsNone(r.terrain)
        r, d = make(FLAT); r.command({"type": "terrain", "on": True}); walk(r, 2); r.command({"type": "estop"}); r.step(.02)
        self.assertEqual(r.state, "FAULT"); self.assertIsNone(r.terrain)

    def test_refusals_and_settings(self):
        r, d = make(FLAT)
        with self.assertRaises(CommandError): r.command({"type": "terrain", "clearance": 30})
        r.feet_loaded = False
        with self.assertRaises(CommandError): r.command({"type": "terrain", "on": True})
        r.feet_loaded = True; r.command({"type": "terrain", "on": True}); r.command({"type": "terrain", "clearance": 99}); self.assertEqual(r.terrain.clear, 40)
        for m in ({"type": "autotrim"}, {"type": "wave"}, {"type": "gait", "name": "wave"}):
            with self.assertRaises(CommandError): r.command(m)
        self.assertEqual(r.snapshot()["terrain"]["clearance"], 40)

if __name__ == "__main__": unittest.main()
