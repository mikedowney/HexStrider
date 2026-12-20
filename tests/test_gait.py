import math, random, unittest
from common import CFG
from pxhex.kinematics import Geometry, IKError, BodyPose
from pxhex.gait import GaitEngine, GAITS, _stance_offset

def make(gait="tripod", speed=1.0):
    g = Geometry(CFG); e = GaitEngine(g, CFG); e.set_gait(gait); e.speed = speed
    return g, e

def solve(g, pose, feet):
    return dict((n, g.ik_leg(g.body_to_leg(n, pose.foot_f_to_body(feet[n])))) for n in g.leg_order)

def hull_contains(points, p):
    """True if p is strictly inside the convex hull of points (2D)."""
    pts = sorted(set(points))
    if len(pts) < 3: return False
    def cross(o, a, b): return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    lower, upper = [], []
    for q in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], q) <= 0: lower.pop()
        lower.append(q)
    for q in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], q) <= 0: upper.pop()
        upper.append(q)
    h = lower[:-1] + upper[:-1]
    return all(cross(h[i], h[(i+1) % len(h)], p) > 0 for i in range(len(h)))

COMMANDS = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0.7, 0.7, 0), (-0.7, 0.7, 0), (0, 0, 1), (0, 0, -1),
            (1, 0, 1), (0.5, -0.5, -1), (0.3, 0, 0.3)]

class GaitTest(unittest.TestCase):
    def test_stance_feet_do_not_slip(self):
        """With a constant command the body moves along an exact arc; every foot in stance must stay put in the world."""
        dt = 0.01
        for gait in GAITS:
            for cmd in COMMANDS:
                g, e = make(gait)
                for _ in range(300): e.update(cmd, dt)                    # let the stride filter settle
                Ts = e.duty / (e.phase * 0 + self.rate(e))                  # stance duration (s)
                vx, vy, w = e.stride[0] / Ts, e.stride[1] / Ts, e.yaw / Ts
                pos, th = [0.0, 0.0], 0.0
                anchors = {}; worst = 0.0
                for _ in range(int(4.0 / dt)):
                    f0 = e.phase
                    e.update(cmd, dt)
                    # body motion over dt: exact arc for constant body-frame velocity
                    ox, oy = _stance_offset((vx * dt, vy * dt), w * dt, 1.0)
                    c, s = math.cos(th), math.sin(th)
                    pos[0] += c * ox - s * oy; pos[1] += s * ox + c * oy; th += w * dt
                    feet, stance = e.feet()
                    c, s = math.cos(th), math.sin(th)
                    for n in g.leg_order:
                        if stance[n]:
                            x, y, _z = feet[n]
                            W = (pos[0] + c * x - s * y, pos[1] + s * x + c * y)
                            if n in anchors:
                                worst = max(worst, math.hypot(W[0] - anchors[n][0], W[1] - anchors[n][1]))
                            else:
                                anchors[n] = W
                        else:
                            anchors.pop(n, None)
                self.assertLess(worst, 0.5, "%s %s slips %.3f mm" % (gait, cmd, worst))

    def rate(self, e):
        swing = e.swing_max - (e.swing_max - e.swing_min) * min(1.0, e.activity) * e.speed
        return (1.0 - e.duty) / swing

    def test_every_command_is_reachable_for_every_gait(self):
        for gait in GAITS:
            g, e = make(gait); pose = BodyPose(z=g.home_height)
            for cmd in COMMANDS:
                e.reset()
                for i in range(int(6 / 0.02)):
                    e.update(cmd, 0.02)
                    try:
                        solve(g, pose, e.feet()[0])
                    except IKError as err:
                        self.fail("%s %s: %s" % (gait, cmd, err))

    def test_joint_speed_demand_is_moderate_and_gaits_agree(self):
        peaks = {}
        for gait in GAITS:
            g, e = make(gait); pose = BodyPose(z=g.home_height); peak = 0.0
            for cmd in COMMANDS:
                e.reset(); prev = None
                for i in range(int(6 / 0.02)):
                    e.update(cmd, 0.02); q = solve(g, pose, e.feet()[0])
                    if prev:
                        for n in g.leg_order:
                            for a, b in zip(prev[n], q[n]): peak = max(peak, abs(b - a) / 0.02)
                    prev = q
            peaks[gait] = math.degrees(peak)
            self.assertLess(peaks[gait], 275.0, "%s needs %.0f deg/s" % (gait, peaks[gait]))   # XL430 no-load max is 366
        self.assertLess(max(peaks.values()) - min(peaks.values()), 30.0)

    def test_support_is_always_stable(self):
        need = {"tripod": 3, "ripple": 4, "wave": 5}
        for gait in GAITS:
            g, e = make(gait)
            for cmd in COMMANDS:
                e.reset()
                for i in range(int(6 / 0.02)):
                    e.update(cmd, 0.02)
                    feet, stance = e.feet()
                    down = [(feet[n][0], feet[n][1]) for n in g.leg_order if feet[n][2] < 1e-6]
                    self.assertGreaterEqual(len(down), need[gait], "%s %s step %d" % (gait, cmd, i))
                    if i > 100:     # once the stride has settled the centre must sit inside the support polygon
                        self.assertTrue(hull_contains(down, (0.0, 0.0)), "%s %s step %d: centre outside support" % (gait, cmd, i))

    def test_stops_with_every_foot_at_home_and_phase_frozen(self):
        for gait in GAITS:
            g, e = make(gait)
            for cmd in COMMANDS:
                e.reset()
                for i in range(200): e.update(cmd, 0.02)
                for i in range(300): e.update((0, 0, 0), 0.02)
                ph = e.phase
                for i in range(50): e.update((0, 0, 0), 0.02)
                self.assertEqual(e.phase, ph, "phase must freeze at rest")
                feet, stance = e.feet()
                for n in g.leg_order:
                    h = g.home_foot(n)
                    for a, b in zip(feet[n], h): self.assertAlmostEqual(a, b, places=9)

    def test_feet_never_jump_when_commands_change(self):
        rnd = random.Random(5)
        for gait in GAITS:
            g, e = make(gait); cmd = (0, 0, 0); prev = None; worst = 0.0
            for i in range(int(60 / 0.02)):
                if i % 40 == 0:
                    cmd = rnd.choice(COMMANDS + [(0, 0, 0)])
                    if rnd.random() < 0.3: e.speed = rnd.choice([0.3, 0.6, 1.0])
                e.update(cmd, 0.02)
                feet, _ = e.feet()
                if prev:
                    for n in g.leg_order:
                        worst = max(worst, math.dist(feet[n], prev[n]) if hasattr(math, "dist") else
                                    math.sqrt(sum((a - b) ** 2 for a, b in zip(feet[n], prev[n]))))
                prev = feet
            # 24 mm in one 20 ms tick would be 1.2 m/s; the fastest legitimate swing is far slower
            self.assertLess(worst, 24.0, "%s foot jumped %.1f mm in one tick" % (gait, worst))

    def test_swing_height_and_ground_contact(self):
        g, e = make("tripod")
        for i in range(300): e.update((1, 0, 0), 0.02)
        zs = []
        for i in range(200):
            e.update((1, 0, 0), 0.02); feet, st = e.feet()
            for n in g.leg_order:
                zs.append(feet[n][2])
                if st[n]: self.assertEqual(feet[n][2], 0.0)
        self.assertAlmostEqual(max(zs), CFG["gait"]["step_height_mm"], delta=1.0)
        self.assertGreaterEqual(min(zs), 0.0)

    def test_reach_limiter_scales_the_stride(self):
        g, e = make("tripod")
        e.limit = 0.5
        for i in range(200): e.update((1, 0, 0), 0.02)
        self.assertAlmostEqual(e.stride[0], 0.5 * CFG["gait"]["max_stride_mm"], places=6)

    def test_bad_gait_name_rejected(self):
        g, e = make()
        with self.assertRaises(ValueError): e.set_gait("gallop")

if __name__ == "__main__":
    unittest.main()


class HighSpeed(unittest.TestCase):
    def test_default_is_one_and_stride_is_capped_above_one(self):
        _, e = make(); self.assertEqual(e.speed, 1.0)
        (_, a), (_, b) = make(speed=1.0), make(speed=5.0)
        for g in (a, b):
            for _ in range(400): g.update((1.0, 0.0, 0.0), 0.02)
        self.assertAlmostEqual(a.stride[0], b.stride[0], places=6)            # same (full) stride at 5x, never longer than the reach allows

    def test_cadence_grows_with_speed_and_never_stalls_or_reverses(self):
        prev = 0.0
        for sp in (0.5, 1.0, 2.0, 3.5, 5.0):
            _, g = make(speed=sp); ph = 0.0; last = g.phase
            for _ in range(1000):
                g.update((1.0, 0.0, 0.0), 0.02); ph += (g.phase - last) % 1.0; last = g.phase
            self.assertGreater(ph, prev, sp); prev = ph
        _, g = make(speed=5.0)
        for _ in range(200): g.update((0.3, 0.0, 0.0), 0.02)                 # partial stick at max speed: still sane
        self.assertTrue(0.0 <= g.phase < 1.0)

    def test_foot_speed_grows_no_faster_than_the_speed_setting(self):
        # at 5x the feet move 5x as fast per tick (the robot's joint speed limiter is what protects the servos); never worse than linear
        worst = {}
        for sp in (1.0, 5.0):
            rnd = random.Random(5); g, e = make("tripod", sp); cmd = (0, 0, 0); prev = None; w = 0.0
            for i in range(int(60 / 0.02)):
                if i % 40 == 0: cmd = rnd.choice(COMMANDS + [(0, 0, 0)])
                e.update(cmd, 0.02); feet, _ = e.feet()
                if prev:
                    for n in g.leg_order: w = max(w, math.dist(feet[n], prev[n]))
                prev = feet
            worst[sp] = w
        self.assertLess(worst[5.0], 5.0 * worst[1.0] * 1.05)
