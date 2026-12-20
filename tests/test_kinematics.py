import math, random, unittest
from common import CFG
from pxhex.kinematics import Geometry, IKError, BodyPose, rot_z

try:
    import numpy as np
except ImportError:          # the cross-check against the old code needs numpy; skip on machines without it
    np = None

def old_ik(p_f, leg, G, home_height):
    """The old Interbotix solve_ik (hexapod.py), transcribed: T_fb is just a translation by home_height here."""
    T_fb = np.identity(4); T_fb[2, 3] = home_height
    T_bc = np.identity(4)
    yaw = G.yaw[leg]
    T_bc[:3, :3] = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    T_bc[:3, 3] = [G.hip[leg][0] / 1000.0, G.hip[leg][1] / 1000.0, 0]
    def inv(T):
        R = T[:3, :3]; t = T[:3, 3]
        out = np.identity(4); out[:3, :3] = R.T; out[:3, 3] = -R.T.dot(t); return out
    p_b = inv(T_fb).dot(np.r_[p_f, 1])
    p_cf = inv(T_bc).dot(p_b)
    theta_1 = math.atan2(p_cf[1], p_cf[0])
    c, s = math.cos(theta_1), math.sin(theta_1)
    R_cfcm = np.identity(3); R_cfcm[:2, :2] = [[c, -s], [s, c]]
    p_cm = R_cfcm.T.dot(p_cf[:3])
    coxa, fl, tl = G.coxa / 1000.0, G.fl / 1000.0, G.tl / 1000.0
    p_femur = np.subtract(p_cm, [coxa, 0, 0])
    theta_3 = math.acos((p_femur[0]**2 + p_femur[2]**2 - fl**2 - tl**2) / (2 * fl * tl))
    theta_2 = -(math.atan2(p_femur[2], p_femur[0]) + math.atan2(tl * math.sin(theta_3), fl + tl * math.cos(theta_3)))
    return [theta_1, theta_2 - G.fo, theta_3 - G.to]

class KinematicsTest(unittest.TestCase):
    def setUp(self):
        self.G = Geometry(CFG)

    def test_dimensions_match_stock_and_cad(self):
        G = self.G
        self.assertAlmostEqual(G.coxa, 52.9, delta=0.2)      # CAD: 53.0
        self.assertAlmostEqual(G.fl, 61.8, delta=0.2)        # CAD: 61.8
        self.assertAlmostEqual(G.tl, 130.9, delta=0.2)       # CAD with foot: 131.6, caliper check agrees to ~1 mm
        self.assertAlmostEqual(math.degrees(G.fo), 14.04, delta=0.05)
        self.assertAlmostEqual(math.degrees(G.to), 29.42, delta=0.05)

    def test_hips_match_cad(self):
        G = self.G
        self.assertEqual(sorted(G.hip.values()), sorted([(125, 65), (0, 100), (-125, 65), (125, -65), (0, -100), (-125, -65)]))
        for n in ("left_front", "left_middle", "left_back"): self.assertGreater(G.hip[n][1], 0)
        for n in ("right_front", "right_middle", "right_back"): self.assertLess(G.hip[n][1], 0)

    def test_home_pose_matches_what_the_robot_was_holding(self):
        """Scan of the real robot at the old software's home pose: femur -47.0 deg, tibia +67.9 deg (raw ticks)."""
        G = self.G
        q = G.ik_leg((G.home_radius, 0.0, -83.0))      # the old software's home height (the default is now 95 mm)
        self.assertAlmostEqual(math.degrees(q[0]), 0.0, delta=1e-9)
        self.assertAlmostEqual(math.degrees(q[1]), -47.0, delta=1.0)
        self.assertAlmostEqual(math.degrees(q[2]), 67.9, delta=1.0)

    def test_fk_ik_round_trip(self):
        G = self.G; rnd = random.Random(1); n = 0
        while n < 2000:
            q = (rnd.uniform(-0.9, 0.9), rnd.uniform(-1.6, 1.5), rnd.uniform(0.0, 2.0))
            foot = G.fk_leg(q)["foot"]
            try:
                q2 = G.ik_leg(foot, check_limits=False)
            except IKError:
                continue
            f2 = G.fk_leg(q2)["foot"]
            for a, b in zip(foot, f2): self.assertAlmostEqual(a, b, delta=1e-6)
            n += 1

    @unittest.skipIf(np is None, "numpy not installed")
    def test_matches_old_interbotix_ik_for_every_leg(self):
        G = self.G; rnd = random.Random(2); n = 0
        while n < 3000:
            leg = rnd.choice(G.leg_order)
            home = G.home_foot(leg)
            p = (home[0] + rnd.uniform(-70, 70), home[1] + rnd.uniform(-70, 70), rnd.uniform(0, 30))
            H = rnd.uniform(60, 105)
            # new code: footprint frame -> body frame (body is H above the floor) -> leg frame
            pb = BodyPose(z=H).foot_f_to_body(p)
            try:
                new = G.ik_leg(G.body_to_leg(leg, pb), check_limits=False)
            except IKError:
                continue
            old = old_ik([p[0] / 1000.0, p[1] / 1000.0, p[2] / 1000.0], leg, G, H / 1000.0)
            for a, b in zip(new, old): self.assertAlmostEqual(a, b, delta=1e-9)
            n += 1

    def test_unreachable_targets_raise_explicit_errors(self):
        G = self.G
        with self.assertRaises(IKError) as c: G.ik_leg((400, 0, -80))
        self.assertEqual(c.exception.kind, "far")
        with self.assertRaises(IKError) as c: G.ik_leg((G.coxa + 5, 0, 0))
        self.assertEqual(c.exception.kind, "near")
        with self.assertRaises(IKError) as c: G.ik_leg((100, 150, -83))     # 56 deg round the hip: beyond the 55 deg coxa limit
        self.assertEqual(c.exception.kind, "limit"); self.assertEqual(c.exception.joint, "coxa")
        with self.assertRaises(IKError) as c: G.ik_leg((-100, 0, -83))      # behind the hip
        self.assertEqual(c.exception.kind, "limit")

    def test_limit_check_covers_all_joints(self):
        G = self.G
        self.assertIsNone(G.limit_violation((0, 0, 0)))
        self.assertEqual(G.limit_violation((math.radians(60), 0, 0))[0], 0)
        self.assertEqual(G.limit_violation((0, math.radians(-100), 0))[0], 1)
        self.assertEqual(G.limit_violation((0, 0, math.radians(130)))[0], 2)

    def test_frames_are_inverse(self):
        G = self.G; rnd = random.Random(3)
        for leg in G.leg_order:
            p = (rnd.uniform(-300, 300), rnd.uniform(-300, 300), rnd.uniform(-100, 100))
            b = G.leg_to_body(leg, G.body_to_leg(leg, p))
            for a, c in zip(p, b): self.assertAlmostEqual(a, c, places=9)
        pose = BodyPose(5, -7, 80, 0.1, -0.2, 0.3)
        p = (10.0, 20.0, 30.0)
        q = pose.body_to_f(pose.foot_f_to_body(p))
        for a, c in zip(p, q): self.assertAlmostEqual(a, c, places=9)

    def test_home_feet_are_symmetric_and_on_the_floor(self):
        G = self.G
        for n in G.leg_order:
            self.assertEqual(G.home_foot(n)[2], 0.0)
        for l, r in (("left_front", "right_front"), ("left_middle", "right_middle"), ("left_back", "right_back")):
            a, b = G.home_foot(l), G.home_foot(r)
            self.assertAlmostEqual(a[0], b[0], places=9); self.assertAlmostEqual(a[1], -b[1], places=9)

    def test_home_pose_inside_all_limits_with_margin(self):
        G = self.G
        for leg in G.leg_order:
            h = G.home_foot(leg)
            q = G.ik_leg(G.body_to_leg(leg, BodyPose(z=G.home_height).foot_f_to_body(h)))
            for i in range(3):
                lo, hi = G.limits[i]
                self.assertGreater(q[i] - lo, math.radians(15)); self.assertGreater(hi - q[i], math.radians(15))

if __name__ == "__main__":
    unittest.main()
