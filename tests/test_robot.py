import copy, math, random, unittest
from common import CFG
from pxhex.kinematics import Geometry, IKError, BodyPose
from pxhex.drivers import SimDriver, Driver
from pxhex.robot import Robot, CommandError

DT = 0.02

def new_robot(start=None, cfg=None):
    cfg = cfg or CFG
    geo = Geometry(cfg)
    drv = SimDriver(geo, cfg["sim"]["servo_lag_s"], start=start)
    r = Robot(cfg, drv)
    r.start()
    return r, drv, geo

def run(r, secs, cmd=None, every=0.1):
    """Step the robot for `secs`; if cmd is given keep sending it (like a UI would)."""
    n = int(round(secs / DT)); nxt = 0.0
    for i in range(n):
        if cmd is not None and r.t >= nxt:
            r.cmd_move(*cmd); nxt = r.t + every
        r.step(DT)

def stand_up(r):
    r.cmd_stand(); run(r, 14.0)                      # rise, re-plant and equalise the femur currents
    assert r.state == "STANDING" and r.settle is None and r.autotrim is None, (r.state, r.settle, r.autotrim)

def joints_close(a, b, tol_deg, geo):
    return max(abs(x - y) for n in geo.leg_order for x, y in zip(a[n], b[n])) < math.radians(tol_deg)

class BootAndStandTest(unittest.TestCase):
    def test_nothing_moves_or_is_written_at_boot(self):
        r, d, g = new_robot()
        run(r, 10.0)
        self.assertEqual(r.state, "SLEEP"); self.assertFalse(d.torque); self.assertEqual(d.writes, 0)
        self.assertFalse(r.snapshot()["torque"])

    def test_commands_other_than_stand_are_refused_while_asleep(self):
        r, d, g = new_robot()
        with self.assertRaises(CommandError): r.cmd_move(1, 0, 0)
        with self.assertRaises(CommandError): r.cmd_pose({"height": 90})
        r.cmd_sit()       # already sitting: harmless
        self.assertEqual(r.state, "SLEEP"); self.assertEqual(d.writes, 0)

    def test_stand_reaches_home_pose(self):
        r, d, g = new_robot(); stand_up(r)
        home = r._home_joints(BodyPose(z=g.home_height))
        run(r, 1.0)
        self.assertTrue(joints_close(r.q_meas, home, 0.5, g))
        self.assertTrue(d.torque)

    def test_rising_is_smooth_and_slow(self):
        r, d, g = new_robot(); r.cmd_stand(); prev = dict(r.q_cmd); worst = 0.0; steps = 0
        while r.state == "RISING" and steps < 2000:
            r.step(DT); steps += 1
            for n in g.leg_order:
                for a, b in zip(prev[n], r.q_cmd[n]): worst = max(worst, abs(a - b) / DT)
            prev = dict(r.q_cmd)
        self.assertEqual(r.state, "STANDING")
        # smoothstep peaks at 1.5x the mean speed; the mean is the configured rise speed
        self.assertLess(math.degrees(worst), CFG["safety"]["rise_speed_dps"] * 1.6 + 1)
        self.assertGreater(steps * DT, CFG["safety"]["rise_min_s"] - 0.05)

    def test_stand_starts_from_the_measured_pose_without_a_snap(self):
        rnd = random.Random(7)
        for k in range(20):
            q0 = (rnd.uniform(-0.5, 0.5), rnd.uniform(-1.2, 0.8), rnd.uniform(0.2, 1.8))   # legs limp in some odd pose
            r, d, g = new_robot(start=q0)
            r.cmd_stand()
            first = dict(r.q_cmd)
            self.assertTrue(joints_close(first, dict((n, q0) for n in g.leg_order), 1e-6, g), "goal must equal present on torque-on")
            r.step(DT)
            self.assertTrue(joints_close(r.q_cmd, first, 1.0, g), "first command must stay within 1 deg of where the legs are")
            run(r, 9.0); self.assertEqual(r.state, "STANDING")

class WalkingTest(unittest.TestCase):
    def test_walk_and_watchdog_stop(self):
        r, d, g = new_robot(); stand_up(r)
        run(r, 3.0, cmd=(1, 0, 0))
        s = r.snapshot(); self.assertEqual(s["state"], "WALKING"); self.assertGreater(s["stride"][0], 50)
        # stop sending: the watchdog must bring it to a standstill on its own
        run(r, 0.45); self.assertEqual(r.snapshot()["state"], "WALKING")      # not yet (0.5 s)
        run(r, 3.0)
        s = r.snapshot(); self.assertEqual(s["state"], "STANDING"); self.assertEqual(s["stride"], [0.0, 0.0])

    def test_stopped_robot_returns_to_exact_home_stance(self):
        r, d, g = new_robot(); stand_up(r)
        run(r, 4.0, cmd=(0.6, 0.4, 0.5)); run(r, 4.0)
        home = r._home_joints(r.pose)
        self.assertTrue(joints_close(r.q_cmd, home, 0.01, g))

    def test_ik_failure_holds_instead_of_snapping_home(self):
        """The old software reset to the home pose on any IK failure. Here: hold, shrink the stride, never jump."""
        cfg = copy.deepcopy(CFG); cfg["gait"]["max_stride_mm"] = 400.0       # absurd stride, certain to leave the workspace
        r, d, g = new_robot(cfg=cfg); stand_up(r)
        step_lim = math.radians(cfg["safety"]["max_joint_speed_dps"]) * DT * 1.001
        prev = dict(r.q_cmd); saw_warning = False; nxt = 0.0
        for i in range(int(20 / DT)):
            if r.t >= nxt: r.cmd_move(1, 0, 0); nxt = r.t + 0.1
            r.step(DT)
            for n in g.leg_order:
                for a, b in zip(prev[n], r.q_cmd[n]): self.assertLessEqual(abs(a - b), step_lim, "joint jumped at t=%.2f" % r.t)
                self.assertIsNone(g.limit_violation(r.q_cmd[n]), "commanded joints outside limits")
            prev = dict(r.q_cmd)
            if r.snapshot()["warnings"]: saw_warning = True
        self.assertTrue(saw_warning, "the operator must be told the reach limiter is working")
        self.assertEqual(r.state, "STANDING")
        self.assertLess(r.gait.limit, 0.9)          # it found a stride that fits and settled there

    def test_pose_commands(self):
        r, d, g = new_robot(); stand_up(r)
        r.cmd_pose({"height": 95, "roll": 5, "pitch": -4, "yaw": 8}); run(r, 3.0)
        b = r.snapshot()["body"]
        self.assertAlmostEqual(b["z"], 95.0, delta=0.2); self.assertAlmostEqual(b["roll"], 5.0, delta=0.05)
        self.assertAlmostEqual(b["pitch"], -4.0, delta=0.05); self.assertAlmostEqual(b["yaw"], 8.0, delta=0.05)
        r.cmd_pose({"height": 83, "roll": 0, "pitch": 0, "yaw": 0}); run(r, 3.0)
        self.assertTrue(joints_close(r.q_cmd, r._home_joints(BodyPose(z=83)), 0.05, g))

    def test_unreachable_pose_is_refused_and_nothing_changes(self):
        r, d, g = new_robot(); stand_up(r)
        before = r.pose_target.copy(); refused = None
        for h in (50, 110):
            for ro in (15, -15):
                for pi in (15, -15):
                    for sx in (40, -40):
                        try:
                            r._home_joints(BodyPose(x=sx, z=h, roll=math.radians(ro), pitch=math.radians(pi)))
                        except CommandError:
                            refused = dict(height=h, roll=ro, pitch=pi, shift_x=sx)
        self.assertIsNotNone(refused, "test needs at least one unreachable pose in the allowed ranges")
        with self.assertRaises(CommandError): r.cmd_pose(refused)
        self.assertEqual((r.pose_target.z, r.pose_target.roll, r.pose_target.pitch, r.pose_target.x),
                         (before.z, before.roll, before.pitch, before.x))

    def test_gait_cannot_change_while_walking(self):
        r, d, g = new_robot(); stand_up(r)
        r.cmd_gait("ripple")
        run(r, 2.0, cmd=(1, 0, 0))
        with self.assertRaises(CommandError): r.cmd_gait("tripod")
        run(r, 3.0); r.cmd_gait("tripod")

class GroundMotionTest(unittest.TestCase):
    """The 3D view slides its ground grid by the measured ground speed and turn rate, so the status must report them with the right signs."""
    def walk(self, cmd, seconds=8):
        r = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r.start(); r.command({"type": "stand"})
        for _ in range(900): r.step(0.02)
        for i in range(int(seconds / 0.02)):
            if i % 25 == 0: r.command({"type": "move", "x": cmd[0], "y": cmd[1], "w": cmd[2]})
            r.step(0.02)
        return r.snapshot()["speed"]

    def test_forward_left_and_turn_have_the_right_signs(self):
        f = self.walk((1, 0, 0)); self.assertGreater(f["vx"], 100); self.assertLess(abs(f["vy"]), 5); self.assertLess(abs(f["wz_dps"]), 3)
        l = self.walk((0, 1, 0)); self.assertGreater(l["vy"], 100); self.assertLess(abs(l["vx"]), 5)
        ccw = self.walk((0, 0, 1)); self.assertGreater(ccw["wz_dps"], 20)
        cw = self.walk((0, 0, -1)); self.assertLess(cw["wz_dps"], -20)

    def test_standing_still_reports_zero(self):
        s = self.walk((0, 0, 0), 2)
        self.assertLess(s["mm_s"], 1.0); self.assertLess(abs(s["wz_dps"]), 0.5)


class SafetyTest(unittest.TestCase):
    def test_estop_then_clear_then_restand(self):
        r, d, g = new_robot(); stand_up(r); run(r, 2.0, cmd=(1, 0, 0))
        r.command({"type": "estop"})
        s = r.snapshot(); self.assertEqual(s["state"], "FAULT"); self.assertFalse(d.torque); self.assertFalse(s["torque"])
        writes = d.writes; run(r, 2.0); self.assertEqual(d.writes, writes, "nothing may be written while faulted")
        for bad in (lambda: r.cmd_move(1, 0, 0), r.cmd_stand, r.cmd_sit):
            with self.assertRaises(CommandError): bad()
        r.cmd_clear(); self.assertEqual(r.state, "SLEEP"); self.assertFalse(d.torque)
        r.cmd_stand(); run(r, 9.0); self.assertEqual(r.state, "STANDING")

    def test_sit_while_walking_stops_first(self):
        r, d, g = new_robot(); stand_up(r)
        run(r, 3.0, cmd=(0.8, 0, 0.3)); r.cmd_sit()
        seen = []
        for i in range(int(12 / DT)):
            r.step(DT); seen.append(r.snapshot()["state"])
        self.assertEqual(r.state, "SLEEP")
        self.assertIn("SITTING", seen)
        self.assertTrue(joints_close(r.q_meas, dict((n, g.sleep) for n in g.leg_order), 0.5, g))
        self.assertTrue(d.torque, "holds the folded pose with torque on, like the old software")

    def test_a_new_drive_command_cancels_a_pending_sit(self):
        r, d, g = new_robot(); stand_up(r); run(r, 2.0, cmd=(1, 0, 0))
        r.cmd_sit(); r.cmd_move(1, 0, 0); run(r, 1.0, cmd=(1, 0, 0))
        self.assertFalse(r.sit_pending); self.assertEqual(r.state, "STANDING")

    def test_driver_failure_becomes_a_fault(self):
        class Boom(SimDriver):
            def write_joints(self, q):
                if self.writes > 50: raise IOError("bus error")
                SimDriver.write_joints(self, q)
        geo = Geometry(CFG); r = Robot(CFG, Boom(geo, 0.08)); r.start(); r.cmd_stand(); run(r, 3.0)
        self.assertEqual(r.state, "FAULT"); self.assertIn("bus error", r.fault)

    def test_driver_that_refuses_torque_leaves_robot_asleep(self):
        class NoTorque(SimDriver):
            def enable_torque(self): raise IOError("no power")
        geo = Geometry(CFG); r = Robot(CFG, NoTorque(geo, 0.08)); r.start()
        with self.assertRaises(CommandError): r.cmd_stand()
        self.assertEqual(r.state, "FAULT")

    def test_malformed_commands_are_rejected(self):
        r, d, g = new_robot(); stand_up(r)
        for msg in ({"type": "move", "x": float("nan"), "y": 0, "w": 0}, {"type": "move", "x": "1", "y": 0, "w": 0},
                    {"type": "move", "x": 0, "y": 0}, {"type": "move", "x": True, "y": 0, "w": 0},
                    {"type": "pose", "height": float("inf")}, {"type": "pose", "roll": "a"}, {"type": "speed", "value": None},
                    {"type": "gait", "name": "gallop"}, {"type": "fly"}, {}):
            with self.assertRaises(CommandError, msg=str(msg)): r.command(msg)

    def test_out_of_range_values_are_clamped(self):
        r, d, g = new_robot(); stand_up(r)
        r.cmd_move(50, -50, 9); self.assertEqual(r.cmd, (1.0, -1.0, 1.0))
        r.cmd_speed(9); self.assertEqual(r.gait.speed, 5.0); r.cmd_speed(-3); self.assertEqual(r.gait.speed, 0.2)
        r.cmd_pose({"height": 9999, "roll": 99}); self.assertEqual(r.pose_target.z, g.height_range[1])
        self.assertAlmostEqual(r.pose_target.roll, math.radians(15))

    def test_long_stall_is_not_executed_as_one_huge_step(self):
        r, d, g = new_robot(); stand_up(r); r.cmd_move(1, 0, 0)
        before = dict(r.q_cmd); r.step(5.0)       # e.g. the process was suspended for 5 s
        self.assertTrue(joints_close(r.q_cmd, before, 6.5, g))
        self.assertEqual(r.stats["overruns"], 1)

class RandomRunTest(unittest.TestCase):
    """Fuzz: random commands for ten simulated minutes. Safety invariants must hold on EVERY tick."""
    def test_invariants_under_random_operation(self):
        rnd = random.Random(11); r, d, g = new_robot()
        step_lim = math.radians(CFG["safety"]["max_joint_speed_dps"]) * DT * 1.001
        rise_lim = math.radians(CFG["safety"]["max_joint_speed_dps"]) * DT * 1.001      # the stand-up stages are quick; the joint speed limit still applies
        prev = dict(r.q_cmd); cmd = (0, 0, 0); stats = {"WALKING": 0, "STANDING": 0, "SLEEP": 0, "RISING": 0, "SITTING": 0, "FAULT": 0}
        for i in range(int(1200 / DT)):
            if i % 25 == 0:
                op = rnd.random()
                try:
                    if op < 0.40: cmd = (rnd.uniform(-1, 1), rnd.uniform(-1, 1), rnd.uniform(-1, 1))
                    elif op < 0.50: cmd = (0, 0, 0)
                    elif op < 0.56: r.cmd_stand()
                    elif op < 0.58: r.cmd_sit()
                    elif op < 0.585: r.command({"type": "estop"})
                    elif op < 0.62: r.cmd_clear()
                    elif op < 0.70: r.cmd_pose({"height": rnd.uniform(55, 108), "roll": rnd.uniform(-12, 12), "pitch": rnd.uniform(-12, 12),
                                                "yaw": rnd.uniform(-15, 15), "shift_x": rnd.uniform(-30, 30), "shift_y": rnd.uniform(-30, 30)})
                    elif op < 0.76: r.cmd_gait(rnd.choice(["tripod", "ripple", "wave"]))
                    elif op < 0.80: r.cmd_speed(rnd.uniform(0.2, 5.0))
                except CommandError:
                    pass
            if rnd.random() < 0.8:
                try: r.cmd_move(*cmd)
                except CommandError: pass
            r.step(DT)
            s = r.state
            snap = r.snapshot(); stats[snap["state"]] += 1
            if s in ("STANDING", "RISING", "SITTING"):
                # the very first tick of a sit-down still contains the last walking step (the gait finishes returning its feet first)
                lim = step_lim if (s == "STANDING" or (s == "SITTING" and r.tr and r.tr["t"] <= DT * 1.5)) else rise_lim
                for n in g.leg_order:
                    for a, b in zip(prev[n], r.q_cmd[n]):
                        self.assertLessEqual(abs(a - b), lim, "joint step at t=%.2f state %s" % (r.t, s))
                    self.assertIsNone(g.limit_violation(r.q_cmd[n]), "limits at t=%.2f" % r.t)
            if s == "FAULT":
                self.assertFalse(d.torque)
            prev = dict(r.q_cmd)
        for k in ("WALKING", "STANDING", "SLEEP", "RISING", "SITTING", "FAULT"):
            self.assertGreater(stats[k], 0, "fuzz run never visited %s" % k)
        print("\n  fuzz coverage (ticks):", stats)

if __name__ == "__main__":
    unittest.main()
