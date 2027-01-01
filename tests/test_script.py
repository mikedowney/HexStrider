import glob, os, tempfile, time, unittest
from common import CFG, ROOT
from test_robot import new_robot, run, stand_up, joints_close, DT
from test_curl import D, R, pose, until
from test_stand_detect import FakeImu, STAND, rig
from test_hardware import make_driver
from pxhex.kinematics import Geometry
from pxhex.robot import CommandError, Robot
from pxhex.script import ScriptStore, Parser, Track, JOINTS

def play(r, text, secs=200, each=None):
    """Run a script to its end. Returns (seconds, fastest commanded joint in deg/s)."""
    r.script.start("test", text); n = 0; fast = 0.0; prev = dict(r.q_cmd)
    while r.script.running and n * DT < secs:
        r.script.alive(); r.step(DT); n += 1
        if r.script.job is not None: time.sleep(0.001)
        if each: each(n * DT)
        fast = max([fast] + [abs(a - b) / DT for k in prev for a, b in zip(prev[k], r.q_cmd[k])]); prev = dict(r.q_cmd)
    return n * DT, D(fast)

def log(r): return [x[1] for x in r.script.log]

class ParserTest(unittest.TestCase):
    def setUp(self): self.p = new_robot()[0].script.parser()
    def errs(self, text): return self.p.parse(text)[1]

    def test_mistakes_are_found_with_their_line(self):
        for text, line, part in (("stand\nfly", 2, "unknown command fly"), ("leg RF femur -95", 1, "outside"), ("leg XX femur 0", 1, "unknown leg"), ("leg RF", 1, "which joint"),
                ("foot RF up 200", 1, "outside"), ("body roll 40", 1, "outside"), ("body wobble 4", 1, "cannot read"), ("height 200", 1, "outside"), ("repeat 3\nstand", 1, "no end"),
                ("stand\nend", 2, "without a block"), ("else", 1, "without"), ("if volts = 3\nsit\nend", 1, "=="), ("wait", 1, "missing"), ("wait 1 2", 1, "cannot read"),
                ("body yaw q", 1, "unknown name q"), ("body yaw t", 1, "during"), ("set volts = 3", 1, "word of the language"), ("set a b", 1, "write it as"), ("during 2\nsit\nend", 2, "inside during"),
                ("during 2\nwait 1\nend", 2, "inside during"), ("together\nstand\nend", 2, "inside together"), ("walk", 1, "which way"), ("walk forward 1 backward 1", 1, "opposite"), ("walk forward 3", 1, "outside"),
                ("gait moon", 1, "unknown gait"), ("dance polka", 1, "unknown dance"), ("record", 1, "write it as"), ('record start "../x"', 1, "recording name"), ("do hop", 1, "no define hop"),
                ("define hop a\nstand\nend\ndo hop", 4, "needs 1"), ("camera size huge", 1, "cannot be"), ("say", 1, "say what"), ('say "a', 1, "closing"), ("stand now", 1, "nothing may follow"),
                ("say (1", 1, "cannot read"), ("body yaw (1", 1, "brackets"), ("say 1/0", 1, "division"), ("say foo(1)", 1, "unknown function"), ("say ma(RF)", 1, "one leg and one joint"), ("say ma(all, femur)", 1, "one leg"), ("", 1, "empty"),
                ("leg RF femur 1 femur 2", 1, "twice"), ("while 1\nrepeat 2\nend", 1, "no end"), ("speed 9", 1, "outside"), ("foot 7 up 3", 1, "leg"), ("tempo 3", 1, "outside")):
            e = self.errs(text); self.assertTrue(e and e[0][0] == line and part in e[0][1], (text, e))

    def test_values_are_no_way_into_python(self):
        for v in ("__import__('os')", "().__class__", "[1][0]", "volts.real", "lambda: 1", "'a'*9", "(1).bit_length()", "f'{1}'", "1 if 2 else 3", "open(1)", "{1}", "a := 3", "9**9**9", "10**400", "1e999", "0x" + "f" * 400, "1;2", "-" * 3000 + "1"):
            self.assertTrue(self.errs("say " + v), v)

    def test_words_spacing_and_case(self):
        for t in ("STAND", "Leg rf, LF Femur -70 Tibia -5 Over 1", "body yaw 3 * (2 + 1) roll -4 over .5", "foot 1 + 1 up 3", "foot RF up max(3, 5) over (1 + 1)", "set a = 2\nset A = a + 1\nsay a > 1 AND NOT a == 5",
                  "wait until volts > max(1, 2) max 10", 'say "a # b, c", 1 # note', "\ufeffstand".replace("\ufeff", ""), "stand\r\nsit\r\n", "\tstand", "say \u201chi\u201d", "leg RF femur \u221270", "leg left_front coxa 3",
                  "if volts > 1\nelse if amps > 2\nsit\nelse\nsit\nend", "repeat forever\nbreak\nend", "define f a, b\nsay a + b\nend\ndo f 1, 2", "turn -0.5 for 2", "dance for 3", "camera awb daylight\ncamera autofocus on\ncamera shutter 125\ncamera flip"):
            self.assertEqual(self.errs(t), [], t)

    def test_garbage_never_crashes_the_parser(self):
        import random
        rnd = random.Random(4); words = "leg foot body RF all femur up over 3 -7 ( ) , \" = if else end repeat during together define do t max until wait set x as 5*3 # sin(".split()
        for _ in range(3000):
            self.p.parse("\n".join(" ".join(rnd.choice(words) for _ in range(rnd.randint(1, 7))) for _ in range(rnd.randint(1, 9))))
        self.assertTrue(self.errs("repeat 2\n" * 3000)); self.assertTrue(self.errs("a" * 300000)); self.assertTrue(self.errs("say " + "(" * 900 + "1" + ")" * 900) or True)

class RunTest(unittest.TestCase):
    def test_everything_a_button_does(self):
        r, d, g = new_robot(); r.imu = FakeImu(); seen = []; r.script.hooks = {"camera": seen.append, "imu": seen.append}
        with tempfile.TemporaryDirectory() as tmp:
            r.record_path = os.path.join(tmp, "walk_record.csv")
            secs, fast = play(r, """
record start "my test"
stand
gait ripple
speed 1.5
tempo 1.4
body height 80 roll 5 pitch -4 yaw 6 x 5 y -5 over 0.4
level
autotrim
cleartrim
wave
twist for 3
gait tripod
walk forward 0.6 left 0.2 turn 0.1 for 2
stop
camera ev 1
camera flip
imu zero
battery reset
lowvoltage clear
show robot off
show horizon on
sit
sky
service
curl
stand
sit
record stop
""")
            self.assertEqual((r.script.state, r.script.error), ("done", None), r.script.log); self.assertEqual(r.state, "SLEEP"); self.assertEqual(r.gait.name, "tripod"); self.assertEqual(r.gait.speed, 1.5)
            self.assertEqual(seen, [{"type": "cam_set", "values": {"ev": 1}}, {"type": "cam_flip"}, {"type": "imu_zero"}]); self.assertEqual(r.script.status()["ui"], {"robot": False, "horizon": True, "n": 2})
            
            with open(os.path.join(tmp, "my_test.csv")) as f: rows = f.read().split("\n")
            self.assertTrue(rows[0].endswith(",script_line")); self.assertGreater(len(rows), 2000); self.assertIn("my_test.csv", " ".join(log(r)))
            lines = [int(x.rsplit(",", 1)[1]) for x in rows[1:-1]]; self.assertEqual(lines, sorted(lines)); self.assertEqual(len(rows[0].split(",")), len(rows[5].split(",")))

    def test_moves_take_their_time_and_arrive(self):
        r, d, g = new_robot(); stand_up(r); r.record = None
        for text, secs in (("leg RF femur -70 tibia -5 over 0.8", 0.8), ("foot LF x 10 up 30 over 0.6", 0.6), ("body yaw 8 over 1", 1.0), ("leg RF femur -60\nleg RF coxa 10 over 0.7", 1.2), ("together\nleg RF femur -70 over 0.4\nfoot LB up 20 over 0.9\nbody roll 3 over 0.2\nend", 0.9), ("wait 1.5", 1.5)):
            t = []; r.script.start("x", text + "\nset done_at = time"); 
            while "done_at" not in r.script.vars: r.step(DT)
            self.assertAlmostEqual(r.script.vars["done_at"], secs, delta=0.15, msg=text)
            while r.script.running: r.step(DT)
        self.assertFalse(r.script.layered); run(r, 0.5); self.assertTrue(joints_close(r.q_cmd, r._home_joints(r.pose), 0.05, g))

    def test_positions_are_what_was_asked(self):
        r, d, g = new_robot(); stand_up(r); got = {}
        def look(t):
            if r.script.vars.get("look"): got.setdefault(r.script.vars["look"], dict(r.q_cmd))
        play(r, "leg RF coxa 12 femur -70 tibia -5\nset look = 1\nwait 0.1\nhome\nfoot LM x 10 y 5 up 30\nset look = 2\nwait 0.1\nbody height 80 yaw 7\nset look = 3\nwait 0.1", each=look)
        self.assertEqual([round(D(v), 1) for v in got[1.0]["right_front"]], [12.0, -70.0, -5.0])
        p = r.pose.copy(); p.z, p.yaw = g.home_height, 0.0
        f = p.body_to_f(g.leg_to_body("left_middle", g.fk_leg(got[2.0]["left_middle"])["foot"])); h = g.home_foot("left_middle")
        for a, b in zip(f, (h[0] + 10, h[1] + 5, h[2] + 30)): self.assertAlmostEqual(a, b, delta=0.1)
        self.assertAlmostEqual(D(r.pose.yaw), 7.0, delta=0.01); self.assertAlmostEqual(r.pose.z, 80.0, delta=0.01)          # the body stays where the script put it

    def test_joints_from_sitting_and_leaving_with_every_button(self):
        for leave, end in (("sit", "SLEEP"), ("stand", "STANDING"), ("sky", "SKY"), ("curl", "CURLED"), ("service", "SERVICE")):
            for how in ("button", "script"):
                r, d, g = new_robot(); text = "leg all femur -40 tibia 40 over 1\nleg LF,RF coxa 15 femur 10"
                secs, fast = play(r, text + ("\n" + leave if how == "script" else "")); self.assertIsNone(r.script.error); self.assertLess(fast, 260.0)
                if how == "button":
                    self.assertEqual(r.state, "SCRIPTED"); run(r, 1.0); self.assertEqual([round(D(v)) for v in r.q_meas["left_front"]], [15, 10, 40]); r.command({"type": leave}); self.assertTrue(until(r, end, 30))
                self.assertEqual(r.state, end, (leave, how)); run(r, 1.0); self.assertEqual(r.state, end); self.assertFalse(r.script.joint)

    def test_during_follows_a_formula(self):
        r, d, g = new_robot(); stand_up(r); ys = []
        secs, fast = play(r, "during 4\nbody yaw 9*sin(360*t)*ramp(t,4)\nfoot tripod1 up 20*max(0,sin(360*t))*ramp(t,4)\nend", each=lambda t: ys.append(D(r.pose.yaw)))
        self.assertAlmostEqual(max(ys), 9.0, delta=0.3); self.assertAlmostEqual(min(ys), -9.0, delta=0.3); self.assertAlmostEqual(secs, 4.0, delta=0.2); self.assertIsNone(r.script.error); self.assertAlmostEqual(D(r.pose.yaw), 0.0, delta=0.01)

    def test_language(self):
        r, d, g = new_robot()
        play(r, """
set n = 0
repeat 5 as i
  if i == 4
    break
  end
  set n = n + i
end
say "n", n
while n > 3
  set n = n - 2
end
say n
define add a b
  set c = a + b
  if a > 2
    do add a - 1, b
  end
end
do add 5, 10
say c, round(2.5), clamp(9, 0, 3), anglediff(-170, 170), min(4, 2)
if n > 5
  say "a"
else if n > 1
  say "b"
else
  say "c"
end
wait until n > 5 max 0.3
say timed_out
exit
say "never"
""")
        self.assertEqual(log(r), ["n 6", "2", "12 3 3 20 2", "b", "1"]); self.assertEqual(r.script.state, "done")

    def test_sensors(self):
        r, d, g = rig(STAND); r.imu.heading = 42.0; r.imu.roll = 1.5
        play(r, "say heading, tilt_roll, on_stand, on_floor, standing, walking, height_now\nsay ma(LF, femur), load(LF, femur), temp(RB, tibia) > 0, volts > 5, battery >= 0, amps >= 0, temperature > 0\nwait until heading > 100 max 5\nsay timed_out", each=lambda t: setattr(r.imu, "heading", 42.0 + 60 * t))
        self.assertEqual(log(r)[0], "43.2 1.5 1 0 1 0 95"); self.assertEqual(log(r)[1], "-43 -1.6 1 1 1 1 1"); self.assertEqual(log(r)[2], "0")
        r.imu.ok = False; play(r, "wait 0.1\nsay heading"); self.assertEqual((r.script.state, r.script.line), ("error", 2)); self.assertIn("IMU", r.script.error); self.assertEqual(r.state, "STANDING")

    def test_endless_loops_do_not_hold_up_the_robot(self):
        for text in ("repeat forever\nset a = 1\nend", "while 1\nend", "repeat forever\nend", "while 1\nrepeat 1000\nset a = sin(3)\nend\nend", "define f\ndo f\nend\ndo f"):
            r, d, g = new_robot(); stand_up(r); r.script.start("x", text); worst = 0.0
            for _ in range(60):
                t0 = time.perf_counter(); r.step(DT); worst = max(worst, time.perf_counter() - t0)
            self.assertLess(worst, 0.05, text); r.script.stop(); run(r, 0.2); self.assertFalse(r.script.running, text)

    def test_stopping_at_any_moment_brings_the_feet_home(self):
        text = "stand\nleg RF femur -70 tibia -5\nfoot LB up 30\nbody roll 8 over 1\nhome\nwalk forward 1 for 2\nhula for 5\nwave\nsit\nsky\nleg all femur -60\nstand"
        r, d, g = new_robot(); total, _ = play(r, text); self.assertEqual(r.script.state, "done", r.script.error)
        for i in range(40):
            r, d, g = new_robot(); r.script.start("x", text); run(r, total * (i + 0.5) / 40)
            r.command({"type": "script_stop"}); n = 0; prev = dict(r.q_cmd); fast = 0.0
            while r.script.running and n < 500:
                r.step(DT); n += 1; fast = max(fast, max(abs(a - b) / DT for k in prev for a, b in zip(prev[k], r.q_cmd[k]))); prev = dict(r.q_cmd)
            self.assertLess(n * DT, 6.5, i); self.assertEqual(r.script.state, "stopped"); self.assertFalse(r.script.layered and r.state == "STANDING"); self.assertLess(D(fast), 301.0)
            until(r, "none", 12.0); self.assertNotEqual(r.state, "FAULT")
            if r.state == "STANDING": self.assertTrue(joints_close(r.q_cmd, r._home_joints(r.pose), 0.1, g)); self.assertFalse(r.gait.moving); r.command({"type": "sit"}); self.assertTrue(until(r, "SLEEP", 20))

    def test_a_person_always_wins(self):
        r, d, g = new_robot(); stand_up(r); r.script.start("x", "leg RF femur -70\nrepeat forever\nwait 1\nend"); run(r, 1.0)
        r.command({"type": "move", "x": 0, "y": 0, "w": 0}); run(r, 0.1); self.assertTrue(r.script.running)
        for m in ({"type": "stand"}, {"type": "curl"}, {"type": "pose", "height": 80}, {"type": "wave"}, {"type": "gait", "name": "ripple"}): self.assertRaises(CommandError, r.command, m)
        self.assertRaises(CommandError, r.script.start, "y", "stand"); r.command({"type": "speed", "value": 1.0})
        r.command({"type": "sit"}); self.assertTrue(until(r, "SLEEP", 15)); self.assertEqual(r.script.state, "stopped")
        r, d, g = new_robot(); stand_up(r); r.script.start("x", "walk forward 1\nwait 60"); run(r, 2.0); self.assertTrue(r.gait.moving); r.command({"type": "move", "x": -0.5, "y": 0, "w": 0}); run(r, 5.0); self.assertEqual(r.script.state, "stopped"); self.assertIn("stick", r.script.error); self.assertFalse(r.gait.moving)
        r, d, g = new_robot(); stand_up(r); r.script.start("x", "leg RF femur -70\nwait 60"); run(r, 1.0); r.command({"type": "estop"}); self.assertFalse(d.torque); run(r, 0.1); self.assertEqual(r.script.state, "error"); self.assertFalse(r.script.layered); r.command({"type": "clear"}); r.command({"type": "stand"}); self.assertTrue(until(r, "STANDING", 20))

    def test_walking_goes_on_only_while_a_page_is_there(self):
        import pxhex.script as S
        r, d, g = new_robot(); stand_up(r); r.script.start("x", "walk forward 1\nwait 60"); run(r, 3.0); self.assertTrue(r.gait.moving)
        r.script.alive_at -= S.ALIVE_S + 1; run(r, 5.0); self.assertIn("went away", r.script.error); self.assertFalse(r.gait.moving); self.assertEqual(r.state, "STANDING")

    def test_locked_or_faulted_robot_does_not_start(self):
        r, d, g = new_robot(); r.set_lock(True); self.assertRaises(CommandError, r.script.start, "x", "stand"); r.set_lock(False)
        self.assertRaises(CommandError, r.script.start, "x", "stand\nfly"); r.command({"type": "estop"}); self.assertRaises(CommandError, r.script.start, "x", "stand")

    def test_errors_while_running(self):
        for text, line, part in (("stand\nset a = 200\nbody yaw a", 3, "outside"), ("foot RF up 5", 1, "stand first"), ("stand\nfoot RF x 60 y -60 over 1\nbody x -40 height 110 yaw 20", 2, "cannot be reached"), ("stand\nfoot RF up 20\nwalk forward 1", 3, "not at home"),
                                 ("stand\nleg RF femur -60\nfoot RF up 5", 3, "home first"), ("stand\nset z1 = 0\nsay 5 / z1", 3, "division"), ("set i = 9\nstand\nfoot i up 5", 3, "leg number"), ("camera flip", 1, "camera is off"),
                                 ("stand\nsky", 2, "sit down first"), ("stand\nduring 3\nbody x -40 height 110 yaw 20*sin(90*t)\nfoot RF x 60 y -60\nend", None, "reached")):
            r, d, g = new_robot(); play(r, text); self.assertEqual(r.script.state, "error", text); self.assertIn(part, r.script.error)
            if line: self.assertEqual(r.script.line, line, r.script.error)
            self.assertNotEqual(r.state, "FAULT"); run(r, 2.0); self.assertFalse(r.script.layered)
            if r.state == "STANDING": self.assertTrue(joints_close(r.q_cmd, r._home_joints(r.pose), 0.2, g), text)

    def test_a_blocked_leg_stops_the_script(self):
        r, d, g = new_robot(); stand_up(r); real = d.servo_data
        def fake():
            s = real()
            if r.script.joint: s["right_front"]["cur_ma"] = [0, 1900, 0]
            return s
        d.servo_data = fake; play(r, "leg RF femur -70 over 2"); self.assertIn("blocked", r.script.error); self.assertEqual(r.state, "STANDING")

    def test_random_scripts_never_break_a_limit(self):
        import random
        rnd = random.Random(11)
        for k in range(25):
            r, d, g = new_robot(); lim = r.script.limits; legs = ["LF", "LM", "LB", "RF", "RM", "RB", "all", "left", "tripod1", "2"]
            def v(a, b): return "%.1f" % rnd.uniform(a, b)
            def line(): return rnd.choice([lambda: "leg %s coxa %s femur %s tibia %s over %s" % (rnd.choice(legs), v(-40, 50), v(-86, 80), v(-44, 100), v(0, 1)), lambda: "foot %s x %s y %s up %s over %s" % (rnd.choice(legs), v(-60, 60), v(-60, 60), v(-20, 80), v(0, 1)),
                lambda: "body x %s y %s height %s roll %s pitch %s yaw %s over %s" % (v(-40, 40), v(-40, 40), v(50, 110), v(-15, 15), v(-15, 15), v(-20, 20), v(0, 1)), lambda: "home", lambda: "level", lambda: "stand", lambda: "sit", lambda: "walk forward %s turn %s for 1" % (v(-1, 1), v(-1, 1)), lambda: "wait 0.2", lambda: "tap for 2", lambda: "sky"])()
            r.script.start("fuzz", "\n".join(line() for _ in range(14))); n = 0
            while r.script.running and n < 6000:
                r.step(DT); n += 1; self.assertNotEqual(r.state, "FAULT", r.fault)
                for leg in g.leg_order:
                    for j in range(3):
                        lo, hi = lim(leg, j); self.assertTrue(lo - 0.01 <= D(r.q_cmd[leg][j]) <= hi + 0.01, (leg, j, D(r.q_cmd[leg][j])))
            self.assertFalse(r.script.running); run(r, 1.0)
            if r.state == "STANDING": self.assertTrue(joints_close(r.q_cmd, r._home_joints(r.pose), 0.3, g))

    def test_real_driver(self):
        d, sim, fc = make_driver(); r = Robot(CFG, d); r.start(); r.script.start("x", "leg all femur -40 tibia 118 over 1\nstand\nleg RF femur -70 tibia -5\nhome\nsit\ncurl"); n = 0
        while r.script.running and n < 3000: fc.advance(DT); r.step(DT); n += 1; self.assertNotEqual(r.state, "FAULT", r.fault)
        self.assertEqual((r.script.state, r.state), ("done", "CURLED"), r.script.error)

    def test_recording_saved_when_the_script_ends_or_the_limit_comes(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, d, g = new_robot(); r.record_path = os.path.join(tmp, "walk_record.csv"); play(r, "record start\nwait 1"); r.script.job.join(); self.assertTrue(os.path.exists(r.record_path)); self.assertIsNone(r.rec)
            r, d, g = new_robot(); r.record_path = os.path.join(tmp, "b.csv"); r.REC_MAX = 50; play(r, "record start\nwait 3\nrecord stop"); self.assertEqual(r.script.state, "done", r.script.error); self.assertTrue(os.path.exists(r.record_path))

    def test_a_recording_that_runs_already_goes_on(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, d, g = new_robot(); r.record_path = os.path.join(tmp, "walk_record.csv"); r.command({"type": "record", "on": True}); run(r, 0.5)
            play(r, 'record start "mine"\nwait 0.5\nrecord stop\nsay "on"'); self.assertEqual((r.script.state, r.script.error), ("done", None)); self.assertIsNotNone(r.rec); self.assertGreater(len(r.rec), 45)
            self.assertIn("running already", log(r)[0]); self.assertIn("goes on", log(r)[1]); self.assertEqual(log(r)[2], "on"); self.assertEqual(os.listdir(tmp), [])
            play(r, "record stop"); self.assertEqual(os.listdir(tmp), ["walk_record.csv"]); self.assertIsNone(r.rec)                 # without a start of its own it stops the one that runs
            play(r, 'record start "a b"\nwait 0.2\nrecord start "c"\nwait 0.2\nrecord stop\nrecord stop'); self.assertEqual(r.script.state, "done"); self.assertEqual(sorted(os.listdir(tmp)), ["a_b.csv", "walk_record.csv"]); self.assertIn("no recording", log(r)[-1])
            r.script.start("x", 'record start "late"\nwait 1'); run(r, 0.3); r.command({"type": "record", "on": False}); r.command({"type": "record", "on": True})      # stopped and started again on the page
            while r.script.running: r.step(DT)
            self.assertIsNotNone(r.rec); self.assertFalse(os.path.exists(os.path.join(tmp, "late.csv")))

class ExampleTest(unittest.TestCase):
    def test_every_example_runs(self):
        files = sorted(glob.glob(os.path.join(ROOT, "pxhex", "scripts", "*.txt"))); self.assertGreaterEqual(len(files), 6)
        for f in files:
            r, d, g = new_robot(); r.imu = FakeImu()
            with open(f) as h: text = h.read()
            with tempfile.TemporaryDirectory() as tmp:
                r.record_path = os.path.join(tmp, "w.csv")
                secs, fast = play(r, text, each=(lambda t: setattr(r.imu, "heading", (170 + 20 * max(0, t - 8) + 180) % 360 - 180)) if "heading" in f else None)
                if r.script.job: r.script.job.join()
            self.assertEqual(r.script.state, "done", (f, r.script.error)); self.assertLess(fast, 301.0)

class StoreTest(unittest.TestCase):
    def test_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            s = ScriptStore(os.path.join(tmp, "own"), os.path.join(tmp, "shared")); self.assertEqual([x for x in s.list()["scripts"] if x["where"] != "examples"], []); self.assertFalse(s.list()["shared"])
            os.mkdir(os.path.join(tmp, "shared")); 
            for n, b in (("shared/from pc.txt", b"\xef\xbb\xbfstand\r\n"), ("secret.txt", b"x")):
                with open(os.path.join(tmp, n), "wb") as f: f.write(b)
            self.assertEqual(s.save("my test.txt", "sit\n", False), "my test"); self.assertRaises(FileExistsError, s.save, "my test", "x", False); s.save("my test", "stand\n", True); self.assertEqual(s.read("pi", "my test"), "stand\n"); self.assertEqual(s.read("shared", "from pc"), "stand\r\n")
            self.assertEqual([(x["where"], x["name"]) for x in s.list()["scripts"]][:2], [("pi", "my test"), ("shared", "from pc")])
            for bad in ("../secret", "..", "", "a/b", "/etc/passwd", ".hidden", "a\0b", "x" * 80, "a..b"):
                for f in (lambda: s.read("pi", bad), lambda: s.save(bad, "x", True), lambda: s.delete(bad)): self.assertRaises((ValueError, OSError), f)
            self.assertRaises(ValueError, s.read, "nowhere", "x"); self.assertRaises(ValueError, s.save, "big", "x" * 300000, True); s.delete("my test"); self.assertRaises(OSError, s.read, "pi", "my test")

if __name__ == "__main__":
    unittest.main()
