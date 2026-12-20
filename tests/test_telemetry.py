import unittest
from common import CFG
from pxhex.kinematics import Geometry
from pxhex.drivers import SimDriver
from pxhex.robot import Robot, CommandError

def run(robot, seconds, dt=0.02):
    for _ in range(int(seconds / dt)): robot.step(dt)

def make(**kw):
    r = Robot(CFG, SimDriver(Geometry(CFG), 0.08, **kw)); r.start(); return r

class Telemetry(unittest.TestCase):
    def test_supply_readout_and_current_follow_activity(self):
        r = make(); s = r.snapshot()["driver"]
        self.assertEqual(s["voltage_v"], 11.9); self.assertEqual(s["current_a"], 0.0)        # torque off: no current
        r.command({"type": "stand"}); run(r, 8)
        idle = r.snapshot()["driver"]
        self.assertGreater(idle["current_a"], 1.0); self.assertLess(idle["current_a"], 6.0)
        self.assertLess(idle["voltage_v"], 11.9)                                              # sags under load
        r.command({"type": "speed", "value": 1.0})
        r.command({"type": "move", "x": 1.0, "y": 0.0, "w": 0.0})
        peak = 0.0
        for _ in range(250):
            r.command({"type": "move", "x": 1.0, "y": 0.0, "w": 0.0}); r.step(0.02); peak = max(peak, r.snapshot()["driver"]["current_a"])
        self.assertGreater(peak, idle["current_a"])                                           # walking draws more than standing
        d = r.snapshot()["driver"]
        self.assertGreaterEqual(d["current_peak_a"], peak - 1e-6); self.assertLessEqual(d["voltage_min_v"], d["voltage_v"])
        self.assertEqual(r.snapshot()["warnings"], [])                                        # normal numbers: no warning

    def test_low_and_high_voltage_and_current_warnings(self):
        r = make(supply_v=9.0); r.command({"type": "stand"}); run(r, 3)
        self.assertTrue(any("LOW" in w for w in r.snapshot()["warnings"]))
        r = make(supply_v=13.5); r.command({"type": "stand"}); run(r, 3)
        self.assertTrue(any("HIGH" in w for w in r.snapshot()["warnings"]))
        r = make(); r.i_warn = 0.5; r.command({"type": "stand"}); run(r, 3)
        self.assertTrue(any("current" in w for w in r.snapshot()["warnings"]))

    def test_driver_without_telemetry_is_fine(self):
        r = make(); r.driver.health = lambda: {"torque": False}
        s = r.snapshot(); self.assertEqual(s["warnings"], [])

if __name__ == "__main__": unittest.main()


class ShutdownCommandTest(unittest.TestCase):
    def test_shutdown_needs_a_callback_and_confirmation(self):
        r = make()
        with self.assertRaises(CommandError): r.command({"type": "shutdown", "confirm": True})      # not wired up (not run.py)
        calls = []
        r.shutdown_cb = lambda: calls.append(1)
        with self.assertRaises(CommandError): r.command({"type": "shutdown"})                        # no confirmation
        self.assertEqual(calls, [])
        self.assertEqual(r.command({"type": "shutdown", "confirm": True}), "shutting down")
        self.assertEqual(calls, [1])

    def test_a_refusing_callback_leaves_the_robot_alone(self):
        r = make()
        def refuse(): raise CommandError("sudo rule missing")
        r.shutdown_cb = refuse
        with self.assertRaises(CommandError): r.command({"type": "shutdown", "confirm": True})


class BeepTest(unittest.TestCase):
    def test_wav_is_valid_and_a_missing_speaker_is_harmless(self):
        import os, tempfile, wave
        from pxhex.beep import make_wav, PATTERNS, Beeper
        p = os.path.join(tempfile.mkdtemp(), "b.wav")
        for name, pat in PATTERNS.items():
            make_wav(p, pat)
            with wave.open(p) as w:
                self.assertEqual(w.getframerate(), 22050)
                self.assertAlmostEqual(w.getnframes() / 22050.0, sum(s for _, s in pat), delta=0.02)
        b = Beeper({"beep": {"device": "nonexistent:CARD=none"}})
        b.play("ready", wait=True); b.play("bye", wait=True)                                          # must not raise
        self.assertFalse(Beeper({"beep": {"enabled": False}}).play("ready"))
