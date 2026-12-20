import json, os, shutil, struct, tempfile, threading, time, unittest
from common import CFG
from pxhex.kinematics import Geometry
from pxhex.drivers import SimDriver
from pxhex.robot import Robot
from pxhex.gamepad import Gamepad, JS_EVENT, JS_AXIS, JS_BUTTON, JS_INIT

def ev(kind, num, value, init=False):
    return JS_EVENT.pack(0, value, kind | (JS_INIT if init else 0), num)

class PadTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.fifo = os.path.join(self.dir, "js0")
        os.mkfifo(self.fifo)
        self.map = os.path.join(self.dir, "map.json")
        self.robot = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); self.robot.start()
        self.stop = threading.Event()
        self.loop = threading.Thread(target=self.robot.run_loop, args=(self.stop,), daemon=True); self.loop.start()
        self.pad = None; self.w = None

    def tearDown(self):
        if self.pad: self.pad.stop()
        if self.w is not None:
            try: os.close(self.w)
            except OSError: pass
        self.stop.set(); self.loop.join(2); shutil.rmtree(self.dir, ignore_errors=True)

    def start_pad(self, **extra):
        cfg = {"device": self.fifo, "rate_hz": 100, "retry_s": 0.05, "map_file": self.map}
        cfg.update(extra)
        self.pad = Gamepad(self.robot, cfg); self.pad.start()
        self.wait(lambda: self.pad.status()["connected"], 3, "pad connect")
        self.w = os.open(self.fifo, os.O_WRONLY | os.O_NONBLOCK)

    def send(self, *evs):
        os.write(self.w, b"".join(evs))

    def wait(self, cond, t, what=""):
        end = time.time() + t
        while time.time() < end:
            if cond(): return True
            time.sleep(0.01)
        self.fail("timed out waiting for " + what)

    def stand(self):
        self.send(ev(JS_BUTTON, 8, 1)); self.send(ev(JS_BUTTON, 8, 0))
        self.wait(lambda: self.robot.snapshot()["state"] == "STANDING" and not self.robot.snapshot()["settling"], 25, "standing")

    def test_1_button_stand_and_stick_walk_and_release(self):
        self.start_pad(); self.stand()
        self.send(ev(JS_AXIS, 1, -32767))                       # left stick forward
        self.wait(lambda: self.robot.snapshot()["cmd"][0] > 0.99, 2, "forward command")
        self.wait(lambda: self.robot.snapshot()["state"] == "WALKING", 3, "walking")
        self.assertEqual(self.pad.status()["out"][0], 1.0)
        self.send(ev(JS_AXIS, 1, 0))
        self.wait(lambda: self.robot.snapshot()["cmd"] == [0, 0, 0] or self.robot.snapshot()["cmd"] == [0.0, 0.0, 0.0], 2, "stop command")

    def test_2_held_stick_keeps_watchdog_fed(self):
        self.start_pad(); self.stand()
        self.send(ev(JS_AXIS, 1, -20000))
        time.sleep(2.0)                                           # 4x the 0.5 s watchdog with no new events
        s = self.robot.snapshot()
        self.assertEqual(s["state"], "WALKING"); self.assertLess(s["watchdog_age"], 0.3)

    def test_3_deadzone_sign_and_scaling(self):
        self.start_pad(); self.stand()
        self.send(ev(JS_AXIS, 0, 2000), ev(JS_AXIS, 3, 3000)); time.sleep(0.2)   # inside 0.12 deadzone (0.06, 0.09)
        self.assertEqual(self.pad.status()["out"], [0.0, 0.0, 0.0])
        self.send(ev(JS_AXIS, 0, -32767))                                         # left stick left = +y (left)
        self.wait(lambda: self.pad.status()["out"][1] == 1.0, 1, "left")
        self.send(ev(JS_AXIS, 0, 0), ev(JS_AXIS, 3, 32767))                       # right stick right = clockwise = -w
        self.wait(lambda: self.pad.status()["out"][2] == -1.0, 1, "turn")
        self.send(ev(JS_AXIS, 3, 0)); self.send(ev(JS_AXIS, 1, -32767), ev(JS_AXIS, 0, -32767))
        self.wait(lambda: abs((self.pad.status()["out"][0]**2 + self.pad.status()["out"][1]**2) ** 0.5 - 1.0) < 1e-3, 1, "diagonal normalised")

    def test_3b_trigger_axis_2_is_ignored_and_axis_4_pitches_the_body(self):
        self.start_pad(); self.stand()
        self.send(ev(JS_AXIS, 2, -32767)); time.sleep(0.3)                         # L2 trigger resting at -1: must not turn the robot
        self.assertEqual(self.pad.status()["out"], [0.0, 0.0, 0.0])
        self.send(ev(JS_AXIS, 4, -32767))                                            # right stick forward = nose down
        self.wait(lambda: self.robot.snapshot()["body"]["pitch"] > 9.0, 3, "pitch up to 10 degrees")
        self.send(ev(JS_AXIS, 4, 0))
        self.wait(lambda: abs(self.robot.snapshot()["body"]["pitch"]) < 0.3, 3, "pitch back to level")
        self.assertEqual(self.pad.status()["pitch"], 0.0)

    def test_4_estop_and_sit_buttons(self):
        self.start_pad(); self.stand()
        self.send(ev(JS_BUTTON, 3, 1), ev(JS_BUTTON, 3, 0))
        self.wait(lambda: self.robot.snapshot()["state"] in ("SITTING", "SLEEP"), 3, "sitting")
        self.wait(lambda: self.robot.snapshot()["state"] == "SLEEP", 15, "asleep")
        self.stand()
        self.send(ev(JS_BUTTON, 2, 1), ev(JS_BUTTON, 2, 0))
        self.wait(lambda: self.robot.snapshot()["state"] == "FAULT", 2, "fault")

    def test_4b_options_button_enables_motion_then_share_stands(self):
        self.robot.set_lock(True)
        self.start_pad()
        self.send(ev(JS_BUTTON, 8, 1), ev(JS_BUTTON, 8, 0)); time.sleep(0.3)                 # Share while locked: refused
        self.assertEqual(self.robot.snapshot()["state"], "SLEEP"); self.assertFalse(self.robot.snapshot()["armed"])
        self.send(ev(JS_BUTTON, 9, 1), ev(JS_BUTTON, 9, 0))                                   # Options = YES - enable motion
        self.wait(lambda: self.robot.snapshot()["armed"], 2, "armed by the pad")
        self.send(ev(JS_BUTTON, 8, 1), ev(JS_BUTTON, 8, 0))
        self.wait(lambda: self.robot.snapshot()["state"] == "RISING", 3, "stand after enabling")

    def test_5_initial_state_events_do_not_press_buttons(self):
        self.start_pad()
        self.send(ev(JS_BUTTON, 8, 1, init=True), ev(JS_BUTTON, 9, 1, init=True), ev(JS_BUTTON, 2, 1, init=True)); time.sleep(0.3)
        self.assertEqual(self.robot.snapshot()["state"], "SLEEP")

    def test_6_disconnect_while_walking_zeroes_command(self):
        self.start_pad(); self.stand()
        self.send(ev(JS_AXIS, 1, -32767)); self.wait(lambda: self.robot.snapshot()["cmd"][0] > 0.99, 2, "forward")
        os.close(self.w); self.w = None                          # writer vanishes = device removed
        self.wait(lambda: self.robot.snapshot()["cmd"] == [0.0, 0.0, 0.0], 1, "zero on disconnect")
        st = self.pad.status(); self.assertFalse(st["connected"]); self.assertIn("disconnected", st["error"])
        self.wait(lambda: self.pad.status()["connected"], 3, "reconnect")      # reopens by itself
        self.assertIsNone(self.pad.status()["error"])

    def test_7_partial_and_garbage_reads(self):
        self.start_pad(); self.stand()
        b = ev(JS_AXIS, 1, -32767)
        self.send(b[:3]); time.sleep(0.05); self.send(b[3:])
        self.wait(lambda: self.pad.status()["out"][0] == 1.0, 1, "split event assembled")
        self.send(ev(JS_AXIS, 40, 12345), ev(JS_BUTTON, 99, 1), ev(0x7f, 3, 5))   # unknown / big indexes must not crash
        self.send(ev(JS_AXIS, 1, 0)); self.wait(lambda: self.pad.status()["out"][0] == 0.0, 1, "still alive")
        self.assertTrue(self.pad.thread.is_alive())

    def test_8_learn_axis_button_and_persist(self):
        self.start_pad(); self.stand()
        self.send(ev(JS_AXIS, 3, 0, init=True), ev(JS_AXIS, 4, -32767, init=True))  # trigger-like axis resting at -1
        time.sleep(0.1)
        self.pad.command({"type": "gp_learn", "target": "turn"})
        self.assertEqual(self.pad.status()["learn"]["target"], "turn")
        self.send(ev(JS_AXIS, 3, -30000))                                           # right stick X (pushed left)
        self.wait(lambda: self.pad.status()["learn"] is None, 1, "learned")
        self.assertEqual(self.pad.status()["map"]["turn"], {"axis": 3, "sign": -1})
        # still holding it: the robot must not start turning until released
        time.sleep(0.2); self.assertEqual(self.robot.snapshot()["cmd"], [0.0, 0.0, 0.0])
        self.send(ev(JS_AXIS, 3, 0)); time.sleep(0.1)
        self.send(ev(JS_AXIS, 3, 32767))                                            # now right = clockwise = negative w
        self.wait(lambda: self.robot.snapshot()["cmd"][2] < -0.99, 1, "turn works with new axis")
        self.send(ev(JS_AXIS, 3, 0))
        # buttons: learning 'stand' with button 7 must NOT also trigger stand/sit
        self.pad.command({"type": "gp_learn", "target": "sit"})
        self.send(ev(JS_BUTTON, 7, 1), ev(JS_BUTTON, 7, 0)); time.sleep(0.3)
        self.assertEqual(self.pad.status()["map"]["sit"], {"button": 7})
        self.assertEqual(self.robot.snapshot()["state"], "STANDING")                 # learning press did not sit
        self.send(ev(JS_BUTTON, 7, 1), ev(JS_BUTTON, 7, 0))
        self.wait(lambda: self.robot.snapshot()["state"] in ("SITTING", "SLEEP"), 3, "learned sit button works")
        with open(self.map) as f: saved = json.load(f)
        self.assertEqual(saved["turn"], {"axis": 3, "sign": -1}); self.assertEqual(saved["sit"], {"button": 7})
        # a fresh Gamepad object reads the saved mapping
        g2 = Gamepad(self.robot, {"device": self.fifo, "map_file": self.map}); self.assertEqual(g2.map["sit"], {"button": 7})

    def test_9_learn_conflicts_timeout_cancel_reset_errors(self):
        self.start_pad()
        self.pad.command({"type": "gp_learn", "target": "stand"})
        self.send(ev(JS_BUTTON, 3, 1), ev(JS_BUTTON, 3, 0)); time.sleep(0.2)         # button 3 was 'sit'
        m = self.pad.status()["map"]; self.assertEqual(m["stand"], {"button": 3}); self.assertIsNone(m["sit"])
        self.assertIn("sit is now unassigned", self.pad.status()["note"])
        self.pad.command({"type": "gp_learn", "target": "forward"}); self.pad.command({"type": "gp_learn_cancel"})
        self.assertIsNone(self.pad.status()["learn"])
        self.pad.command({"type": "gp_learn", "target": "left"}); self.pad.learn["deadline"] = time.monotonic() - 1
        self.wait(lambda: self.pad.status()["learn"] is None, 1, "timeout"); self.assertIn("timed out", self.pad.status()["note"])
        self.pad.command({"type": "gp_map_reset"}); self.assertEqual(self.pad.status()["map"]["sit"], {"button": 3})
        from pxhex.robot import CommandError
        for bad in ({"type": "gp_learn", "target": "bogus"}, {"type": "gp_nope"}):
            with self.assertRaises(CommandError): self.pad.command(bad)

    def test_10_estop_works_while_mapping_something_else(self):
        self.start_pad(); self.stand()
        self.pad.command({"type": "gp_learn", "target": "forward"})
        self.send(ev(JS_BUTTON, 2, 1), ev(JS_BUTTON, 2, 0))
        self.wait(lambda: self.robot.snapshot()["state"] == "FAULT", 2, "estop during learning")

    def test_11_no_device_and_permission_messages(self):
        g = Gamepad(self.robot, {"device": os.path.join(self.dir, "nothing"), "map_file": self.map}); g._try_open()
        self.assertIn("cannot open", g.status()["error"]); self.assertFalse(g.status()["connected"])
        g = Gamepad(self.robot, {"device": "auto", "map_file": self.map}); g._try_open()
        self.assertFalse(g.status()["connected"])
        if os.geteuid() != 0:
            p = os.path.join(self.dir, "denied"); open(p, "w").close(); os.chmod(p, 0)
            g = Gamepad(self.robot, {"device": p, "map_file": self.map}); g._try_open(); self.assertIn("input", g.status()["error"])
        with self.assertRaises(Exception): g.command({"type": "gp_learn", "target": "turn"})     # nothing connected

    def test_12_bad_map_file_is_ignored(self):
        with open(self.map, "w") as f: f.write("{ not json")
        g = Gamepad(self.robot, {"map_file": self.map}); self.assertEqual(g.map["forward"], {"axis": 1, "sign": -1}); self.assertIn("damaged", g.note)
        with open(self.map, "w") as f: f.write(json.dumps({"forward": {"axis": "x", "sign": 5}, "stand": {"button": -3}, "turn": {"axis": 4, "sign": 1}}))
        g = Gamepad(self.robot, {"map_file": self.map})
        self.assertEqual(g.map["forward"], {"axis": 1, "sign": -1}); self.assertEqual(g.map["stand"], {"button": 8}); self.assertEqual(g.map["turn"], {"axis": 4, "sign": 1})

if __name__ == "__main__":
    unittest.main()


class PadServerTest(PadTest):
    """Same fixture plus the HTTP server: pad state is in /api/state and gp_ commands go through /api/cmd."""
    def test_13_http_integration(self):
        import urllib.request, urllib.error
        from pxhex.server import serve
        self.start_pad()
        srv = serve(self.robot, "127.0.0.1", 0, self.pad); port = srv.server_address[1]
        th = threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True); th.start()
        def post(obj):
            req = urllib.request.Request("http://127.0.0.1:%d/api/cmd" % port, data=json.dumps(obj).encode())
            try:
                with urllib.request.urlopen(req, timeout=5) as r: return r.status, json.loads(r.read())
            except urllib.error.HTTPError as e: return e.code, json.loads(e.read())
        try:
            with urllib.request.urlopen("http://127.0.0.1:%d/api/state" % port, timeout=5) as r: st = json.loads(r.read())
            self.assertTrue(st["pad"]["connected"]); self.assertEqual(st["pad"]["map"]["forward"], {"axis": 1, "sign": -1})
            self.assertEqual(post({"type": "gp_learn", "target": "turn"})[0], 200)
            self.assertEqual(post({"type": "gp_learn", "target": "nope"})[0], 409)
            self.assertEqual(post({"type": "gp_learn_cancel"})[0], 200)
        finally:
            self.stop.set(); srv.stopping.set(); srv.shutdown(); srv.server_close()
        srv2 = serve(self.robot, "127.0.0.1", 0); port = srv2.server_address[1]       # gamepad support off
        th = threading.Thread(target=srv2.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True); th.start()
        try:
            code, body = post({"type": "gp_learn", "target": "turn"})
            self.assertEqual(code, 409); self.assertIn("off", body["error"])
            with urllib.request.urlopen("http://127.0.0.1:%d/api/state" % port, timeout=5) as r: self.assertNotIn("pad", json.loads(r.read()))
        finally:
            srv2.stopping.set(); srv2.shutdown(); srv2.server_close()
