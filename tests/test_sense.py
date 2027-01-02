"""IMU and camera: maths against real readings, settings, and the video path with a stand-in camera program."""
import json, math, os, pty, shutil, struct, sys, tempfile, threading, time, tty, unittest, urllib.request, urllib.error
from common import CFG
from pxhex.kinematics import Geometry, rot_rpy
from pxhex.drivers import SimDriver
from pxhex.robot import Robot, CommandError
from pxhex.server import serve
from pxhex import imu as I
from pxhex.camera import Camera

# yaw, pitch, roll, ax, ay, az printed by the real BNO085 (2026-12-29), board held still in different positions
REAL = [(32.13, -11.99, 0.00, -0.04, -2.03, 9.58), (49.07, -5.71, 58.54, -8.04, -0.50, 4.98), (50.65, -3.97, 57.20, -8.09, -0.62, 5.26),
        (37.48, 57.94, -24.61, 2.15, 8.02, 4.37), (36.86, -56.35, 36.85, -3.22, -8.24, 4.33)]

def frame(n, yaw, pitch, roll, ax=0, ay=0, az=1000):
    b = struct.pack("<Bhhhhhh3x", n & 255, *(int(round(v * 100)) for v in (yaw, pitch, roll)), ax, ay, az)
    return b"\xaa\xaa" + b + bytes([sum(b) & 255])

class ImuTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(); self.path = os.path.join(self.dir, "s", "imu.json")
    def tearDown(self): shutil.rmtree(self.dir)
    def make(self, **k): return I.Imu(k, self.path)
    def hold(self, m, pitch, roll, yaw=0.0, n=60):
        m.recent.clear(); m.feed([(yaw, pitch, roll, 0, 0, 9.8)] * n)

    def test_angle_convention_matches_the_real_accelerometer(self):
        for y, p, r, ax, ay, az in REAL:
            u = I.up_vector(p, r); g = math.sqrt(ax * ax + ay * ay + az * az)
            self.assertLess(math.degrees(math.acos(min(1, (u[0] * ax + u[1] * ay + u[2] * az) / g))), 4.0, (p, r))

    def test_parse_split_noise_and_bad_checksum(self):
        good = b"".join(frame(i, 10, -5, 3) for i in range(5)); bad = bytearray(frame(9, 1, 1, 1)); bad[7] ^= 0x55
        data = b"\x00\xaa\x17" + good + bytes(bad) + frame(6, 10, -5, 3); buf = bytearray(); got = []; nbad = 0
        for i in range(0, len(data), 7):
            buf += data[i:i + 7]; f, b = I.parse(buf); got += f; nbad += b
        self.assertEqual(len(got), 6); self.assertGreaterEqual(nbad, 1); self.assertAlmostEqual(got[0][1], -5.0)

    def test_signs_match_the_body_pose(self):
        for roll, pitch in ((10, 0), (0, 10), (-7, 4), (12, -9)):
            up = rot_rpy(math.radians(roll), math.radians(pitch), 0.4)[2]          # world "up" seen in body axes
            r, p = I.roll_pitch(up); self.assertAlmostEqual(r, roll, 6); self.assertAlmostEqual(p, pitch, 6)

    def test_facing(self):
        # the nose goes down 10 degrees: whichever way the board faces, it must read body pitch +10, roll 0
        up = rot_rpy(0, math.radians(10), 0)[2]
        for f in (0, 90, 180, 270):
            m = self.make(facing_deg=f); s = I.turn_z(up, -f)                       # the same vector in the board's own axes
            pitch = math.degrees(math.asin(s[1])); roll = math.degrees(math.atan2(-s[0], s[2]))
            self.hold(m, pitch, roll); st = m.status()
            self.assertAlmostEqual(st["pitch"], 10, 1, f); self.assertAlmostEqual(st["roll"], 0, 1, f)

    def test_level_then_tilt_and_survives_restart_and_a_facing_change(self):
        m = self.make(); self.hold(m, 8, -5); m.command({"type": "imu_level"})
        s = m.status(); self.assertTrue(s["leveled"]); self.assertAlmostEqual(s["roll"], 0, 1); self.assertAlmostEqual(s["pitch"], 0, 1)
        m = self.make(); self.hold(m, 8, -5); s = m.status(); self.assertAlmostEqual(s["roll"], 0, 1); self.assertAlmostEqual(s["pitch"], 0, 1)
        m.command({"type": "imu_facing", "value": 90}); s = m.status(); self.assertAlmostEqual(s["roll"], 0, 1); self.assertAlmostEqual(s["pitch"], 0, 1)
        m.command({"type": "imu_unlevel"}); self.assertFalse(m.status()["leveled"])

    def test_level_apply_is_a_rotation(self):
        u0 = I.up_vector(17, -21); self.assertTrue(all(abs(a - b) < 1e-12 for a, b in zip(I.level_apply(u0, u0), (0, 0, 1))))
        for v in ((1, 0, 0), (0, 1, 0), (0.3, -0.5, 0.2)):
            w = I.level_apply(v, u0); self.assertAlmostEqual(sum(a * a for a in v), sum(a * a for a in w), 12)
            self.assertAlmostEqual(w[2], sum(a * b for a, b in zip(v, u0)), 12)

    def test_level_refusals(self):
        m = self.make()
        with self.assertRaises(CommandError): m.command({"type": "imu_level"})
        self.hold(m, 50, 0)
        with self.assertRaises(CommandError): m.command({"type": "imu_level"})
        m.recent.clear(); m.feed([(0, i * 0.2, 0, 0, 0, 9.8) for i in range(60)])
        with self.assertRaises(CommandError): m.command({"type": "imu_level"})
        for v in (45, "90", None, True):
            with self.assertRaises(CommandError): m.command({"type": "imu_facing", "value": v})
        self.assertFalse(os.path.exists(self.path))

    def test_heading_unwraps(self):
        m = self.make(); m.feed([(y, 0, 0, 0, 0, 9.8) for y in (170, 178, -174, -166)]); self.assertAlmostEqual(m.status()["heading"], -24, 1)      # the sensor yaw rises when the robot turns right (walk of 2027-01-01)
        m.command({"type": "imu_zero"}); self.assertEqual(m.status()["heading"], 0)

    def test_damaged_settings_and_missing_port(self):
        os.makedirs(os.path.dirname(self.path))
        for t in ("{", "[]", '{"level": [0, 0, 9]}', '{"level": ["a", 1, 2], "facing": 33}'):
            open(self.path, "w").write(t); m = self.make(); self.assertFalse(m.leveled); self.assertEqual(m.facing, 0)
        m = self.make(port="/dev/does-not-exist"); m.start(); time.sleep(0.2); s = m.status(); m.stop(); self.assertFalse(s["ok"]); self.assertIn("does-not-exist", s["error"])

    def test_serial_port_end_to_end(self):
        master, slave = pty.openpty(); tty.setraw(slave); m = self.make(port=os.ttyname(slave)); m.start(); time.sleep(0.2)
        for i in range(60): os.write(master, frame(i, 5, -12, 0)); time.sleep(0.01)
        s = m.status(); self.assertTrue(s["ok"], s); self.assertAlmostEqual(s["roll"], -12, 1); self.assertGreater(s["hz"], 40)
        time.sleep(0.7); self.assertFalse(m.status()["ok"]); m.stop(); os.close(master); os.close(slave)

FAKE = """#!%s
import sys, time
if "--die" in sys.argv: sys.stderr.write("ERROR: *** no cameras available ***\\n"); sys.exit(1)
tag = b"FLIP" if "--rotation" in sys.argv else b"NORM"
i = 0
while True:
    sys.stdout.buffer.write(b"\\xff\\xd8" + tag + b"%%06d" %% i + b"x" * 30000 + b"\\xff\\xd9"); sys.stdout.buffer.flush(); i += 1; time.sleep(0.02)
""" % sys.executable

class CameraTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(); self.prog = os.path.join(self.dir, "fakecam"); open(self.prog, "w").write(FAKE); os.chmod(self.prog, 0o755)
        self.cam = None
    def tearDown(self):
        if self.cam: self.cam.stop()
        shutil.rmtree(self.dir)
    def make(self, **k):
        self.cam = Camera(dict({"program": self.prog, "idle_stop_s": 0.3}, **k), os.path.join(self.dir, "camera.json")); return self.cam
    def wait(self, f, t=6):
        end = time.time() + t
        while time.time() < end:
            if f(): return True
            time.sleep(0.02)
        return False

    def test_runs_only_while_watched(self):
        c = self.make(); time.sleep(0.2); self.assertFalse(c.status()["running"])
        c.join(); a = c.next_frame(0, 5); b = c.next_frame(a[0], 5)
        self.assertGreater(b[0], a[0]); self.assertTrue(a[1].startswith(b"\xff\xd8NORM") and a[1].endswith(b"\xff\xd9")); self.assertEqual(len(a[1]), 30014)
        self.assertTrue(self.wait(lambda: c.status()["fps"] > 20)); c.leave()
        self.assertTrue(self.wait(lambda: not c.status()["running"])); c.join(); self.assertIsNotNone(c.next_frame(b[0] + 9999, 5)); c.leave()

    def test_flip_restarts_and_is_remembered(self):
        c = self.make(); c.join(); c.next_frame(0, 5); c.command({"type": "cam_flip"})
        self.assertTrue(self.wait(lambda: (c.next_frame(-1, 1) or (0, b""))[1][2:6] == b"FLIP")); c.leave(); c.stop()
        self.assertTrue(self.make().flip)

    def test_settings_are_checked_remembered_and_reach_the_program(self):
        c = self.make(); base = c.command_line(); self.assertNotIn("--ev", base); self.assertNotIn("--shutter", base)
        for bad in ({"fps": 200}, {"fps": True}, {"awb": "; rm"}, {"shutter": 7}, {"nonsense": 1}, {"autofocus": 1}, {"lens": None}, {"ev": 1, "gain": 99}, {}, None):
            with self.assertRaises(CommandError, msg=str(bad)): c.command({"type": "cam_set", "values": bad})
        self.assertEqual(c.command_line(), base)
        c.command({"type": "cam_set", "values": {"fps": 30, "ev": -1.5, "shutter": 250, "gain": 0.5, "awb": "cloudy", "size": "large", "autofocus": True, "saturation": 0}})
        t = " ".join(c.command_line())
        for w in ("--framerate 30", "--ev -1.5", "--shutter 4000", "--gain 1", "--awb cloudy", "--width 1280 --height 720", "--autofocus-mode continuous", "--saturation 0"): self.assertIn(w, t)
        self.assertNotIn("--lens-position", t); c.command({"type": "cam_flip"})
        c = self.make(); self.assertEqual(" ".join(x for x in c.command_line()), t.replace(" --mode", " --rotation 180 --mode", 1) if "--rotation" not in t else t)
        self.assertEqual(c.status()["set"]["fps"], 30); self.assertTrue(c.flip)
        c.command({"type": "cam_reset"}); self.assertTrue(c.flip); c.command({"type": "cam_flip"}); self.assertEqual(c.command_line(), base)

    def test_zoom_cuts_out_the_middle(self):
        c = self.make(); self.assertNotIn("--roi", c.command_line())
        for bad in (0.5, 4, "2"):
            with self.assertRaises(CommandError): c.command({"type": "cam_set", "values": {"zoom": bad}})
        c.command({"type": "cam_set", "values": {"zoom": 2}}); a = c.command_line(); self.assertEqual(a[a.index("--roi") + 1], "0.2500,0.2500,0.5000,0.5000")
        for t, y in ((100, "0.0000"), (-100, "0.5000"), (50, "0.1250")):
            c.command({"type": "cam_set", "values": {"tilt": t}}); a = c.command_line(); self.assertEqual(a[a.index("--roi") + 1], "0.2500,%s,0.5000,0.5000" % y)
        for p, x in ((100, "0.5000"), (-100, "0.0000"), (0, "0.2500")):
            c.command({"type": "cam_set", "values": {"pan": p}}); a = c.command_line(); self.assertEqual(a[a.index("--roi") + 1], x + ",0.1250,0.5000,0.5000")
        c.command({"type": "cam_set", "values": {"zoom": 1}}); self.assertNotIn("--roi", c.command_line())
        self.assertIn("2304:1296:10:P", a); c.command({"type": "cam_reset"}); self.assertNotIn("--roi", c.command_line()); self.assertEqual(c.status()["view_deg"], 102)

    def test_a_setting_restarts_the_running_camera_once(self):
        c = self.make(); c.join(); c.next_frame(0, 5); p = c.proc; c.command({"type": "cam_set", "values": {"fps": 15}}); time.sleep(0.4); self.assertIs(c.proc, p)      # nothing changed
        c.command({"type": "cam_set", "values": {"brightness": 0.2}}); self.assertTrue(self.wait(lambda: c.proc is not None and c.proc is not p and c.status()["fps"] > 5)); c.leave()

    def test_damaged_and_old_settings_files(self):
        for t, flip in (("{", False), ("[]", False), ('{"flip": true}', True), ('{"flip": true, "set": {"fps": 999, "ev": 1}}', True), ('{"set": 5}', False)):
            open(os.path.join(self.dir, "camera.json"), "w").write(t); c = self.make(); self.assertEqual(c.flip, flip, t); self.assertEqual(c.set["fps"], 15)
        self.assertEqual(self.make(lens_position="auto", width=800, height=450).sizes["medium"], (800, 450)); self.assertTrue(self.cam.set["autofocus"])

    def test_failure_is_reported_and_missing_program_is_not_available(self):
        c = self.make(extra_args=["--die"]); c.join(); self.assertTrue(self.wait(lambda: "no cameras" in (c.status()["error"] or ""))); c.leave(); c.stop()
        c = self.make(program="no-such-program-xyz"); self.assertFalse(c.available)
        with self.assertRaises(CommandError): c.join()

    def test_over_http(self):
        r = Robot(CFG, SimDriver(Geometry(CFG), 0.08)); r.start(); c = self.make(max_viewers=1); m = I.Imu({}, os.path.join(self.dir, "imu.json"))
        srv = serve(r, "127.0.0.1", 0, None, m, c); port = srv.server_address[1]
        threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True).start(); url = "http://127.0.0.1:%d" % port
        try:
            v = urllib.request.urlopen(url + "/camera.mjpg", timeout=5); self.assertIn("multipart/x-mixed-replace", v.headers["Content-Type"])
            self.assertEqual(v.read(100000).count(b"--frame"), 4)
            with self.assertRaises(urllib.error.HTTPError) as e: urllib.request.urlopen(url + "/camera.mjpg", timeout=5)
            self.assertEqual(e.exception.code, 503)
            s = json.loads(urllib.request.urlopen(url + "/api/state", timeout=5).read()); self.assertTrue(s["cam"]["available"]); self.assertEqual(s["cam"]["viewers"], 1); self.assertFalse(s["imu"]["ok"])
            v.close(); self.assertTrue(self.wait(lambda: c.status()["viewers"] == 0 and not c.status()["running"]), c.status())
            q = urllib.request.Request(url + "/api/cmd", data=b'{"type":"imu_facing","value":180}'); self.assertTrue(json.loads(urllib.request.urlopen(q, timeout=5).read())["ok"]); self.assertEqual(m.facing, 180)
        finally:
            srv.stopping.set(); srv.shutdown(); srv.server_close()

if __name__ == "__main__":
    unittest.main()
