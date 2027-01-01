import http.client, json, socket, threading, time, unittest, urllib.request, urllib.error
from common import CFG
from pxhex.kinematics import Geometry
from pxhex.drivers import SimDriver
from pxhex.robot import Robot
from pxhex.server import serve

class ServerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        geo = Geometry(CFG)
        cls.robot = Robot(CFG, SimDriver(geo, 0.08)); cls.robot.start()
        cls.stop = threading.Event()
        cls.loop = threading.Thread(target=cls.robot.run_loop, args=(cls.stop,), daemon=True); cls.loop.start()
        cls.srv = serve(cls.robot, "127.0.0.1", 0)
        cls.port = cls.srv.server_address[1]
        cls.th = threading.Thread(target=cls.srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True); cls.th.start()

    @classmethod
    def tearDownClass(cls):
        cls.stop.set(); cls.srv.stopping.set(); cls.srv.shutdown(); cls.srv.server_close(); cls.loop.join(2)

    def get(self, path):
        with urllib.request.urlopen("http://127.0.0.1:%d%s" % (self.port, path), timeout=5) as r:
            return r.status, r.headers, r.read()

    def post(self, obj, raw=None):
        body = raw if raw is not None else json.dumps(obj).encode()
        req = urllib.request.Request("http://127.0.0.1:%d/api/cmd" % self.port, data=body, headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=5) as r: return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    def test_scripts_over_http(self):
        import tempfile, os
        from pxhex.script import ScriptStore
        def call(obj, ctype="application/json"):
            req = urllib.request.Request("http://127.0.0.1:%d/api/script" % srv.server_address[1], data=json.dumps(obj).encode(), headers={"Content-Type": ctype})
            try:
                with urllib.request.urlopen(req, timeout=5) as r: return r.status, json.loads(r.read())
            except urllib.error.HTTPError as e: return e.code, json.loads(e.read())
        with tempfile.TemporaryDirectory() as tmp:
            srv = serve(self.robot, "127.0.0.1", 0, scripts=ScriptStore(os.path.join(tmp, "own"), None)); threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True).start()
            def get(path):
                with urllib.request.urlopen("http://127.0.0.1:%d%s" % (srv.server_address[1], path), timeout=5) as r: return json.loads(r.read())
            try:
                self.assertEqual(call({"op": "save", "name": "a b", "text": "say 1\n"}), (200, {"ok": True, "name": "a b"})); self.assertTrue(call({"op": "save", "name": "a b", "text": "x"})[1]["exists"]); self.assertEqual(get("/api/script?where=pi&name=a%20b")["text"], "say 1\n")
                self.assertIn({"where": "pi", "name": "a b"}, get("/api/scripts")["scripts"])
                for bad in ("/api/script?where=pi&name=..%2F..%2Fetc%2Fpasswd", "/api/script?where=x&name=a", "/api/script"): self.assertRaises(urllib.error.HTTPError, get, bad)
                self.assertEqual(call({"op": "check", "text": "fly"})[1]["errors"], [[1, "unknown command fly"]]); self.assertEqual(call({"op": "run", "text": "fly"})[0], 409); self.assertEqual(call({"op": "save", "name": "../x", "text": "a"})[0], 409)
                self.assertEqual(call({"op": "save", "name": "c", "text": "a"}, "text/plain")[0], 415); self.assertEqual(call({"op": "nope"})[0], 409); self.assertEqual(call({"op": "run"})[0], 409)
                self.assertEqual(call({"op": "run", "name": "n", "text": "say 5\nwait 0.3"})[0], 200); time.sleep(0.2); s = get("/api/state")["script"]; self.assertEqual((s["state"], s["name"], s["line"]), ("running", "n", 2)); time.sleep(0.4); self.assertEqual(get("/api/state")["script"]["state"], "done")
                self.assertEqual(call({"op": "delete", "name": "a b"})[0], 200)
            finally: srv.shutdown(); srv.server_close()

    def state(self):
        return json.loads(self.get("/api/state")[2])

    def wait_state(self, want, timeout):
        end = time.time() + timeout
        while time.time() < end:
            st = self.state()
            if st["state"] == want and not (want == "STANDING" and st.get("settling")): return True     # settling = still doing the foot-settle after a rise
            time.sleep(0.05)
        return False

    def test_1_pages_and_info(self):
        st, h, body = self.get("/")
        self.assertEqual(st, 200); self.assertIn("text/html", h["Content-Type"]); self.assertIn(b"HexStrider", body)
        st, h, body = self.get("/docs")
        self.assertEqual(st, 200); self.assertIn("text/html", h["Content-Type"]); self.assertIn(b"Inverse kinematics", body)
        self.assertIn(b"/docs", self.get("/")[2])                                   # the controller page links to it
        info = json.loads(self.get("/api/info")[2])
        self.assertTrue(info["simulation"]); self.assertEqual(len(info["legs"]), 6); self.assertEqual(sorted(info["gaits"]), ["ripple", "tripod", "wave"])
        s = self.state(); self.assertEqual(s["state"], "SLEEP"); self.assertEqual(len(s["legs"]), 6)
        with self.assertRaises(urllib.error.HTTPError) as c: self.get("/nope")
        self.assertEqual(c.exception.code, 404)
        with self.assertRaises(urllib.error.HTTPError) as c: self.get("/../config.json")
        self.assertEqual(c.exception.code, 404)

    def test_2_rejects_bad_requests(self):
        self.assertEqual(self.post(None, raw=b"{not json")[0], 400)
        self.assertEqual(self.post(None, raw=b"[1,2]")[0], 400)
        self.assertEqual(self.post(None, raw=b"\xff\xfe")[0], 400)
        self.assertEqual(self.post(None, raw=b"x" * 5000)[0], 400)
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        c.request("POST", "/api/cmd", body=None); r = c.getresponse(); self.assertEqual(r.status, 400); r.read(); c.close()
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        c.request("POST", "/elsewhere", body=b"{}"); r = c.getresponse(); self.assertEqual(r.status, 404); r.read(); c.close()
        st, j = self.post({"type": "move", "x": 1, "y": 0, "w": 0}); self.assertEqual(st, 409); self.assertFalse(j["ok"])
        st, j = self.post({"type": "teleport"}); self.assertEqual(st, 409)
        self.assertEqual(self.state()["state"], "SLEEP")

    def test_3_stand_walk_watchdog_sit(self):
        self.assertEqual(self.post({"type": "stand"})[0], 200)
        self.assertTrue(self.wait_state("RISING", 1.0) or self.state()["state"] == "STANDING")
        self.assertTrue(self.wait_state("STANDING", 12.0), self.state()["state"])
        t0 = time.time()
        while time.time() - t0 < 2.0:                         # a browser sending a drive command 20x per second
            self.assertEqual(self.post({"type": "move", "x": 1, "y": 0, "w": 0})[0], 200); time.sleep(0.05)
        s = self.state(); self.assertEqual(s["state"], "WALKING"); self.assertGreater(s["stride"][0], 40)
        self.assertTrue(any(l["stance"] for l in s["legs"].values()) and any(not l["stance"] for l in s["legs"].values()))
        # the browser "dies": no more commands. The robot must stop on its own.
        self.assertTrue(self.wait_state("STANDING", 4.0), "watchdog did not stop the robot")
        self.assertEqual(self.post({"type": "sit"})[0], 200)
        self.assertTrue(self.wait_state("SLEEP", 12.0))

    def test_4_event_stream_and_dropped_clients(self):
        for k in range(5):                                    # connect, read a little, hang up abruptly
            s = socket.create_connection(("127.0.0.1", self.port), timeout=5)
            s.sendall(b"GET /api/events HTTP/1.1\r\nHost: x\r\n\r\n")
            buf = b""
            while buf.count(b"data: ") < 3: buf += s.recv(65536)
            self.assertIn(b"text/event-stream", buf)
            s.close()
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        c.request("GET", "/api/events"); r = c.getresponse()
        line = r.fp.readline().decode(); self.assertTrue(line.startswith("data: "))
        snap = json.loads(line[6:]); self.assertIn("legs", snap); c.close()
        time.sleep(0.3); self.assertEqual(self.get("/api/info")[0], 200)     # server still healthy

    def test_5_concurrent_clients(self):
        errs = []
        def hammer():
            try:
                for i in range(60):
                    self.state(); self.post({"type": "speed", "value": 0.5 + (i % 5) / 10.0})
            except Exception as e: errs.append(repr(e))
        ts = [threading.Thread(target=hammer) for _ in range(8)]
        [t.start() for t in ts]; [t.join(30) for t in ts]
        self.assertEqual(errs, [])

    def test_6_estop_over_http(self):
        self.post({"type": "stand"}); self.assertTrue(self.wait_state("STANDING", 12.0))
        self.assertEqual(self.post({"type": "estop"})[0], 200)
        s = self.state(); self.assertEqual(s["state"], "FAULT"); self.assertFalse(s["torque"])
        self.assertEqual(self.post({"type": "stand"})[0], 409)
        self.assertEqual(self.post({"type": "clear"})[0], 200); self.assertEqual(self.state()["state"], "SLEEP")

    def test_7_loop_timing_is_healthy(self):
        under_load = self.state()["stats"]["max_dt_ms"]         # includes the 8-client hammering above
        self.robot.stats["max_dt_ms"] = 0.0; self.robot.stats["overruns"] = 0
        time.sleep(2.0); s = self.state()
        print("\n  control loop worst tick: %.1f ms quiet, %.1f ms under 8 hammering clients (target 20 ms)" % (s["stats"]["max_dt_ms"], under_load))
        self.assertLess(s["stats"]["max_dt_ms"], 100.0, s["stats"])
        self.assertEqual(s["stats"]["overruns"], 0)

if __name__ == "__main__":
    unittest.main(verbosity=2)
