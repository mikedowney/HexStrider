import json, math, os, random, signal, struct, subprocess, sys, tempfile, threading, time, unittest, urllib.request, urllib.error
from common import CFG, ROOT
from pxhex.kinematics import Geometry
from pxhex.dynamixel import (Bus, PacketParser, build_packet, crc16, stuff, unstuff, INST_PING, INST_READ, INST_WRITE,
                             INST_SYNC_WRITE, INST_REBOOT, INST_STATUS, HEADER)
from pxhex.simbus import SimServoBus
from pxhex.hwdriver import DynamixelDriver, DriverError
from pxhex.robot import Robot

GEO = Geometry(CFG)
IDS = [i for n in GEO.leg_order for i in GEO.servo_ids[n]]

class FakeClock(object):
    def __init__(self): self.t = 1000.0
    def __call__(self): return self.t
    def advance(self, dt): self.t += dt

def make_bus(fc=None, **kw):
    fc = fc or FakeClock()
    drive = dict((i, 0x05 if j > 0 else 0x04) for n in GEO.leg_order for j, i in enumerate(GEO.servo_ids[n]))
    ticks = dict((i, int(round(2048 + GEO.sleep[j] * 4096 / (2 * math.pi)))) for n in GEO.leg_order for j, i in enumerate(GEO.servo_ids[n]))
    return SimServoBus(IDS, drive, clock=fc, start_ticks=ticks, **kw), fc

def make_driver(**hw):
    sim, fc = make_bus()
    cfg = dict(CFG["hardware"]); cfg.update(hw)
    d = DynamixelDriver(GEO, cfg, transport=sim)
    return d, sim, fc

class Codec(unittest.TestCase):
    def test_vectors_from_the_manual(self):
        self.assertEqual(build_packet(1, INST_PING).hex(), "fffffd00010300011" "94e")
        self.assertEqual(build_packet(1, INST_READ, struct.pack("<HH", 132, 4)).hex(), "fffffd00010700028400040" "01d15")
        self.assertEqual(crc16(bytes.fromhex("fffffd00010700550006" "0426")), 0x5D65)
        self.assertEqual(build_packet(1, INST_WRITE, struct.pack("<HI", 116, 512)).hex(), "fffffd0001090003740000020000ca89")

    def test_stuffing_roundtrip_and_parse(self):
        rnd = random.Random(5)
        for _ in range(500):
            params = bytes(bytearray(rnd.choice([0xFF, 0xFD, 0xFF, rnd.randrange(256)]) for _ in range(rnd.randrange(0, 20))))
            self.assertEqual(unstuff(stuff(params)), params)
            pkt = build_packet(rnd.randrange(1, 20), INST_STATUS, b"\x00" + params)
            got = PacketParser().feed(pkt)
            self.assertEqual(len(got), 1); self.assertEqual(got[0][2], b"\x00" + params)
        self.assertEqual(stuff(b"\xff\xff\xfd"), b"\xff\xff\xfd\xfd")

    def test_parser_resync_and_split(self):
        p = PacketParser(); a = build_packet(3, INST_STATUS, b"\x00\x01\x02"); b = build_packet(4, INST_STATUS, b"\x00\x09")
        bad = bytearray(a); bad[-1] ^= 0xFF
        out = []
        for byte in b"\x12\x34\xff\xff" + bytes(bad) + b"\x00\xff" + a + b:          # garbage, a corrupt packet, then two good ones, byte by byte
            out += p.feed(bytes(bytearray([byte])))
        self.assertEqual([(x[0], x[2]) for x in out], [(3, b"\x00\x01\x02"), (4, b"\x00\x09")])
        self.assertGreaterEqual(p.crc_errors, 1)
        both = PacketParser().feed(a + b); self.assertEqual(len(both), 2)

    def test_parser_fuzz_never_raises(self):
        rnd = random.Random(9); p = PacketParser()
        good = build_packet(2, INST_STATUS, b"\x00" * 21)
        for _ in range(3000):
            data = bytes(bytearray(rnd.randrange(256) for _ in range(rnd.randrange(1, 40))))
            if rnd.random() < 0.3: data = HEADER + data
            if rnd.random() < 0.2: data = good[:rnd.randrange(len(good))] + data
            p.feed(data)
        self.assertLess(len(p.buf), PacketParser.MAX_LENGTH + 10)

class BusTests(unittest.TestCase):
    def setUp(self):
        self.sim, self.fc = make_bus(); self.bus = Bus(self.sim, clock=self.fc)

    def test_ping_read_write_and_access_rules(self):
        for i in IDS: self.assertEqual(self.bus.ping(i), (1060, 47))
        self.assertEqual(self.bus.read(1, 0, 2)[1], struct.pack("<H", 1060))
        self.assertEqual(self.bus.write(1, 116, struct.pack("<i", 2100)), 0)
        self.assertEqual(struct.unpack("<i", self.bus.read(1, 116, 4)[1])[0], 2100)
        self.assertEqual(self.bus.write(1, 64, b"\x01"), 0)                       # torque on
        self.assertEqual(self.bus.write(1, 11, b"\x01"), 7)                       # EEPROM locked while torque is on
        self.assertEqual(self.bus.write(1, 132, b"\x00\x00\x00\x00"), 7)          # read-only register
        self.assertEqual(self.bus.write(1, 116, b"\xff\xff\xfd\x00"), 0)          # a value that needs byte stuffing
        self.assertEqual(self.bus.read(1, 116, 4)[1], b"\xff\xff\xfd\x00")
        self.assertIsNone(self.bus.ping(99))

    def test_sync_read_all_and_failures(self):
        r = self.bus.sync_read(IDS, 126, 21); self.assertEqual(sorted(r), sorted(IDS))
        self.assertTrue(all(len(d) == 21 and e == 0 for e, d in r.values()))
        self.sim.kill(5); r = self.bus.sync_read(IDS, 126, 21); self.assertEqual(sorted(set(IDS) - set(r)), [5])
        self.sim.revive(5); self.sim.drop[7] = 1; r = self.bus.sync_read(IDS, 126, 21); self.assertEqual(sorted(set(IDS) - set(r)), [7])
        self.sim.corrupt[9] = 1; r = self.bus.sync_read(IDS, 126, 21); self.assertEqual(sorted(set(IDS) - set(r)), [9])
        self.assertGreaterEqual(self.bus.stats["crc_errors"], 1); self.assertGreaterEqual(self.bus.stats["timeouts"], 3)
        self.assertEqual(len(self.bus.sync_read(IDS, 126, 21)), 18)                # back to normal

    def test_sync_write_goes_to_the_right_servos(self):
        self.bus.sync_write(64, 1, {1: b"\x01", 2: b"\x01"})
        self.bus.sync_write(116, 4, {1: struct.pack("<i", 2500), 2: struct.pack("<i", 1500), 3: struct.pack("<i", 1000)})
        self.assertEqual([self.sim.servos[i].torque for i in (1, 2, 3)], [True, True, False])
        for _ in range(30): self.fc.advance(0.1); self.bus.ping(1)
        self.assertAlmostEqual(self.sim.servos[1].pos, 2500, delta=2); self.assertAlmostEqual(self.sim.servos[2].pos, 1500, delta=2)
        self.assertGreater(self.sim.servos[3].pos, 2000)                           # no torque: did not move toward 1000

class DriverTests(unittest.TestCase):
    def test_connect_writes_nothing(self):
        d, sim, fc = make_driver(); d.connect()
        self.assertEqual(sim.writes_seen(), []); self.assertFalse(d.torque)
        q = d.read_joints()
        for n in GEO.leg_order:
            for a, b in zip(q[n], GEO.sleep): self.assertAlmostEqual(a, b, delta=0.002)
        self.assertEqual(sim.writes_seen(), [])

    def test_connect_refuses_wrong_servos_and_settings(self):
        d, sim, fc = make_driver(); sim.kill(12)
        with self.assertRaises(DriverError) as c: d.connect()
        self.assertIn("12", str(c.exception))
        d, sim, fc = make_driver(); sim.servos[3]._set(0, 2, 1020)
        with self.assertRaises(DriverError) as c: d.connect()
        self.assertIn("model", str(c.exception))
        d, sim, fc = make_driver(); sim.servos[2]._set(10, 1, 0x04)                # femur with the coxa's drive mode: would run backwards
        with self.assertRaises(DriverError) as c: d.connect()
        self.assertIn("drive mode", str(c.exception))
        d, sim, fc = make_driver(); sim.servos[1]._set(11, 1, 1)
        with self.assertRaises(DriverError) as c: d.connect()
        self.assertIn("operating mode", str(c.exception))
        d, sim, fc = make_driver(); sim.servos[4]._set(20, 4, 100)
        with self.assertRaises(DriverError) as c: d.connect()
        self.assertIn("homing offset", str(c.exception))
        d, sim, fc = make_driver(verify_servo_config=False); sim.servos[2]._set(10, 1, 0x04); d.connect()   # opt-out works
        self.assertEqual(sim.writes_seen(), [])

    def test_conversions(self):
        d, sim, fc = make_driver()
        self.assertEqual(d.to_ticks(0.0), 2048); self.assertEqual(d.to_ticks(math.pi / 2), 3072); self.assertEqual(d.to_ticks(-math.pi / 2), 1024)
        for a in (-1.7, -0.3, 0.0, 0.77, 2.1): self.assertAlmostEqual(d.to_angle(d.to_ticks(a)), a, delta=0.0008)

    def test_enable_torque_copies_present_into_goal_first(self):
        d, sim, fc = make_driver(); d.connect()
        for s in sim.servos.values(): s._set(116, 4, 3300)                         # stale goal far from the present position
        before = sim.positions(); d.enable_torque()
        log = sim.log
        goal_i = max(k for k, e in enumerate(log) if e[0] == INST_SYNC_WRITE and struct.unpack("<H", e[2][:2])[0] == 116)
        torque_i = min(k for k, e in enumerate(log) if e[0] == INST_SYNC_WRITE and struct.unpack("<H", e[2][:2])[0] == 64)
        self.assertLess(goal_i, torque_i)
        fc.advance(1.0); sim.positions(); d.read_joints(); fc.advance(1.0); d.read_joints()
        for i, p in sim.positions().items(): self.assertAlmostEqual(p, before[i], delta=1.0)     # nothing moved
        self.assertTrue(all(s.torque for s in sim.servos.values()))

    def test_enable_refuses_unsafe_situations(self):
        d, sim, fc = make_driver(); d.connect(); sim.kill(6)
        with self.assertRaises(DriverError): d.enable_torque()
        self.assertFalse(any(s.torque for s in sim.servos.values()))
        d, sim, fc = make_driver(); d.connect(); sim.inject_hw_error(8, 1 << 5)
        with self.assertRaises(DriverError) as c: d.enable_torque()
        self.assertIn("latched", str(c.exception)); self.assertFalse(any(s.torque for s in sim.servos.values()))

    def test_write_joints_clamps_and_converts(self):
        d, sim, fc = make_driver(); d.connect(); d.enable_torque()
        q = dict(d.q); q["left_front"] = (0.2, 9.0, -9.0); d.write_joints(q)
        ids = GEO.servo_ids["left_front"]
        self.assertEqual(sim.servos[ids[0]].goal, 2048 + int(round(0.2 * 4096 / (2 * math.pi))))
        self.assertEqual(sim.servos[ids[1]].goal, d.to_ticks(GEO.limits[1][1])); self.assertEqual(sim.servos[ids[2]].goal, d.to_ticks(GEO.limits[2][0]))
        n = len(sim.log); d.disable_torque(); d.write_joints(q); self.assertEqual(len([e for e in sim.log[n:] if e[0] == INST_SYNC_WRITE]), 1)   # only the torque-off write

    def test_missed_replies_tolerated_then_reported(self):
        d, sim, fc = make_driver(max_missed_cycles=4); d.connect(); sim.kill(4)
        for _ in range(4): d.read_joints()                                          # last known position reused
        sim.revive(4); d.read_joints(); sim.kill(4)
        for _ in range(4): d.read_joints()
        with self.assertRaises(DriverError) as c: d.read_joints()
        self.assertIn("servo 4", str(c.exception))
        d, sim, fc = make_driver(); d.connect(); sim.drop[10] = 1; d.read_joints()  # a single dropped reply is retried within the same cycle
        self.assertEqual(d.missed[10], 0)

    def test_hardware_error_raises_with_reason(self):
        d, sim, fc = make_driver(); d.connect(); d.enable_torque(); sim.inject_hw_error(7, 1 << 5)
        with self.assertRaises(DriverError) as c: d.read_joints()
        self.assertIn("servo 7", str(c.exception)); self.assertIn("overload", str(c.exception))
        d.disable_torque(); self.assertFalse(any(s.torque for s in sim.servos.values()))

    def test_disable_torque_confirms_and_retries(self):
        d, sim, fc = make_driver(); d.connect(); d.enable_torque()
        for i in (1, 2, 3): sim.drop[i] = 2                                        # verification replies lost twice
        d.disable_torque(); self.assertFalse(any(s.torque for s in sim.servos.values()))
        d.enable_torque(); sim.kill(9)
        with self.assertRaises(DriverError): d.disable_torque()                   # cannot confirm -> says so
        self.assertEqual([i for i, s in sim.servos.items() if s.torque], [9])      # every servo that can listen is off; the dead one cannot be told

    def test_telemetry_units(self):
        d, sim, fc = make_driver(); d.connect()
        for s in sim.servos.values(): s.advance = (lambda s: lambda dt: setattr(s, "current_ma", 100.0))(s); s.temp = 41.0
        sim.supply_v = 12.0; fc.advance(0.01); d.read_joints(); h = d.health()
        self.assertAlmostEqual(h["current_a"], 18 * 0.1, delta=0.1); self.assertEqual(h["temp_max_c"], 41.0)
        self.assertGreater(h["voltage_v"], 11.0); self.assertLessEqual(h["voltage_v"], 12.0)
        for k in ("bus_cycle_ms", "bus_timeouts", "voltage_min_v", "current_peak_a", "writes"): self.assertIn(k, h)
        self.assertTrue(h["simulated_supply"])

class RobotThroughDriver(unittest.TestCase):
    def rig(self):
        d, sim, fc = make_driver(); cfg = json.loads(json.dumps(CFG)); cfg["safety"]["max_joint_speed_dps"] = 250.0
        r = Robot(cfg, d); r.start(); return r, d, sim, fc
    def run_for(self, r, fc, s, dt=0.02):
        for _ in range(int(s / dt)): fc.advance(dt); r.step(dt)

    def test_stand_walk_sit_tracks_commands(self):
        r, d, sim, fc = self.rig()
        self.assertEqual(sim.writes_seen(), [])
        r.command({"type": "stand"}); self.run_for(r, fc, 8); self.assertEqual(r.snapshot()["state"], "STANDING")
        worst = 0.0
        for k in range(300):
            r.command({"type": "move", "x": 1.0, "y": 0.0, "w": 0.3}); fc.advance(0.02); r.step(0.02)
            if k > 50:
                for n in GEO.leg_order:
                    for j, i in enumerate(GEO.servo_ids[n]):
                        worst = max(worst, abs(d.to_angle(sim.servos[i].pos) - r.q_cmd[n][j]))
        self.assertLess(math.degrees(worst), 25.0)                                 # lag only: speed x 0.08 s lag is up to ~19 deg; a sign/unit error would be 50+
        self.assertEqual(r.snapshot()["state"], "WALKING")
        r.command({"type": "sit"}); self.run_for(r, fc, 12); self.assertEqual(r.snapshot()["state"], "SLEEP")
        self.assertTrue(all(s.torque for s in sim.servos.values()))                # holds the folded pose

    def test_estop_cuts_every_servo(self):
        r, d, sim, fc = self.rig(); r.command({"type": "stand"}); self.run_for(r, fc, 8)
        r.command({"type": "estop"}); self.assertFalse(any(s.torque for s in sim.servos.values())); self.assertEqual(r.snapshot()["state"], "FAULT")

    def test_dead_servo_or_hardware_error_while_walking_faults_safely(self):
        r, d, sim, fc = self.rig(); r.command({"type": "stand"}); self.run_for(r, fc, 8)
        for k in range(40): r.command({"type": "move", "x": 1.0, "y": 0, "w": 0}); fc.advance(0.02); r.step(0.02)
        sim.kill(11)
        for k in range(30):
            try: r.command({"type": "move", "x": 1.0, "y": 0, "w": 0})
            except Exception: pass
            fc.advance(0.02); r.step(0.02)
        s = r.snapshot(); self.assertEqual(s["state"], "FAULT"); self.assertIn("11", s["fault"])
        self.assertFalse(any(sv.torque for i, sv in sim.servos.items() if i != 11))
        r, d, sim, fc = self.rig(); r.command({"type": "stand"}); self.run_for(r, fc, 8)
        sim.inject_hw_error(3, 1 << 5); self.run_for(r, fc, 0.1)
        s = r.snapshot(); self.assertEqual(s["state"], "FAULT"); self.assertIn("overload", s["fault"])
        from pxhex.robot import CommandError
        r.command({"type": "estop"}); self.assertIn("overload", r.snapshot()["fault"])                # E-STOP on top does not hide the reason
        self.run_for(r, fc, 1.0); self.assertIsNotNone(r.snapshot()["driver"].get("voltage_v"))     # the other servos are still read
        with self.assertRaises(CommandError): r.command({"type": "stand"})
        self.assertIn("servo 3 (left back tibia)", r.command({"type": "clear"})); self.assertEqual(r.snapshot()["state"], "SLEEP")     # clear restarts it
        self.assertEqual(sim.servos[3].hw_error, 0); self.assertFalse(any(sv.torque for sv in sim.servos.values()))
        r.estop("x"); sim.inject_hw_error(3, 1 << 4)                              # electrical shock: not restarted, stays in FAULT, says why
        with self.assertRaises(CommandError) as c: r.command({"type": "clear"})
        self.assertIn("electrical shock", str(c.exception)); self.assertEqual(r.snapshot()["state"], "FAULT")
        with self.assertRaises(CommandError): r.command({"type": "stand"})
        self.assertFalse(any(sv.torque for sv in sim.servos.values()))
        sim.servos[3].hw_error = 0; r.command({"type": "clear"}); r.command({"type": "stand"})   # once the servo is healthy again, it works
        self.assertTrue(all(sv.torque for sv in sim.servos.values()))

    def test_servo_power_switch_off_and_on(self):
        r, d, sim, fc = self.rig(); self.run_for(r, fc, 1)
        for i in IDS: sim.kill(i)
        self.run_for(r, fc, 2); s = r.snapshot()
        self.assertEqual(s["state"], "FAULT"); self.assertIn("power switched off", s["fault"])
        self.assertIsNone(s["driver"].get("voltage_v")); self.assertAlmostEqual(r.supply_a, 0.31, 2)
        n = r.battery.mah_used; self.run_for(r, fc, 3.6); self.assertGreater(r.battery.mah_used, n)
        from pxhex.robot import CommandError
        with self.assertRaises(CommandError) as c: r.command({"type": "clear"})
        self.assertIn("power switched off", str(c.exception))
        for i in IDS: sim.revive(i); sim.servos[i].reg[64] = 0
        self.run_for(r, fc, 1); self.assertIsNotNone(r.snapshot()["driver"].get("voltage_v"))
        r.command({"type": "clear"}); r.command({"type": "stand"}); self.run_for(r, fc, 8); self.assertEqual(r.snapshot()["state"], "STANDING")

    def test_pose_left_by_a_script_sits_down_before_a_servo_overloads(self):
        r, d, sim, fc = self.rig(); r.command({"type": "stand"}); self.run_for(r, fc, 8); r.command({"type": "sit"}); self.run_for(r, fc, 8)
        r.state = "SCRIPTED"; r.q_cmd = dict(r.q_meas)
        if not r.torque_on: r._power_up()
        real = d.servo_data
        def loaded():
            out = real(); out["right_back"]["cur_ma"][1] = 26.9 * 66; return out
        d.servo_data = loaded
        self.run_for(r, fc, 1.0); self.assertEqual(r.state, "SCRIPTED")
        self.run_for(r, fc, 1.0); self.assertEqual(r.state, "SITTING"); self.assertIn("right back femur", r.script.log[-1][1])

class BenchTool(unittest.TestCase):
    def setUp(self):
        sys.path.insert(0, ROOT)
        import hwtest; self.hw = hwtest

    def test_status_bench_and_reports(self):
        with tempfile.TemporaryDirectory() as td:
            out = os.path.join(td, "s.json")
            self.assertEqual(self.hw.main(["--simbus", "--out", out, "status"]), 0)
            with open(out) as f: rep = json.load(f)
            self.assertEqual(len(rep["result"]["servos"]), 18); self.assertTrue(rep["simulated"])
            self.assertEqual(self.hw.main(["--simbus", "bench", "--count", "50"]), 0)

    def test_leg_test_moves_only_that_leg_and_reports(self):
        d, sim, fc = make_driver(); d.connect(); n0 = len(sim.log)
        res = self.hw.run_leg_test(d, GEO, "left_front", 8.0, 1.0, 5.0, sleep=fc.advance, say=lambda *a: None)
        self.assertIsNone(res["aborted"]); self.assertEqual(set(res["joints"]), {"coxa", "femur", "tibia"})
        for j in res["joints"].values():
            self.assertTrue(j["direction_ok"]); self.assertLess(j["max_err_deg"], 8.0)
        ids = set(GEO.servo_ids["left_front"])
        for inst, pid, params in sim.log[n0:]:
            if inst == INST_SYNC_WRITE:
                body = params[4:]; n = struct.unpack("<H", params[2:4])[0]
                sent = set(bytearray(body[k] for k in range(0, len(body), 1 + n)))
                self.assertTrue(sent <= ids, "wrote to servos outside the leg: %s" % (sent - ids))
        self.assertFalse(any(s.torque for s in sim.servos.values()))               # limp again afterwards

    def test_leg_test_to_stand_from_a_sagged_folded_leg(self):
        d, sim, fc = make_driver(); d.connect(); ids = GEO.servo_ids["right_front"]
        for i, deg in zip(ids, (-2.3, -83.1, 85.0)): sim.servos[i].pos = int(round(2048 + deg * 4096 / 360.0))      # sagged, tibia near its limit
        d.read_joints()
        stand = (0.0, math.radians(-47.5), math.radians(67.5))
        res = self.hw.run_leg_test(d, GEO, "right_front", 8.0, 1.0, 5.0, sleep=fc.advance, say=lambda *a: None, stand_q=stand)
        self.assertIsNone(res["aborted"]); self.assertEqual(res["start_deg"][2], 85.0)
        for jn, j in res["joints"].items():
            self.assertGreater(j["amplitude_deg"], 7.0, jn); self.assertTrue(j["direction_ok"])
        self.assertFalse(any(s.torque for s in sim.servos.values()))
        # a leg that cannot follow while lifting is stopped
        d, sim, fc = make_driver(); d.connect(); sim.servos[ids[1]].lag = 1000.0
        sim.servos[ids[1]].pos = int(round(2048 - 83.1 * 4096 / 360.0)); d.read_joints()
        res = self.hw.run_leg_test(d, GEO, "right_front", 8.0, 1.0, 5.0, sleep=fc.advance, say=lambda *a: None, stand_q=stand)
        self.assertIn("not following", res["aborted"]); self.assertFalse(any(s.torque for s in sim.servos.values()))

    def test_leg_test_aborts_on_blocked_joint_dead_servo_and_high_current(self):
        d, sim, fc = make_driver(); d.connect(); ids = GEO.servo_ids["right_middle"]
        for i, deg in zip(ids, (0.0, -47.5, 67.5)): sim.servos[i].pos = int(round(2048 + deg * 4096 / 360.0))     # start from the standing pose so there is room to move
        d.read_joints()
        sim.servos[ids[1]].lag = 1000.0                                            # joint that will not follow (blocked)
        res = self.hw.run_leg_test(d, GEO, "right_middle", 8.0, 1.0, 5.0, sleep=fc.advance, say=lambda *a: None)
        self.assertIn("not following", res["aborted"]); self.assertFalse(any(s.torque for s in sim.servos.values()))
        d, sim, fc = make_driver(); d.connect()
        orig = sim.servos[GEO.servo_ids["left_back"][0]]; orig.current_ma = 0.0
        for s in sim.servos.values(): s.advance = (lambda s=s: (lambda dt: setattr(s, "current_ma", 900.0)))()
        res = self.hw.run_leg_test(d, GEO, "left_back", 8.0, 1.0, 0.5, sleep=fc.advance, say=lambda *a: None)
        self.assertIn("current", res["aborted"]); self.assertFalse(any(s.torque for s in sim.servos.values()))
        d, sim, fc = make_driver(); d.connect(); ids = GEO.servo_ids["left_middle"]
        def die(dt, s=sim.servos[ids[0]], real=sim.servos[ids[0]].advance):
            real(dt); fc.t > 1000.5 and setattr(s, "alive", False)
        sim.servos[ids[0]].advance = die
        res = self.hw.run_leg_test(d, GEO, "left_middle", 8.0, 1.0, 5.0, sleep=fc.advance, say=lambda *a: None)
        self.assertIn("not answering", res["aborted"])

    def test_leg_command_needs_confirmation_and_reboot_clears_error(self):
        # Pretend there is NO person at a keyboard, whatever the test runner is attached to, so the tool must refuse
        # instead of waiting at a "Type MOVE" prompt (a real terminal used to make this test hang).
        import unittest.mock as um
        with um.patch.object(sys.stdin, "isatty", return_value=False), um.patch("builtins.input", side_effect=AssertionError("must not prompt")):
            self.assertEqual(self.hw.main(["--simbus", "leg", "left_front"]), 1)       # no tty, no --confirm-move: refuses, moves nothing
            self.assertEqual(self.hw.main(["--simbus", "leg", "nonexistent"]), 1)
        d, sim, fc = make_driver(); d.connect(); sim.inject_hw_error(5, 1 << 5)
        class A: id = 5; yes = True
        res = self.hw.cmd_reboot(A, d, GEO); self.assertEqual(res["hw_error_after"], 0); self.assertEqual(d.read_joints() is not None, True)

    def test_reboot_works_when_connect_refuses_because_of_the_very_error(self):
        import unittest.mock as um
        d, sim, fc = make_driver(); sim.inject_hw_error(5, 1 << 5)
        with self.assertRaises(Exception): d.connect()                        # the latched error makes connect() refuse
        d2, sim2, fc2 = make_driver(); sim2.inject_hw_error(5, 1 << 5)
        with um.patch.object(self.hw, "make_driver", return_value=d2):
            self.assertEqual(self.hw.main(["--simbus", "reboot", "5", "--yes"]), 0)
        self.assertEqual(sim2.servos[5].hw_error, 0)

class RunPy(unittest.TestCase):
    def test_hardware_flag_needs_a_bus_but_no_keyboard(self):
        # the YES moved from the terminal to the web page, so a missing keyboard is fine; a missing bus is not
        run = os.path.join(ROOT, "run.py")
        cfgp = os.path.join(tempfile.mkdtemp(), "c.json"); c = json.loads(json.dumps(CFG)); c["hardware"]["port"] = "/dev/does-not-exist"
        with open(cfgp, "w") as f: json.dump(c, f)
        p = subprocess.run([sys.executable, run, "--hardware", "--config", cfgp], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=20,
                           env=dict(os.environ, HOME=tempfile.mkdtemp()))
        self.assertEqual(p.returncode, 1); self.assertIn(b"cannot open the servo bus", p.stdout); self.assertNotIn(b"person at the keyboard", p.stdout)

    def test_simbus_full_stack_and_graceful_sit_on_ctrl_c(self):
        run = os.path.join(ROOT, "run.py")
        home = tempfile.mkdtemp()                                                    # keep the battery counter file out of the real home folder
        proc = subprocess.Popen([sys.executable, run, "--simbus", "--port", "8791", "--no-gamepad"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=dict(os.environ, HOME=home))
        def get(path): return json.loads(urllib.request.urlopen("http://127.0.0.1:8791" + path, timeout=5).read())
        def post(o): return json.loads(urllib.request.urlopen(urllib.request.Request("http://127.0.0.1:8791/api/cmd", data=json.dumps(o).encode()), timeout=5).read())
        try:
            for _ in range(50):
                try: info = get("/api/info"); break
                except Exception: time.sleep(0.2)
            else: self.fail("server did not start")
            self.assertTrue(info["simulation"]); self.assertIn("SIMBUS", info["driver"])
            self.assertTrue(info["needs_arm"]); self.assertFalse(get("/api/state")["armed"])
            with self.assertRaises(urllib.error.HTTPError): post({"type": "stand"})            # locked: refused until YES is pressed in the page
            time.sleep(0.3); self.assertEqual(get("/api/state")["state"], "SLEEP")
            self.assertTrue(post({"type": "arm"})["ok"]); self.assertTrue(get("/api/state")["armed"])
            self.assertTrue(post({"type": "stand"})["ok"])
            end = time.time() + 15
            while time.time() < end and get("/api/state")["state"] != "STANDING": time.sleep(0.1)
            self.assertEqual(get("/api/state")["state"], "STANDING")
            for _ in range(15): post({"type": "move", "x": 1, "y": 0, "w": 0}); time.sleep(0.05)
            st = get("/api/state"); self.assertIn("bus_cycle_ms", st["driver"]); self.assertGreater(st["driver"]["current_a"], 0.5)
            proc.send_signal(signal.SIGINT)                                          # must sit down first, then exit cleanly
            out = proc.communicate(timeout=30)[0]
            self.assertEqual(proc.returncode, 0); self.assertIn(b"sitting the robot down", out); self.assertIn(b"LOCKED", out)
            with open(os.path.join(home, ".pxhex", "battery.json")) as f: self.assertGreater(json.load(f)["mah_used"], 0.0)     # counter saved on exit
        finally:
            if proc.poll() is None: proc.kill()

if __name__ == "__main__":
    unittest.main()


class SerialOverPty(unittest.TestCase):
    """The real SerialTransport (termios raw mode, select, flush, lock) talking to emulated servos through a pseudo-terminal."""
    def setUp(self):
        import pty, tty
        self.master, self.slave = pty.openpty()
        tty.setraw(self.master)
        self.path = os.ttyname(self.slave)
        self.sim, self.fc = make_bus(clock=time.monotonic) if False else (None, None)
        drive = dict((i, 0x05 if j > 0 else 0x04) for n in GEO.leg_order for j, i in enumerate(GEO.servo_ids[n]))
        ticks = dict((i, int(round(2048 + GEO.sleep[j] * 4096 / (2 * math.pi)))) for n in GEO.leg_order for j, i in enumerate(GEO.servo_ids[n]))
        self.sim = SimServoBus(IDS, drive, start_ticks=ticks)
        self.stop = threading.Event()
        def pump():
            import select
            while not self.stop.is_set():
                r, _, _ = select.select([self.master], [], [], 0.02)
                if r:
                    try: data = os.read(self.master, 4096)
                    except OSError:
                        time.sleep(0.01); continue      # no slave open for a moment (EIO on some kernels): keep waiting
                    self.sim.write(data)
                    out = self.sim.read_some(0)
                    if out: os.write(self.master, out)
        self.th = threading.Thread(target=pump, daemon=True); self.th.start()

    def tearDown(self):
        self.stop.set(); self.th.join(2)
        for fd in (self.master, self.slave):
            try: os.close(fd)
            except OSError: pass

    def test_driver_over_a_real_serial_port(self):
        # keep our own slave handle open the whole time: on some kernels (the Pi's 5.4) the master side reports EIO once no slave is open
        d = DynamixelDriver(GEO, dict(CFG["hardware"], port=self.path, bus_base_timeout_s=0.3))   # a pty plus a Python thread is far slower than a real servo bus
        d.connect()
        self.assertEqual(self.sim.writes_seen(), [])
        d.enable_torque()
        q = dict(d.q); q["left_front"] = (0.1, -0.8, 1.0); d.write_joints(q)
        end = time.monotonic() + 8.0       # wait until it arrives (a loaded machine is slow here); do not assume a fixed time
        while time.monotonic() < end:
            d.read_joints(); time.sleep(0.02)
            if abs(d.q["left_front"][0] - 0.1) < 0.02 and abs(d.q["left_front"][1] + 0.8) < 0.02: break
        i = GEO.servo_ids["left_front"]
        self.assertAlmostEqual(d.q["left_front"][0], 0.1, delta=0.03); self.assertAlmostEqual(d.q["left_front"][1], -0.8, delta=0.03)
        # values that contain the bytes a cooked terminal would mangle (0x0a 0x0d 0x03 0x11 0x13 0xff 0xfd)
        for v in (0x0A0D, 0x0311, 0x13FF, 0xFFFD):
            self.assertEqual(d.bus.write(i[0], 116, struct.pack("<i", v & 0xFFFF)), 0)
            self.assertEqual(struct.unpack("<i", d.bus.read(i[0], 116, 4)[1])[0], v & 0xFFFF)
        t0 = time.monotonic(); [d.read_joints() for _ in range(50)]; per = (time.monotonic() - t0) / 50
        self.assertLess(per, 0.25)      # only a sanity bound: a pseudo-terminal plus a Python thread says nothing about the real bus (hwtest bench measures that)
        d.disable_torque(); self.assertFalse(any(s.torque for s in self.sim.servos.values())); d.close()

    def test_second_opener_is_refused(self):
        from pxhex.dynamixel import SerialTransport, BusError
        a = SerialTransport(self.path)
        with self.assertRaises(BusError) as c: SerialTransport(self.path)
        self.assertIn("already in use", str(c.exception)); a.close()
        b = SerialTransport(self.path); b.close()                                          # free again after close
