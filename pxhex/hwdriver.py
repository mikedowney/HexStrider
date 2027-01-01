"""Real servo driver: 18 Dynamixel XL430-W250-T on one U2D2 bus.

Design rules (every one of them exists because the alternative can hurt the robot):
  * connect() only reads: it checks every servo's model, operating mode, drive mode and homing offset against what the
    joint-angle conversion assumes, and writes nothing.
  * enable_torque() reads every servo, copies the present position into the goal position BEFORE torque comes on, and
    verifies that nothing moved. A stale goal can therefore never make a leg jump.
  * One bus cycle per control tick: a single sync read (position, current, voltage, temperature for all servos) and a
    single sync write of goal positions.
  * A missed reply is tolerated for a few cycles (last known position is reused); a servo that stays silent, or a servo
    that reports a hardware error, raises DriverError, which the robot turns into a fault with torque off.
  * No EEPROM writes, ever. Only RAM registers (torque, profile, goal) are touched.
  * A servo that latched a hardware error is NOT cleared automatically: enable_torque() refuses until a person has looked
    (tools: hwtest.py reboot <id>).
"""
import math
import struct
import time

from .drivers import Driver
from .dynamixel import Bus, SerialTransport, BusError

R_ID, R_DRIVE_MODE, R_OP_MODE, R_HOMING = 7, 10, 11, 20
R_TORQUE, R_HW_ERROR = 64, 70
R_PROFILE_ACC, R_GOAL_POS, R_PRESENT = 108, 116, 126
PRESENT_LEN = 21                       # 126..146: current, velocity, position, trajectory, voltage, temperature
HW_ERRORS = {0: "input voltage", 2: "overheating", 3: "motor encoder", 4: "electrical shock", 5: "overload"}
TICKS_PER_REV = 4096.0
MA_PER_UNIT = 2.69
MODEL_XL430_W250 = 1060


class DriverError(Exception):
    pass


def describe_hw_error(bits):
    names = [n for b, n in sorted(HW_ERRORS.items()) if bits & (1 << b)]
    return ", ".join(names) if names else "0x%02x" % bits


class DynamixelDriver(Driver):
    is_simulation = False

    def __init__(self, geo, hw=None, transport=None, clock=time.monotonic):
        hw = hw or {}
        self.geo = geo
        self.hw = hw
        self.clock = clock
        self.port = hw.get("port", "/dev/ttyDXL")
        self.baud = int(hw.get("baud", 1000000))
        self.expected_model = int(hw.get("expected_model", MODEL_XL430_W250))
        self.profile_vel = int(hw.get("profile_velocity", 0))
        self.profile_acc = int(hw.get("profile_acceleration", 0))
        self.max_missed = int(hw.get("max_missed_cycles", 5))
        self.verify_cfg = bool(hw.get("verify_servo_config", True))
        self.zero = int(hw.get("zero_ticks", 2048))
        self.max_enable_jump = math.radians(float(hw.get("max_enable_jump_deg", 3.0)))
        self.transport = transport
        self.bus = None
        self.legs = list(geo.leg_order)
        self.ids = {}                                   # leg -> (coxa, femur, tibia) servo ids
        for n in self.legs:
            self.ids[n] = tuple(int(i) for i in geo.servo_ids[n])
        self.all_ids = [i for n in self.legs for i in self.ids[n]]
        self.joint_of = dict((i, (n, j)) for n in self.legs for j, i in enumerate(self.ids[n]))
        self.active_ids = []                            # servos that currently have torque (all, or one leg in tests)
        self.torque = False
        self.is_simulation = bool(getattr(transport, "is_simulation", False))
        self.name = ("SIMBUS (protocol-level simulation, no hardware)" if self.is_simulation
                     else "Dynamixel XL430 x%d on %s @ %d baud" % (len(self.all_ids), self.port, self.baud))
        self.q = dict((n, tuple(geo.sleep)) for n in self.legs)         # last known joint angles
        self.missed = dict((i, 0) for i in self.all_ids)
        self.tele = {}
        self.silent = 0                                 # servos that did not answer the last tolerant read (all of them = servo power off)
        self.static = dict((i, {}) for i in self.all_ids)     # read once at connect: model, firmware, operating mode, drive mode, homing offset
        self.live = {}                                       # read every cycle
        self.v_min = None
        self.i_peak = 0.0
        self.cycle_ms = 0.0
        self.cycle_max_ms = 0.0
        self.cycles = 0
        self.writes = 0
        self.latency_ms = None
        self.low_latency = None
        self.last_goal = {}

    # ------------------------------------------------------------------ conversions
    def to_ticks(self, angle):
        return int(round(self.zero + angle * TICKS_PER_REV / (2.0 * math.pi)))

    def to_angle(self, ticks):
        return (ticks - self.zero) * 2.0 * math.pi / TICKS_PER_REV

    # ------------------------------------------------------------------ lifecycle
    def connect(self):
        if self.transport is None:
            try:
                self.transport = SerialTransport(self.port, self.baud)
            except (OSError, BusError) as e:
                raise DriverError("cannot open the servo bus %s: %s" % (self.port, e))
            self.latency_ms = self.transport.latency_timer_ms()
            self.low_latency = self.transport.low_latency
        self.bus = Bus(self.transport, base_timeout_s=float(self.hw.get("bus_base_timeout_s", 0.006)), clock=self.clock)
        found = {}
        for attempt in range(3):
            for i in self.all_ids:
                if i not in found:
                    r = self.bus.ping(i)
                    if r:
                        found[i] = r
        for i, r in found.items():
            self.static[i].update({"model": r[0], "fw": r[1]})
        missing = [i for i in self.all_ids if i not in found]
        if missing:
            raise DriverError("servos not answering: %s (power on? cable? another program using the bus?)" % missing)
        bad = [i for i in self.all_ids if found[i][0] != self.expected_model]
        if bad:
            raise DriverError("unexpected servo model on id %s (got %s, expected %d)" %
                              (bad, [found[i][0] for i in bad], self.expected_model))
        if self.verify_cfg:
            self._verify_servo_config()
        self.read_joints(strict=True)

    def close(self):
        if self.bus:
            self.bus.close()
        self.bus = None

    def _verify_servo_config(self):
        """The angle conversion assumes: position mode, no homing offset, coxa drive mode normal, femur/tibia reversed."""
        problems = []
        for i in self.all_ids:
            n, j = self.joint_of[i]
            op = self._read_retry(i, R_OP_MODE, 1)
            dm = self._read_retry(i, R_DRIVE_MODE, 1)
            ho = self._read_retry(i, R_HOMING, 4)
            if op is not None: self.static[i]["op_mode"] = op[0]
            if dm is not None: self.static[i]["drive"] = dm[0]
            if ho is not None: self.static[i]["homing"] = struct.unpack("<i", ho)[0]
            if op is None or dm is None or ho is None:
                problems.append("servo %d: could not read its settings" % i)
                continue
            if op[0] != 3:
                problems.append("servo %d (%s): operating mode %d, needs 3 (position)" % (i, n, op[0]))
            want_reversed = (j > 0)
            if bool(dm[0] & 1) != want_reversed:
                problems.append("servo %d (%s joint %d): drive mode %d would run the joint the wrong way" % (i, n, j, dm[0]))
            if struct.unpack("<i", ho)[0] != 0:
                problems.append("servo %d (%s): homing offset %d is not 0" % (i, n, struct.unpack("<i", ho)[0]))
        if problems:
            raise DriverError("servo settings do not match the software: " + "; ".join(problems))

    def _read_retry(self, i, addr, n, tries=3):
        for _ in range(tries):
            r = self.bus.read(i, addr, n)
            if r is not None:
                return r[1]
        return None

    # ------------------------------------------------------------------ bus cycle
    def _read_block(self, ids, tries=2):
        """Sync read of the present block with a retry for servos that did not answer. -> {id: (err, data)}"""
        got = self.bus.sync_read(ids, R_PRESENT, PRESENT_LEN)
        for _ in range(tries - 1):
            miss = [i for i in ids if i not in got]
            if not miss:
                break
            got.update(self.bus.sync_read(miss, R_PRESENT, PRESENT_LEN))
        return got

    def name_of(self, i):
        n, j = self.joint_of[i]
        return "servo %d (%s %s)" % (i, n.replace("_", " "), ("coxa", "femur", "tibia")[j])

    def read_faulted(self):
        """What can still be read while the robot is in FAULT: servos that are silent or report an error do not stop the others."""
        return self.read_joints(tolerant=True)

    def clear_errors(self):
        """Restart servos that locked themselves after an overload or a supply voltage error. Torque must be off. -> names of the restarted ones.
        Overheating, encoder and electrical errors are left alone: those need a look at the servo first."""
        if self.torque:
            raise DriverError("torque is on")
        done = []
        for i, (err, _) in sorted(self._read_block(self.all_ids).items()):
            if not err & 0x80:
                continue
            bits = self._hw_error_bits(i)
            if not bits or bits & ~(1 << 5 | 1 << 0):
                raise DriverError("%s reports a hardware error: %s. Let it cool and check it, then switch the servo power off and on" % (self.name_of(i), describe_hw_error(bits)))
            self.bus.reboot(i)
            for _ in range(20):                               # it is back after about half a second
                time.sleep(0.1)
                if self.bus.ping(i) and self._read_retry(i, R_HW_ERROR, 1) == b"\x00":
                    break
            else:
                raise DriverError("%s did not come back after a restart: switch the servo power off and on" % self.name_of(i))
            done.append("%s, %s" % (self.name_of(i), describe_hw_error(bits)))
        return done

    def read_joints(self, strict=False, tolerant=False):
        t0 = self.clock()
        got = self._read_block(self.all_ids, tries=3 if strict else 1 if tolerant else 2)
        self.silent = len(self.all_ids) - len(got)
        amps_units = 0
        volts, temps = [], []
        for i in self.all_ids:
            n, j = self.joint_of[i]
            if i not in got:
                self.missed[i] += 1
                if tolerant:
                    self.live.pop(i, None)
                    continue
                if strict or self.missed[i] > self.max_missed:
                    if not got:
                        raise DriverError("no servo answers: is the servo power switched off?")
                    raise DriverError("%s is not answering" % self.name_of(i))
                continue
            self.missed[i] = 0
            err, d = got[i]
            if err & 0x80 and not tolerant:                       # hardware error alert
                raise DriverError("%s reports a hardware error: %s" % (self.name_of(i), describe_hw_error(self._hw_error_bits(i))))
            if err & 0x7F and not tolerant:
                raise DriverError("servo %d (%s) status error code %d" % (i, n, err & 0x7F))
            cur = struct.unpack_from("<h", d, 0)[0]
            pos = struct.unpack_from("<i", d, 6)[0]
            volts.append(struct.unpack_from("<H", d, 18)[0] / 10.0)
            temps.append(d[20])
            amps_units += abs(cur)
            self.live[i] = {"cur_ma": cur * MA_PER_UNIT, "vel_dps": struct.unpack_from("<i", d, 2)[0] * 0.229 * 6.0,
                            "pos_deg": math.degrees(self.to_angle(pos)), "goal_deg": math.degrees(self.to_angle(struct.unpack_from("<i", d, 14)[0])),
                            "volt_v": struct.unpack_from("<H", d, 18)[0] / 10.0, "temp_c": d[20]}
            qs = list(self.q[n])
            qs[j] = self.to_angle(pos)
            self.q[n] = tuple(qs)
        if volts:
            v = sum(volts) / len(volts)
            a = amps_units * MA_PER_UNIT / 1000.0
            self.v_min = v if self.v_min is None else min(self.v_min, v)
            self.i_peak = max(self.i_peak, a)
            self.tele = {"voltage_v": round(v, 2), "current_a": round(a, 2), "temp_max_c": float(max(temps))}
        elif tolerant:
            self.tele = {}                                        # nobody answers: the last voltage says nothing any more
        dt = (self.clock() - t0) * 1000.0
        self.cycles += 1
        self.cycle_ms = dt if self.cycles == 1 else 0.95 * self.cycle_ms + 0.05 * dt
        self.cycle_max_ms = max(self.cycle_max_ms, dt)
        return dict(self.q)

    MODE_NAMES = {0: "current", 1: "velocity", 3: "position", 4: "extended position", 5: "current-based position", 16: "PWM"}

    def servo_data(self):
        """Everything read from each servo, per leg: [coxa, femur, tibia] lists (None where not read)."""
        out = {}
        for n in self.legs:
            ids = self.ids[n]
            def col(fn):
                return [fn(i) for i in ids]
            def live(k, nd=1):
                return col(lambda i: round(self.live[i][k], nd) if i in self.live else None)
            def stat(k):
                return col(lambda i: self.static[i].get(k))
            out[n] = {"id": list(ids), "pos_deg": live("pos_deg", 2), "goal_deg": live("goal_deg", 2), "cur_ma": live("cur_ma", 0),
                      "vel_dps": live("vel_dps", 1), "temp_c": live("temp_c", 0), "volt_v": live("volt_v", 1),
                      "torque": [bool(self.torque and i in self.active_ids) for i in ids],
                      "model": stat("model"), "fw": stat("fw"),
                      "op_mode": col(lambda i: self.MODE_NAMES.get(self.static[i].get("op_mode"), self.static[i].get("op_mode"))),
                      "drive": col(lambda i: None if self.static[i].get("drive") is None else ("reversed" if self.static[i]["drive"] & 1 else "normal")),
                      "homing": stat("homing"), "hw_error": [0, 0, 0]}
        return out

    def _hw_error_bits(self, i):
        r = self._read_retry(i, R_HW_ERROR, 1)
        return r[0] if r else 0

    def write_joints(self, q):
        if not self.torque or not self.active_ids:
            return
        items = {}
        for i in self.active_ids:
            n, j = self.joint_of[i]
            lo, hi = self.limits_for(n)[j]
            a = max(lo, min(hi, q[n][j]))                      # last line of defence: never beyond the joint limits (a little wider while curling)
            if not math.isfinite(a):
                raise DriverError("non-finite joint command for %s" % n)
            items[i] = struct.pack("<i", max(0, min(4095, self.to_ticks(a))))
        self.bus.sync_write(R_GOAL_POS, 4, items)
        self.last_goal = items
        self.writes += 1

    # ------------------------------------------------------------------ torque
    def enable_torque(self, legs=None):
        ids = self.all_ids if legs is None else [i for n in legs for i in self.ids[n]]
        if not ids:
            raise DriverError("no servos selected")
        before = self._read_block(ids, tries=3)
        missing = [i for i in ids if i not in before]
        if missing:
            raise DriverError("servos %s did not answer: torque not enabled" % missing)
        for i in ids:
            err, d = before[i]
            if err & 0x80:
                raise DriverError("servo %d (%s) has a hardware error latched (%s): torque not enabled; check it, then "
                                  "python3 hwtest.py reboot %d" % (i, self.joint_of[i][0], describe_hw_error(self._hw_error_bits(i)), i))
        pos = dict((i, struct.unpack_from("<i", before[i][1], 6)[0]) for i in ids)
        # 1. goal = present (and profile), while torque is still off
        self.bus.sync_write(R_GOAL_POS, 4, dict((i, struct.pack("<i", pos[i])) for i in ids))
        self.bus.sync_write(R_PROFILE_ACC, 8, dict((i, struct.pack("<ii", self.profile_acc, self.profile_vel)) for i in ids))
        # 2. torque on
        self.bus.sync_write(R_TORQUE, 1, dict((i, b"\x01") for i in ids))
        self.torque = True
        self.active_ids = list(ids)
        # 3. verify: torque is on and nothing jumped
        try:
            ok = self._verify_torque(ids, 1)
            if not ok:
                raise DriverError("torque did not switch on for every servo")
            after = self._read_block(ids, tries=3)
            for i in ids:
                if i not in after:
                    raise DriverError("servo %d stopped answering while enabling torque" % i)
                p2 = struct.unpack_from("<i", after[i][1], 6)[0]
                if abs(self.to_angle(p2) - self.to_angle(pos[i])) > self.max_enable_jump:
                    raise DriverError("servo %d moved %.1f deg when torque came on" % (i, math.degrees(abs(self.to_angle(p2) - self.to_angle(pos[i])))))
        except DriverError:
            try:
                self._disable(ids)
            except DriverError:
                pass
            raise
        for i in ids:
            n, j = self.joint_of[i]
            qs = list(self.q[n]); qs[j] = self.to_angle(pos[i]); self.q[n] = tuple(qs)

    def _verify_torque(self, ids, want):
        for _ in range(3):
            got = self.bus.sync_read(ids, R_TORQUE, 1)
            if all(i in got and got[i][1][0] == want for i in ids):
                return True
        return False

    def disable_torque(self, legs=None):
        """Torque off. With no argument it cuts EVERY servo (what the robot does on a stop or a fault);
        with legs=[...] only those legs (used by the one-leg bench test, which must not touch the others)."""
        ids = self.all_ids if legs is None else [i for n in legs for i in self.ids[n]]
        self._disable(ids)

    def _disable(self, ids):
        self.active_ids = [i for i in self.active_ids if i not in ids]
        self.torque = bool(self.active_ids)
        for _ in range(3):
            self.bus.sync_write(R_TORQUE, 1, dict((i, b"\x00") for i in ids))
            if self._verify_torque(ids, 0):
                return
        raise DriverError("could not confirm torque is off on every servo")

    # ------------------------------------------------------------------ for the UI
    def health(self):
        d = {"torque": self.torque, "writes": self.writes, "simulated_supply": self.is_simulation,
             "bus_cycle_ms": round(self.cycle_ms, 1), "bus_cycle_max_ms": round(self.cycle_max_ms, 1),
             "bus_timeouts": self.bus.stats["timeouts"] if self.bus else 0,
             "bus_crc_errors": self.bus.stats["crc_errors"] if self.bus else 0}
        if self.latency_ms is not None:
            d["usb_latency_ms"] = self.latency_ms
        d.update(self.tele)
        d["servos_silent"] = self.silent
        if self.v_min is not None:
            d["voltage_min_v"] = round(self.v_min, 2)
            d["current_peak_a"] = round(self.i_peak, 2)
        return d
