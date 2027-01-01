"""A simulated Dynamixel bus: emulated XL430-W250-T servos that speak the real protocol 2.0 packets.

Used for tests and for `run.py --simbus`, which drives the complete hardware path (packets, CRC, sync read/write,
torque rules, error handling) without any hardware. Fault injection hooks let the tests drop replies, corrupt
packets, kill servos and raise hardware errors.

Register layout follows the XL430-W250-T control table (addresses in bytes).
"""
import math
import struct
import time

from .dynamixel import (HEADER, INST_PING, INST_READ, INST_WRITE, INST_REG_WRITE, INST_REBOOT, INST_STATUS,
                        INST_SYNC_READ, INST_SYNC_WRITE, BROADCAST, PacketParser, build_packet, crc16)

R_ID, R_DRIVE_MODE, R_OP_MODE, R_HOMING, R_TEMP_LIMIT = 7, 10, 11, 20, 31
R_VELOCITY_LIMIT, R_MAX_POS, R_MIN_POS, R_SHUTDOWN = 44, 48, 52, 63
R_TORQUE, R_HW_ERROR = 64, 70
R_PROFILE_ACC, R_PROFILE_VEL, R_GOAL_POS = 108, 112, 116
R_PRESENT = 126                    # current(2) velocity(4) position(6..9) traj(4+4) voltage(2 @ +18) temp(1 @ +20)
TABLE_SIZE = 256


class SimXL430(object):
    def __init__(self, pid, drive_mode=0x04, pos_ticks=2048, lag_s=0.08):
        self.id = pid
        self.alive = True
        self.lag = lag_s
        self.reg = bytearray(TABLE_SIZE)
        self._set(0, 2, 1060)                      # model number
        self._set(2, 1, 47)                        # firmware
        self._set(R_ID, 1, pid)
        self._set(R_DRIVE_MODE, 1, drive_mode)
        self._set(R_OP_MODE, 1, 3)
        self._set(R_HOMING, 4, 0)
        self._set(R_TEMP_LIMIT, 1, 72)
        self._set(R_VELOCITY_LIMIT, 4, 200)
        self._set(R_MAX_POS, 4, 4095)
        self._set(R_MIN_POS, 4, 0)
        self._set(R_SHUTDOWN, 1, 52)
        self._set(R_PROFILE_ACC, 4, 75)
        self._set(R_PROFILE_VEL, 4, 150)
        self.pos = float(pos_ticks)
        self.vel_dps = 0.0
        self.volts = 11.9
        self.temp = 36.0
        self.current_ma = 0.0
        self._set(R_GOAL_POS, 4, pos_ticks)
        self.hw_error = 0
        self.error_alert_on_reply = False

    def _set(self, addr, n, value):
        self.reg[addr:addr + n] = struct.pack("<q", value)[:n] if value < 0 else int(value).to_bytes(n, "little")

    def _get(self, addr, n, signed=False):
        return int.from_bytes(bytes(self.reg[addr:addr + n]), "little", signed=signed)

    @property
    def torque(self):
        return self.reg[R_TORQUE] == 1

    @property
    def goal(self):
        return self._get(R_GOAL_POS, 4, True)

    def advance(self, dt):
        if self.torque and not self.hw_error:
            goal = float(self.goal)
            prof = self._get(R_PROFILE_VEL, 4)
            old = self.pos
            a = 1.0 - math.exp(-dt / self.lag)
            new = old + (goal - old) * a
            if prof > 0:                              # profile velocity: units of 0.229 rpm = 1.374 deg/s = 3.746 ticks/s
                step = prof * 3.746 * dt
                new = old + max(-step, min(step, new - old))
            self.pos = new
            self.vel_dps = (new - old) * 360.0 / 4096.0 / dt if dt > 0 else 0.0
            load = abs(goal - old) * 0.4 + 60.0       # holding + proportional to error (mA)
            self.current_ma = min(1400.0, load + abs(self.vel_dps) * 1.5)
        else:
            self.vel_dps = 0.0
            self.current_ma = 0.0

    def refresh_present(self):
        """Mirror the dynamic state into the register table (done lazily, only when someone reads)."""
        self._set(R_PRESENT, 2, int(round(self.current_ma / 2.69)) & 0xFFFF)
        self.reg[R_PRESENT:R_PRESENT + 2] = struct.pack("<h", int(round(self.current_ma / 2.69)))
        self.reg[R_PRESENT + 2:R_PRESENT + 6] = struct.pack("<i", int(round(self.vel_dps / 6.0 / 0.229)))
        self.reg[R_PRESENT + 6:R_PRESENT + 10] = struct.pack("<i", int(round(self.pos)))
        self.reg[R_PRESENT + 18:R_PRESENT + 20] = struct.pack("<H", int(round(self.volts * 10)))
        self.reg[R_PRESENT + 20] = int(round(self.temp))
        self.reg[R_HW_ERROR] = self.hw_error


class SimServoBus(object):
    """Transport that behaves like a USB serial adapter with servos behind it."""
    is_simulation = True

    def __init__(self, ids, drive_modes=None, clock=time.monotonic, lag_s=0.08, start_ticks=None):
        self.clock = clock
        self.servos = dict((i, SimXL430(i, (drive_modes or {}).get(i, 0x04), (start_ticks or {}).get(i, 2048), lag_s)) for i in ids)
        self.last = clock()
        self.rx = bytearray()                       # bytes waiting for the host to read
        self.parser = PacketParser()
        self.log = []                               # (instruction, id, params) for every instruction received
        self.drop = {}                              # id -> number of upcoming replies to swallow
        self.corrupt = {}                           # id -> number of upcoming replies to corrupt (bad CRC)
        self.supply_v = 11.9
        self.supply_ohm = 0.12
        self.closed = False

    # ---------------------------------------------------------------- fault injection / inspection
    def kill(self, pid):
        self.servos[pid].alive = False

    def revive(self, pid):
        self.servos[pid].alive = True

    def inject_hw_error(self, pid, bits):
        self.servos[pid].hw_error |= bits
        if bits & (1 << 5 | 1 << 2 | 1 << 4):       # shutdown register 52: overheating / shock / overload cut the torque
            self.servos[pid].reg[R_TORQUE] = 0

    def writes_seen(self):
        return [e for e in self.log if e[0] in (INST_WRITE, INST_SYNC_WRITE, INST_REBOOT, INST_REG_WRITE)]

    def positions(self):
        return dict((i, s.pos) for i, s in self.servos.items())

    # ---------------------------------------------------------------- physics
    def _advance(self):
        now = self.clock()
        dt = min(0.2, max(0.0, now - self.last))
        self.last = now
        amps = 0.0
        for s in self.servos.values():
            s.advance(dt)
            amps += s.current_ma / 1000.0
        v = self.supply_v - amps * self.supply_ohm
        for s in self.servos.values():
            s.volts = v
            s.temp += (s.current_ma / 1000.0 * 0.05 - 0.004 * (s.temp - 30.0)) * dt

    # ---------------------------------------------------------------- Transport interface
    def write(self, data):
        self._advance()
        for pid, inst, params in self.parser.feed(bytes(data)):
            self._handle(pid, inst, params)

    def read_some(self, timeout):
        if not self.rx:
            return None
        out = bytes(self.rx)
        del self.rx[:]
        return out

    def flush_input(self):
        del self.rx[:]

    def close(self):
        self.closed = True

    # ---------------------------------------------------------------- instruction handling
    def _reply(self, s, err, data=b""):
        if not s.alive:
            return
        if self.drop.get(s.id, 0) > 0:
            self.drop[s.id] -= 1
            return
        alert = 0x80 if s.hw_error else 0
        pkt = build_packet(s.id, INST_STATUS, bytes(bytearray([(err & 0x7F) | alert])) + data)
        if self.corrupt.get(s.id, 0) > 0:
            self.corrupt[s.id] -= 1
            pkt = pkt[:-1] + bytes(bytearray([pkt[-1] ^ 0x55]))
        self.rx += pkt

    def _read_reg(self, s, addr, n):
        if addr < 0 or n < 0 or addr + n > TABLE_SIZE:
            return 4, b""                           # data range error
        s.refresh_present()
        return 0, bytes(s.reg[addr:addr + n])

    def _write_reg(self, s, addr, data):
        n = len(data)
        if addr < 0 or addr + n > TABLE_SIZE:
            return 4
        if addr < R_TORQUE and s.torque:
            return 7                                # EEPROM area is locked while torque is on
        if addr >= R_PRESENT or (addr <= R_HW_ERROR < addr + n):
            return 7                                # read-only registers
        s.reg[addr:addr + n] = data
        return 0

    def _handle(self, pid, inst, params):
        self.log.append((inst, pid, bytes(params)))
        if inst == INST_PING:
            targets = self.servos.values() if pid == BROADCAST else ([self.servos[pid]] if pid in self.servos else [])
            for s in targets:
                s.refresh_present()
                self._reply(s, 0, bytes(s.reg[0:3]))
        elif inst == INST_READ and pid in self.servos:
            addr, n = struct.unpack("<HH", params[:4])
            err, data = self._read_reg(self.servos[pid], addr, n)
            self._reply(self.servos[pid], err, data)
        elif inst in (INST_WRITE, INST_REG_WRITE) and pid in self.servos:
            addr = struct.unpack("<H", params[:2])[0]
            s = self.servos[pid]
            if s.alive:
                err = self._write_reg(s, addr, params[2:])
                self._reply(s, err)
        elif inst == INST_REBOOT and pid in self.servos:
            s = self.servos[pid]
            if s.alive:
                s.hw_error = 0
                s.reg[R_TORQUE] = 0
                s.current_ma = 0.0
                self._reply(s, 0)
        elif inst == INST_SYNC_READ:
            addr, n = struct.unpack("<HH", params[:4])
            for i in bytearray(params[4:]):
                if i in self.servos and self.servos[i].alive:
                    err, data = self._read_reg(self.servos[i], addr, n)
                    self._reply(self.servos[i], err, data)
        elif inst == INST_SYNC_WRITE:
            addr, n = struct.unpack("<HH", params[:4])
            body = bytearray(params[4:])
            k = 0
            while k + 1 + n <= len(body):
                i = body[k]
                if i in self.servos and self.servos[i].alive:
                    self._write_reg(self.servos[i], addr, bytes(body[k + 1:k + 1 + n]))
                k += 1 + n
