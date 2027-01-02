"""BNO085 IMU in UART-RVC mode, standard library only. Nothing here moves the robot; the robot only uses it to notice that it was picked up.

The sensor sends 100 frames a second: AA AA index yaw pitch roll ax ay az (int16, 0.01 deg and milli-g) 3 reserved, checksum.
Its angles are Rz(yaw) * Rx(pitch) * Ry(roll) (checked against the accelerometer on the real part), so gravity's "up" direction seen by the
board is (-sin(roll) cos(pitch), sin(pitch), cos(roll) cos(pitch)). That vector is turned to the robot's axes with two settings:
  facing   which way the board's X arrow points on the robot: 0 front, 90 left, 180 back, 270 right
  level    the "up" vector stored by Set level, so a board that is not quite flat reads zero when the robot is level
Heading is relative (this mode has no compass) and drifts slowly."""
import collections
import glob
import json
import math
import os
import select
import struct
import termios
import threading
import time

from .robot import CommandError

FRAME = struct.Struct("<Bhhhhhh")
G_PER_LSB = 0.0098067
UART3 = "fe201600"                              # address of the Pi 4's uart3 (RX = GPIO5, pin 29)

def parse(buf):
    """Take whole frames out of a bytearray. Returns ([(yaw, pitch, roll, ax, ay, az)], bad checksums); degrees and m/s2."""
    out, bad = [], 0
    while True:
        i = buf.find(b"\xaa\xaa")
        if i < 0:
            del buf[:max(0, len(buf) - 1)]
            return out, bad
        del buf[:i]
        if len(buf) < 19:
            return out, bad
        if sum(buf[2:18]) & 0xFF != buf[18]:
            bad += 1
            del buf[:1]
            continue
        v = FRAME.unpack_from(buf, 2)
        out.append(tuple(a * 0.01 for a in v[1:4]) + tuple(a * G_PER_LSB for a in v[4:]))
        del buf[:19]

def up_vector(pitch_deg, roll_deg):
    p, r = math.radians(pitch_deg), math.radians(roll_deg)
    return (-math.sin(r) * math.cos(p), math.sin(p), math.cos(r) * math.cos(p))

def turn_z(v, deg):
    a = math.radians(deg)
    return (v[0] * math.cos(a) - v[1] * math.sin(a), v[0] * math.sin(a) + v[1] * math.cos(a), v[2])

def level_apply(v, u0):
    """Rotate v by the smallest rotation that takes the unit vector u0 to straight up (0, 0, 1)."""
    x, y, c = u0[1], -u0[0], u0[2]              # axis = u0 x z (not normalised), cosine
    k = 1.0 / (1.0 + c)
    d = x * v[0] + y * v[1]
    cx, cy, cz = y * v[2], -x * v[2], x * v[1] - y * v[0]
    return (v[0] * c + cx + x * d * k, v[1] * c + cy + y * d * k, v[2] * c + cz)

def roll_pitch(u):
    """Body roll and pitch (deg) from the up vector in body axes; same signs as the body pose: pitch + = nose down, roll + = left side up."""
    return math.degrees(math.atan2(u[1], u[2])), math.degrees(math.atan2(-u[0], math.hypot(u[1], u[2])))

class Imu(object):
    def __init__(self, cfg=None, path=None):
        c = cfg or {}
        self.port = str(c.get("port", "auto"))
        self.path = path or os.path.expanduser("~/.pxhex/imu.json")
        self.facing = int(c.get("facing_deg", 0)) % 360
        self.level = (0.0, 0.0, 1.0)
        self.leveled = False
        self.lock = threading.Lock()
        self.recent = collections.deque(maxlen=100)          # (time, frame), about one second
        self.heading = 0.0
        self.last_yaw = None
        self.bad = 0
        self.error = "starting"
        self.stop_ev = threading.Event()
        self.thread = None
        self._load()

    def _load(self):
        try:
            with open(self.path) as f:
                d = json.load(f)
            if d.get("facing") in (0, 90, 180, 270):
                self.facing = d["facing"]
            u = d.get("level")
            if isinstance(u, list) and len(u) == 3 and abs(sum(float(a) * a for a in u) - 1.0) < 0.01 and u[2] > 0.5:
                self.level, self.leveled = tuple(u), True
        except (OSError, ValueError, TypeError, AttributeError):
            pass

    def _save(self):
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            with open(self.path + ".tmp", "w") as f:
                json.dump({"facing": self.facing, "level": list(self.level) if self.leveled else None}, f)
            os.replace(self.path + ".tmp", self.path)
        except OSError as e:
            raise CommandError("could not save the IMU setting: %s" % e)

    # ------------------------------------------------------------------ reading
    def start(self):
        self.thread = threading.Thread(target=self._run, name="imu", daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_ev.set()
        if self.thread:
            self.thread.join(2)

    def _find(self):
        if self.port != "auto":
            return self.port
        for d in glob.glob("/sys/class/tty/ttyAMA*"):
            if UART3 in os.path.realpath(d + "/device"):
                return "/dev/" + os.path.basename(d)
        return None

    def _run(self):
        while not self.stop_ev.is_set():
            dev = self._find()
            if not dev:
                self.error = "no serial port for it (dtoverlay=uart3)"
            else:
                try:
                    self._read(dev)
                except Exception as e:                  # an IMU problem must never disturb the robot
                    self.error = "%s: %s" % (dev, e)
            self.stop_ev.wait(3.0)

    def _read(self, dev):
        fd = os.open(dev, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            a = termios.tcgetattr(fd)
            a[0] = a[1] = a[3] = 0
            a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            a[4] = a[5] = termios.B115200
            termios.tcsetattr(fd, termios.TCSANOW, a)
            termios.tcflush(fd, termios.TCIFLUSH)
            buf = bytearray()
            self.error = "no data from the sensor"
            while not self.stop_ev.is_set():
                if not select.select([fd], [], [], 0.5)[0]:
                    continue
                d = os.read(fd, 4096)
                if not d:
                    raise OSError("port closed")
                buf += d
                got, bad = parse(buf)
                self.feed(got, bad)
                self.stop_ev.wait(0.01)                 # gather a couple of frames per wake-up
        finally:
            os.close(fd)

    def feed(self, frames, bad=0):
        now = time.monotonic()
        with self.lock:
            self.bad += bad
            for f in frames:
                if self.last_yaw is not None:           # the sensor counts clockwise; + is a left turn here, like everywhere else in the program
                    self.heading -= (f[0] - self.last_yaw + 180.0) % 360.0 - 180.0
                self.last_yaw = f[0]
                self.recent.append((now, f))

    # ------------------------------------------------------------------ results
    def _body_up(self, f):
        u = turn_z(up_vector(f[1], f[2]), self.facing)
        return level_apply(u, self.level) if self.leveled else u

    def status(self):
        now = time.monotonic()
        with self.lock:
            s = {"ok": False, "facing": self.facing, "leveled": self.leveled, "bad": self.bad}
            fresh = [x for x in self.recent if now - x[0] < 1.0]
            if not fresh or now - fresh[-1][0] > 0.5:
                s["error"] = self.error
                return s
            f = fresh[-1][1]
            roll, pitch = roll_pitch(self._body_up(f))
            s.update(ok=True, roll=round(roll, 2), pitch=round(pitch, 2), heading=round((self.heading + 180.0) % 360.0 - 180.0, 1),
                     accel=[round(a, 2) for a in turn_z(f[3:6], self.facing)], hz=len(fresh))
            return s

    def command(self, msg):
        kind = msg.get("type")
        if kind == "imu_facing":
            v = msg.get("value")
            if v not in (0, 90, 180, 270) or isinstance(v, bool):
                raise CommandError("facing must be 0, 90, 180 or 270")
            with self.lock:
                if self.leveled:                        # keep the stored level: it turns with the board
                    self.level = turn_z(self.level, v - self.facing)
                self.facing = v
                self._save()
            return "IMU direction saved"
        if kind == "imu_zero":
            with self.lock:
                self.heading = 0.0
            return "heading set to zero"
        if kind == "imu_unlevel":
            with self.lock:
                self.level, self.leveled = (0.0, 0.0, 1.0), False
                self._save()
            return "IMU level cleared"
        if kind == "imu_level":
            now = time.monotonic()
            with self.lock:
                us = [turn_z(up_vector(f[1], f[2]), self.facing) for t, f in self.recent if now - t < 1.0]
                if len(us) < 30:
                    raise CommandError("no steady data from the IMU yet")
                m = [sum(u[i] for u in us) / len(us) for i in range(3)]
                n = math.sqrt(sum(a * a for a in m))
                m = tuple(a / n for a in m)
                if any(sum(a * b for a, b in zip(u, m)) < math.cos(math.radians(1.0)) for u in us):
                    raise CommandError("hold the robot still, then press Set level again")
                if m[2] < math.cos(math.radians(30.0)):
                    raise CommandError("the IMU is tilted more than 30 degrees: mount it flat, parts side up")
                self.level, self.leveled = m, True
                self._save()
            return "level set"
        raise CommandError("unknown IMU command %r" % (kind,))
