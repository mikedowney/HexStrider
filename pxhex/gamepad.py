"""Gamepad input read on the robot itself (Linux joystick device /dev/input/js*), standard library only.

A Bluetooth pad paired with the Pi shows up as /dev/input/js0. This module reads it in a background thread,
turns the sticks into the same 'move' commands the browser sends, maps three buttons to stand / sit / E-STOP,
and exposes the raw and mapped positions so the web page can mirror them.

Safety behaviour:
  * the pad only ever issues ordinary robot commands, so all of the robot's own checks still apply
  * the move command is re-sent while a stick is held (the robot's watchdog stops the robot if it is not)
  * if the pad disappears (Bluetooth drop, battery) a zero move command is sent at once
  * E-STOP is always available while a pad is connected, even during mapping
Mapping is learned from the web page ("move the stick now") and saved to a small JSON file outside the install folder.
"""
import copy
import errno
import fcntl
import glob
import json
import math
import os
import select
import struct
import threading
import time

from .robot import CommandError

JS_EVENT = struct.Struct("<IhBB")            # time ms, value, type, number
JS_BUTTON, JS_AXIS, JS_INIT = 0x01, 0x02, 0x80
JSIOCGAXES = 0x80016a11
JSIOCGBUTTONS = 0x80016a12

def _jsiocgname(n):
    return 0x80006a13 | (n << 16)

DEFAULT_MAP = {
    "forward": {"axis": 1, "sign": -1},      # stick pushed forward gives a negative axis value on Linux
    "left":    {"axis": 0, "sign": -1},
    "turn":    {"axis": 3, "sign": -1},      # right stick X (axis 2 is the L2 trigger on a PS4 pad, resting at -1 = full turn). Pushed left = counter-clockwise = positive
    "pitch":   {"axis": 4, "sign": -1},      # right stick Y: forward = nose down, +/-PITCH_MAX_DEG, centred when released
    "stand":   {"button": 8},                # PS4 pad: Share
    "arm":     {"button": 9},                # PS4 pad: Options = the web page's "YES - enable motion"
    "sit":     {"button": 3},                # PS4 pad: square
    "estop":   {"button": 2},
    "curl":    None,                         # no button by default; map one in the Pad tab if you want it
    "sky":     None,
    "service": None,
    "wave":    None,
    "dance":   None,
    "twist":   None,
    "hula":    None,
    "tap":     None,
}
AXIS_TARGETS = ("forward", "left", "turn", "pitch")
PITCH_MAX_DEG = 10.0
BUTTON_TARGETS = ("stand", "arm", "sit", "curl", "sky", "service", "wave", "dance", "twist", "hula", "tap", "estop")
PROMPTS = {
    "forward": "Push the stick you want for WALKING FORWARD all the way forward and hold it",
    "left": "Push the stick you want for SIDESTEP all the way to the LEFT and hold it",
    "turn": "Push the stick you want for TURNING all the way to the LEFT and hold it",
    "pitch": "Push the stick you want for BODY PITCH all the way forward (nose down) and hold it",
    "stand": "Press the button you want for STAND",
    "arm": "Press the button you want for YES - ENABLE MOTION",
    "sit": "Press the button you want for SIT",
    "curl": "Press the button you want for CURL AND SLEEP (robot off the floor)",
    "sky": "Press the button you want for SKY (all legs up)",
    "service": "Press the button you want for SERVICE (legs straight out)",
    "wave": "Press the button you want for WAVE",
    "dance": "Press the button you want for DANCE",
    "twist": "Press the button you want for TWIST",
    "hula": "Press the button you want for HULA",
    "tap": "Press the button you want for TAP",
    "estop": "Press the button you want for E-STOP",
}
LEARN_SECONDS = 15.0
LEARN_THRESHOLD = 0.6


class Gamepad(object):
    def __init__(self, robot, cfg=None, map_path=None):
        g = cfg or {}
        self.robot = robot
        self.device = g.get("device", "auto")
        self.deadzone = min(0.9, max(0.0, float(g.get("deadzone", 0.12))))
        self.hz = max(5.0, float(g.get("rate_hz", 30)))
        self.retry_s = max(0.05, float(g.get("retry_s", 1.0)))
        self.map_path = os.path.expanduser(map_path or g.get("map_file", "~/.pxhex/gamepad_map.json"))
        self.lock = threading.Lock()
        self.map = copy.deepcopy(DEFAULT_MAP)
        self.error = None
        self.note = None
        self._load_map()
        self.fd = None
        self.path = None
        self.name = ""
        self.axes = []
        self.buttons = []
        self._buf = b""
        self._edges = []
        self.hold_off = False                     # after learning: ignore sticks until they are back at rest
        self.learn = None
        self.last_sent = (0.0, 0.0, 0.0)
        self.last_send_time = 0.0
        self.last_out = (0.0, 0.0, 0.0)
        self.last_pitch = 0.0                     # body pitch last sent from the pad (degrees)
        self.last_pitch_time = 0.0
        self.stop_ev = threading.Event()
        self.thread = None

    # ------------------------------------------------------------------ mapping file
    def _load_map(self):
        try:
            with open(self.map_path) as f:
                data = json.load(f)
        except IOError:
            return
        except ValueError:
            self.note = "mapping file is damaged; using defaults"
            return
        if not isinstance(data, dict):
            return
        for k in AXIS_TARGETS:
            m = data.get(k)
            if m is None and k in data:
                self.map[k] = None
            elif isinstance(m, dict) and isinstance(m.get("axis"), int) and m.get("sign") in (1, -1) and m["axis"] >= 0:
                self.map[k] = {"axis": m["axis"], "sign": m["sign"]}
        for k in BUTTON_TARGETS:
            m = data.get(k)
            if m is None and k in data:
                self.map[k] = None
            elif isinstance(m, dict) and isinstance(m.get("button"), int) and m["button"] >= 0:
                self.map[k] = {"button": m["button"]}

    def _save_map(self):
        try:
            d = os.path.dirname(self.map_path)
            if d and not os.path.isdir(d):
                os.makedirs(d)
            tmp = self.map_path + ".tmp"
            with open(tmp, "w") as f:
                json.dump(self.map, f, indent=1)
            os.replace(tmp, self.map_path)
            return True
        except (IOError, OSError) as e:
            self.error = "could not save the mapping: %s" % e
            return False

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        self.thread = threading.Thread(target=self._run, name="gamepad", daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_ev.set()
        if self.thread:
            self.thread.join(timeout=2)
        with self.lock:
            self._close()

    def _close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
        self.fd = None
        self.axes = []
        self.buttons = []
        self._buf = b""
        self._edges = []

    # ------------------------------------------------------------------ device handling
    def _ident(self, fd, path):
        name, na, nb = os.path.basename(path), 0, 0
        try:
            b = bytearray(1)
            fcntl.ioctl(fd, JSIOCGAXES, b, True)
            na = b[0]
            b = bytearray(1)
            fcntl.ioctl(fd, JSIOCGBUTTONS, b, True)
            nb = b[0]
            b = bytearray(128)
            fcntl.ioctl(fd, _jsiocgname(128), b, True)
            name = bytes(b).split(b"\0", 1)[0].decode("utf-8", "replace") or name
        except (IOError, OSError, ValueError):
            pass                                  # not a real joystick node (tests use a pipe): sizes grow on demand
        return name, na, nb

    def _try_open(self):
        paths = [self.device] if self.device != "auto" else sorted(glob.glob("/dev/input/js*"))
        if not paths:
            self.error = "no gamepad found (no /dev/input/js*): is the pad switched on and connected to the Pi?"
            return
        err = None
        for p in paths:
            try:
                fd = os.open(p, os.O_RDONLY | os.O_NONBLOCK)
            except PermissionError:
                err = "no permission to read %s (the robot's user must be in the 'input' group)" % p
                continue
            except OSError as e:
                err = "cannot open %s: %s" % (p, e.strerror or e)
                continue
            name, na, nb = self._ident(fd, p)
            with self.lock:
                self.fd, self.path, self.name = fd, p, name
                self.axes = [0.0] * na
                self.buttons = [0] * nb
                self._buf = b""
                self._edges = []
                self.error = None
                self.note = "gamepad connected: %s" % name
            return
        self.error = err

    def _lost(self, why):
        with self.lock:
            had = self.fd is not None
            self._close()
            self.learn = None
            if had:
                self.error = "gamepad disconnected (%s)" % why
        self._send_zero_now()

    def _read(self):
        """Read every pending event. Returns False when the device is gone."""
        while True:
            try:
                data = os.read(self.fd, JS_EVENT.size * 64)
            except BlockingIOError:
                return True
            except OSError as e:
                if e.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    return True
                self._lost(e.strerror or "read error")
                return False
            if not data:
                self._lost("device closed")
                return False
            with self.lock:
                self._buf += data
                while len(self._buf) >= JS_EVENT.size:
                    _t, value, typ, num = JS_EVENT.unpack(self._buf[:JS_EVENT.size])
                    self._buf = self._buf[JS_EVENT.size:]
                    self._event(value, typ, num)

    def _event(self, value, typ, num):
        init = bool(typ & JS_INIT)
        typ &= ~JS_INIT
        if typ == JS_AXIS:
            while len(self.axes) <= num:
                self.axes.append(0.0)
            self.axes[num] = max(-1.0, min(1.0, value / 32767.0))
        elif typ == JS_BUTTON:
            while len(self.buttons) <= num:
                self.buttons.append(0)
            was = self.buttons[num]
            self.buttons[num] = 1 if value else 0
            if value and not was and not init:
                self._edges.append(num)

    # ------------------------------------------------------------------ mapping of values
    def _axis_value(self, key):
        m = self.map.get(key)
        if not m or "axis" not in m:
            return 0.0
        i = m["axis"]
        v = self.axes[i] if i < len(self.axes) else 0.0
        a = abs(v)
        if a <= self.deadzone:
            return 0.0
        return m["sign"] * math.copysign((a - self.deadzone) / (1.0 - self.deadzone), v)

    def _outputs(self):
        x, y, w = self._axis_value("forward"), self._axis_value("left"), self._axis_value("turn")
        n = math.hypot(x, y)
        if n > 1.0:
            x, y = x / n, y / n
        return (x, y, w)

    # ------------------------------------------------------------------ learning
    def command(self, msg):
        kind = msg.get("type")
        with self.lock:
            if kind == "gp_learn":
                target = msg.get("target")
                if target not in AXIS_TARGETS and target not in BUTTON_TARGETS:
                    raise CommandError("unknown mapping target %r" % (target,))
                if self.fd is None:
                    raise CommandError("no gamepad connected")
                self.learn = {"target": target, "base": list(self.axes), "deadline": time.monotonic() + LEARN_SECONDS}
                self._edges = []
                self.note = None
                return "learning %s" % target
            if kind == "gp_learn_cancel":
                self.learn = None
                return "ok"
            if kind == "gp_map_reset":
                self.map = copy.deepcopy(DEFAULT_MAP)
                self.learn = None
                self.note = "mapping reset to defaults" if self._save_map() else None
                return "ok"
        raise CommandError("unknown command %r" % (kind,))

    def _learn_step(self, edges):
        """Called with the lock held; updates the map when the user has moved the stick / pressed the button."""
        L = self.learn
        t = L["target"]
        if time.monotonic() > L["deadline"]:
            self.learn = None
            self.note = "mapping %s timed out: nothing moved" % t
            return
        if t in AXIS_TARGETS:
            best, bd = None, LEARN_THRESHOLD
            for i, v in enumerate(self.axes):
                b = L["base"][i] if i < len(L["base"]) else 0.0
                if abs(v - b) > bd:
                    best, bd = i, abs(v - b)
            if best is not None:
                b = L["base"][best] if best < len(L["base"]) else 0.0
                self._assign(t, {"axis": best, "sign": 1 if self.axes[best] - b > 0 else -1})
        elif edges:
            self._assign(t, {"button": edges[0]})

    def _assign(self, target, entry):
        key = "axis" if "axis" in entry else "button"
        freed = []
        for k, m in list(self.map.items()):
            if k != target and m and key in m and m[key] == entry[key] and (k in AXIS_TARGETS) == (target in AXIS_TARGETS):
                self.map[k] = None
                freed.append(k)
        self.map[target] = entry
        self.learn = None
        self.hold_off = True
        ok = self._save_map()
        what = ("axis %d" % entry["axis"]) if key == "axis" else ("button %d" % entry["button"])
        self.note = "%s = %s%s%s" % (target, what, ("; %s is now unassigned" % ", ".join(freed)) if freed else "",
                                       "" if ok else " (NOT saved)")

    # ------------------------------------------------------------------ background loop
    def _send(self, x, y, w):
        try:
            self.robot.command({"type": "move", "x": x, "y": y, "w": w})
        except CommandError:
            pass                                  # not standing: nothing to drive

    def _send_zero_now(self):
        if any(self.last_sent):
            self._send(0.0, 0.0, 0.0)
        self.last_sent = (0.0, 0.0, 0.0)

    def _act(self):
        actions = []
        send = None
        with self.lock:
            connected = self.fd is not None
            edges, self._edges = self._edges, []
            was_learning = self.learn is not None
            if connected and was_learning:
                self._learn_step(edges)
            learning = self.learn is not None
            out = (0.0, 0.0, 0.0)
            pitch = 0.0
            if connected and not was_learning:
                out = self._outputs()
                pitch = round(self._axis_value("pitch") * PITCH_MAX_DEG, 1)
                if self.hold_off:                 # a stick was just held for mapping: wait until it is released
                    if any(out):
                        out = (0.0, 0.0, 0.0)
                    else:
                        self.hold_off = False
                for b in edges:
                    for act in BUTTON_TARGETS:
                        m = self.map.get(act)
                        if m and m.get("button") == b:
                            actions.append(act)
            elif connected:                       # mapping in progress: E-STOP stays live
                m = self.map.get("estop")
                if learning and self.learn["target"] != "estop" and m and m.get("button") in edges:
                    actions.append("estop")
            self.last_out = out
        now = time.monotonic()
        if any(out):
            if out != self.last_sent or now - self.last_send_time >= 0.08:
                send = out
        elif any(self.last_sent):
            send = (0.0, 0.0, 0.0)
        if pitch != self.last_pitch and (now - self.last_pitch_time >= 0.08 or pitch == 0.0):
            try:
                self.robot.command({"type": "pose", "pitch": pitch})
                self.last_pitch, self.last_pitch_time = pitch, now
            except CommandError as e:
                if pitch == 0.0:
                    self.last_pitch = 0.0         # not standing: nothing to level
                elif self.robot.state == "STANDING":
                    self.note = "pad: pitch refused (%s)" % e
        for act in actions:                       # estop first if several buttons arrived together
            if act == "estop":
                actions = ["estop"]
                break
        for act in actions:
            try:
                self.robot.command({"type": act})
                self.note = "pad: %s" % act
            except CommandError as e:
                self.note = "pad: %s refused (%s)" % (act, e)
        if send is not None:
            self._send(*send)
            self.last_sent = send
            self.last_send_time = now

    def _run(self):
        period = 1.0 / self.hz
        while not self.stop_ev.is_set():
            if self.fd is None:
                self._try_open()
                if self.fd is None:
                    self.stop_ev.wait(self.retry_s)
                    continue
            try:
                r, _, _ = select.select([self.fd], [], [], period)
                if r and not self._read():
                    self.stop_ev.wait(self.retry_s)
                    continue
            except (OSError, ValueError):
                self._lost("select failed")
                self.stop_ev.wait(self.retry_s)
                continue
            self._act()

    # ------------------------------------------------------------------ for the UI
    def status(self):
        with self.lock:
            learn = None
            if self.learn:
                learn = {"target": self.learn["target"], "prompt": PROMPTS[self.learn["target"]],
                         "seconds_left": round(max(0.0, self.learn["deadline"] - time.monotonic()), 1)}
            return {"connected": self.fd is not None, "name": self.name, "device": self.path,
                    "axes": [round(v, 2) for v in self.axes], "buttons": list(self.buttons),
                    "out": [round(v, 3) for v in self.last_out], "pitch": round(self._axis_value("pitch"), 3), "map": copy.deepcopy(self.map),
                    "learn": learn, "error": self.error, "note": self.note}
