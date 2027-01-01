"""Live video from the Raspberry Pi camera, standard library only.

Runs `rpicam-vid` as a separate low-priority process that writes JPEG frames to a pipe, and hands the newest frame to every viewer
(motion JPEG over HTTP). The process runs only while somebody is watching, so the camera costs no power or CPU otherwise."""
import json
import os
import shutil
import subprocess
import threading
import time

from .robot import CommandError

MAX_FRAME = 4 * 1024 * 1024
SIZES = {"small": (640, 360), "medium": (960, 540), "large": (1280, 720)}
SHUTTERS = (0, 30, 60, 125, 250, 500, 1000)                      # 1/x second, 0 = automatic
AWB = ("auto", "daylight", "cloudy", "indoor", "incandescent", "tungsten", "fluorescent")
# setting: (kind, limits, value when nothing else is set)
SETTINGS = {
    "size": ("choice", ("small", "medium", "large"), "medium"), "fps": ("number", (5, 30), 15), "quality": ("number", (20, 90), 50),
    "autofocus": ("switch", None, False), "lens": ("number", (0, 10), 1.0),               # lens: 1 / focus distance in metres, 0 = far away
    "ev": ("number", (-3, 3), 0), "exposure": ("choice", ("normal", "sport"), "normal"), "shutter": ("choice", SHUTTERS, 0),
    "gain": ("number", (0, 16), 0),                                                       # 0 = automatic
    "brightness": ("number", (-0.5, 0.5), 0), "contrast": ("number", (0, 2), 1), "saturation": ("number", (0, 2), 1), "sharpness": ("number", (0, 4), 1),
    "awb": ("choice", AWB, "auto"),
    "zoom": ("number", (1, 3), 1),                                                        # shows 1/zoom of the picture
    "pan": ("number", (-100, 100), 0),                                                    # zoomed in: which part, -100 = the left edge, 100 = the right edge
    "tilt": ("number", (-100, 100), 0),                                                   # zoomed in: which part, -100 = the bottom, 100 = the top
}

def check(key, v):
    """The value in its proper type, or CommandError."""
    if key not in SETTINGS:
        raise CommandError("unknown camera setting %r" % (key,))
    kind, lim, _ = SETTINGS[key]
    if kind == "switch":
        if isinstance(v, bool):
            return v
    elif kind == "choice":
        if not isinstance(v, bool) and isinstance(v, (str, int)) and v in lim:
            return v
    elif isinstance(v, (int, float)) and not isinstance(v, bool) and lim[0] <= v <= lim[1]:
        return round(v, 3)
    raise CommandError("camera %s cannot be %r" % (key, v))

class Camera(object):
    def __init__(self, cfg=None, path=None):
        c = cfg or {}
        self.enabled = bool(c.get("enabled", True))
        self.program = str(c.get("program", "rpicam-vid"))
        self.base = {k: d for k, (_, _, d) in SETTINGS.items()}         # what Reset goes back to: the built-in values and config.json
        wh = (int(c.get("width", 960)), int(c.get("height", 540)))
        self.sizes = dict(SIZES)
        self.base["size"] = next((k for k, v in SIZES.items() if v == wh), "medium")
        self.sizes[self.base["size"]] = wh
        lens = c.get("lens_position", 1.0)                   # 1 / focus distance in metres; "auto" = continuous autofocus
        self.base["autofocus"] = lens == "auto"
        for k, v in [("fps", c.get("fps", 15)), ("quality", c.get("quality", 50))] + ([] if lens == "auto" else [("lens", lens)]):
            self.base[k] = check(k, v)
        self.set = dict(self.base)
        self.extra = [str(a) for a in c.get("extra_args", ["--mode", "2304:1296:10:P"])]
        self.idle_s = float(c.get("idle_stop_s", 5.0))
        self.view_deg = float(c.get("view_deg", 102.0))                   # width of the lens's whole view: 102 for Camera Module 3 Wide, 66 for the standard one
        self.max_viewers = int(c.get("max_viewers", 4))
        self.flip = bool(c.get("flip", False))
        self.installed = self.enabled and shutil.which(self.program) is not None
        self.path = path or os.path.expanduser("~/.pxhex/camera.json")
        self.cond = threading.Condition()
        self.frame, self.seq, self.t_frame = None, 0, 0.0
        self.times = []
        self.viewers = 0
        self.idle_since = 0.0
        self.proc = None
        self.error = None
        self.restart = False
        self.stopping = False
        self.thread = None
        try:
            with open(self.path) as f:
                d = json.load(f)
            self.flip = bool(d.get("flip", self.flip))
            for k, v in (d.get("set") or {}).items():
                try:
                    self.set[k] = check(k, v)
                except CommandError:
                    pass
        except (OSError, ValueError, AttributeError):
            pass

    @property
    def available(self):
        return self.installed

    def command_line(self):
        s = dict(self.set)
        w, h = self.sizes[s["size"]]
        a = [self.program, "-n", "-t", "0", "--codec", "mjpeg", "--width", str(w), "--height", str(h),
             "--framerate", "%g" % s["fps"], "--quality", "%d" % s["quality"], "--flush"]
        a += ["--autofocus-mode", "continuous"] if s["autofocus"] else ["--autofocus-mode", "manual", "--lens-position", "%g" % s["lens"]]
        for k in ("ev", "exposure", "brightness", "contrast", "saturation", "sharpness", "awb"):      # only what differs from the camera's own
            if s[k] != SETTINGS[k][2]:
                a += ["--" + k, s[k] if isinstance(s[k], str) else "%g" % s[k]]
        if s["shutter"]:
            a += ["--shutter", "%d" % round(1e6 / s["shutter"])]
        if s["gain"]:
            a += ["--gain", "%g" % max(1.0, s["gain"])]
        if s["zoom"] > 1:                                                    # the sensor still reads everything; a part is cut out before scaling
            k = 1.0 / s["zoom"]
            a += ["--roi", "%.4f,%.4f,%.4f,%.4f" % ((1 - k) / 2 * (1 + s["pan"] / 100.0), (1 - k) / 2 * (1 - s["tilt"] / 100.0), k, k)]
        if self.flip:
            a += ["--rotation", "180"]
        a += self.extra + ["-o", "-"]
        return (["nice", "-n", "10"] if shutil.which("nice") else []) + a

    # ------------------------------------------------------------------ viewers
    def join(self):
        with self.cond:
            if not self.available or self.stopping:
                raise CommandError("no camera software on this machine")
            if self.viewers >= self.max_viewers:
                raise CommandError("too many people are watching")
            self.viewers += 1
            if self.thread is None or not self.thread.is_alive():
                self.thread = threading.Thread(target=self._run, name="camera", daemon=True)
                self.thread.start()

    def leave(self):
        with self.cond:
            self.viewers -= 1
            self.idle_since = time.monotonic()

    def next_frame(self, seen, timeout=1.0):
        """(number, jpeg) of a frame newer than `seen`, or None after the timeout."""
        with self.cond:
            self.cond.wait_for(lambda: (self.seq != seen and self.frame is not None) or self.stopping, timeout)
            return None if self.stopping or self.frame is None or self.seq == seen else (self.seq, self.frame)

    # ------------------------------------------------------------------ the camera process
    def _wanted(self):
        return not self.stopping and (self.viewers > 0 or time.monotonic() - self.idle_since < self.idle_s)

    def _run(self):
        while True:
            with self.cond:
                if not self._wanted():
                    self.thread = None
                    self.frame = None
                    return
                self.restart = False
            err = self._capture()
            with self.cond:
                self.frame = None
                self.times = []
                self.error = err
            t = time.monotonic()
            while err and self._wanted() and time.monotonic() - t < 3.0:       # failed: try again in 3 s
                time.sleep(0.1)

    def _capture(self):
        """Run the program until nobody wants it any more. Returns an error text, or None after a normal stop."""
        log = []
        try:
            p = subprocess.Popen(self.command_line(), stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        except OSError as e:
            return "could not start the camera: %s" % e
        self.proc = p
        def drain():
            with p.stderr:
                for line in p.stderr:
                    log.append(line.decode("utf-8", "replace").strip())
                    del log[:-20]
        threading.Thread(target=drain, daemon=True).start()
        alive = [time.monotonic()]
        def guard():                                    # ends the process when it is unwanted, must restart, or has gone silent
            while p.poll() is None:
                if self.restart or not self._wanted() or time.monotonic() - alive[0] > 8.0:
                    p.terminate()
                    try:
                        p.wait(2)
                    except subprocess.TimeoutExpired:
                        p.kill()
                    return
                time.sleep(0.1)
        g = threading.Thread(target=guard, daemon=True)
        g.start()
        buf = bytearray()
        try:
            while True:
                d = os.read(p.stdout.fileno(), 65536)
                if not d:
                    break
                start = max(0, len(buf) - 1)
                buf += d
                while True:
                    e = buf.find(b"\xff\xd9", start)
                    if e < 0:
                        break
                    s = buf.find(b"\xff\xd8", 0, e)
                    if s >= 0:
                        alive[0] = time.monotonic()
                        self._publish(bytes(buf[s:e + 2]))
                    del buf[:e + 2]
                    start = 0
                if len(buf) > MAX_FRAME:
                    del buf[:]
        finally:
            silent = time.monotonic() - alive[0] > 8.0
            if p.poll() is None:
                p.terminate()
            try:
                p.wait(3)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
            p.stdout.close()
            self.proc = None
        if silent:
            return "the camera stopped sending pictures"
        if self.restart or not self._wanted():
            return None
        why = [x for x in log if "error" in x.lower() or "no cameras" in x.lower()] or log[-1:]
        return "camera stopped: %s" % (why[-1][:160] if why else "no reason given")

    def _publish(self, jpeg):
        with self.cond:
            now = time.monotonic()
            self.frame, self.t_frame = jpeg, now
            self.seq += 1
            self.error = None
            self.times = [t for t in self.times if now - t < 2.0] + [now]
            self.cond.notify_all()

    # ------------------------------------------------------------------
    def status(self):
        with self.cond:
            t = self.times
            fps = (len(t) - 1) / (t[-1] - t[0]) if len(t) > 2 and t[-1] > t[0] and time.monotonic() - t[-1] < 2.0 else 0.0
            return {"available": self.available, "running": self.proc is not None, "viewers": self.viewers, "fps": round(fps, 1),
                    "flip": self.flip, "error": self.error, "size": list(self.sizes[self.set["size"]]), "set": dict(self.set),
                    "view_deg": self.view_deg}

    def command(self, msg):
        """cam_flip; cam_set with values {setting: value}; cam_reset. The program takes no changes while it runs, so it restarts (about a second)."""
        kind = msg.get("type")
        if kind == "cam_set":
            vals = msg.get("values")
            if not isinstance(vals, dict) or not vals:
                raise CommandError("no camera settings given")
            vals = {k: check(k, v) for k, v in vals.items()}
        elif kind not in ("cam_flip", "cam_reset"):
            raise CommandError("unknown camera command")
        with self.cond:
            before = (self.flip, dict(self.set))
            if kind == "cam_flip":
                self.flip = not self.flip
                text = "picture turned upside down" if self.flip else "picture upright"
            elif kind == "cam_reset":
                self.set = dict(self.base)
                text = "camera settings reset"
            else:
                self.set.update(vals)
                text = "camera: " + ", ".join("%s %s" % kv for kv in vals.items())
            if (self.flip, self.set) != before:
                self.restart = True
            keep = {"flip": self.flip, "set": {k: v for k, v in self.set.items() if v != self.base[k]}}
            try:
                os.makedirs(os.path.dirname(self.path), exist_ok=True)
                with open(self.path + ".tmp", "w") as f:
                    json.dump(keep, f)
                os.replace(self.path + ".tmp", self.path)
            except OSError as e:
                raise CommandError("could not save the camera setting: %s" % e)
        return text

    def stop(self):
        with self.cond:
            self.stopping = True
            self.cond.notify_all()
            th = self.thread
        if th:
            th.join(5)
