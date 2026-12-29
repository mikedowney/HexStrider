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

class Camera(object):
    def __init__(self, cfg=None, path=None):
        c = cfg or {}
        self.enabled = bool(c.get("enabled", True))
        self.program = str(c.get("program", "rpicam-vid"))
        self.width, self.height = int(c.get("width", 960)), int(c.get("height", 540))
        self.fps = float(c.get("fps", 15))
        self.quality = int(c.get("quality", 50))
        self.lens = c.get("lens_position", 1.0)              # 1 / focus distance in metres; "auto" = continuous autofocus
        self.extra = [str(a) for a in c.get("extra_args", ["--mode", "2304:1296:10:P"])]
        self.idle_s = float(c.get("idle_stop_s", 5.0))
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
                self.flip = bool(json.load(f).get("flip", self.flip))
        except (OSError, ValueError, AttributeError):
            pass

    @property
    def available(self):
        return self.installed

    def command_line(self):
        a = [self.program, "-n", "-t", "0", "--codec", "mjpeg", "--width", str(self.width), "--height", str(self.height),
             "--framerate", "%g" % self.fps, "--quality", str(self.quality), "--flush"]
        a += ["--autofocus-mode", "continuous"] if self.lens == "auto" else ["--autofocus-mode", "manual", "--lens-position", "%g" % float(self.lens)]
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
                    "flip": self.flip, "error": self.error, "size": [self.width, self.height]}

    def command(self, msg):
        if msg.get("type") != "cam_flip":
            raise CommandError("unknown camera command")
        with self.cond:
            self.flip = not self.flip
            self.restart = True
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            with open(self.path + ".tmp", "w") as f:
                json.dump({"flip": self.flip}, f)
            os.replace(self.path + ".tmp", self.path)
        except OSError as e:
            raise CommandError("could not save the camera setting: %s" % e)
        return "picture turned upside down" if self.flip else "picture upright"

    def stop(self):
        with self.cond:
            self.stopping = True
            self.cond.notify_all()
            th = self.thread
        if th:
            th.join(5)
