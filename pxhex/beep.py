"""Beeps through ALSA's `aplay` (stdlib only): the Pi has no buzzer, so this needs a speaker on the 3.5 mm jack (or any other sound
device named in config "beep"."device"). Every failure is silent: a missing speaker must never stop the robot."""
import math
import os
import shutil
import struct
import subprocess
import tempfile
import threading
import wave

# (frequency Hz, seconds); frequency 0 = silence
PATTERNS = {
    "ready": [(660, 0.12), (0, 0.05), (880, 0.12), (0, 0.05), (1320, 0.28)],      # rising: up and ready
    "bye": [(1320, 0.12), (0, 0.05), (880, 0.12), (0, 0.05), (660, 0.30)],        # falling: powering off
    "warn": [(440, 0.25), (0, 0.08), (440, 0.25)],
}

def make_wav(path, pattern, rate=22050, volume=0.7):
    frames = bytearray()
    for hz, secs in pattern:
        n = int(rate * secs)
        for i in range(n):
            env = min(1.0, i / (0.01 * rate), (n - i) / (0.02 * rate))            # short fade in/out: no clicks
            v = 0.0 if hz <= 0 else math.sin(2.0 * math.pi * hz * i / rate) * volume * env
            frames += struct.pack("<h", int(v * 32767))
    with wave.open(path, "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(rate); w.writeframes(bytes(frames))

class Beeper:
    def __init__(self, cfg=None):
        c = (cfg or {}).get("beep", {})
        self.enabled = bool(c.get("enabled", True))
        self.device = str(c.get("device", ""))                 # e.g. "plughw:CARD=Headphones,DEV=0"; empty = the default device
        self.volume = float(c.get("volume", 0.7))
        self.aplay = shutil.which("aplay")

    def play(self, name, wait=False):
        if not self.enabled or not self.aplay or name not in PATTERNS:
            return False
        t = threading.Thread(target=self._play, args=(name,), daemon=True)
        t.start()
        if wait:
            t.join(timeout=6.0)
        return True

    def _play(self, name):
        path = None
        try:
            fd, path = tempfile.mkstemp(suffix=".wav", prefix="pxhex_beep_"); os.close(fd)
            make_wav(path, PATTERNS[name], volume=self.volume)
            cmd = [self.aplay, "-q"] + (["-D", self.device] if self.device else []) + [path]
            subprocess.call(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=8)
        except Exception:
            pass
        finally:
            if path:
                try: os.remove(path)
                except OSError: pass
