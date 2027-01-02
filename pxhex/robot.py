"""Robot controller: state machine, safety layer and the per-tick control step.

States:   SLEEP     legs folded (or unknown after power-up / e-stop); nothing moves until 'stand'
          RISING    moving from the measured pose to the standing pose
          STANDING  holding the stance; also walking whenever the gait engine is active
          SITTING   moving back to the folded pose
          CURLING   folding the legs in tighter than sitting (only for a robot that is off the floor)
          CURLED    legs curled, torque holds them; Sit or Stand unfold them again
          RAISING   swinging the legs up into the air, belly on the floor
          SKY       all legs pointing up, torque holds them; Sit or Stand bring them down again
          SPREADING stretching the legs out sideways
          SERVICE   legs straight out at hip height, torque holds them
          SCRIPTED  a script has moved single legs from a sitting or folded pose; torque holds them, Sit or Stand leave it
          FAULT     e-stop or driver error: torque off, nothing moves until 'clear'
Every motion starts from the MEASURED joint positions and is rate-limited, so nothing can snap to a pose.
"""
import json
import math
import os
import threading
import time

from .kinematics import Geometry, BodyPose, IKError
from .battery import PowerModel, BatteryEstimator
from .terrain import TerrainWalk
from .gait import GaitEngine, GAITS
from .script import ScriptRunner

STATES = ("SLEEP", "RISING", "STANDING", "SITTING", "CURLING", "CURLED", "RAISING", "SKY", "SPREADING", "SERVICE", "SCRIPTED", "FAULT")
FOLDS = {"curl": ("CURLING", "CURLED"), "sky": ("RAISING", "SKY"), "service": ("SPREADING", "SERVICE")}   # pose name: (state while moving, state when there)
FOLDING = tuple(v[0] for v in FOLDS.values())
FOLDED = tuple(v[1] for v in FOLDS.values())
DANCES = ("dance", "twist", "hula", "tap")
SHOWS = ("wave",) + DANCES                     # little shows from standing; they end standing
WAVE_LEG = "right_front"
WAVE_Q = tuple(math.radians(v) for v in (0.0, -70.0, -5.0))        # the waving leg, raised: foot about 120 mm above the hips
WAVE_SHIFT = (-20.0, 12.0)                     # the body first moves away from the waving leg, mm

def _smooth(s):
    s = max(0.0, min(1.0, s))
    return s * s * (3.0 - 2.0 * s)

TAP_ORDER = ("left_front", "right_front", "left_middle", "right_middle", "left_back", "right_back",            # side to side ...
             "left_front", "right_front", "left_middle", "right_middle", "left_back", "right_back",
             "left_front", "left_middle", "left_back", "right_back", "right_middle", "right_front",             # ... then once around, twice
             "left_front", "left_middle", "left_back", "right_back", "right_middle", "right_front")
TAP_S, TAP_MM = 0.5, 25.0                      # one foot up and down again
DANCE_S = {"dance": 12.0, "twist": 12.0, "hula": 10.0, "tap": TAP_S * len(TAP_ORDER) + 1.0}         # seconds at tempo 1, then it starts over
DANCE_MAX_S = 60.0                             # a dance repeats until it is stopped, or for this long

def dance_offsets(name, t):
    """Body offsets (x, y, z mm, roll, pitch, yaw deg) at time t of a dance. One beat = 1 s at tempo 1."""
    def bar(parts):                            # which part, its phase, and a window that is zero at both ends of the part
        part = DANCE_S[name] / parts
        k = max(0, min(parts - 1, int(t / part))); u = max(0.0, min(part, t - k * part))
        return k, 2.0 * math.pi * u, _smooth(min(u, part - u) / 0.7)
    sin, cos = math.sin, math.cos
    if name == "dance":                        # sway, circles, dips with a slow twist
        k, a, w = bar(3)
        if k == 0:
            return (0.0, 18.0 * w * sin(a), 0.0, 5.0 * w * sin(a), 0.0, 0.0)
        if k == 1:
            return (18.0 * w * cos(a), 18.0 * w * sin(a), 0.0, 0.0, 0.0, 6.0 * w * sin(a))
        return (0.0, 0.0, -14.0 * w * (0.5 - 0.5 * cos(a)), 0.0, 4.0 * w * sin(a), 10.0 * w * sin(a / 2.0))
    if name == "twist":                        # quick twists: level, going down, leaning back
        k, a, w = bar(3)
        return (0.0, 0.0, -16.0 * w if k == 1 else 0.0, 0.0, (0.0, 0.0, -6.0)[k] * w, 9.0 * w * sin(a))
    if name == "hula":                         # the tilt runs around in a circle, then the other way
        k, a, w = bar(2); d = 1.0 if k == 0 else -1.0
        return (-10.0 * w * cos(a), 10.0 * d * w * sin(a), 0.0, 6.0 * d * w * sin(a), 6.0 * w * cos(a), 0.0)
    w = _smooth(min(t, DANCE_S[name] - t) / 0.7)      # tap: a small bounce under the feet
    return (0.0, 0.0, -5.0 * w * (0.5 - 0.5 * cos(2.0 * math.pi * t)), 0.0, 0.0, 0.0)

def tap_lift(t):
    """(index, leg, height mm) of the foot that is in the air at time t of the tap dance, or None."""
    u = t - 0.5
    k = int(u / TAP_S) if u >= 0.0 else -1
    if not 0 <= k < len(TAP_ORDER):
        return None
    return k, TAP_ORDER[k], TAP_MM * math.sin(math.pi * (u - k * TAP_S) / TAP_S) ** 2

def _finite(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)

def _clamp(v, lo, hi):
    return max(lo, min(hi, v))

class CommandError(Exception):
    pass

MAX_SPEED = 5.0


class Robot(object):
    def __init__(self, cfg, driver):
        self.cfg = cfg
        self.geo = Geometry(cfg)
        self.gait = GaitEngine(self.geo, cfg)
        self.driver = driver
        s = cfg["safety"]
        self.watchdog_s = float(s["watchdog_s"])
        self.max_joint_step = math.radians(float(s["max_joint_speed_dps"]))   # rad per second
        self.rise_speed = math.radians(float(s["rise_speed_dps"]))
        self.rise_min = float(s["rise_min_s"])
        self.ik_hold_fault_s = float(s["ik_hold_fault_s"])
        self.v_low = float(s.get("voltage_warn_low_v", 0.0))
        self.v_high = float(s.get("voltage_warn_high_v", 99.0))
        self.i_warn = float(s.get("current_warn_a", 1e9))
        self.lowv_at = float(s.get("low_voltage_v", 6.5))                 # supply below this: limit the walking speed ...
        self.lowv_speed = float(s.get("low_voltage_speed", 1.0))         # ... to this, until the person lifts the limit
        self.lowv = None               # lowest voltage seen since the limit came on, or None
        self._lowv_n = 0
        self.terrain = None            # uneven terrain walking (terrain.py) while it is switched on (state STANDING)
        self.show = None               # wave or dance in progress (state STANDING)
        self.tempo = 1.0               # speed of the dances, 0.6 - 1.5
        self.pose_show = None
        self.battery = BatteryEstimator(cfg.get("battery"))
        self.rec = None
        self.settle = None
        self.speed_v = [0.0, 0.0]            # body velocity over the floor from the stance feet, mm/s (x forward, y left)
        self.speed_mm_s = 0.0
        self.yaw_rate = 0.0                  # body turn rate over the floor, rad/s, + = counter-clockwise (from the stance feet, like speed_v)
        self._prev_feet = None
        self._prev_stance = {}
        rc = cfg.get("rise", {})
        self.rise_staged = bool(rc.get("staged", True))
        self.rise_lift = float(rc.get("lift_mm", 10.0))            # how far the feet are lifted off the floor before they are put down again
        self.rise_up_dps = float(rc.get("up_dps", 60.0))           # ... but no faster than this on average: a leg that has dropped has far to go
        self.rise_up_s = float(rc.get("up_s", 0.9))                # 1. pull the legs in (feet off the floor)
        self.rise_center_s = float(rc.get("center_s", 0.4))        # 2. centre the coxas
        self.rise_down_s = float(rc.get("down_s", 0.6))            # 3. put the feet on the floor
        self.rise_push_s = float(rc.get("push_s", 2.0))            # 4. raise the body
        self.stand_balance = bool(rc.get("balance", True))         # 6./7. equalise the femur currents after standing (see autotrim)
        self.plant_off = {}                                        # feet were planted this far (x, y) from home; the re-plant moves them home
        self.plant_rem = {}
        self.push_plan = None
        sc = cfg.get("settle", {})
        self.settle_on = bool(sc.get("enabled", True))
        self.settle_lift = float(sc.get("lift_mm", 22.0))
        self.settle_up = float(sc.get("up_s", 0.5))
        self.settle_hold = float(sc.get("hold_s", 0.25))
        self.settle_gap = float(sc.get("gap_s", 0.3))
        ac = cfg.get("autotrim", {})
        self.at_gain = float(ac.get("gain_mm_s_per_ma", 0.005))     # a foot is raised/lowered at this speed per mA its femur is above/below the average
        self.at_rate = float(ac.get("max_rate_mm_s", 1.5))
        self.at_done = float(ac.get("converge_spread", 0.08))       # balanced when (max-min)/mean of the femur currents stays below this ...
        self.at_hold = float(ac.get("converge_hold_s", 2.0))        # ... for this long
        self.at_timeout = float(ac.get("balance_timeout_s", 60.0))
        self.at_stand_timeout = float(ac.get("stand_timeout_s", 20.0))   # the equalising after standing up gives up after this
        self.at_min_ma = float(ac.get("min_load_ma", 150.0))           # mean femur current below this: the feet are not carrying the robot, so there is nothing to equalise
        self.feet_loaded = None        # True: standing on the floor, False: feet in the air (on the stand), None: not known
        self.imu = None                # run.py sets this; used to notice that the robot was picked up while it is not standing
        self._imu_ok = None; self._imu_n = 0
        self._gr_t = 0.0; self._gr_ref = None; self._gr_rest = 0.0; self._gr_n = 0
        self.at_settle = float(ac.get("settle_s", 0.8))              # pause after the re-plant before the loop starts, so the currents are steady
        self.hold_ma = 26.9 * float(cfg.get("script", {}).get("hold_load_pct", 50.0))      # a pose left by a script: more load than this for 1.5 s = sit down
        self._hold_t = 0.0; self._fault_read_t = -1e9
        self.at_abort_ma = float(ac.get("abort_ma", 1600.0))        # stop at once if any femur draws more than this
        self.at_max_trim = float(ac.get("max_trim_mm", 12.0))
        self.trim = dict((n, float(cfg.get("foot_trim_mm", {}).get(n, 0.0))) for n in self.geo.leg_order)    # target foot height trim, mm, + = up
        self.trim_cur = dict((n, 0.0) for n in self.geo.leg_order)  # what is applied now (slews to the target at 6 mm/s)
        self.trim_path = None          # run.py sets this so measured trims survive a restart
        self.autotrim = None
        self.shutdown_cb = None                    # set by run.py: starts "sit, torque off, exit, power off"
        self.rec_t0 = 0.0
        self.record_path = os.path.join(os.path.expanduser("~/.pxhex"), "walk_record.csv")
        self.power = PowerModel(cfg.get("power"))
        self.camera_on = self.gamepad_on = lambda: False      # run.py sets these: both add to the supply current
        self.supply_a = self.servo_a = 0.0                    # estimated current from the battery, and the servos' part of it
        self.supply_peak_a = 0.0
        self.battery_path = None       # run.py sets this so the consumed-mAh count survives a restart
        self._bat_saved = 0.0
        self.require_arm = False       # real robot: motion stays locked until the person presses YES in the web page
        self.armed = True
        self.history = []        # (robot time s, volts, servo amps) about 5 per second, the last 15 minutes, for the UI graph
        self._hist_t = -1e9
        self.lock = threading.RLock()
        self.t = 0.0
        self.state = "SLEEP"
        self.fault = None
        self.torque_on = False
        self.rec = None
        self.script = ScriptRunner(self)
        self.fold = "curl"                                                        # the pose last asked for: curl or sky
        self.sky_time_s = max(1.0, float(cfg["pose"].get("sky_time_s", 4.0)))     # the tibias swing 125 degrees, so take it gently
        self.curl_sleep = float(cfg["pose"].get("curl_sleep_s", 2.0))              # curled this long: torque off (0 = keep holding)
        self._curl_t = 0.0
        self.curl_loose = False        # asleep in the curl, and a leg has moved out of it
        self.curl_ma = float(cfg["pose"].get("curl_abort_ma", 900.0))              # curling: a joint pushing this hard ...
        self.curl_err = math.radians(float(cfg["pose"].get("curl_abort_err_deg", 10.0)))   # ... or lagging this far has met something
        self.curl_bad_s = 0.0
        sleep = tuple(self.geo.sleep)
        self.q_cmd = dict((n, sleep) for n in self.geo.leg_order)
        self.q_meas = dict(self.q_cmd)
        self.tr = None
        self.sit_pending = False
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_time = -1e9
        self.pose = BodyPose(z=self.geo.home_height)
        self.pose_target = self.pose.copy()
        self.pose_good = self.pose.copy()
        self.stance = dict((n, True) for n in self.geo.leg_order)
        self.ik_hold_s = 0.0
        self.ik_message = None
        self.clip_ticks = 0
        self.clip_recent = 0.0
        self.notes = []          # short event log shown in the UI
        self.stats = {"ticks": 0, "overruns": 0, "max_dt_ms": 0.0, "last_dt_ms": 0.0}

    @property
    def walking(self):
        return self.gait.moving or (self.terrain is not None and self.terrain.busy)

    def set_lock(self, locked):
        with self.lock:
            self.require_arm = bool(locked)
            self.armed = not locked

    def save_battery(self):
        if not self.battery_path:
            return
        try:
            d = os.path.dirname(self.battery_path)
            if d and not os.path.isdir(d):
                os.makedirs(d)
            tmp = self.battery_path + ".tmp"
            with open(tmp, "w") as f:
                json.dump(self.battery.dump(), f)
            os.replace(tmp, self.battery_path)
        except (IOError, OSError, ValueError):
            pass

    def load_battery(self):
        if not self.battery_path:
            return
        try:
            with open(self.battery_path) as f:
                self.battery.load(json.load(f))
        except (IOError, OSError, ValueError):
            pass

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        with self.lock:
            self.driver.connect()
            m = self.driver.read_joints()
            if m:
                self.q_meas = dict(m)
                self.q_cmd = dict(m)
            self._note("started with %s" % self.driver.name)

    def stop(self):
        with self.lock:
            self.save_battery()
            try:
                self.driver.disable_torque()
            finally:
                self.torque_on = False
                self.driver.close()

    def _note(self, text):
        self.notes.append("%7.1fs  %s" % (self.t, text))
        del self.notes[:-12]

    # ------------------------------------------------------------------ commands
    def command(self, msg):
        """Dispatch one command dict from the UI. Returns a short message; raises CommandError if refused."""
        with self.lock:
            kind = msg.get("type")
            if kind == "script_stop":
                self.script.stop()
                return "stopping"
            if kind == "script_alive":
                self.script.alive()
                return "ok"
            if self.script.running:                                  # what a person does while a script runs
                if kind == "move":
                    if any(_finite(msg.get(k)) and msg.get(k) for k in ("x", "y", "w")):
                        self.script.stop("the stick was moved")
                    return "ok"
                if kind in ("sit", "shutdown", "disarm"):
                    self.script.stop("%s was pressed" % kind)
                elif kind not in ("estop", "speed", "tempo", "record", "battery_reset", "low_voltage_clear", "arm"):
                    raise CommandError("a script is running: stop it first")
            if kind == "shutdown":
                if self.shutdown_cb is None:
                    raise CommandError("shutdown is not available here")
                if msg.get("confirm") is not True:
                    raise CommandError("shutdown needs confirmation")
                self.cmd = (0.0, 0.0, 0.0)
                self.shutdown_cb()                                   # may raise CommandError (e.g. the sudo rule is missing)
                self._note("SHUTDOWN: " + ("legs stay curled" if self.state == "CURLED" else "sitting down") + ", cutting servo power, exiting, powering off the computer")
                return "shutting down"
            if kind == "move":
                return self.cmd_move(msg.get("x"), msg.get("y"), msg.get("w"))
            if kind == "stand":
                return self.cmd_stand()
            if kind == "sit":
                return self.cmd_sit()
            if kind in FOLDS:
                return self.cmd_fold(kind)
            if kind == "tempo":
                if not _finite(msg.get("value")):
                    raise CommandError("tempo must be a number")
                self.tempo = _clamp(float(msg["value"]), 0.6, 1.5)
                return "ok"
            if kind in SHOWS:
                return self.cmd_show(kind)
            if kind == "low_voltage_clear":
                return self.cmd_low_voltage_clear()
            if kind == "estop":
                return self.estop("E-STOP pressed")
            if kind == "clear":
                return self.cmd_clear()
            if kind == "gait":
                return self.cmd_gait(msg.get("name"))
            if kind == "arm":
                return self.cmd_arm(True)
            if kind == "disarm":
                return self.cmd_arm(False)
            if kind == "battery_reset":
                return self.reset_battery()
            if kind == "record":
                return self.cmd_record(bool(msg.get("on")))
            if kind == "speed":
                return self.cmd_speed(msg.get("value"))
            if kind == "pose":
                return self.cmd_pose(msg)
            if kind == "terrain":
                return self.cmd_terrain(msg)
            if kind == "autotrim":
                return self.cmd_autotrim()
            if kind == "trim_clear":
                return self.cmd_trim_clear()
            raise CommandError("unknown command %r" % (kind,))

    def reset_battery(self):
        done = self.battery.summary(); self.battery.reset(); self.save_battery(); self.lowv = None; self._note("battery counter reset. Before: " + done)
        return "battery counter reset"

    REC_MAX = 9000                                             # 3 minutes at 50 Hz

    def cmd_record(self, on):
        """Start/stop a walk recording: commanded vs measured joints, command age, gait phase, loop timing."""
        if on:
            self.rec = []
            self.rec_t0 = self.t
            self._note("recording started")
            return "recording"
        rows = getattr(self, "rec", None)
        self.script.recording = False
        self.rec = None
        if not rows:
            return "nothing recorded"
        return self.write_recording(rows, self.record_path)

    def write_recording(self, rows, path):
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
        except OSError:
            path = os.path.join(os.path.expanduser("~/.pxhex"), os.path.basename(path)); os.makedirs(os.path.dirname(path), exist_ok=True)
        head = ["t", "dt_ms", "state", "cmd_age_s", "cmd_x", "cmd_y", "cmd_w", "stride_x", "stride_y", "yaw", "phase", "lift", "limiter", "volts", "amps"]
        for n in self.geo.leg_order:
            for j in ("coxa", "femur", "tibia"):
                head += ["%s_%s_cmd" % (n, j), "%s_%s_meas" % (n, j), "%s_%s_ma" % (n, j)]
        with open(path, "w") as f:
            head += ["imu_roll", "imu_pitch", "imu_heading", "imu_ax", "imu_ay", "imu_az"]
            head += ["terrain"] + ["%s_force_n" % n for n in self.geo.leg_order] + ["%s_foot_z" % n for n in self.geo.leg_order]
            f.write(",".join(head + ["script_line"]) + "\n")
            for i, r in enumerate(rows):
                f.write(",".join(str(v) for v in r) + "\n")
                if i % 20 == 0:
                    time.sleep(0)                              # let the control loop in
        self._note("recording saved: %s (%d rows)" % (path, len(rows)))
        return "saved %s (%d rows)" % (path, len(rows))

    def _record_row(self, dt):
        h = self.driver.health()
        g = self.gait
        row = [round(self.t - self.rec_t0, 3), round(dt * 1000.0, 1), self.state, round(self.t - self.cmd_time, 2),
               round(self.cmd[0], 2), round(self.cmd[1], 2), round(self.cmd[2], 2),
               round(g.stride[0], 1), round(g.stride[1], 1), round(math.degrees(g.yaw), 1), round(g.phase, 3), round(g.lift_scale, 2),
               round(self.clip_recent, 2), h.get("voltage_v"), round(self.supply_a, 2)]
        sv = self.driver.servo_data() if hasattr(self.driver, "servo_data") else {}
        for n in self.geo.leg_order:
            c = self.q_cmd[n]; m = self.q_meas.get(n) if self.q_meas else None
            ma = sv.get(n, {}).get("cur_ma") or [None, None, None]
            for j in range(3):
                row.append(round(math.degrees(c[j]), 1))
                row.append(round(math.degrees(m[j]), 1) if m else "")
                row.append(ma[j] if ma[j] is not None else "")
        try:
            s = self.imu.status() if self.imu is not None else {}
        except Exception:                                      # an IMU problem must never disturb the robot
            s = {}
        row += [s["roll"], s["pitch"], s["heading"]] + list(s["accel"]) if s.get("ok") else [""] * 6       # degrees, m/s2; empty while the IMU is silent
        tw = self.terrain                                      # uneven terrain: phase, foot forces (N) and commanded foot heights (mm)
        row.append(tw.phase if tw else "")
        row += [round(tw.force.f[n], 1) if tw and n in tw.force.f else "" for n in self.geo.leg_order]
        row += [round(tw.p[n][2], 1) if tw else "" for n in self.geo.leg_order]
        row.append(self.script.line if self.script.running else "")
        return row

    def cmd_move(self, x, y, w):
        for v in (x, y, w):
            if not _finite(v):
                raise CommandError("move needs numeric x, y, w")
        if self.state != "STANDING":
            self.cmd = (0.0, 0.0, 0.0)
            raise CommandError("not standing")
        self.sit_pending = False if (x or y or w) else self.sit_pending
        if x or y or w:
            self._show_stop()                          # the stick ends a wave or dance; walking starts when the feet are down
        self.cmd = (_clamp(float(x), -1, 1), _clamp(float(y), -1, 1), _clamp(float(w), -1, 1))
        self.cmd_time = self.t
        return "ok"

    def cmd_arm(self, on):
        if on:
            if not self.armed:
                self.armed = True
                self._note("motion ENABLED from the web page")
            return "motion enabled"
        if self.state not in ("SLEEP", "CURLED", "FAULT"):
            raise CommandError("sit down before locking motion")
        if self.require_arm and self.armed:
            self.armed = False
            self._note("motion locked")
        return "motion locked"

    def cmd_stand(self):
        if not self.armed:
            raise CommandError("motion is locked: confirm with YES in the web page first")
        if self.state == "FAULT":
            raise CommandError("clear the fault first")
        if self.state in ("RISING", "STANDING"):
            self.sit_pending = False
            return "already standing"
        if self.state == "SITTING" or self.state in FOLDING:
            raise CommandError("busy " + {"SITTING": "sitting down", "CURLING": "curling", "RAISING": "raising the legs", "SPREADING": "spreading the legs"}[self.state])
        from_sky = self.state in ("SKY", "SERVICE", "SCRIPTED")
        self.pose = BodyPose(z=_clamp(self.pose_target.z, *self.geo.height_range))
        self.pose_target = self.pose.copy()
        target = self._home_joints(self.pose)          # raises CommandError if unreachable
        self._power_up()
        self.plant_off = {}; self.plant_rem = {}
        self._relax([])
        if from_sky or self._legs_up():
            self._begin(self._all(self.geo.sleep), "UNCURL", self._swing_time(self.geo.sleep))
            self._note("standing up: bringing the legs down first")
            return "standing up"
        if any(self.q_cmd[n][2] > self.geo.limits_for(n)[2][1] + math.radians(2.0) for n in self.geo.leg_order):
            self._begin(self._all(self.geo.sleep), "UNCURL")
            self._note("standing up: unfolding the curled legs first")
            return "standing up"
        return self._begin_rise(target)

    def _power_up(self):
        """Torque on (the servos hold where they are) and start planning from the measured pose."""
        try:
            self.driver.enable_torque()
            self.torque_on = True
            m = self.driver.read_joints()
        except Exception as e:                         # driver refused: stay put
            self.estop("driver error: %s" % e)
            raise CommandError("driver error: %s" % e)
        if m:
            self.q_meas = dict(m)
            self.q_cmd = dict(m)

    def _relax(self, targets):
        """Let the driver accept angles outside the walking limits, but only as far as the legs already are or the given poses need.
        Without this a leg that starts outside its limits would be snapped to the limit by the driver's clamp."""
        out = {}
        for n in self.geo.leg_order:
            pts = [self.q_cmd[n]] + list(targets)
            out[n] = tuple((min([lo] + [p[j] for p in pts]), max([hi] + [p[j] for p in pts]))
                           for j, (lo, hi) in enumerate(self.geo.limits_for(n)))
        self.driver.relax = out

    def _all(self, q):
        return dict((n, tuple(q)) for n in self.geo.leg_order)

    def _legs_up(self):
        """Every leg points up (the sky pose, or raised by hand)."""
        return all(q[1] < math.radians(-60.0) and q[2] < math.radians(20.0) for q in self.q_cmd.values())

    def _swing_time(self, target):
        """Seconds for a swing between the sky pose and target: sky_time_s for the full 125 degrees, less for a shorter way."""
        full = max(abs(a - b) for a, b in zip(self.geo.sky, self.geo.sleep)) or 1.0
        far = max(abs(a - b) for q in self.q_cmd.values() for a, b in zip(q, target))
        return max(self.rise_min, self.sky_time_s * far / full)

    def _posture(self):
        """(roll, pitch, heading, |acceleration|) from the IMU, or None."""
        try:
            s = self.imu.status() if self.imu is not None else None
            return (s["roll"], s["pitch"], s["heading"], math.sqrt(sum(a * a for a in s["accel"]))) if s and s.get("ok") else None
        except Exception:                              # an IMU problem must never disturb the robot
            return None

    def _imu_watch(self):
        """Once a second: a line in the log when the IMU goes silent or comes back."""
        self._imu_n += 1
        if self.imu is None or self._imu_n % 50:
            return
        try:
            s = self.imu.status()
        except Exception:
            return
        ok = bool(s.get("ok"))
        if self._imu_ok is None and not ok and self._imu_n < 500:          # it may take a few seconds to start
            return
        if ok != self._imu_ok:
            if not ok:
                self._note("IMU: no data (%s)" % s.get("error", "silent"))
            elif self._imu_ok is False:
                self._note("IMU: data is back")
            self._imu_ok = ok

    def _ground_step(self, dt):
        """Are the feet carrying the robot? Only standing still tells: the femurs then push (about +270 mA on average on the floor)
        or just hold the legs up (about -40 mA on the stand). In the other poses the last answer "in the air" is kept only while the
        IMU says the robot has not been moved; without an IMU it is forgotten."""
        if self.state in ("FAULT", "RISING") or not (self.torque_on or self.state == "CURLED"):
            self.feet_loaded = None; self._gr_t = 0.0
            return
        if self.state == "STANDING":
            if self.walking or self.settle is not None or self.autotrim is not None or self.show is not None or self.script.layered or self.script.body is not None:
                self._gr_t = 0.0                       # keep the last answer while walking
                return
            f = self._femur_ma()
            v = None
            if f:
                mean = sum(f.values()) / len(f)
                if mean > self.at_min_ma:
                    v = True
                elif mean < 100.0 and max(abs(x) for x in f.values()) < self.at_min_ma:
                    v = False
            if v is not False:
                self._gr_t = 0.0
                self.feet_loaded = v                   # loaded or doubtful: at once
                return
            self._gr_t += dt
            if self._gr_t >= 1.0 and self.feet_loaded is not False:
                self.feet_loaded = False               # in the air: only after a full second
                self._note("feet are in the air (on the stand): poses are available without sitting first")
            self._gr_n += 1
            if self._gr_n % 5 == 0:
                self._gr_ref = self._posture()
            self._gr_rest = 0.0
            return
        if self.feet_loaded is not False:
            self.feet_loaded = None
            return
        self._gr_rest = self._gr_rest + dt if self.tr is None else 0.0
        self._gr_n += 1
        if self._gr_n % 5:
            return
        p, ref = self._posture(), self._gr_ref
        if p and ref:
            still = self._gr_rest > 1.0                # the legs' own swinging shakes the robot a little
            tilt = max(abs(p[0] - ref[0]), abs(p[1] - ref[1]))
            turn = abs((p[2] - ref[2] + 180.0) % 360.0 - 180.0)
            if tilt < (3.0 if still else 5.0) and turn < 8.0 and (not still or abs(p[3] - ref[3]) < 0.8):
                return
            self._note("the robot was moved: not sure any more that it is on the stand")
        self.feet_loaded = None

    def cmd_fold(self, name):
        """The show and storage poses, from sitting or from each other; also straight from standing when the feet are in the air.
        curl ("Curl and sleep"): the legs fold in tighter than sitting, then the servos switch off (_curl_step). The feet end up lower than the belly, so this is for a robot on a stand or in the hand.
        sky:  the legs unfold outward and then up, with the belly on the floor. The feet only ever rise, so it works anywhere with room.
        service: the legs straight out to the sides at hip height, to reach screws and cables. The feet only rise here too."""
        moving, there = FOLDS[name]
        if not self.armed:
            raise CommandError("motion is locked: confirm with YES in the web page first")
        if self.state == "FAULT":
            raise CommandError("clear the fault first")
        asleep = self.state == "CURLED" and not self.torque_on         # curl again then tucks the legs back in
        if self.state in (moving, there) and not (asleep and name == "curl"):
            return "already in the %s pose" % name
        if self.state == "STANDING" and self.feet_loaded is False:
            if self.walking or self.settle is not None or self.autotrim is not None or self.show is not None:
                raise CommandError("stop moving first, then " + name)
            self.cmd = (0.0, 0.0, 0.0); self.sit_pending = False       # goes through the sitting pose (FOLD2 below)
        elif self.state not in ("SLEEP", "SCRIPTED") + FOLDED:
            raise CommandError("sit down first, then " + name)
        else:
            self._power_up()
        self._relax([self.geo.sleep, self.geo.curl, self.geo.sky, self.geo.service])
        self.curl_bad_s = 0.0
        self.fold = name
        # Legs that are neither folded, curled nor up (hanging or spread) go through the sitting pose first.
        tidy = self._legs_up() or (self.state == "SERVICE" and name == "sky") or all(q[1] < math.radians(-70.0) and q[2] > math.radians(70.0) for q in self.q_cmd.values())
        if tidy:
            self._fold_go()
        else:
            self._begin(self._all(self.geo.sleep), "FOLD2")
        self._note({"curl": "curling the legs in", "sky": "raising the legs to the sky", "service": "stretching the legs out for service"}[name])
        return {"curl": "curling", "sky": "raising the legs", "service": "stretching the legs out"}[name]

    def _fold_go(self):
        q = getattr(self.geo, self.fold)
        slow = self.fold != "curl" or self._legs_up()
        self._begin(self._all(q), FOLDS[self.fold][1], self._swing_time(q) if slow else None)

    def _fold_guard(self, dt):
        """While curling or raising: a joint that pushes hard or falls behind has met something. Go back to sitting."""
        sv = self.driver.servo_data() if hasattr(self.driver, "servo_data") else {}
        bad = None
        for n in self.geo.leg_order:
            ma = sv.get(n, {}).get("cur_ma") or [None] * 3
            for j, k in enumerate(("coxa", "femur", "tibia")):
                if (ma[j] is not None and abs(ma[j]) > self.curl_ma) or abs(self.q_cmd[n][j] - self.q_meas[n][j]) > self.curl_err:
                    bad = "%s %s" % (n.replace("_", " "), k)
        self.curl_bad_s = self.curl_bad_s + dt if bad else 0.0
        if self.curl_bad_s >= 0.15:
            self._begin(self._all(self.geo.sleep), "SITTING", self._swing_time(self.geo.sleep) if self.fold != "curl" else None)
            self._note("%s stopped: %s met something%s; back to sitting" % (self.fold, bad, " (is the robot on the floor?)" if self.fold == "curl" else ""))

    def _curl_step(self, dt):
        """Curled: hold for curl_sleep_s, then switch the servos off. The legs stay folded by gearbox friction (checked on the robot,
        2026-12-31). Any command that moves the legs switches them on again, starting from where the legs are."""
        self._curl_t += dt
        if self.torque_on:
            self.driver.write_joints(self.q_cmd)
            if self.curl_sleep > 0.0 and self._curl_t >= self.curl_sleep:
                self.driver.disable_torque()
                self.torque_on = False
                self._note("asleep: legs curled, servos off")
            return
        loose = [n for n in self.geo.leg_order if max(abs(a - b) for a, b in zip(self.q_meas[n], self.geo.curl)) > math.radians(10.0)]
        if loose and not self.curl_loose:
            self._note("asleep: %s moved out of the curl" % ", ".join(n.replace("_", " ") for n in loose))
        self.curl_loose = bool(loose)

    def _begin_rise(self, target):
        plan = self._plan_rise() if self.rise_staged else None
        if plan:
            self.push_plan = plan
            q_up = dict((n, (self.q_cmd[n][0], plan["q_lift"][n][1], plan["q_lift"][n][2])) for n in self.geo.leg_order)
            far = max(abs(a - b) for n in self.geo.leg_order for a, b in zip(self.q_cmd[n], q_up[n]))
            self._begin(q_up, "UP", max(self.rise_up_s, math.degrees(far) / self.rise_up_dps))
            self._note("standing up: legs pulled in, coxas centred, feet put down, then the body rises")
        else:
            self._begin(target, "RISING")
            self._note("standing up (the gentle sequence does not fit inside the joint margins: plain rise)")
        return "standing up"

    def cmd_sit(self):
        if self.state == "FAULT":
            raise CommandError("clear the fault first")
        if self.state in ("SLEEP", "SITTING"):
            return "already sitting"
        if self.state in FOLDING + FOLDED + ("SCRIPTED",):
            if not self.armed:
                raise CommandError("motion is locked: confirm with YES in the web page first")
            up = self.state not in ("CURLING", "CURLED")
            if not self.torque_on:                         # asleep in the curl: wake up where the legs are now
                self._power_up()
                self._relax([self.geo.sleep, self.geo.curl])
            self._begin(self._all(self.geo.sleep), "SITTING", self._swing_time(self.geo.sleep) if up else None)
            self._note("bringing the legs down to the sitting pose" if up else "unfolding the legs to the sitting pose")
            return "unfolding to sit"
        if self.state == "RISING":
            raise CommandError("busy standing up")
        self.cmd = (0.0, 0.0, 0.0)
        self.autotrim = None
        self._show_stop()
        self.sit_pending = True
        self._note("sit requested")
        return "sitting down once stopped"

    def estop(self, reason="E-STOP"):
        self.settle = None
        self.autotrim = None
        self.show = None
        try:
            self.driver.disable_torque()
        except Exception:
            pass
        self.torque_on = False
        if self.state == "FAULT" and self.fault and not self.fault.startswith("E-STOP"):
            reason = self.fault                            # E-STOP on top of a fault: keep showing what went wrong
        self.state = "FAULT"
        self.fault = reason
        self.tr = None
        self.sit_pending = False
        self.cmd = (0.0, 0.0, 0.0)
        self.gait.reset()
        self._note("FAULT: %s" % reason)
        return "stopped"

    def cmd_clear(self):
        if self.state != "FAULT":
            return "no fault"
        try:
            try:
                self.driver.disable_torque()
            except Exception:
                self.driver.read_joints()                  # says which servo is silent
                raise
            done = self.driver.clear_errors() if hasattr(self.driver, "clear_errors") else []      # an overloaded servo stays locked until it restarts
            for d in done:
                self._note("restarted %s" % d)
            m = self.driver.read_joints()              # a servo that still reports an error keeps us in FAULT
        except Exception as e:
            self._note("cannot clear: %s" % e)
            raise CommandError("cannot clear: %s" % e)
        self.state = "SLEEP"
        self.fault = None
        if m:
            self.q_meas = dict(m)
            self.q_cmd = dict(m)
        self._note("fault cleared; pose unknown, press Stand to rise from where the legs are")
        return "cleared; restarted " + "; ".join(done) if done else "cleared"

    def cmd_gait(self, name):
        if name not in GAITS:
            raise CommandError("unknown gait %r" % (name,))
        if self.terrain is not None and name != "tripod":
            raise CommandError("uneven terrain walks in tripod: switch it off first")
        if self.walking:
            raise CommandError("stop walking before changing gait")
        self.gait.set_gait(name)
        self.gait.phase = 0.0
        return "gait " + name

    def cmd_speed(self, v):
        if not _finite(v):
            raise CommandError("speed needs a number")
        if self.terrain is not None and not self.terrain.leaving:
            self.gait.speed = _clamp(float(v), 0.2, self.terrain.speed)
            return "ok" if float(v) <= self.terrain.speed else "uneven terrain: speed limited to %.1f" % self.terrain.speed
        self.gait.speed = _clamp(float(v), 0.2, MAX_SPEED if self.lowv is None else self.lowv_speed)
        return "ok" if self.gait.speed >= float(v) or self.lowv is None else "low voltage: speed limited to %.2f" % self.lowv_speed

    # ------------------------------------------------------------------ uneven terrain
    def cmd_terrain(self, m):
        """{"on": true/false} and/or {"clearance": mm}."""
        if "clearance" in m and self.terrain is not None:
            if not _finite(m["clearance"]):
                raise CommandError("clearance must be a number")
            self.terrain.clear = _clamp(float(m["clearance"]), *self.terrain.clear_range)
        if "on" not in m:
            if self.terrain is None:
                raise CommandError("uneven terrain is off")
            return "ok"
        if not m["on"]:
            if self.terrain is None:
                return "already off"
            self.terrain.leaving = True
            return "going back to normal walking"
        if self.terrain is not None:
            self.terrain.leaving = False
            return "already on"
        if not self.armed:
            raise CommandError("motion is locked: confirm with YES in the web page first")
        if self.state != "STANDING":
            raise CommandError("stand first")
        if self.walking or self.settle is not None or self.autotrim is not None or self.show is not None or self.sit_pending:
            raise CommandError("wait until the robot stands still")
        if self.script.running or self.script.layered or self.script.body is not None:
            raise CommandError("a script still holds the robot: let it finish first")
        f = self._femur_ma()
        if f is None:
            raise CommandError("no servo loads available, so the feet cannot feel the floor")
        if self.feet_loaded is False:
            raise CommandError("the feet are in the air: put the robot on the floor first")
        t = TerrainWalk(self, self.cfg)
        new = self.pose_target.copy(); new.z = _clamp(max(t.height, new.z), *self.geo.height_range); new.roll = new.pitch = new.yaw = new.x = new.y = 0.0
        t.saved = {"speed": self.gait.speed, "gait": self.gait.name, "z": self.pose_target.z}
        t.start(dict((n, (h[0], h[1], self.trim_cur[n])) for n, h in ((n, self.geo.home_foot(n)) for n in self.geo.leg_order)))
        self._home_joints(new)
        self.pose_target = new
        self.gait.set_gait("tripod"); self.gait.reset()
        self.gait.speed = min(self.gait.speed, t.speed) if self.lowv is not None else t.speed
        self.terrain = t
        self._note("uneven terrain on: tripod, speed %.1f, body up to %d mm, about %d mm foot clearance; every foot feels for the floor" % (t.speed, round(new.z), round(t.clear)))
        return "uneven terrain on"

    def _terrain_end(self, why="off"):
        t = self.terrain
        if t is None:
            return
        self.terrain = None
        if t.saved:
            self.gait.set_gait(t.saved["gait"])
            self.gait.speed = t.saved["speed"] if self.lowv is None else min(t.saved["speed"], self.lowv_speed)
            self.pose_target.z = t.saved["z"]
        self.gait.reset()
        self._note("uneven terrain %s: back to %s, speed %.1f" % (why, self.gait.name, self.gait.speed))

    def _low_voltage_step(self, v):
        """The supply sagged below low_voltage_v (two readings in a row, 40 ms): keep the speed down until the person lifts the limit.
        It does not lift by itself: the voltage recovers as soon as the robot slows down, and it would only sag again."""
        self._lowv_n = self._lowv_n + 1 if 0.0 < v < self.lowv_at else 0
        if self.lowv is not None:
            self.lowv = min(self.lowv, v) if v > 0.0 else self.lowv
        elif self._lowv_n >= 2:
            self.lowv = v
            self.gait.speed = min(self.gait.speed, self.lowv_speed)
            self._note("LOW VOLTAGE: the supply dropped to %.1f V; speed limited to %.2f until you lift the limit" % (v, self.lowv_speed))
            if self.show is not None and not self.show["stop"]:
                self._show_stop(); self._note("%s stopped: low voltage" % self.show["name"])

    def cmd_low_voltage_clear(self):
        if self.lowv is None:
            return "no limit"
        v = self.driver.health().get("voltage_v")
        if isinstance(v, (int, float)) and v < self.v_low:
            raise CommandError("the supply is still low (%.1f V): charge or change it first" % v)
        self.lowv = None; self._lowv_n = 0
        self._note("low-voltage speed limit lifted (speed stays at %.2f until you raise it)" % self.gait.speed)
        return "limit lifted: raise the speed when you want"

    # ------------------------------------------------------------------ wave and dance
    def cmd_show(self, name):
        if not self.armed:
            raise CommandError("motion is locked: confirm with YES in the web page first")
        if self.show is not None:                      # pressed again (or the other one): stop
            self._show_stop()
            return "stopping"
        if self.state != "STANDING":
            raise CommandError("stand first, then " + name)
        if self.terrain is not None:
            raise CommandError("switch off Uneven terrain first, then " + name)
        if self.walking or self.settle is not None or self.autotrim is not None or self.sit_pending:
            raise CommandError("stop moving first, then " + name)
        if self.lowv is not None:
            raise CommandError("low voltage: lift the speed limit first")
        self.pose = self.pose.copy()
        for amp in (1.0, 0.8, 0.6, 0.4):               # rehearse it: every joint must stay inside its limits from start to end
            if self._show_fits(name, amp):
                break
        else:
            raise CommandError("%s does not fit from this body position: press Reset body pose first" % name)
        self.cmd = (0.0, 0.0, 0.0)
        self.pose_target = self.pose.copy()
        self.show = {"name": name, "t": 0.0, "amp": amp, "body": 0.0, "leg": 0.0, "swing": 0.0, "stop": False, "over": 0.0, "last": None, "rate": self.tempo, "run": 0.0}
        self._note(("waving hello" if name == "wave" else "dancing" if name == "dance" else "dancing: " + name) + (" (smaller moves: %d%%)" % round(amp * 100) if amp < 1.0 else ""))
        return "waving" if name == "wave" else "dancing"

    def _show_stop(self):
        if self.show is not None:
            self.show["stop"] = True

    def _show_pose(self, name, t, amp, body):
        p = self.pose.copy()
        if name in DANCES:
            x, y, z, ro, pi, ya = dance_offsets(name, t)
        else:
            x, y, z, ro, pi, ya = WAVE_SHIFT + (0.0, 0.0, 0.0, 0.0)
        k = amp * _smooth(body)
        p.x += k * x; p.y += k * y
        p.z = _clamp(p.z + k * z, min(p.z, self.geo.height_range[0]), max(p.z, self.geo.height_range[1]))
        p.roll += math.radians(k * ro); p.pitch += math.radians(k * pi); p.yaw += math.radians(k * ya)
        return p

    def _show_fits(self, name, amp):
        feet = dict((n, tuple(a + b for a, b in zip(self.geo.home_foot(n), (0.0, 0.0, self.trim[n])))) for n in self.geo.leg_order)
        steps = [(i * 0.05, 1.0) for i in range(int(DANCE_S[name] / 0.05) + 1)] if name in DANCES else [(0.0, i / 10.0) for i in range(11)]
        try:
            for t, body in steps:
                f, tap = feet, tap_lift(t) if name == "tap" else None
                if tap:
                    x, y, z = feet[tap[1]]
                    f = dict(feet); f[tap[1]] = (x, y, z + amp * tap[2])
                self._solve(f, self._show_pose(name, t, amp, body))
        except IKError:
            return False
        return True

    def _show_step(self, dt):
        """Advance the show one tick. Dances: the body moves over planted feet; tap also lifts one foot at a time. Wave: body away from the leg, leg up, swing, leg down, body back;
        a stop runs the same way back from wherever it is, so the foot is always put down before the weight returns."""
        sh = self.show
        cur = self._femur_ma()
        sh["over"] = sh["over"] + dt if cur and max(abs(v) for v in cur.values()) > self.at_abort_ma else 0.0
        if sh["over"] > 0.3 and not sh["stop"]:
            sh["stop"] = True; self._note("%s stopped: a femur was over %d%% load" % (sh["name"], round(self.at_abort_ma / 26.9)))
        def go(key, up, secs):
            sh[key] = max(0.0, min(1.0, sh[key] + (dt if up else -dt) / secs))
        if sh["name"] in DANCES:
            end = DANCE_S[sh["name"]]
            sh["run"] += dt
            if sh["run"] >= DANCE_MAX_S - 1.0:
                sh["stop"] = True                      # the last second is for coming to rest
            sh["rate"] += max(-dt, min(dt, self.tempo - sh["rate"]))
            if sh["name"] == "tap" and sh["stop"] and sh["last"] is None:
                tap = tap_lift(sh["t"]); sh["last"] = tap[0] if tap else -1        # finish the tap in progress, then no more
            sh["t"] = (sh["t"] + dt * sh["rate"]) % end    # every dance starts and ends at rest, so it can start over
            down = self._tap(sh) is None
            go("body", not (sh["stop"] and down), 0.8)
            done = sh["stop"] and down and sh["body"] <= 0.0
        else:
            if sh["leg"] >= 1.0:
                sh["t"] += dt
            back = sh["stop"] or sh["t"] >= 4.5
            go("swing", sh["leg"] >= 1.0 and not back, 0.5)
            if sh["swing"] <= 0.0 or not back:
                go("leg", sh["body"] >= 1.0 and not back, 1.4)
            if sh["leg"] <= 0.0 or not back:
                go("body", not back, 1.0)
            done = back and sh["body"] <= 0.0 and sh["leg"] <= 0.0
        if done:
            self._note("%s finished" % sh["name"]); self.show = None

    def _tap(self, sh):
        """The foot the tap dance holds in the air now: (index, leg, mm), or None."""
        tap = tap_lift(sh["t"]) if sh["name"] == "tap" else None
        return tap if tap and (sh["last"] is None or tap[0] == sh["last"]) else None

    def _wave_joints(self, q):
        """The waving leg: from where the foot stands (q) to the raised pose, plus the swing."""
        sh = self.show; k = _smooth(sh["leg"]); s = _smooth(sh["swing"]) * math.sin(2.0 * math.pi * 0.9 * sh["t"])
        up = (WAVE_Q[0] + math.radians(20.0) * s, WAVE_Q[1], WAVE_Q[2] + math.radians(10.0) * s)
        return tuple(a + (b - a) * k for a, b in zip(q, up))

    def cmd_pose(self, m):
        if self.state != "STANDING":
            raise CommandError("not standing")
        if self.autotrim is not None:
            raise CommandError("auto-trim is running")
        if self.terrain is not None:
            return "uneven terrain holds the body level"
        if self.show is not None:
            raise CommandError("busy: " + self.show["name"])
        new = self.pose_target.copy()
        lim = {"height": (self.geo.height_range[0], self.geo.height_range[1]), "roll": (-15, 15),
               "pitch": (-15, 15), "yaw": (-20, 20), "shift_x": (-40, 40), "shift_y": (-40, 40)}
        for key in lim:
            if key in m:
                if not _finite(m[key]):
                    raise CommandError("%s must be a number" % key)
                v = _clamp(float(m[key]), *lim[key])
                if key == "height": new.z = v
                elif key == "roll": new.roll = math.radians(v)
                elif key == "pitch": new.pitch = math.radians(v)
                elif key == "yaw": new.yaw = math.radians(v)
                elif key == "shift_x": new.x = v
                elif key == "shift_y": new.y = v
        try:
            self._home_joints(new)
        except CommandError as e:
            raise CommandError("pose refused: %s" % e)
        self.pose_target = new
        return "ok"

    # ------------------------------------------------------------------ kinematics helpers
    def _solve(self, feet, pose):
        """feet in frame F -> joints per leg. Raises IKError carrying the leg name in .leg"""
        out = {}
        for n in self.geo.leg_order:
            pb = pose.foot_f_to_body(feet[n])
            try:
                out[n] = self.geo.ik_leg(self.geo.body_to_leg(n, pb), leg=n)
            except IKError as e:
                e.leg = n
                raise
        return out

    def _home_joints(self, pose):
        feet = dict((n, self.geo.home_foot(n)) for n in self.geo.leg_order)
        try:
            return self._solve(feet, pose)
        except IKError as e:
            raise CommandError("%s: %s" % (e.leg, e))

    def _rise_feet_pose(self, s):
        """Push stage: the feet stay where they were planted (on the floor) while the body rises from the belly (s = 0) to the
        standing height (s = 1)."""
        z0 = self.geo.bottom
        b = s * s * (3.0 - 2.0 * s)
        pose = BodyPose(z=z0 + (self.pose.z - z0) * b)
        return pose, dict((n, (self.push_plan["plant"][n][0], self.push_plan["plant"][n][1], 0.0)) for n in self.geo.leg_order)

    def _plan_rise(self):
        """Gentle stand-up from the belly: (1) pull femur and tibia in to lift every foot off the floor, (2) centre the coxas,
        (3) put the feet on the floor, (4) raise the body with every foot planted so nothing slides. The legs are folded so far
        in on the belly that a foot cannot be put on the floor at its home radius without going past the joint margins (3 degrees
        inside the measured stops), so each foot is planted a few mm further out, at the nearest radius where the lifted pose,
        the planted pose and the whole rise stay inside every joint's limits; the tripod re-plant after standing up then moves
        it to its home position. The lift is reduced if that is what it takes. None if nothing fits (plain rise instead)."""
        g = self.geo
        z0 = g.bottom
        zt = self.pose.z
        def feasible(n, r, zleg):
            try:
                g.ik_leg((r, 0.0, zleg), leg=n)
                return True
            except IKError:
                return False
        for lift in (10.0, 8.0, 6.0, 4.0, 2.0):
            if lift > self.rise_lift:
                continue
            zs = [-z0 + lift, -z0] + [-(z0 + (zt - z0) * k / 20.0) for k in range(1, 21)]
            radius = {}
            for n in g.leg_order:
                r = g.home_radius
                while r <= g.home_radius + 25.0 and not all(feasible(n, r, z) for z in zs):
                    r += 0.5
                if r > g.home_radius + 25.0:
                    break
                radius[n] = r
            if len(radius) < len(g.leg_order):
                continue
            plant = {}
            for n in g.leg_order:
                hx, hy, _ = g.home_foot(n)
                px, py = g.hip[n]
                k = radius[n] / g.home_radius
                plant[n] = (px + (hx - px) * k, py + (hy - py) * k)
            belly = BodyPose(z=z0)
            try:
                q_lift = self._solve(dict((n, (plant[n][0], plant[n][1], lift)) for n in g.leg_order), belly)
                q_floor = self._solve(dict((n, (plant[n][0], plant[n][1], 0.0)) for n in g.leg_order), belly)
            except IKError:
                continue
            return {"plant": plant, "lift": lift, "q_lift": q_lift, "q_floor": q_floor}
        return None

    def _begin(self, target, next_state, dur=None):
        # Start from the last COMMANDED pose so the command stream stays continuous. (cmd_stand has already set
        # q_cmd to the measured pose when the torque was just enabled, which is the only case that matters.)
        q0 = self.q_cmd
        self.script.forget()
        if dur is None:
            dmax = 0.0
            for n in self.geo.leg_order:
                for a, b in zip(q0[n], target[n]):
                    dmax = max(dmax, abs(a - b))
            dur = max(self.rise_min, dmax / self.rise_speed)
        self.tr = {"t": 0.0, "dur": dur, "q0": dict(q0), "q1": dict(target), "next": next_state}
        self.state = {"RISING": "RISING", "UP": "RISING", "CENTER": "RISING", "DOWN": "RISING", "UNCURL": "RISING", "SITTING": "SITTING",
                      "CURLED": "CURLING", "SKY": "RAISING", "SERVICE": "SPREADING", "FOLD2": FOLDS[self.fold][0]}.get(next_state, self.state)
        self.gait.reset()

    # ------------------------------------------------------------------ control step
    def step(self, dt):
        """Advance the robot by dt seconds (called at ~50 Hz)."""
        with self.lock:
            if dt > 0.1:
                self.stats["overruns"] += 1
                dt = 0.1
            self.t += dt
            self.stats["ticks"] += 1
            try:
                self.driver.tick(dt)
                m = self._read_faulted() if self.state == "FAULT" else self.driver.read_joints()
                if m:
                    self.q_meas = dict(m)
                self._sample_supply(dt)
                self.script.tick(dt)
                if self.state in ("RISING", "SITTING") + FOLDING:
                    self._step_transition(dt)
                elif self.state == "STANDING":
                    self._step_standing(dt)
                elif self.state == "CURLED":
                    self._curl_step(dt)
                elif self.state == "SCRIPTED":
                    self._write_limited(self.script.apply_joints(dict(self.q_cmd)), dt)
                    self._hold_guard(dt)
                elif self.state in ("SLEEP",) + FOLDED and self.torque_on:
                    self.driver.write_joints(self.q_cmd)       # keep holding the folded pose
                if self.state != "STANDING":
                    self.autotrim = None
                    self._terrain_end()
                    self.show = None
                    if self.state in ("SLEEP", "SITTING", "FAULT", "SCRIPTED") + FOLDING + FOLDED:
                        self.plant_off = {}; self.plant_rem = {}
                    if self.state != "WALKING":
                        self.trim_cur = dict((n, 0.0) for n in self.geo.leg_order)
                    self.speed_v = [0.0, 0.0]; self.speed_mm_s = 0.0; self.yaw_rate = 0.0; self._prev_feet = None
                self._ground_step(dt)
                self._imu_watch()
                if getattr(self, "rec", None) is not None:
                    self.rec.append(self._record_row(dt))
                    if len(self.rec) >= self.REC_MAX:
                        if self.script.recording:
                            self.script._save_recording(); self.script.rec_full = True
                        else:
                            self.cmd_record(False)
            except Exception as e:                             # driver or logic failure: stop safely
                if self.state != "FAULT":
                    self.estop("controller error: %s" % e)

    def _read_faulted(self):
        """Keep the page alive in FAULT. Silent servos cost a long timeout each time, so then ask only twice a second."""
        if getattr(self.driver, "silent", 0) and self.t - self._fault_read_t < 0.5:
            return None
        self._fault_read_t = self.t
        return getattr(self.driver, "read_faulted", self.driver.read_joints)()

    def _hold_guard(self, dt):
        """A script has ended and its pose stays: a servo that has to push hard all the time locks itself after a while. Sit down before that."""
        sv = self.driver.servo_data() if hasattr(self.driver, "servo_data") and not self.script.running else {}
        ma, who = max([(abs(v), "%s %s" % (n.replace("_", " "), ("coxa", "femur", "tibia")[j])) for n in sv for j, v in enumerate(sv[n]["cur_ma"]) if v is not None] or [(0.0, "")])
        self._hold_t = self._hold_t + dt if ma > self.hold_ma else 0.0
        if self._hold_t > 1.5:
            self._hold_t = 0.0
            text = "the %s has to hold %d%% load: sitting down, so that it does not overload" % (who, round(ma / 26.9))
            self._note(text); self.script.add_log(text)
            self.cmd_sit()

    def _sample_supply(self, dt):
        h = self.driver.health()
        v, a = h.get("voltage_v"), h.get("current_a")
        on = self.state != "FAULT" or h.get("servos_silent", 0) < 3 * len(self.geo.leg_order)
        base, self.servo_a = self.power.split(a, self.camera_on(), self.gamepad_on(), on)
        self.supply_a = base + self.servo_a; self.supply_peak_a = max(self.supply_peak_a, self.supply_a)
        if on: self.battery.update(dt, v, self.supply_a, self.servo_a)
        else: self.battery.count(dt, self.supply_a)
        if self.battery_path and self.t - self._bat_saved >= 30.0:
            self._bat_saved = self.t
            self.save_battery()
        if isinstance(v, (int, float)):
            self._low_voltage_step(float(v))
        if isinstance(v, (int, float)) and self.t - self._hist_t >= 0.2:
            self._hist_t = self.t
            self.history.append((round(self.t, 1), round(float(v), 2), round(self.supply_a, 2)))
            if len(self.history) > 4500:
                del self.history[:len(self.history) - 4500]

    def supply_history(self):
        with self.lock:
            return {"t": round(self.t, 1), "samples": [list(x) for x in self.history]}

    def _step_transition(self, dt):
        tr = self.tr
        kind_push = tr.get("kind") == "push"
        tr["t"] += dt
        s = min(1.0, tr["t"] / tr["dur"])
        e = s * s * (3.0 - 2.0 * s)
        q = {}
        if tr.get("kind") == "push":
            pose, feet = self._rise_feet_pose(s)
            q = self._solve(feet, pose)
        else:
            for n in self.geo.leg_order:
                q[n] = tuple(a + (b - a) * e for a, b in zip(tr["q0"][n], tr["q1"][n]))
        self.q_cmd = q
        self.driver.write_joints(q)
        if self.state in FOLDING:
            self._fold_guard(dt)
            if self.state not in FOLDING:
                return
        if s >= 1.0 and tr["next"] == "UNCURL":
            self._begin_rise(self._home_joints(self.pose))
            return
        if s >= 1.0 and tr["next"] == "FOLD2":
            self._fold_go()
            return
        if s >= 1.0 and tr["next"] == "UP":
            self.driver.relax = None                   # inside the walking limits again
            self._begin(self.push_plan["q_lift"], "CENTER", self.rise_center_s)
            return
        if s >= 1.0 and tr["next"] == "CENTER":
            self._begin(self.push_plan["q_floor"], "DOWN", self.rise_down_s)
            return
        if s >= 1.0 and tr["next"] == "DOWN":
            self.tr = {"t": 0.0, "dur": self.rise_push_s, "kind": "push", "next": "RISING"}
            return
        if s >= 1.0:
            nxt = tr["next"]
            self.tr = None
            if nxt in FOLDED:
                self.state = nxt
                self._curl_t = 0.0; self.curl_loose = False
                self._note({"CURLED": "curled", "SKY": "legs up", "SERVICE": "legs out for service"}[nxt])
                return
            self.driver.relax = None
            if nxt == "RISING":
                self.state = "STANDING"
                self.gait.reset()
                self.pose_good = self.pose.copy()
                self._note("standing")
                if self.push_plan and kind_push:
                    for n in self.geo.leg_order:
                        hx, hy, _ = self.geo.home_foot(n)
                        px, py = self.push_plan["plant"][n]
                        if abs(px - hx) + abs(py - hy) > 0.05:
                            self.plant_off[n] = (px - hx, py - hy)
                            self.plant_rem[n] = 1.0
                if self.settle_on:
                    self.settle = {"t": 0.0, "phase": "groups"}
                    self._note("re-planting each tripod group so no foot is left bound or dragging")
                else:
                    self.plant_off = {}; self.plant_rem = {}
                    self._autotrim_begin("stand")
            else:
                self.state = "SLEEP"
                self._note("sitting")

    def _update_speed(self, dt, feet, stance):
        """Ground speed of the body: a foot in stance stays put on the floor, so the body moves the opposite way to it."""
        vx = vy = wz = 0.0; k = 0
        if self._prev_feet is not None and dt > 0:
            for n, f in feet.items():
                if stance.get(n) and self._prev_stance.get(n) and n in self._prev_feet:
                    p = self._prev_feet[n]
                    vx -= (f[0] - p[0]) / dt; vy -= (f[1] - p[1]) / dt; k += 1
                    d = math.atan2(f[1], f[0]) - math.atan2(p[1], p[0])         # a foot fixed on the floor turns the opposite way to the body
                    d = (d + math.pi) % (2.0 * math.pi) - math.pi
                    wz -= d / dt
        if k:
            vx /= k; vy /= k; wz /= k
        a = min(1.0, dt / 0.35)                                  # smooth over about a third of a second
        self.speed_v[0] += (vx - self.speed_v[0]) * a; self.speed_v[1] += (vy - self.speed_v[1]) * a
        self.yaw_rate += (wz - self.yaw_rate) * a
        self.speed_mm_s = math.hypot(*self.speed_v)
        self._prev_feet = dict(feet); self._prev_stance = dict(stance)

    def _lift_k(self, u):
        """0..1..0 lift profile over one lift-hold-lower of length settle_up + settle_hold + settle_up."""
        if u < self.settle_up:
            k = u / self.settle_up
        elif u < self.settle_up + self.settle_hold:
            k = 1.0
        else:
            k = 1.0 - (u - self.settle_up - self.settle_hold) / self.settle_up
        return k * k * (3.0 - 2.0 * k)

    def _settle_feet(self, dt, feet, stance):
        """Re-plant: lift each tripod group a little and put it down again. A foot that was planted a few mm off its home position
        (see _plan_rise), or dragged across the floor, is carried to its home position while it is in the air."""
        st = self.settle
        st["t"] += dt
        t = st["t"]
        one = self.settle_up + self.settle_hold + self.settle_up
        feet = dict(feet); stance = dict(stance)
        def lift(names, u):
            if 0.0 <= u < one:
                k = self._lift_k(u)
                for n in names:
                    x, y, z = feet[n]
                    feet[n] = (x, y, z + self.settle_lift * k)
                    stance[n] = False
                    if n in self.plant_rem:                                   # slide the foot home once it is clear of the floor
                        far = math.hypot(*self.plant_off.get(n, (0.0, 0.0))) > 10.0      # a long way: wait until the leg has really let go of the floor
                        w = max(0.0, min(1.0, (k - 0.55) / 0.4 if far else (k - 0.25) / 0.35))
                        self.plant_rem[n] = min(self.plant_rem[n], 1.0 - w * w * (3.0 - 2.0 * w))
        groups = [[n for n, o in GAITS["tripod"][1].items() if o == 0.0], [n for n, o in GAITS["tripod"][1].items() if o != 0.0]]
        for gi, names in enumerate(groups):
            lift(names, t - gi * (one + self.settle_gap))
        if t >= 2 * one + self.settle_gap:
            self.settle = None
            self.plant_rem = dict((n, 0.0) for n in self.plant_rem)
            self._note("re-planted: all feet at their home positions")
            if self.autotrim is None:
                self._autotrim_begin("stand")
        return feet, stance

    # ------------------------------------------------------------------ auto-trim of the foot heights
    def _femur_ma(self):
        sv = self.driver.servo_data() if hasattr(self.driver, "servo_data") else {}
        out = {}
        for n in self.geo.leg_order:
            c = sv.get(n, {}).get("cur_ma")
            if not c or c[1] is None:
                return None
            out[n] = float(c[1])
        return out

    @staticmethod
    def _spread(f):
        v = [abs(x) for x in f.values()]
        m = sum(v) / len(v)
        return (max(v) - min(v)) / m if m > 1e-6 else 0.0

    def _autotrim_begin(self, mode):
        """mode "stand": equalise the femur currents once (starting from the saved trims) as the last step of standing up.
        mode "full": the Auto-trim button: equalise, re-plant every foot, equalise again."""
        if mode == "stand" and not self.stand_balance:
            self._note("ready to walk")
            return
        if self._femur_ma() is None:
            self._note("ready to walk (no servo currents to equalise)")
            return
        self.cmd = (0.0, 0.0, 0.0)
        self.autotrim = {"mode": mode, "phase": "settle", "t": 0.0, "stage": 0, "f": {}, "before": None, "start": dict(self.trim), "ok_t": 0.0, "frozen": set()}

    def cmd_autotrim(self):
        if self.state != "STANDING":
            raise CommandError("stand first (and stop walking)")
        if self.terrain is not None:
            raise CommandError("uneven terrain finds the height of each foot itself: switch it off first")
        if self.settle is not None:
            raise CommandError("wait for the re-plant to finish")
        if self.show is not None:
            raise CommandError("busy: " + self.show["name"])
        if self.autotrim is not None:
            raise CommandError("auto-trim is already running")
        if self._femur_ma() is None:
            raise CommandError("no servo currents available")
        self._autotrim_begin("full")
        self._note("auto-trim: raising feet whose femur draws more than the average and lowering the others until all six femur currents are equal")
        return "auto-trim started"

    def cmd_trim_clear(self):
        if self.autotrim is not None:
            raise CommandError("auto-trim is running")
        self.trim = dict((n, 0.0) for n in self.geo.leg_order)
        self.save_trims()
        self._note("foot trims cleared")
        return "trims cleared"

    def load_trims(self):
        try:
            with open(self.trim_path) as f:
                d = json.load(f)
            for n in self.geo.leg_order:
                if isinstance(d.get(n), (int, float)) and abs(d[n]) <= self.at_max_trim:
                    self.trim[n] = float(d[n])
        except (IOError, OSError, ValueError, AttributeError, TypeError):
            pass

    def save_trims(self):
        if not self.trim_path:
            return
        try:
            os.makedirs(os.path.dirname(self.trim_path), exist_ok=True)
            with open(self.trim_path, "w") as f:
                json.dump(dict((n, round(v, 2)) for n, v in self.trim.items()), f)
        except (IOError, OSError) as e:
            self._note("could not save the foot trims: %s" % e)

    def _at_to(self, phase, **kw):
        at = self.autotrim
        at["phase"] = phase
        at["t"] = 0.0
        at.update(kw)

    def _autotrim_step(self, dt):
        """One tick of the femur-current equaliser, with all six feet on the floor. Phase "balance": every foot is moved at the same
        time, at a speed proportional to how far its femur current is from the average of the six: a femur drawing more is raised
        (it presses less), one drawing less is lowered. This is a slow integrating loop, so the way the body shares its weight
        between the legs settles by itself. When the currents have stayed alike for a moment the trims are kept.
        mode "stand" (last step of standing up) ends there; mode "full" (the Auto-trim button) then re-plants every foot (the same
        lift of each tripod group) and equalises once more, so it ends in the state the robot will be walking from."""
        at = self.autotrim
        at["t"] += dt
        t = at["t"]
        cur = self._femur_ma()
        if cur is None:
            self.autotrim = None
            self._note("auto-trim stopped: no servo currents")
            return {}
        f = at["f"]
        for n, v in cur.items():
            f[n] = v if n not in f else f[n] + 0.2 * (v - f[n])
        if max(abs(v) for v in cur.values()) > self.at_abort_ma:
            self.autotrim = None
            self._note("auto-trim stopped: a femur was over %d%% load" % round(self.at_abort_ma / 26.9))
            return {}
        ph = at["phase"]
        legs = self.geo.leg_order
        if ph == "settle":
            if t >= self.at_settle:
                if at["before"] is None:
                    at["before"] = dict(f)
                mean0 = sum(abs(v) for v in f.values()) / max(1, len(f))
                if mean0 < self.at_min_ma:
                    self._note("balancing skipped: the femurs carry only %d%% load on average (under %d%%), so the feet are not carrying the robot's weight (on blocks? torque low?) and the readings are just noise; foot trims left unchanged" % (round(mean0 / 26.9), round(self.at_min_ma / 26.9)))
                    self.autotrim = None
                    return {}
                at["sp0"] = self._spread(f)
                self._at_to("balance", ok_t=0.0)
            return {}
        if ph == "balance":
            live = [n for n in legs if n not in at["frozen"]]
            mean = sum(abs(f[n]) for n in live) / max(1, len(live))
            for n in live:
                e = abs(f[n]) - mean                                   # mA above the average: raise this foot
                rate = max(-self.at_rate, min(self.at_rate, self.at_gain * e))
                new = self.trim[n] + rate * dt
                if abs(new) >= self.at_max_trim:
                    new = max(-self.at_max_trim, min(self.at_max_trim, new))
                    at["frozen"].add(n)                                 # cannot be evened out within the allowed trim
                    self._note("auto-trim: %s reached the %.0f mm trim limit without matching the others; leaving it at its starting height" % (n.replace("_", " "), self.at_max_trim))
                self.trim[n] = new
            sp = self._spread(dict((n, f[n]) for n in live)) if len(live) > 1 else 0.0
            limit = self.at_stand_timeout if at["mode"] == "stand" else self.at_timeout
            at["ok_t"] = at["ok_t"] + dt if sp < self.at_done else 0.0
            if at["ok_t"] >= self.at_hold or t >= limit:
                if t >= limit and at["ok_t"] < self.at_hold:
                    self._note("auto-trim: not balanced after %d s (spread %d%%); keeping the best so far" % (limit, round(100 * sp)))
                    if sp >= 0.9 * at.get("sp0", 0.0):                    # no better than it started: undo everything
                        for n in live:
                            self.trim[n] = at["start"][n]
                        self._note("auto-trim: no improvement (spread %d%% -> %d%%); foot trims left as they were" % (round(100 * at.get("sp0", 0.0)), round(100 * sp)))
                    for n in live:
                        if abs(abs(f[n]) - mean) > 0.25 * mean:         # legs still far from the average: do not trust them
                            at["frozen"].add(n)
                            self._note("auto-trim: %s could not be matched to the average femur current; leaving it at its starting height" % n.replace("_", " "))
                for n in at["frozen"]:
                    self.trim[n] = at["start"][n]
                if at["mode"] == "full" and at["stage"] == 0:
                    self.save_trims()
                    if self.settle_on:
                        self.settle = {"t": 0.0, "phase": "groups"}
                        self._note("auto-trim: trims found; re-planting all the feet, then equalising once more")
                    at["stage"] = 1
                    self._at_to("replant")
                    return {}
                self._at_finish()
            return {}
        if ph == "replant":
            if self.settle is None:
                self._at_to("balance", ok_t=0.0, start=dict(self.trim), frozen=set(), sp0=self._spread(at["f"]))
            return {}
        return {}

    def _at_finish(self):
        at = self.autotrim
        f, b = at["f"], at["before"]
        self.save_trims()
        self._note("%s: femur loads %.1f..%.1f%% before, %.1f..%.1f%% after (spread %d%% -> %d%%); foot trims (mm, + = up): %s" % (
            "ready to walk" if at["mode"] == "stand" else "auto-trim done",
            min(abs(x) for x in b.values()) / 26.9, max(abs(x) for x in b.values()) / 26.9, min(abs(x) for x in f.values()) / 26.9,
            max(abs(x) for x in f.values()) / 26.9, round(100 * self._spread(b)), round(100 * self._spread(f)),
            ", ".join("%s %+.1f" % (n.replace("_", " "), v) for n, v in self.trim.items())))
        self.autotrim = None

    def _slew_pose(self, dt):
        p, t = self.pose, self.pose_target
        def mv(a, b, rate):
            d = b - a
            st = rate * dt
            return b if abs(d) <= st else a + math.copysign(st, d)
        p.x, p.y, p.z = mv(p.x, t.x, 60.0), mv(p.y, t.y, 60.0), mv(p.z, t.z, 50.0)
        r = math.radians(40.0)
        p.roll, p.pitch, p.yaw = mv(p.roll, t.roll, r), mv(p.pitch, t.pitch, r), mv(p.yaw, t.yaw, r)

    def _step_standing(self, dt):
        cmd = self.cmd
        if self.t - self.cmd_time > self.watchdog_s or self.settle is not None or self.autotrim is not None or self.show is not None:
            cmd = (0.0, 0.0, 0.0)                              # watchdog: no recent command means stop; no walking while settling
        self._slew_pose(dt)
        tw = self.terrain
        if tw is not None:
            feet, stance = tw.step((0.0, 0.0, 0.0) if self.sit_pending else cmd, dt)
            if tw.leaving and not tw.busy and all(v == 0.0 for v in cmd):
                self.trim_cur = dict((n, feet[n][2]) for n in feet)      # the normal walk takes over from these heights
                off = dict((n, (feet[n][0] - self.geo.home_foot(n)[0], feet[n][1] - self.geo.home_foot(n)[1])) for n in feet)
                self._terrain_end()
                feet = dict((n, self.geo.home_foot(n)) for n in feet)
                if max(math.hypot(*v) for v in off.values()) > 5.0:     # could not bring every foot home: lift them there, never drag them
                    self.plant_off = off; self.plant_rem = dict((n, 1.0) for n in off)
                    self.settle = {"t": -0.5, "phase": "groups"}              # after the body has come down to its normal height
        else:
            self.gait.update(cmd, dt)
            feet, stance = self.gait.feet()
        if self.settle is not None:
            feet, stance = self._settle_feet(dt, feet, stance)
        if self.plant_off:                                       # feet planted off home while standing up: carried home during the re-plant
            keep = False
            for n, (dx, dy) in self.plant_off.items():
                rem = self.plant_rem.get(n, 0.0)
                if rem > 0.0:
                    keep = True
                    x, y, z = feet[n]
                    feet[n] = (x + dx * rem, y + dy * rem, z)
            if not keep:
                self.plant_off = {}
        off = self._autotrim_step(dt) if self.autotrim is not None else {}
        for n in self.geo.leg_order if tw is None else ():      # per-leg foot height trim (+ the leg being measured by auto-trim)
            d = self.trim[n] - self.trim_cur[n]
            self.trim_cur[n] += max(-6.0 * dt, min(6.0 * dt, d))
            dz = self.trim_cur[n] + off.get(n, 0.0)
            if dz:
                x, y, z = feet[n]
                feet[n] = (x, y, z + dz)
        if self.show is not None:
            self._show_step(dt)
        sh = self.show
        self.pose_show = self._show_pose(sh["name"], sh["t"], sh["amp"], sh["body"]) if sh else None
        if sh and sh["leg"] > 0.0:
            stance = dict(stance); stance[WAVE_LEG] = False
        tap = self._tap(sh) if sh else None
        if tap:
            x, y, z = feet[tap[1]]
            feet = dict(feet); feet[tap[1]] = (x, y, z + sh["amp"] * tap[2])
            stance = dict(stance); stance[tap[1]] = False
        feet, stance = self.script.apply_feet(feet, stance)
        self._update_speed(dt, feet, stance)
        try:
            q = self._solve(feet, self.pose_show or self.pose)
            if sh and sh["leg"] > 0.0:
                q[WAVE_LEG] = self._wave_joints(q[WAVE_LEG])
            q = self.script.apply_joints(q)
            self.ik_hold_s = 0.0
            self.ik_message = None
            self.gait.limit = min(1.0, self.gait.limit + 0.4 * dt)
            self.pose_good = self.pose.copy()
        except IKError as e:
            # Unreachable this tick: hold the last good joints (never snap home) and shrink the stride limit.
            self.ik_hold_s += dt
            self.ik_message = "%s: %s" % (e.leg, e)
            self.gait.limit = max(0.0, self.gait.limit - 3.0 * dt)
            if self.ik_hold_s > self.ik_hold_fault_s:
                self.cmd = (0.0, 0.0, 0.0)
                self.show = None
                self.pose = self.pose_good.copy()
                self.pose_target = self.pose_good.copy()
                self.ik_hold_s = 0.0
                self._note("target unreachable (%s): stride cancelled, pose reverted" % self.ik_message)
            self.driver.write_joints(self.q_cmd)
            return
        self.stance = stance
        self._write_limited(q, dt)
        if self.sit_pending and not self.walking and self.show is None and not self.script.layered:
            self.sit_pending = False
            self._begin(dict((n, tuple(self.geo.sleep)) for n in self.geo.leg_order), "SITTING")
            self._note("sitting down")

    def _write_limited(self, q, dt):
        """Send joint targets, none faster than the joint speed limit."""
        step = self.max_joint_step * dt
        clipped = False
        out = {}
        for n in self.geo.leg_order:
            cur = self.q_cmd[n]
            new = []
            for a, b in zip(cur, q[n]):
                d = b - a
                if abs(d) > step:
                    d = math.copysign(step, d)
                    clipped = True
                new.append(a + d)
            out[n] = tuple(new)
        self.clip_recent = self.clip_recent * (1.0 - min(1.0, 2.0 * dt)) + (1.0 if clipped else 0.0) * min(1.0, 2.0 * dt)
        if clipped:
            self.clip_ticks += 1
        self.q_cmd = out
        self.driver.write_joints(out)

    # ------------------------------------------------------------------ telemetry
    def info(self):
        g = self.geo
        from . import __version__
        return {"version": __version__, "driver": self.driver.name, "simulation": bool(self.driver.is_simulation),
                "legs": g.leg_order, "hips": dict((n, g.hip[n]) for n in g.leg_order),
                "yaws": dict((n, math.degrees(g.yaw[n])) for n in g.leg_order),
                "servo_ids": g.servo_ids, "gaits": sorted(GAITS), "height_range": g.height_range,
                "needs_arm": self.require_arm, "supply": {"v_low": self.v_low, "v_high": self.v_high, "i_warn": self.i_warn,
                           "battery": self.battery.enabled, "cells": self.battery.cells, "capacity_mah": self.battery.capacity_mah},
                "home_height": g.home_height, "belly": g.bottom, "limits_deg": [[math.degrees(a) for a in l] for l in g.limits]}

    def snapshot(self):
        with self.lock:
            g = self.geo
            q = self.q_meas
            if self.state == "STANDING":
                pose = self.pose_show or self.pose
            else:
                # Not under gait control: rest the body on its belly or on the feet, whichever is higher.
                low = 0.0
                for n in g.leg_order:
                    low = max(low, -g.leg_to_body(n, g.fk_leg(q[n])["foot"])[2])
                pose = BodyPose(z=max(g.bottom, low))
            legs = {}
            for n in g.leg_order:
                pts = g.leg_points_body(n, q[n])
                legs[n] = {"q": [round(math.degrees(a), 2) for a in q[n]],
                           "err": [round(math.degrees(a - b), 2) for a, b in zip(self.q_cmd[n], q[n])],
                           "pts": dict((k, [round(c, 1) for c in pose.body_to_f(v)]) for k, v in pts.items()),
                           "stance": bool(self.stance.get(n, True))}
            sv = self.driver.servo_data() if hasattr(self.driver, "servo_data") else {}
            for n in legs:
                if n in sv:
                    legs[n]["servo"] = sv[n]
            warns = []
            if self.ik_message:
                warns.append("reach limit: " + self.ik_message)
            if self.gait.limit < 0.98:
                warns.append("stride limited to %d%% by leg reach" % round(self.gait.limit * 100))
            if self.clip_recent > 0.3:
                warns.append("joint speed limiter active")
            dh = self.driver.health()
            v, amps = dh.get("voltage_v"), self.supply_a
            if isinstance(v, (int, float)):
                if v < self.v_low:
                    warns.append("servo supply LOW: %.1f V" % v)
                elif v > self.v_high:
                    warns.append("servo supply HIGH: %.1f V" % v)
            if self.lowv is not None:
                warns.append("LOW VOLTAGE (down to %.1f V): speed limited to %.2f" % (self.lowv, self.lowv_speed))
            lat = dh.get("usb_latency_ms")
            if isinstance(lat, (int, float)) and lat > 4:
                warns.append("USB serial latency timer is %d ms (should be 1): servo bus will be slow" % lat)
            if isinstance(amps, (int, float)) and amps > self.i_warn:
                warns.append("supply current high: about %.1f A" % amps)
            bat = self.battery.status()
            if bat and not bat["warming_up"]:
                if bat["pct"] <= self.battery.crit_pct:
                    warns.append("battery about %d%%: land and swap it soon" % bat["pct"])
                elif bat["pct"] <= self.battery.warn_pct:
                    warns.append("battery low: about %d%%" % bat["pct"])
            if self.terrain is not None and self.terrain.blocked:
                warns.append("uneven terrain stopped: " + self.terrain.blocked)
            walking = self.state == "STANDING" and self.walking
            return {"t": round(self.t, 2), "state": "WALKING" if walking else self.state, "fault": self.fault,
                    "torque": self.torque_on, "asleep": self.state == "CURLED" and not self.torque_on, "curl_loose": self.state == "CURLED" and self.curl_loose, "gait": self.gait.name, "speed_set": round(self.gait.speed, 2), "show": self.show["name"] if self.show else None, "tempo": round(self.tempo, 2), "script": self.script.status(),
                    "low_v": None if self.lowv is None else {"min_v": round(self.lowv, 1), "speed": self.lowv_speed},
                    "cmd": list(self.cmd), "watchdog_age": round(min(99.0, self.t - self.cmd_time), 2),
                    "phase": round(self.gait.phase, 3), "stride": [round(v, 1) for v in self.gait.stride],
                    "yaw_stride_deg": round(math.degrees(self.gait.yaw), 1),
                    "body": {"x": round(pose.x, 1), "y": round(pose.y, 1), "z": round(pose.z, 1),
                             "roll": round(math.degrees(pose.roll), 2), "pitch": round(math.degrees(pose.pitch), 2),
                             "yaw": round(math.degrees(pose.yaw), 2)},
                    "target_height": round(self.pose_target.z, 1), "feet_loaded": self.feet_loaded,
                    "legs": legs, "warnings": warns, "notes": list(self.notes),
                    "stats": dict(self.stats), "sit_pending": self.sit_pending, "terrain": None if self.terrain is None else self.terrain.status(),
                    "transition": None if not self.tr else round(min(1.0, self.tr["t"] / self.tr["dur"]), 2),
                    "driver": dh, "battery": bat, "supply_a": round(self.supply_a, 2), "servo_a": round(self.servo_a, 2), "supply_peak_a": round(self.supply_peak_a, 2), "armed": self.armed, "recording": self.rec is not None, "settling": self.settle is not None or (self.autotrim is not None and self.autotrim.get("mode") == "stand"),
                    "autotrim": None if self.autotrim is None else {"phase": self.autotrim["phase"], "pass": self.autotrim["stage"] + 1, "mode": self.autotrim["mode"],
                        "leg": None},
                    "trim": dict((n, round(v, 1)) for n, v in self.trim_cur.items()),
                    "speed": {"mm_s": round(self.speed_mm_s, 1), "vx": round(self.speed_v[0], 1), "vy": round(self.speed_v[1], 1), "wz_dps": round(math.degrees(self.yaw_rate), 1)}}

    # ------------------------------------------------------------------ real-time loop
    def run_loop(self, stop_event, hz=50.0):
        period = 1.0 / hz
        nxt = time.monotonic()
        last = nxt
        while not stop_event.is_set():
            now = time.monotonic()
            self.step(now - last)
            self.stats["last_dt_ms"] = round((now - last) * 1000.0, 1)
            self.stats["max_dt_ms"] = max(self.stats["max_dt_ms"], self.stats["last_dt_ms"])
            last = now
            nxt += period
            delay = nxt - time.monotonic()
            if delay < -0.2:                    # fell far behind: resync instead of bursting
                nxt = time.monotonic()
                delay = 0.0
            stop_event.wait(max(delay, 0.003))      # always let go of the lock for a moment: E-STOP and the page must get in on a slow bus
