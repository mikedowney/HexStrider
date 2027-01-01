"""Supply current model and battery charge estimate for a LiPo pack.

The XL430 servos cannot measure current. At address 126 they report a LOAD, in 0.1 % of full drive. PowerModel turns the
sum of those loads into an estimate of the current the whole robot takes from the battery:

    total = idle + camera + gamepad + amps_per_load * (sum of the 18 loads, 1.0 = one servo at full drive)

The constants were fitted to readings of a bench supply at about 12 V (2027-01-01): 1.18 A with the torque off and the camera
on, 1.10 A with the camera off, +0.03 A with the Bluetooth pad, 1.43 A in the service pose, 2.8 A on average while walking (2.3 to 3.2 A).
Expect roughly +-10 percent while moving, better at rest.

The charge estimate:
  * Under load the pack sags (V = V_rest - I * R), so the current is used to add the sag back. The result is smoothed (slowly
    while moving, quickly at rest) and looked up in a typical LiPo resting-voltage curve, per cell.
  * It also counts the mAh taken from the battery while this program runs, split into the always-on part and the servo part.
It is meaningless on a bench power supply (the "pack" would never run down).
"""

LEGACY_A_PER_LOAD = 2.69          # drivers report "current_a" = sum of loads * 2.69 (the XM430 scale); kept as an internal unit


class PowerModel(object):
    def __init__(self, cfg=None):
        c = dict(cfg or {})
        self.servo_idle_a = float(c.get("servo_idle_a", 0.79))    # the part of idle_a that stops with the servo power switch
        self.idle_a = float(c.get("idle_a", 1.10))                # Pi, IMU, converter losses and the electronics of the 18 servos
        self.camera_a = float(c.get("camera_a", 0.08))
        self.gamepad_a = float(c.get("gamepad_a", 0.03))
        self.amps_per_load = float(c.get("amps_per_load", 0.60))  # per servo-equivalent of full drive

    def split(self, driver_amps, camera=False, gamepad=False, servo_power=True):
        """(always-on amps, servo amps) from the driver's legacy figure."""
        a = float(driver_amps) if isinstance(driver_amps, (int, float)) else 0.0
        return (self.idle_a - (0.0 if servo_power else self.servo_idle_a) + (self.camera_a if camera else 0.0) + (self.gamepad_a if gamepad else 0.0),
                max(0.0, a) / LEGACY_A_PER_LOAD * self.amps_per_load)

# typical resting voltage per cell -> state of charge (percent), 4.20 V = full
CURVE = [(3.27, 0), (3.61, 5), (3.69, 10), (3.71, 15), (3.73, 20), (3.75, 25), (3.77, 30), (3.79, 35), (3.80, 40),
         (3.82, 45), (3.84, 50), (3.85, 55), (3.87, 60), (3.91, 65), (3.95, 70), (3.98, 75), (4.02, 80), (4.08, 85),
         (4.11, 90), (4.15, 95), (4.20, 100)]


def soc_from_cell_voltage(v):
    if v <= CURVE[0][0]:
        return 0.0
    if v >= CURVE[-1][0]:
        return 100.0
    for (v0, s0), (v1, s1) in zip(CURVE, CURVE[1:]):
        if v0 <= v <= v1:
            return s0 + (s1 - s0) * (v - v0) / (v1 - v0)
    return 0.0


class BatteryEstimator(object):
    def __init__(self, cfg=None):
        c = dict(cfg or {})
        self.enabled = bool(c.get("enabled", True))
        self.cells = int(c.get("cells", 3))
        self.capacity_mah = float(c.get("capacity_mah", 2200))
        self.r_pack = float(c.get("internal_resistance_ohm", 0.06))     # whole pack plus its wiring, ohms
        self.warn_pct = float(c.get("warn_percent", 20))
        self.crit_pct = float(c.get("critical_percent", 10))
        self.extra_a = float(c.get("extra_load_a", 0.0))               # other things on the same battery (the Pi, via its converter), counted in mAh
        self.v_rest = None            # smoothed estimate of the resting pack voltage
        self.mah_used = 0.0
        self.mah_servo = 0.0          # the part of mah_used that moved and held the legs
        self.run_s = 0.0              # time counted since the last reset
        self.seconds = 0.0

    def count(self, dt, amps):
        """Only add up: for when the servos are off and there is no voltage reading."""
        if self.enabled:
            self.mah_used += (max(0.0, amps) + self.extra_a) * dt / 3.6; self.run_s += dt

    def update(self, dt, volts, amps, servo_a=None):
        """Call every control tick with the supply voltage (V) and the total current (A); either may be None.
        servo_a: the part of it that the servos take for moving and holding (decides whether this is a quiet moment)."""
        if not self.enabled or not isinstance(volts, (int, float)) or volts < 3.0:
            return
        amps = float(amps) if isinstance(amps, (int, float)) else 0.0
        amps = max(0.0, amps)
        rest = volts + amps * self.r_pack
        if self.v_rest is None:
            self.v_rest = rest
        else:
            tau = 4.0 if (amps < 0.4 if servo_a is None else servo_a < 0.12) else 25.0                       # trust a quiet reading sooner than a loaded one
            a = min(1.0, dt / tau)
            self.v_rest += (rest - self.v_rest) * a
        self.mah_used += (amps + self.extra_a) * dt / 3.6
        self.mah_servo += (servo_a or 0.0) * dt / 3.6
        self.run_s += dt
        self.seconds += dt

    def reset(self):
        """A fresh battery: start counting consumed mAh from zero."""
        self.mah_used = self.mah_servo = self.run_s = 0.0

    def summary(self):
        return "%d mAh counted in %d min: %d mAh always-on, %d mAh servos" % (
            round(self.mah_used), round(self.run_s / 60.0), round(self.mah_used - self.mah_servo), round(self.mah_servo))

    def dump(self):
        return {"mah_used": round(self.mah_used, 2), "mah_servo": round(self.mah_servo, 2), "run_s": round(self.run_s, 1)}

    def load(self, d):
        try:
            v, m, t = (float(d.get(k, 0.0)) for k in ("mah_used", "mah_servo", "run_s"))
            if 0.0 <= v < 1e6 and "mah_servo" in d:          # a file without it is from before 0.7.3: that count was wrong
                self.mah_used, self.mah_servo, self.run_s = v, max(0.0, min(v, m)), max(0.0, t)
        except (AttributeError, TypeError, ValueError):
            pass

    def status(self):
        if not self.enabled or self.v_rest is None:
            return None
        cell = self.v_rest / self.cells
        pct = soc_from_cell_voltage(cell)
        return {"pct": int(round(pct)), "cell_v": round(cell, 2), "rest_v": round(self.v_rest, 2),
                "mah_used": int(round(self.mah_used)), "mah_servo": int(round(self.mah_servo)), "run_min": int(round(self.run_s / 60.0)), "capacity_mah": int(self.capacity_mah), "cells": self.cells,
                "consumed_pct": int(round(min(999.0, 100.0 * self.mah_used / self.capacity_mah))),
                "warming_up": bool(self.seconds < 5.0)}
