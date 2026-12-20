"""Battery charge estimate for a LiPo pack, from the supply voltage and the servo current the servos report.

How it works (and how far to trust it):
  * The servos report the voltage at their own connector. Under load the pack sags (V = V_rest - I * R_internal), so the
    current is used to add the sag back and get the voltage the pack would have at rest.
  * That is smoothed (slowly while the robot is drawing current, quickly when it is idle) and looked up in a typical
    LiPo resting-voltage curve, per cell.
  * It also counts the mAh the SERVOS have drawn since the controller started. The Pi's own draw is not included.
Expect roughly +-10-15 percent. It is meaningless on a bench power supply (the "pack" would never run down).
"""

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
        self.seconds = 0.0

    def update(self, dt, volts, amps):
        """Call every control tick with the latest supply voltage (V) and total servo current (A); either may be None."""
        if not self.enabled or not isinstance(volts, (int, float)) or volts < 3.0:
            return
        amps = float(amps) if isinstance(amps, (int, float)) else 0.0
        amps = max(0.0, amps)
        rest = volts + amps * self.r_pack
        if self.v_rest is None:
            self.v_rest = rest
        else:
            tau = 4.0 if amps < 0.4 else 25.0                       # trust a quiet reading sooner than a loaded one
            a = min(1.0, dt / tau)
            self.v_rest += (rest - self.v_rest) * a
        self.mah_used += (amps + self.extra_a) * dt / 3.6
        self.seconds += dt

    def reset(self):
        """A fresh battery: start counting consumed mAh from zero."""
        self.mah_used = 0.0

    def dump(self):
        return {"mah_used": round(self.mah_used, 2)}

    def load(self, d):
        try:
            v = float(d.get("mah_used", 0.0))
            if 0.0 <= v < 1e6:
                self.mah_used = v
        except (AttributeError, TypeError, ValueError):
            pass

    def status(self):
        if not self.enabled or self.v_rest is None:
            return None
        cell = self.v_rest / self.cells
        pct = soc_from_cell_voltage(cell)
        return {"pct": int(round(pct)), "cell_v": round(cell, 2), "rest_v": round(self.v_rest, 2),
                "mah_used": int(round(self.mah_used)), "capacity_mah": int(self.capacity_mah), "cells": self.cells,
                "consumed_pct": int(round(min(999.0, 100.0 * self.mah_used / self.capacity_mah))),
                "warming_up": bool(self.seconds < 5.0)}
