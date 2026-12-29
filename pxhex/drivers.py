"""Servo drivers. A driver turns joint angles (radians, per leg) into servo motion and reads positions back.

Contract every driver follows:
  connect()            open the bus; must not move anything
  enable_torque()      MUST first copy each servo's present position into its goal position, then enable torque,
                       so servos hold where they are instead of jumping to a stale goal
  disable_torque()     servos go limp
  write_joints(q)      q = {leg: (theta1, theta2, theta3)}
  read_joints()        -> {leg: (theta1, theta2, theta3)} measured, or None if unavailable
  tick(dt)             advance simulated time (no-op for real hardware)
  health()             dict for the UI. Optional supply telemetry, read from the servos themselves:
                         voltage_v (Present Input Voltage), current_a (sum of |Present Current| over all servos, i.e.
                         the servo bus only, not the Pi), voltage_min_v, current_peak_a, temp_max_c
"""
import math

class Driver(object):
    name = "base"
    is_simulation = False
    relax = None          # {leg: ((lo, hi), (lo, hi), (lo, hi))}: wider limits the robot allows during curl moves only
    def limits_for(self, leg):
        return self.relax[leg] if self.relax else self.geo.limits_for(leg)
    def connect(self): pass
    def close(self): pass
    def enable_torque(self): raise NotImplementedError
    def disable_torque(self): raise NotImplementedError
    def write_joints(self, q): raise NotImplementedError
    def read_joints(self): raise NotImplementedError
    def tick(self, dt): pass
    def health(self):
        return {}

    def servo_data(self):
        """Per-servo readings for the web page: {leg: {field: [coxa, femur, tibia]}}. Empty if the driver has none."""
        return {}

class SimDriver(Driver):
    """Dry-run driver: a first-order lag stands in for the servo's time profile. Touches no hardware.
    The supply voltage / current / temperature it reports are INVENTED (a plausible model), only to exercise the UI."""
    name = "SIM (dry run, no hardware)"
    is_simulation = True

    def __init__(self, geo, lag_s=0.08, start=None, supply_v=11.9, supply_ohm=0.12):
        self.geo = geo
        self.lag = max(1e-3, float(lag_s))
        q0 = tuple(start) if start else tuple(geo.sleep)
        self.actual = dict((n, tuple(q0)) for n in geo.leg_order)
        self.goal = dict(self.actual)
        self.torque = False
        self.writes = 0
        self.supply_v = float(supply_v)
        self.supply_ohm = float(supply_ohm)
        self.v_now = self.supply_v
        self.v_min = self.supply_v
        self.i_now = 0.0
        self.i_peak = 0.0
        self.temp = 30.0
        self.joint_i = dict((n, [0.0, 0.0, 0.0]) for n in geo.leg_order)      # simulated mA per joint

    def enable_torque(self):
        self.goal = dict(self.actual)      # same rule as the real driver: hold where we are
        self.torque = True

    def disable_torque(self):
        self.torque = False

    def write_joints(self, q):
        if not self.torque:
            return
        for n in self.geo.leg_order:
            self.goal[n] = tuple(q[n])
        self.writes += 1

    def read_joints(self):
        return dict(self.actual)

    def tick(self, dt):
        if not self.torque:
            self.i_now = 0.0
            self.v_now = self.supply_v
            self.temp = max(30.0, self.temp - 0.01 * dt)
            return
        a = 1.0 - math.exp(-dt / self.lag)
        amps = 0.0
        for n in self.geo.leg_order:
            old = self.actual[n]
            self.actual[n] = tuple(x + (g - x) * a for x, g in zip(old, self.goal[n]))
            for j, (o, nw) in enumerate(zip(old, self.actual[n])):
                dps = abs(math.degrees(nw - o)) / dt if dt > 0 else 0.0
                hold = 0.17 if j > 0 else 0.05              # femur/tibia carry the weight
                amps += 0.04 + hold + 0.0016 * dps          # idle + holding + motion
                self.joint_i[n][j] = (0.04 + hold + 0.0016 * dps) * 1000.0
        self.i_now = amps
        self.v_now = self.supply_v - amps * self.supply_ohm  # sag across the supply and wiring
        self.v_min = min(self.v_min, self.v_now)
        self.i_peak = max(self.i_peak, amps)
        self.temp += (amps * 0.05) * dt - 0.004 * (self.temp - 30.0) * dt

    def servo_data(self):
        out = {}
        for n in self.geo.leg_order:
            ids = list(self.geo.servo_ids[n])
            out[n] = {"id": ids,
                      "pos_deg": [round(math.degrees(a), 2) for a in self.actual[n]],
                      "goal_deg": [round(math.degrees(a), 2) for a in self.goal[n]],
                      "cur_ma": [round(x) for x in self.joint_i[n]],
                      "vel_dps": [0.0, 0.0, 0.0],
                      "temp_c": [round(self.temp)] * 3,
                      "volt_v": [round(self.v_now, 1)] * 3,
                      "torque": [bool(self.torque)] * 3,
                      "model": ["simulated"] * 3, "fw": ["-"] * 3, "op_mode": ["simulated"] * 3,
                      "drive": ["normal", "reversed", "reversed"], "homing": [0, 0, 0], "hw_error": [0, 0, 0]}
        return out

    def health(self):
        return {"torque": self.torque, "writes": self.writes, "simulated_supply": True,
                "voltage_v": round(self.v_now, 2), "current_a": round(self.i_now, 2),
                "voltage_min_v": round(self.v_min, 2), "current_peak_a": round(self.i_peak, 2),
                "temp_max_c": round(self.temp, 1)}
