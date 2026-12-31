"""Leg and body kinematics for the hexapod.

Conventions (identical to the old Interbotix hexapod.py so the two can be cross-checked):
  * theta1 = coxa yaw, theta2 = femur, theta3 = tibia, all in radians. Zero = servo centre (2048 ticks).
  * Femur and tibia angles are measured so that positive tilts the segment DOWN.
  * The knee-up/out branch of the IK is used (theta3 >= 0 before the offset is removed).
Pure Python (no numpy) so it runs unchanged on the Pi.
"""
import math

class IKError(Exception):
    """The foot target cannot be reached. `kind` is 'far', 'near' or 'limit'; `joint` names the joint at fault."""
    def __init__(self, kind, message, joint=None):
        Exception.__init__(self, message)
        self.kind = kind
        self.joint = joint

def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))

def rot_rpy(roll, pitch, yaw):
    """Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))

def mat_vec(m, v):
    return (m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2])

def mat_t_vec(m, v):
    """Transpose(m) * v  (inverse rotation)."""
    return (m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
            m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
            m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2])

class Geometry(object):
    """All leg/body dimensions, built from the config dict."""

    def __init__(self, cfg):
        g = cfg["geometry"]
        self.coxa = float(g["coxa_mm"])
        fx, fz = g["femur_vec_mm"]
        tx, tz = g["tibia_vec_mm"]
        self.fl = math.hypot(fx, fz)
        self.fo = abs(math.atan2(fz, fx))
        self.tl = math.hypot(tx, tz)
        self.to = abs(math.atan2(tz, tx)) - self.fo
        self.bottom = float(g["bottom_clearance_mm"])
        lim = cfg["joint_limits_deg"]
        self.limits = [tuple(math.radians(v) for v in lim[k]) for k in ("coxa", "femur", "tibia")]
        # Optional tighter limits for single legs (measured mechanical stops minus a safety margin): joint_limits_by_leg_deg.
        self.leg_limits = {}
        for leg, ov in cfg.get("joint_limits_by_leg_deg", {}).items():
            lims = list(self.limits)
            for i, k in enumerate(("coxa", "femur", "tibia")):
                if k in ov:
                    lo, hi = (math.radians(v) for v in ov[k])
                    lims[i] = (max(lo, self.limits[i][0]), min(hi, self.limits[i][1]))      # never wider than the global limit
            self.leg_limits[leg] = lims

        self.leg_order = list(cfg["leg_order"])
        self.hip = {}
        self.yaw = {}
        self.servo_ids = {}
        for name in self.leg_order:
            leg = cfg["legs"][name]
            self.hip[name] = (float(leg["hip_mm"][0]), float(leg["hip_mm"][1]))
            self.yaw[name] = math.radians(float(leg["yaw_deg"]))
            self.servo_ids[name] = list(leg["servo_ids"])
        self.sleep = tuple(math.radians(v) for v in cfg["pose"]["sleep_deg"])
        # Curled pose (off the floor only): the tibias fold past their walking limit, so it is checked against the global limits.
        self.curl = tuple(math.radians(v) for v in cfg["pose"].get("curl_deg", cfg["pose"]["sleep_deg"]))
        for a, (lo, hi) in zip(self.curl, self.limits):
            if not lo <= a <= hi:
                raise ValueError("pose.curl_deg is outside joint_limits_deg")
        # Sky pose: every leg straight up, body on its belly. It stays inside each leg's own walking limits.
        self.sky = tuple(math.radians(v) for v in cfg["pose"].get("sky_deg", (0, -85, -45)))
        for name in self.leg_order:
            v = self.limit_violation(self.sky, name)
            if v:
                raise ValueError("pose.sky_deg: %s %s" % (name, v[1]))
        # Service pose: femur and tibia in one straight, level line (their built-in offsets taken out), foot at hip height.
        self.service = (0.0, -self.fo, -self.to)
        for name in self.leg_order:
            v = self.limit_violation(self.service, name)
            if v:
                raise ValueError("service pose: %s %s" % (name, v[1]))
        r = cfg["pose"].get("home_radius_mm")
        # Like the old software: the home foot sits at the same radius from the hip as the sleep-pose foot.
        self.home_radius = float(r) if r else self.fk_leg(self.sleep)["foot"][0]
        self.home_height = float(cfg["pose"]["home_height_mm"])
        self.height_range = tuple(float(v) for v in cfg["pose"]["height_range_mm"])

    # ----- single leg, leg frame -----
    def limits_for(self, leg):
        return self.leg_limits.get(leg, self.limits)

    def fk_leg(self, q):
        t1, t2, t3 = q
        a2 = t2 + self.fo
        a3 = a2 + t3 + self.to
        x = self.fl * math.cos(a2) + self.tl * math.cos(a3)
        z = -self.fl * math.sin(a2) - self.tl * math.sin(a3)
        c1, s1 = math.cos(t1), math.sin(t1)
        def place(r, zz):
            return (r * c1, r * s1, zz)
        return {"femur_axis": place(self.coxa, 0.0),
                "knee": place(self.coxa + self.fl * math.cos(a2), -self.fl * math.sin(a2)),
                "foot": place(self.coxa + x, z)}

    def limit_violation(self, q, leg=None):
        """Return None if q is inside the joint limits, else (joint_index, message)."""
        names = ("coxa", "femur", "tibia")
        for i in range(3):
            lo, hi = self.limits_for(leg)[i]
            if q[i] < lo - 1e-9 or q[i] > hi + 1e-9:
                return i, "%s %.1f deg outside %.0f..%.0f" % (names[i], math.degrees(q[i]),
                                                              math.degrees(lo), math.degrees(hi))
        return None

    def ik_leg(self, p, check_limits=True, leg=None):
        """Foot position p (leg frame, mm) -> (theta1, theta2, theta3). Raises IKError."""
        px, py, pz = p
        t1 = math.atan2(py, px)
        r = math.hypot(px, py)
        x = r - self.coxa
        d2 = x * x + pz * pz
        c = (d2 - self.fl ** 2 - self.tl ** 2) / (2.0 * self.fl * self.tl)
        if c > 1.0 + 1e-9:
            raise IKError("far", "target %.0f mm from the femur axis is beyond reach" % math.sqrt(d2), "tibia")
        if c < -1.0 - 1e-9:
            raise IKError("near", "target %.0f mm from the femur axis is too close" % math.sqrt(d2), "tibia")
        c = max(-1.0, min(1.0, c))
        t3 = math.acos(c)
        t2 = -(math.atan2(pz, x) + math.atan2(self.tl * math.sin(t3), self.fl + self.tl * math.cos(t3)))
        q = (t1, t2 - self.fo, t3 - self.to)
        if check_limits:
            v = self.limit_violation(q, leg)
            if v:
                raise IKError("limit", v[1], ("coxa", "femur", "tibia")[v[0]])
        return q

    # ----- frames -----
    def body_to_leg(self, name, p):
        hx, hy = self.hip[name]
        d = (p[0] - hx, p[1] - hy, p[2])
        return mat_t_vec(rot_z(self.yaw[name]), d)

    def leg_to_body(self, name, p):
        hx, hy = self.hip[name]
        v = mat_vec(rot_z(self.yaw[name]), p)
        return (v[0] + hx, v[1] + hy, v[2])

    def home_foot(self, name):
        """Neutral foot position in the ground-aligned footprint frame (z = 0 is the floor)."""
        v = mat_vec(rot_z(self.yaw[name]), (self.home_radius, 0.0, 0.0))
        return (self.hip[name][0] + v[0], self.hip[name][1] + v[1], 0.0)

    def leg_points_body(self, name, q):
        pts = self.fk_leg(q)
        out = {"hip": (self.hip[name][0], self.hip[name][1], 0.0)}
        for k in ("femur_axis", "knee", "foot"):
            out[k] = self.leg_to_body(name, pts[k])
        return out

class BodyPose(object):
    """Pose of the body relative to the footprint frame F (ground-aligned, origin under the body centre)."""
    def __init__(self, x=0.0, y=0.0, z=83.0, roll=0.0, pitch=0.0, yaw=0.0):
        self.x, self.y, self.z, self.roll, self.pitch, self.yaw = x, y, z, roll, pitch, yaw

    def copy(self):
        return BodyPose(self.x, self.y, self.z, self.roll, self.pitch, self.yaw)

    def rotation(self):
        return rot_rpy(self.roll, self.pitch, self.yaw)

    def foot_f_to_body(self, p):
        r = self.rotation()
        return mat_t_vec(r, (p[0] - self.x, p[1] - self.y, p[2] - self.z))

    def body_to_f(self, p):
        r = self.rotation()
        v = mat_vec(r, p)
        return (v[0] + self.x, v[1] + self.y, v[2] + self.z)
