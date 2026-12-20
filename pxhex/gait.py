"""Gait engine: turns a velocity command into foot positions in the footprint frame F.

Each foot has its own phase. During stance the foot stays fixed on the ground while the body moves over it
(exact for constant body-frame velocity, including turning); during swing it lifts and returns to the start of
the next stance. Commands are normalised: cx, cy, cw in [-1, 1] (forward, left, counter-clockwise).
"""
import math

# name -> (duty factor, {leg: phase offset}).  Duty = fraction of the cycle a foot is on the ground.
GAITS = {
    # Two alternating tripods. Duty a little over 0.5 so both tripods touch the floor briefly at each handover.
    "tripod": (0.55, {"left_front": 0.0, "right_middle": 0.0, "left_back": 0.0,
                      "right_front": 0.5, "left_middle": 0.5, "right_back": 0.5}),
    # Three pairs, a third of a cycle apart (same pairing the old software used).
    "ripple": (2.0 / 3.0, {"left_middle": 0.0, "right_front": 0.0,
                           "left_back": 1.0 / 3.0, "right_middle": 1.0 / 3.0,
                           "left_front": 2.0 / 3.0, "right_back": 2.0 / 3.0}),
    # One leg at a time, rear to front on the right side then on the left.
    "wave": (5.0 / 6.0, {"right_back": 0.0, "right_middle": 1.0 / 6.0, "right_front": 2.0 / 6.0,
                         "left_back": 3.0 / 6.0, "left_middle": 4.0 / 6.0, "left_front": 5.0 / 6.0}),
}

def _stance_offset(stride, yaw, s):
    """Body displacement (x, y) after fraction s of a stance, for constant body-frame velocity.
    stride = (sx, sy) is the body's translation over a whole stance, yaw the body's rotation over a whole stance."""
    sx, sy = stride
    a = yaw * s
    if abs(yaw) < 1e-6:
        return (sx * s, sy * s)
    # integral of R(yaw*u) * stride du for u in 0..s
    sn, cs = math.sin(a), math.cos(a)
    return ((sx * sn - sy * (1.0 - cs)) / yaw, (sx * (1.0 - cs) + sy * sn) / yaw)

def _ease(s):
    return 0.5 * (1.0 - math.cos(math.pi * s))

class GaitEngine(object):
    def __init__(self, geo, cfg):
        g = cfg["gait"]
        self.geo = geo
        self.step_height = float(g["step_height_mm"])
        self.max_stride = float(g["max_stride_mm"])
        self.max_yaw = math.radians(float(g["max_yaw_stride_deg"]))
        self.swing_min = float(g["swing_time_s_min"])   # fastest allowed leg swing, seconds
        self.swing_max = float(g["swing_time_s_max"])   # swing time at the gentlest command
        self.stride_slew = float(g["stride_slew_mm_s"])
        self.yaw_slew = math.radians(float(g["yaw_slew_deg_s"]))
        self.speed = float(g.get("default_speed", 1.0))           # user speed scale 0.2..5 (above 1 = faster stepping)
        self.limit = 1.0           # reach limiter, lowered by the controller when a stride is not reachable
        self.stride = [0.0, 0.0]   # filtered stride, mm per stance
        self.yaw = 0.0             # filtered yaw per stance, rad
        self.phase = 0.0
        self.lift_scale = 0.0      # 0..1 multiplier on step height; ramped slowly so a foot never drops or pops up
        self.tangent_gain = float(g.get("swing_tangent_gain", 0.25))   # 0 = old stop-and-go, 1 = fully matched to stance speed
        self.swing_profile = g.get("swing_profile", "hermite")   # "hermite": foot leaves and lands at the stance velocity; "ease": old stop-and-go swing
        self.name = g.get("name", "tripod")
        self.set_gait(self.name)

    def set_gait(self, name):
        if name not in GAITS:
            raise ValueError("unknown gait %r" % (name,))
        self.name = name
        self.duty, self.offsets = GAITS[name]

    @property
    def activity(self):
        """0..1 measure of how hard the gait is working (filtered command magnitude)."""
        return max(math.hypot(*self.stride) / self.max_stride, abs(self.yaw) / self.max_yaw)

    @property
    def moving(self):
        return self.activity > 1e-3

    def reset(self):
        self.stride = [0.0, 0.0]
        self.yaw = 0.0
        self.phase = 0.0
        self.lift_scale = 0.0
        self.limit = 1.0

    def update(self, cmd, dt):
        """Advance filters and phase by dt seconds. cmd = (cx, cy, cw)."""
        cx, cy, cw = cmd
        m = math.hypot(cx, cy)
        if m > 1.0:
            cx, cy = cx / m, cy / m
        cw = max(-1.0, min(1.0, cw))
        k = min(1.0, self.speed) * self.limit           # above 1 the strides stay as long as they can be; only the stepping rate grows
        tx, ty = cx * self.max_stride * k, cy * self.max_stride * k
        tw = cw * self.max_yaw * k
        # slew-limit the filtered stride toward the target
        dx, dy = tx - self.stride[0], ty - self.stride[1]
        dist = math.hypot(dx, dy)
        step = self.stride_slew * dt
        if dist > step:
            dx, dy = dx * step / dist, dy * step / dist
        self.stride[0] += dx
        self.stride[1] += dy
        dw = tw - self.yaw
        wstep = self.yaw_slew * dt
        self.yaw += max(-wstep, min(wstep, dw))
        # settle exactly to zero when stopped, so the phase can freeze with every foot at its home position
        if cx == 0.0 and cy == 0.0 and cw == 0.0:
            if math.hypot(*self.stride) < 0.5:
                self.stride = [0.0, 0.0]
            if abs(self.yaw) < math.radians(0.2):
                self.yaw = 0.0
        act = self.activity
        want = min(1.0, act / 0.15)
        rate = 4.0 if want > self.lift_scale else 2.0          # per second; going down is gentler
        self.lift_scale = max(0.0, min(1.0, self.lift_scale + max(-rate * dt, min(rate * dt, want - self.lift_scale))))
        if act > 0.0 or self.lift_scale > 0.0:
            # Keep cycling until the feet have come down, then freeze with every foot at home.
            # Cycle rate is set from the swing time, so every gait swings its legs at the same speed.
            sp = self.speed
            swing = self.swing_max - (self.swing_max - self.swing_min) * min(1.0, act) * min(1.0, sp)
            if sp > 1.0:
                swing = max(0.05, swing / sp)                # speeds above 1: a faster stepping rate (the joint speed limiter still applies)
            f = (1.0 - self.duty) / swing
            self.phase = (self.phase + f * dt) % 1.0

    def feet(self):
        """Return ({leg: (x, y, z)} in frame F, {leg: True if in stance})."""
        lift = self.step_height * self.lift_scale
        feet, stance = {}, {}
        for name in self.geo.leg_order:
            hx, hy, _ = self.geo.home_foot(name)
            phi = (self.phase + self.offsets[name]) % 1.0
            if phi < self.duty:
                s = phi / self.duty - 0.5
                x, y = self._stance_xy(hx, hy, s)
                feet[name] = (x, y, 0.0)
                stance[name] = True
            else:
                u = (phi - self.duty) / (1.0 - self.duty)
                ex, ey = self._stance_xy(hx, hy, 0.5)
                sx, sy = self._stance_xy(hx, hy, -0.5)
                z = lift * 0.5 * (1.0 - math.cos(2.0 * math.pi * u))
                if self.swing_profile == "hermite":
                    # Cubic through both ends with the foot's STANCE velocity at each end, so the foot never stops and restarts
                    # at lift-off and touch-down (a stop-and-go there is what shows up as a hitch between steps).
                    m0 = self._stance_tangent(hx, hy, 0.5, self.tangent_gain)
                    m1 = self._stance_tangent(hx, hy, -0.5, self.tangent_gain)
                    u2, u3 = u * u, u * u * u
                    h00, h10, h01, h11 = 2 * u3 - 3 * u2 + 1, u3 - 2 * u2 + u, -2 * u3 + 3 * u2, u3 - u2
                    feet[name] = (h00 * ex + h10 * m0[0] + h01 * sx + h11 * m1[0],
                                  h00 * ey + h10 * m0[1] + h01 * sy + h11 * m1[1], z)
                else:
                    e = _ease(u)
                    feet[name] = (ex + (sx - ex) * e, ey + (sy - ey) * e, z)
                stance[name] = False
        return feet, stance

    def _stance_tangent(self, hx, hy, s, gain=1.0):
        """Foot velocity during stance at fraction s, in mm per unit of swing progress (what a Hermite swing needs at its ends)."""
        ds = 1e-3
        a = self._stance_xy(hx, hy, s + ds)
        b = self._stance_xy(hx, hy, s - ds)
        k = (1.0 - self.duty) / self.duty / (2.0 * ds)         # d(stance fraction) per d(swing fraction) = (1 - duty) / duty
        return ((a[0] - b[0]) * k * gain, (a[1] - b[1]) * k * gain)

    def _stance_xy(self, hx, hy, s):
        """Foot position (body-centred, heading-aligned frame) at stance fraction s in -0.5..0.5."""
        dx, dy = _stance_offset(self.stride, self.yaw, s)
        a = -self.yaw * s
        c, sn = math.cos(a), math.sin(a)
        px, py = hx - dx, hy - dy
        return (c * px - sn * py, sn * px + c * py)
