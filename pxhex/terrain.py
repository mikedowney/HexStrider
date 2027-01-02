"""Uneven terrain walking: a slow tripod walk that feels for the floor instead of assuming it is flat.

One step of three legs:
  up       raise the three feet until the MEASURED clearance over the spot they left is large enough (the standing legs sag when they take
           over the weight, so a commanded lift says little), or the leg cannot go higher
  over     carry them forward while the body moves over the three standing feet; the body also follows the ground (parallel to the plane
           through the six feet)
  down     lower each foot slowly until the motors say it presses on something; every foot stops on its own
  balance  all six feet are down: shift weight between them for a moment until they share it evenly (not saved: the next step is different)
then the other three. Without a stick command the feet are brought home one tripod at a time and the robot stands still.
A foot that finds no floor within drop_mm is not trusted with weight: the step is taken back and the walk stops until the stick is let go.

Foot force: Present Load of the femur and tibia servos (percent of full drive), minus the part that only comes from the leg moving,
turned into a vertical force at the foot tip with the leg's own geometry. On the floor the six add up to about 85 % of the robot's weight."""
import math
from .kinematics import IKError
from .gait import GAITS

MA_PER_PCT = 26.9             # the driver reports load on its old "mA" scale

def solve3(a, b):
    """3x3 linear system (Cramer)."""
    def det(m):
        return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    d = det(a)
    if abs(d) < 1e-9:
        return (0.0, 0.0, 0.0)
    return tuple(det([[b[r] if c == k else a[r][c] for c in range(3)] for r in range(3)]) / d for k in range(3))

def plane(pts):
    """Least-squares plane z = a + b x + c y through points (x, y, z)."""
    m = [[0.0] * 3 for _ in range(3)]; v = [0.0] * 3
    for x, y, z in pts:
        r = (1.0, x / 100.0, y / 100.0)
        for i in range(3):
            v[i] += r[i] * z
            for j in range(3):
                m[i][j] += r[i] * r[j]
    a, b, c = solve3(m, v)
    return a, b / 100.0, c / 100.0

def _ease(s):
    s = max(0.0, min(1.0, s))
    return s * s * (3.0 - 2.0 * s)

class FootForce(object):
    """Vertical force each foot presses with, in newtons (+ = carrying weight)."""
    def __init__(self, geo, cfg):
        self.geo = geo
        self.nmm = float(cfg.get("torque_nmm_per_pct", 15.0))             # XL430: about 1.5 Nm at full drive
        self.cf = float(cfg.get("femur_motion", 0.075)); self.ct = float(cfg.get("tibia_motion", 0.12))      # % load per deg/s, from a recorded walk
        self.prev = None; self.raw = {}; self.f = {}

    def _leg(self, q, lf, lt):
        fk, e = self.geo.fk_leg, 1e-4
        def d(a, b):
            p, m = fk((0.0, q[1] + a, q[2] + b))["foot"], fk((0.0, q[1] - a, q[2] - b))["foot"]
            return (p[0] - m[0]) / (2 * e), (p[2] - m[2]) / (2 * e)
        (xf, zf), (xt, zt) = d(e, 0.0), d(0.0, e)
        det = xf * zt - zf * xt
        if abs(det) < 300.0:                                             # leg nearly stretched: no usable answer
            return None
        return -(xf * lt - xt * lf) * self.nmm / det                       # vertical part of J^T F = torque

    def update(self, q, servo, dt):
        out = {}
        for n in self.geo.leg_order:
            c = (servo.get(n) or {}).get("cur_ma")
            if not c or c[1] is None or c[2] is None:
                return None
            vf = vt = 0.0
            if self.prev and dt > 0:
                vf, vt = (math.degrees(q[n][j] - self.prev[n][j]) / dt for j in (1, 2))
            v = self._leg(q[n], c[1] / MA_PER_PCT - self.cf * vf, c[2] / MA_PER_PCT - self.ct * vt)
            if v is None:
                v = self.raw.get(n, 0.0)
            out[n] = v
        self.f = dict((n, v if n not in self.f else self.f[n] + 0.5 * (v - self.f[n])) for n, v in out.items())
        self.raw = out; self.prev = dict(q)
        return self.f

class TerrainWalk(object):
    def __init__(self, robot, cfg):
        c = cfg.get("terrain", {}); g = lambda k, d: float(c.get(k, d))
        self.r, self.geo = robot, robot.geo
        self.speed = g("speed", 0.5)                    # the speed setting this mode switches to (and its upper limit)
        self.height = g("body_height_mm", 110.0)
        self.stride = g("stride_mm", 40.0)              # body travel per tripod step at full stick
        self.yaw = math.radians(g("yaw_stride_deg", 9.0))
        self.clear_range = (20.0, 40.0)
        self.clear = g("clearance_mm", 30.0)            # wanted real clearance
        self.v_up, self.v_down, self.v_touch = g("up_mm_s", 180.0), g("down_mm_s", 130.0), g("touch_mm_s", 50.0)
        self.over_s = g("over_s", 0.36)
        self.drop = g("drop_mm", 35.0)                  # how far below the other feet a foot may look for the floor
        self.touch = g("touch_n", 2.5)                  # this much more force than while lowering in the air = on the floor
        self.touch_mm = g("touch_err_mm", 9.0)          # or: the foot stays this far behind its command
        self.gain, self.rate = g("balance_mm_s_per_n", 9.0), g("balance_rate_mm_s", 40.0)
        self.bal_min, self.bal_max = g("balance_min_s", 0.24), g("balance_max_s", 0.6)
        self.bal_ok = g("balance_ok_n", 0.8)
        self.hold = g("hold_per_s", 6.0)                 # how fast the standing legs take out what is left of the sag of their servos
        self.weight, self.stiff = g("weight_n", 22.4), g("leg_n_per_mm", 0.54)       # the sag to expect: what a leg carries / how much it gives
        self.shift_s = g("shift_s", 0.22)                # time to move the weight from six feet to three, and back
        self.follow = g("height_follow", 0.4)            # part of the change in floor height the body follows per step
        self.k = dict((n, self.stiff) for n in self.geo.leg_order)      # learned for each leg while walking
        self.cop = None                                  # where the weight sits, mm from the body centre, from the foot forces
        self.want = {}; self.load = {}
        self.least = g("least_n", 1.0)                   # every foot has to press at least this much before the next step
        self.soft = g("soft_n", 5.0)                     # a foot that landed gives way above this while the others are still coming down
        self.level_gain = g("level_gain", 0.8); self.level_max = math.tan(math.radians(g("level_max_deg", 5.0)))      # body held level with the IMU
        self.turn_max = math.radians(g("heading_max_deg", 3.0))      # most the heading hold may turn per step
        self.floor = dict((n, 0.0) for n in self.geo.leg_order)      # estimated floor height under each foot, mm, 0 = where the mode was switched on
        self.landed = []; self.void = None               # feet of the last step; foot that found no floor
        self.zero = None                                 # IMU roll and pitch that count as level
        self.worse = 0; self.last_off = 0.0; self.no_hold = False      # steps in a row that ended further off course although it was corrected
        self.course = None                               # heading to hold while walking without turning, degrees
        self.tilt = None
        self.force = FootForce(self.geo, c)
        off = GAITS["tripod"][1]
        self.groups = [[n for n in self.geo.leg_order if off[n] == k] for k in (0.0, 0.5)]
        self.home = dict((n, self.geo.home_foot(n)[:2]) for n in self.geo.leg_order)
        self.saved = None                                # what to go back to when the mode is switched off
        self.leaving = False
        self.blocked = None                              # why it stopped; cleared when the stick is let go
        self.p = {}
        self.phase = "idle"; self.t = 0.0; self.g = 0; self.steps = 0
        self.t_top = None
        self.got = None                                  # clearance reached on the last step, mm
        self.reach = None                                # most clearance a leg could get on the last step when it was not enough
        self.meas0 = {}; self.base = {}; self.down = {}; self.mot = (0.0, 0.0, 0.0); self.back = False; self.bal = {}; self.load0 = {}; self.vz = {}; self.near = 0.0; self.learned = True

    @property
    def busy(self):
        return self.phase != "idle"

    def start(self, feet):
        self.p = dict((n, list(f)) for n, f in feet.items())
        q = self.r._posture()
        if q:                                            # a stored level counts as level; without one, the way it stands now does
            self.zero = (0.0, 0.0) if self.r.imu.status().get("leveled") else q[:2]
            z = dict((n, self._level_z(n, (q[0] - self.zero[0], q[1] - self.zero[1]))) for n in self.p)
            v = sorted(z.values()); mid = (v[2] + v[3]) / 2.0      # some feet may already stand on the rug
            self.floor = dict((n, z[n] - mid) for n in z)

    # ---- helpers
    def _to(self, ph):
        self.phase, self.t = ph, 0.0

    def _foot_meas(self, n):
        """Measured foot position in the same frame as the commanded ones."""
        return self.r.pose.body_to_f(self.geo.leg_to_body(n, self.geo.fk_leg(self.r.q_meas[n])["foot"]))

    def _ok(self, n, x, y, z):
        try:
            self.geo.ik_leg(self.geo.body_to_leg(n, self.r.pose.foot_f_to_body((x, y, z))), leg=n)
            return True
        except IKError:
            return False

    def _cap(self, n, a, b):
        """Highest z foot n can have all the way from a to b (x, y)."""
        pts = [a, ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0), b]
        lo, hi = -40.0, 110.0
        for _ in range(7):
            m = (lo + hi) / 2.0
            lo, hi = (m, hi) if all(self._ok(n, x, y, m) for x, y in pts) else (lo, m)
        return lo - 2.0

    @staticmethod
    def _land(h, m):
        """Where a foot has to land so that it passes its home spot h half way through the next body move m = (x, y, yaw)."""
        c, s = math.cos(m[2] / 2.0), math.sin(m[2] / 2.0)
        return (c * h[0] - s * h[1] + m[0] / 2.0, s * h[0] + c * h[1] + m[1] / 2.0)

    @staticmethod
    def _carry(p, m, e):
        """A planted foot as seen from the body after the fraction e of the body move m."""
        x, y = p[0] - m[0] * e, p[1] - m[1] * e
        c, s = math.cos(-m[2] * e), math.sin(-m[2] * e)
        return (c * x - s * y, s * x + c * y)

    def _off_home(self, legs, m):
        """How far the farthest of these standing feet is from home after the body move m."""
        q = [self._carry(self.p[n], m, 1.0) + self.home[n] for n in legs]
        return max(math.hypot(x - hx, y - hy) for x, y, hx, hy in q)

    def _center(self, legs):
        """The body move that puts these standing feet at their home spots."""
        k = float(len(legs)); px, py = (sum(self.p[n][i] for n in legs) / k for i in (0, 1)); hx, hy = (sum(self.home[n][i] for n in legs) / k for i in (0, 1))
        s = c = 0.0
        for n in legs:
            ax, ay, bx, by = self.home[n][0] - hx, self.home[n][1] - hy, self.p[n][0] - px, self.p[n][1] - py
            s += ax * by - ay * bx; c += ax * bx + ay * by
        w = math.atan2(s, c); cw, sw = math.cos(w), math.sin(w)
        return (px - (cw * hx - sw * hy), py - (sw * hx + cw * hy), w)

    def _try(self, G, O, m, to, ground, best):
        """(clearance the legs can reach, body move, landing spots, highest foot heights) of this step if it is possible and better than best."""
        if not all(self._ok(n, *(self._carry(self.p[n], m, 1.0) + (self.p[n][2],))) for n in O):
            return best
        cap = dict((n, self._cap(n, self.p[n][:2], to[n])) for n in G)
        room = min(cap[n] - ground[n][2] for n in G)
        return (room, m, to, cap) if best is None or room > best[0] + 3.0 else best

    def _plan(self, cmd):
        """Start the next step if there is one to take."""
        r = self.r
        want = any(abs(v) > 1e-3 for v in cmd)
        if not want:
            self.blocked = self.void = None
        elif self.blocked:
            want = False; cmd = (0.0, 0.0, 0.0)
        if abs(r.pose.z - r.pose_target.z) > 0.5:
            return                                        # the body is still going to its height
        q = r._posture()
        self.tilt = (q[0] - self.zero[0], q[1] - self.zero[1]) if q and self.zero else None
        fix = 0.0
        if not want or cmd[2] or not q or self.no_hold:
            self.course = None; self.worse = 0; self.last_off = 0.0
        elif self.course is None:
            self.course = q[2]
        else:
            fix = math.radians((self.course - q[2] + 180.0) % 360.0 - 180.0)
            if abs(fix) > math.radians(30.0):            # picked up and turned by hand: take the new direction
                self.course, fix = q[2], 0.0
            off = abs(fix); self.worse = self.worse + 1 if off > self.last_off + math.radians(0.3) and off > math.radians(2.0) else 0; self.last_off = off
            if self.worse >= 3:
                self.no_hold = True; fix = 0.0; self.course = None
                r._note("uneven terrain: holding the course made it worse, so it is off until the mode is switched on again")
            fix = max(-self.turn_max, min(self.turn_max, fix))
        away = lambda g: any(math.hypot(self.p[n][0] - self.home[n][0], self.p[n][1] - self.home[n][1]) > 4.0 for n in g)
        if not want:
            if not (away(self.groups[0]) or away(self.groups[1])):
                return
        sp = min(1.0, r.gait.speed / self.speed) if self.speed > 0 else 1.0
        k = math.hypot(cmd[0], cmd[1]); k = sp / max(1.0, k)
        G, O = self.groups[self.g], self.groups[1 - self.g]
        ground = dict((n, self._foot_meas(n)) for n in self.p)
        best = None
        for f in (1.0, 0.75, 0.5, 0.25) if want else ():     # shorter steps if the legs cannot reach or cannot lift enough
            m = (cmd[0] * self.stride * k * f, cmd[1] * self.stride * k * f, max(-1.0, min(1.0, cmd[2])) * self.yaw * sp * f + fix)
            to = dict((n, self._land(self.home[n], m)) for n in G)
            far = 1.1 * max(3.0, max(math.hypot(to[n][0] - self.home[n][0], to[n][1] - self.home[n][1]) for n in G))
            for part in (1.0, 0.75, 0.5, 0.25, 0.0):      # the standing feet may end as far behind home as the others land ahead of it, whatever they did before:
                b = tuple(v * part for v in m)            # half a move from a standstill, less or nothing after a change of direction
                if self._off_home(O, b) <= max(far, 1.0 + self._off_home(O, (0.0, 0.0, 0.0)) if part == 0.0 else far):
                    break
            best = self._try(G, O, b, to, ground, best)
            if best is not None and best[0] >= self.clear + 5.0:
                break
        if best is None or best[0] < 8.0:                 # standing still, or no way on from here: center the body over the standing feet and put the others at home
            if want and not (away(G) or away(O)):
                self._stop("the legs cannot reach any further this way")
                return
            best = None
            for g in (self.g, 1 - self.g):
                G, O = self.groups[g], self.groups[1 - g]
                was = best; best = self._try(G, O, self._center(O), dict((n, self.home[n]) for n in G), ground, best)
                if best is not was:
                    self.g = g
                if best is not None and best[0] >= min(self.clear, 20.0):
                    break
            if best is None or best[0] < 3.0:
                if want:
                    self._stop("the legs cannot reach any further this way")
                return
            G, O = self.groups[self.g], self.groups[1 - self.g]
        _, self.mot, self.to_xy, self.cap = best
        self.back = False
        self.from_p = dict((n, tuple(v)) for n, v in self.p.items())
        self.meas0 = dict((n, v[2]) for n, v in ground.items())
        self.want = dict(self.meas0)                      # the body is to stay where it is over the standing feet
        self._weigh()
        self.load = self._share(self.p)                   # what each leg carries now ...
        self._ground = [ground[n] for n in self.p]
        self._to("up")

    def _weigh(self):
        f = dict((n, max(0.0, v)) for n, v in self.force.f.items()); w = sum(f.values())
        if w < 5.0:
            return
        c = [max(-25.0, min(25.0, sum(f[n] * self.p[n][k] for n in f) / w)) for k in (0, 1)]
        self.cop = c if self.cop is None else [o + 0.3 * (v - o) for o, v in zip(self.cop, c)]

    def _share(self, legs, given=None):
        """Force each of these legs carries, N, so that they hold the weight at its place: for three legs the only answer, for six the most even one.
        given = {leg: N} other legs already carry."""
        cx, cy = ((v / 100.0) for v in (self.cop or (0.0, 0.0)))
        rows = [(1.0, self.p[n][0] / 100.0, self.p[n][1] / 100.0) for n in legs]
        m = [[sum(r[i] * r[j] for r in rows) for j in range(3)] for i in range(3)]
        g = given or {}
        k = solve3(m, [self.weight - sum(g.values()), self.weight * cx - sum(v * self.p[n][0] / 100.0 for n, v in g.items()),
                       self.weight * cy - sum(v * self.p[n][1] / 100.0 for n, v in g.items())])
        v = dict((n, sum(a * b for a, b in zip(r, k))) for n, r in zip(legs, rows))
        return dict((n, max(0.0, min(0.7 * self.weight, v[n])) if n in v else g.get(n, 0.0)) for n in self.p)

    def _carry_load(self, new, only=None):
        """Change what the legs are expected to carry: a leg that gets more is pushed down by what it will give, so the body stays where it is."""
        for n in only or self.p:
            self.p[n][2] -= (new[n] - self.load[n]) / self.k[n]
        self.load = new

    def _hold_body(self, dt):
        """Keep the body at its height and attitude over the standing feet: what the joints measure is steered to what is wanted.
        Returns the error as a plane (a, b, c) for the balance phase, where all six feet move together."""
        O = self.groups[1 - self.g]
        err = dict((n, self.want[n] - self._foot_meas(n)[2]) for n in O)
        if self.phase == "balance":
            return plane([(self.p[n][0], self.p[n][1], err[n]) for n in O])
        for n in O:
            z = self.p[n][2] + max(-60.0, min(60.0, self.hold * err[n])) * dt
            self.p[n][2] = max(self.want[n] - 28.0, min(self.want[n] + 12.0, z))      # never further from the floor than any real sag
        return None

    def _stop(self, why):
        if self.blocked != why:
            self.r._note("uneven terrain: stopped, %s. Let go of the stick, then try another way" % why)
        self.blocked = why

    def _level_z(self, n, tilt):
        """Measured height of a foot with the body's measured tilt taken out."""
        x, y, z = self._foot_meas(n)
        return z - math.tan(math.radians(tilt[1])) * x + math.tan(math.radians(tilt[0])) * y

    def _map_floor(self):
        """After a step: the floor height under the three feet that landed, from the three that stood still. For display only;
        small errors add up over many steps."""
        q = self.r._posture()
        tilt = (q[0] - self.zero[0], q[1] - self.zero[1]) if q and self.zero else (0.0, 0.0)
        G, O = self.groups[self.g], self.groups[1 - self.g]
        z = dict((n, self._level_z(n, tilt)) for n in self.p)
        if not (q and self.zero):                          # no IMU: slope and height cannot be told apart, so only the differences between the feet
            mean = sum(z.values()) / len(z)
            self.floor = dict((n, v - mean) for n, v in z.items())
        else:
            off = sum(self.floor[n] - z[n] for n in O) / len(O)
            for n in G:
                self.floor[n] = z[n] + off
        self.landed = list(G)

    def _floor_ref(self):
        """Height of the robot's own zero level over the floor it started on."""
        on = self.groups[1 - self.g] if self.busy else list(self.p)
        return sum(self.floor[n] - self._foot_meas(n)[2] for n in on) / len(on) if on and self.p else 0.0

    def _clearance(self, n):
        O = self.groups[1 - self.g]                          # the body sinks onto the standing legs, and tips towards the lifted ones
        a, b, c = plane([tuple(self.p[o][:2]) + (self._foot_meas(o)[2] - self.meas0[o],) for o in O])
        return self._foot_meas(n)[2] - self.meas0[n] - (a + b * self.p[n][0] + c * self.p[n][1])

    # ---- one tick
    def step(self, cmd, dt):
        """Returns (feet, stance) like the normal gait."""
        f = self.force.update(self.r.q_meas, self.r.driver.servo_data(), dt)
        if self.leaving:
            cmd = (0.0, 0.0, 0.0)
        self.t += dt
        G, O = self.groups[self.g], self.groups[1 - self.g]
        p = self.p
        if self.phase == "idle":
            self._plan(cmd)
        elif self.phase == "up":
            x = _ease(self.t / self.shift_s)
            if not self.back:
                six, three = self._share(p), self._share(O)
                self._carry_load(dict((n, six[n] + (three[n] - six[n]) * x) for n in p))
            self._hold_body(dt)
            need = self.clear if not self.back else max(0.0, (self.got or self.clear) - 5.0)
            have = dict((n, self._clearance(n)) for n in G)
            done = True
            for n in G:
                if x < 1.0 and not self.back:
                    done = False                          # first hand the weight over, then lift
                elif have[n] < need and p[n][2] < self.cap[n]:
                    p[n][2] = min(self.cap[n], p[n][2] + self.v_up * dt); done = False
            if done and self.t < 1.3 and min(have.values()) < need and self.t_top is not None and self.t - self.t_top < 0.15:
                done = False                              # at the top: give the legs a moment to get there
            elif done and min(have.values()) < need and self.t_top is None:
                self.t_top = self.t; done = False
            if done:
                self.got = min(have.values())
                short = self.got < min(self.clear, 20.0) - 2.0 and any(abs(v) > 1e-3 for v in self.mot)
                if short and self.reach is None:
                    self.r._note("uneven terrain: only %d mm clearance here, the legs are at their limit" % round(self.got))
                self.reach = self.got if short else None
                self._begin_over()
        elif self.phase == "over":
            e = _ease(self.t / self.over_s)
            a, b, c = self.pl
            de = e - self.e0; self.e0 = e
            for n in O:
                x, y = self._carry(self.p0[n], self.mot, e)
                p[n][0], p[n][1] = x, y
                q = self.p0[n]; z = (a + b * q[0] + c * q[1]) * de
                p[n][2] -= z; self.want[n] -= z
            self._carry_load(self._share(O))
            self._hold_body(dt)
            for n in G:
                q, to = self.p0[n], self.to_xy[n]
                p[n][0], p[n][1] = q[0] + (to[0] - q[0]) * e, q[1] + (to[1] - q[1]) * e
            for n in G:
                q = self.p0[n]
                p[n][2] = min(q[2] - (a + b * q[0] + c * q[1]) * e, self.cap[n])
            if self.t >= self.over_s:
                self.down = {}; self.base = dict((n, []) for n in G); self.vz = dict((n, 0.0) for n in G); self.gave = dict((n, 0.0) for n in G); self.learned = False
                self.near = max(self.want[n] for n in O)
                self._to("down")
        elif self.phase == "down":
            if not self.learned and self.t >= 0.14 and not self.down:      # the standing legs are at rest under a known load: how much do they give?
                self.learned = True
                for n in O:
                    sag = self._foot_meas(n)[2] - p[n][2]
                    if sag > 2.0 and self.load[n] > 3.0:
                        self.k[n] += 0.4 * (max(0.3, min(1.3, self.load[n] / sag)) - self.k[n])
            if f:                                         # what the landing feet already carry comes off the standing ones, or they would push the body up
                for n in G:
                    b = self.base[n]
                    if self.t > 0.12 and b:
                        v = f[n] - sum(b) / len(b) if self.down.get(n) or f[n] - sum(b) / len(b) > 1.0 else 0.0
                        self.gave[n] += 0.5 * (max(0.0, min(5.0, v)) - self.gave[n])
                self._carry_load(self._share(O, self.gave), O)
            self._hold_body(dt)
            for n in G:
                if n in self.down:
                    if f and f[n] > self.soft:            # first one down: give way instead of tipping the body while the others are still coming
                        p[n][2] += min(self.rate, self.gain * (f[n] - self.soft)) * dt
                    continue
                mz = self._foot_meas(n)[2]
                v = self.v_down if p[n][2] > self.near + 12.0 else self.v_touch      # quickly to just over the floor the other feet stand on, then gently
                self.vz[n] += max(-900.0 * dt, min(900.0 * dt, v - self.vz[n]))
                p[n][2] -= self.vz[n] * dt
                lag = mz - p[n][2]
                F = f[n] if f else 0.0
                if 0.10 <= self.t < 0.20:
                    self.base[n].append(F)
                b = sum(self.base[n]) / len(self.base[n]) if self.base[n] else 0.0
                hit = self.t > 0.12 and (lag > self.touch_mm + 0.09 * self.vz[n] or F > 7.0 or (self.t >= 0.20 and F > max(b + self.touch, 0.5)))
                if not self._ok(n, p[n][0], p[n][1], p[n][2]):
                    p[n][2] += self.vz[n] * dt                # as low as the leg goes
                if self.r.driver.is_simulation and not getattr(self.r.driver, "feels_floor", False):
                    hit = p[n][2] <= 0.0                  # dry run without a floor model: flat ground
                if self.back and p[n][2] <= self.ret[n] - 6.0:
                    hit = True                            # going back to a spot that carried it before
                if hit:
                    self.down[n] = True
                    if f and not self.r.driver.is_simulation or getattr(self.r.driver, "feels_floor", False):
                        p[n][2] = max(p[n][2], mz - 1.0)     # the command ran ahead of the foot: take that back, so it only rests on the floor
                elif mz < -self.drop or (not self._ok(n, p[n][0], p[n][1], p[n][2] - 2.0) and lag < 4.0):
                    self._retreat(n)
                    break
            else:
                if len(self.down) == len(G):
                    self.bal = dict((n, 0.0) for n in p); self.load0 = dict(self.load)
                    self._to("balance")
        elif self.phase == "balance":
            x = _ease(self.t / self.shift_s); six = self._share(p)
            self._carry_load(dict((n, self.load0[n] + (six[n] - self.load0[n]) * x) for n in p))
            a, b, c = self._hold_body(dt)
            for n in p:                                   # all six together: lifts or tilts the body back without changing who carries what
                p[n][2] += max(-60.0, min(60.0, self.hold * (a + b * p[n][0] + c * p[n][1]))) * dt
            err = self._balance_err(f) if f and x >= 0.6 else None
            if err:
                for n in p:
                    d = max(-self.rate, min(self.rate, self.gain * err[n])) * dt
                    if f[n] < self.least:
                        d = min(d, -25.0 * dt)            # hardly touching: go down and find the floor
                    d = max(-10.0 - self.bal[n], min(10.0 - self.bal[n], d))         # at most 10 mm per step and foot
                    self.bal[n] += d; p[n][2] += d
            if x < 1.0:
                err = dict((n, 99.0) for n in p)
            loose = bool(f) and min(f.values()) < self.least
            if self.t >= self.bal_max + (0.3 if loose else 0.0) or (self.t >= self.bal_min and not loose and (not err or max(abs(v) for v in err.values()) < self.bal_ok)):
                if not self.back:
                    self._map_floor()
                self.g = 1 - self.g; self.steps += 1
                self._to("idle")
                self._plan(cmd)                            # straight on into the next step
        stance = dict((n, True) for n in p)
        if self.phase in ("up", "over", "down"):
            for n in self.groups[self.g]:
                stance[n] = self.phase == "down" and n in self.down
        return dict((n, tuple(v)) for n, v in p.items()), stance

    def _begin_over(self):
        self.t_top = None
        self.p0 = dict((n, tuple(v)) for n, v in self.p.items())
        self.e0 = 0.0
        # What the body does while it moves: a part of the way to its height over the ground (the mean of the six feet), and level (IMU).
        # Without an IMU it keeps its attitude over the standing feet, and very slowly turns parallel to the ground so that errors cannot add up.
        self.pl = (0.0, 0.0, 0.0)
        if not self.back:
            a, b, c = plane(self._ground)
            a *= self.follow
            if self.tilt is not None:
                lim = self.level_max
                b2 = b - self.level_gain * math.tan(math.radians(self.tilt[1]))         # nose down: push the front feet down
                c2 = c + self.level_gain * math.tan(math.radians(self.tilt[0]))         # left side up: pull the left feet up
                b, c = b - max(-lim, min(lim, b2)), c - max(-lim, min(lim, c2))
            else:
                b, c = 0.1 * b, 0.1 * c
            self.pl = (a, b, c)
        self._to("over")

    def _retreat(self, n):
        self.void = n
        self._stop("no floor found under the %s foot" % n.replace("_", " "))
        if self.back:                                     # not even where it came from: hold still
            self.down = dict((k, True) for k in self.groups[self.g]); self.bal = dict((k, 0.0) for k in self.p); self.load0 = dict(self.load)
            self._to("balance")
            return
        G, O = self.groups[self.g], self.groups[1 - self.g]
        m = self.mot
        c, s = math.cos(m[2]), math.sin(m[2])            # the same body move, backwards
        self.mot = (-(c * m[0] + s * m[1]), -(-s * m[0] + c * m[1]), -m[2])
        self.to_xy = dict((k, self.from_p[k][:2]) for k in G)
        a, b, cc = self.pl
        self.ret = dict((k, self.meas0[k] - (a + b * self.from_p[k][0] + cc * self.from_p[k][1])) for k in G)
        self.cap = dict((k, self._cap(k, self.p[k][:2], self.to_xy[k])) for k in G)
        self.back = True
        self.meas0 = dict((k, self._foot_meas(k)[2]) for k in self.p)
        for k in G:                                       # clearance counts from where the foot stood
            self.meas0[k] = self._foot_meas(k)[2] - (self.p[k][2] - self.ret[k])
        self._to("up")

    def _balance_err(self, f):
        """How much more than its fair share each foot carries, N, without the parts that only depend on where the weight is:
        moving all feet along a plane tilts or lifts the body and changes no load, so that part must not be chased."""
        names = list(self.p)
        mean = sum(f[n] for n in names) / len(names)
        a, b, c = plane([(self.p[n][0], self.p[n][1], f[n] - mean) for n in names])
        return dict((n, f[n] - mean - a - b * self.p[n][0] - c * self.p[n][1]) for n in names)

    def status(self):
        return {"phase": self.phase, "clearance": round(self.clear), "reached": None if self.got is None else round(self.got), "steps": self.steps,
                "level": None if self.tilt is None else [round(v, 1) for v in self.tilt], "leaving": self.leaving, "floor": dict((n, round(v, 1)) for n, v in self.floor.items()), "ref": round(self._floor_ref(), 1),
                "landed": self.landed, "void": self.void, "blocked": self.blocked, "range": list(self.clear_range),
                "force": dict((n, round(v, 1)) for n, v in self.force.f.items())}
