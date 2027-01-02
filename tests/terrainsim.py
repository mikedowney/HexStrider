"""A stand-in robot on uneven ground for the terrain tests: six springy legs under a rigid body at rest, feet that only push, a floor given
as a height function, servo lag, and servo loads made from the foot forces plus motion, leg weight and noise. Constants from the real robot
(2283 g, about 7 mm sag standing on six feet, 80 ms lag)."""
import math, random
import numpy as np
from pxhex.drivers import SimDriver

class TerrainSim(SimDriver):
    feels_floor = True
    def __init__(self, geo, ground, lag_s=0.08, start=None, k=0.60, spread=0.2, seed=1, weight=22.4, cog=(0.0, -6.0), noise=0.8):
        SimDriver.__init__(self, geo, lag_s, start=start)
        rnd = random.Random(seed); self.rnd = rnd; self.noise = noise
        self.k = dict((n, k * (1 + rnd.uniform(-spread, spread))) for n in geo.leg_order)
        self.off = dict((n, (rnd.uniform(-2, 3), rnd.uniform(-2, 3))) for n in geo.leg_order)
        self.ground, self.W, self.cog = ground, weight, cog
        self.x = self.y = self.yaw = 0.0; self.att = np.array([60.0, 0.0, 0.0])           # body z over the floor datum, slopes dz/dx, dz/dy
        self.pos = dict(self.actual); self.meas = dict(self.actual); self.F = dict((n, 0.0) for n in geo.leg_order)
        self.true = {}; self.load = dict((n, [0.0, 0.0, 0.0]) for n in geo.leg_order); self.scrub = 0.0; self.prev = None; self.air = {}; self.slip = 0.0
    def read_joints(self): return dict(self.meas)
    def _world(self, b):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * b[0] - s * b[1], self.y + s * b[0] + c * b[1]
    def tick(self, dt):
        before = dict(self.actual); SimDriver.tick(self, dt); g = self.geo; N = g.leg_order
        B = np.array([g.leg_to_body(n, g.fk_leg(self.actual[n])["foot"]) for n in N])
        if self.prev is not None:                                 # the body moves so that the loaded feet stay put (weighted best fit)
            w = np.array([self.F[n] for n in N]); P = self.prev
            if w.sum() > 1:
                A = []; r = []
                for i in range(6):
                    q = math.sqrt(w[i]); A += [[q, 0, -q * B[i, 1]], [0, q, q * B[i, 0]]]; r += [q * (P[i, 0] - B[i, 0]), q * (P[i, 1] - B[i, 1])]
                m = np.linalg.lstsq(np.array(A), np.array(r), rcond=None)[0]
                c, s = math.cos(self.yaw), math.sin(self.yaw); self.x += c * m[0] - s * m[1]; self.y += s * m[0] + c * m[1]; self.yaw += m[2]
        self.yaw += self.slip * dt                              # feet that slip a little: the robot slowly turns off course
        self.prev = B.copy()
        gz = np.array([self.ground(*self._world(b)) for b in B]); K = np.array([self.k[n] for n in N]); J = np.c_[np.ones(6), B[:, 0], B[:, 1]]
        cz = np.array([1.0, self.cog[0], self.cog[1]]); belly = 25.0
        for _ in range(40):                                       # equilibrium: springs that only push
            pen = gz - (J @ self.att + B[:, 2]); on = pen > 0
            res = J.T @ (K * pen * on) - self.W * cz
            H = J.T @ ((K * on + 1e-3)[:, None] * J); step = np.linalg.solve(H, res); step *= min(1.0, 15.0 / max(1e-9, abs(step[0]))); self.att = self.att + step
            if abs(step[0]) < 1e-6: break
        bz = max(self.ground(*self._world((a, b))) + belly - self.att[0] for a in (-80, 0, 80) for b in (-50, 50)); self.belly = bz > 0
        if bz > 0: self.att[0] += bz
        pen = gz - (J @ self.att + B[:, 2])
        for i, n in enumerate(N):
            d = max(0.0, pen[i]); self.F[n] = self.k[n] * d
            q = self.actual[n]
            try:
                from pxhex.kinematics import mat_t_vec
                self.meas[n] = g.ik_leg(g.body_to_leg(n, (B[i, 0], B[i, 1], B[i, 2] + d)), check_limits=False)
            except Exception: self.meas[n] = q
            e = 1e-4; f = lambda a, b: g.fk_leg((0.0, q[1] + a, q[2] + b))["foot"]
            Jz = [(f(e, 0)[2] - f(-e, 0)[2]) / 2 / e, (f(0, e)[2] - f(0, -e)[2]) / 2 / e]; v = [math.degrees(self.actual[n][j] - before[n][j]) / dt for j in range(3)]
            self.load[n] = [self.rnd.gauss(0, 1), -Jz[0] * self.F[n] / 15.0 + 0.085 * v[1] + self.off[n][0] - 2 + self.rnd.gauss(0, self.noise),
                            -Jz[1] * self.F[n] / 15.0 + 0.10 * v[2] + self.off[n][1] + self.rnd.gauss(0, self.noise)]
            self.air[n] = -pen[i]
            self.true[n] = self._world(B[i])
    def servo_data(self):
        o = SimDriver.servo_data(self)
        for n in o: o[n]["cur_ma"] = [round(x * 26.9) for x in self.load[n]]
        return o

class SimImu(object):
    """What the IMU would say about the simulated robot."""
    def __init__(self, d): self.d = d; self.sign = 1.0
    def status(self):
        a = self.d.att
        return {"ok": True, "leveled": True, "roll": math.degrees(math.atan(a[2])) + self.d.rnd.gauss(0, .1), "pitch": -math.degrees(math.atan(a[1])) + self.d.rnd.gauss(0, .1),
                "heading": self.sign * math.degrees(self.d.yaw), "accel": [0.0, 0.0, 9.81], "hz": 100}
