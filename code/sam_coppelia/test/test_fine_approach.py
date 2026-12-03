import math
import random

from sam_coppelia.fine_approach import Params, approach, errors, pose_behind


class Unicycle:
    """Base diferencial con un paso de retardo, deslizamiento del 5 % y ruido en la pose medida."""

    def __init__(self, pose, seed=0):
        self.x, self.y, self.th = pose
        self.t = 0.0
        self.cmd = self.pend = (0.0, 0.0)
        self.rng = random.Random(seed)

    def get_pose(self):
        n = self.rng.gauss
        return self.x + n(0, 0.002), self.y + n(0, 0.002), self.th + n(0, 0.003)

    def send(self, v, w):
        self.pend = (v, w)

    def now(self):
        return self.t

    def sleep(self, dt):
        for _ in range(int(round(dt / 0.01))):
            v, w = self.cmd
            v *= 0.95
            self.x += v * math.cos(self.th) * 0.01
            self.y += v * math.sin(self.th) * 0.01
            self.th += w * 0.97 * 0.01
            self.t += 0.01
        self.cmd = self.pend


def run(start, goal, seed=0):
    u = Unicycle(start, seed)
    r = approach(u.get_pose, u.send, u.now, u.sleep, goal, Params())
    ex, ey, eth = errors((u.x, u.y, u.th), goal)
    return r, ex, ey, eth


def test_converges_from_nav2_errors():
    goal = (1.33, 0.43, math.pi / 2)
    rng = random.Random(3)
    worst = 0.0
    for k in range(40):
        base = pose_behind(goal, rng.uniform(0.15, 0.45))
        start = (base[0] + rng.uniform(-0.15, 0.15), base[1] + rng.uniform(-0.05, 0.05),
                 base[2] + rng.uniform(-0.35, 0.35))
        r, ex, ey, eth = run(start, goal, seed=k)
        assert r["ok"], (k, start, r)
        assert abs(ex) < 0.025 and abs(ey) < 0.025 and abs(math.degrees(eth)) < 3.5, (k, ex, ey, eth)
        worst = max(worst, math.hypot(ex, ey))
    assert worst < 0.025


def test_overshoot_goes_back():
    goal = (0.0, 0.0, 0.0)
    r, ex, ey, eth = run((0.12, 0.03, 0.1), goal)
    assert r["ok"], r


def test_point_turn_from_staging():
    from sam_coppelia.fine_approach import point_turn, back_out
    goal = (1.33 + 0.063 * math.cos(math.pi / 2), 0.43 + 0.063, math.pi / 2)   # eje de las ruedas, mirando +y
    rng = random.Random(5)
    for k in range(30):
        start = (2.55 + rng.uniform(-0.25, 0.25), 0.43 + rng.uniform(-0.15, 0.15), math.pi + rng.uniform(-0.3, 0.3))
        u = Unicycle(start, seed=k)
        r = point_turn(u.get_pose, u.send, u.now, u.sleep, goal, Params())
        assert r["ok"], (k, r)
        ex, ey, eth = errors((u.x, u.y, u.th), goal)
        assert math.hypot(ex, ey) < 0.022 and abs(math.degrees(eth)) < 3.2, (k, ex, ey, eth)
        d = back_out(u.get_pose, u.send, u.now, u.sleep, (2.55, 0.43))
        assert d < 0.03


class OffCenterUnicycle(Unicycle):
    """gira sobre un punto desplazado rc (marco del robot) en vez del eje: como SAM en la casa"""

    def __init__(self, pose, rc, seed=0):
        super().__init__(pose, seed)
        self.rc = rc

    def sleep(self, dt):
        for _ in range(int(round(dt / 0.01))):
            v, w = self.cmd
            v *= 0.95
            dth = w * 0.97 * 0.01
            cx, cy = self.rc
            c0, s0 = math.cos(self.th), math.sin(self.th)
            px, py = self.x + c0 * cx - s0 * cy, self.y + s0 * cx + c0 * cy        # centro de giro en el mundo
            self.th += dth
            c1, s1 = math.cos(self.th), math.sin(self.th)
            self.x, self.y = px - (c1 * cx - s1 * cy), py - (s1 * cx + c1 * cy)
            self.x += v * math.cos(self.th) * 0.01
            self.y += v * math.sin(self.th) * 0.01
            self.t += 0.01
        self.cmd = self.pend


def test_turn_compensation():
    from sam_coppelia.fine_approach import point_turn
    rc = (-0.003, 0.023)
    goal = (1.33, 0.493, math.pi / 2)
    errs = {}
    for comp in (False, True):
        u = OffCenterUnicycle((2.55, 0.45, math.pi), rc)
        p = Params(tol_xy=0.01, retries=0, rot_center=rc if comp else (0.0, 0.0))
        point_turn(u.get_pose, u.send, u.now, u.sleep, goal, p)
        ex, ey, _ = errors((u.x, u.y, u.th), goal)
        errs[comp] = math.hypot(ex, ey)
    assert errs[False] > 0.025 and errs[True] < 0.012, errs
