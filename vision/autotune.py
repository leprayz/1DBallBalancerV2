"""Automatic tuning of the PID gains while the ball is balancing (no camera or serial code here).

Every trial sends the ball through the same setpoints with one set of gains and measures how well it
followed. The search does not move kp, kd, ki one by one, because they only work in the right proportion.
It varies the three things they stand for (G = ball acceleration per degree of tilt):
    speed    w      kp = w^2 / G
    damping  z      kd = 2 z w / G
    integral c      ki = c w^3 / G
within limits that leave a safety margin. The ball never rolls the same way twice, so a single trial says
little. All trials together are therefore fitted with a smooth surface (Gaussian process: expected error and
how sure it is, for every combination), and the next trial goes where the error may be lowest. New gains are
never far from ones that already worked. At the end the best point of the surface and the original gains run
alternately, and the new ones are only used if they are better there too.

If the ball runs away in a trial, the best gains so far take over at once and that trial counts as failed;
if the tuning is stopped, the original gains come back.
"""

import math

import numpy as np

LEGS = (60.0, -60.0, -20.0)   # mm, setpoints of one trial (it starts from 0); the last one is a sudden jump
LEG_S = 4.0                   # s per setpoint
HOLD_S = 1.5                  # s at the end of each leg that count as holding still
SETTLE_S, SETTLE_MAX = 1.0, 8.0   # ball near 0 for this long before a trial starts, or give up waiting
RUNAWAY = 70.0                # mm away from the smoothed setpoint: trial failed
LOST_S = 1.0                  # s without the ball in a trial: trial failed
GONE_S = 15.0                 # s without the ball at all: stop tuning
MAX_FAILS = 5                 # failed trials before giving up
TRIALS = 16                   # trials of the search
STEP = 0.35                   # largest distance to gains that worked, as a part of the allowed range
FINAL_PAIRS = 3               # new against original, alternately
FINAL_MARGIN = 0.05
# Fixed while tuning, whatever the sliders say: smoothing of the setpoint (s) and largest tilt (deg)
TUNE_REF_TAU, TUNE_LIMIT = 0.45, 4.5
# Allowed range of (speed 1/s, damping, integral). The camera delay and the beam's reaction time leave no
# margin for more speed, and with less damping a run can look good and still start to swing at the next bump.
SHAPE_MIN = (1.5, 0.5, 0.04)
SHAPE_MAX = (5.0, 1.3, 0.45)


class Surface:
    """Gaussian process through (point in the unit cube, log of the error). Squared-exponential kernel; its
    width and the scatter of the trials are the most likely ones from a small grid."""

    def __init__(self, X, y):
        self.X, y = np.array(X), np.array(y)
        self.mean, self.std = y.mean(), max(y.std(), 0.05)
        yn = (y - self.mean) / self.std
        best = None
        for width in (0.4, 0.7, 1.2):
            for noise in (0.1, 0.2, 0.4, 0.7):
                L = np.linalg.cholesky(self._k(self.X, self.X, width) + noise ** 2 * np.eye(len(yn)))
                a = np.linalg.solve(L.T, np.linalg.solve(L, yn))
                fit = -0.5 * yn @ a - np.log(np.diag(L)).sum()
                if best is None or fit > best:
                    best, self.width, self.L, self.a = fit, width, L, a

    @staticmethod
    def _k(A, B, width):
        return np.exp(-0.5 * ((A[:, None] - B[None]) ** 2).sum(-1) / width ** 2)

    def __call__(self, Q):
        """Expected log error at the points Q and its uncertainty."""
        k = self._k(Q, self.X, self.width)
        v = np.linalg.solve(self.L, k.T)
        return (self.mean + self.std * (k @ self.a),
                self.std * np.sqrt(np.maximum(1 - (v ** 2).sum(0), 1e-9)))


class AutoTuner:
    """Call step() for every picture, before the controller; it returns the setpoint to use.
    When `done` is True the controller has its final gains and `message` says what happened."""

    def __init__(self, ctl, now):
        self.ctl = ctl
        self.start = (ctl.kp, ctl.kd, ctl.ki)
        self.best = self.start
        self.saved = {k: ctl.p[k] for k in ("ref_tau", "limit")}
        ctl.p["ref_tau"], ctl.p["limit"] = TUNE_REF_TAU, min(TUNE_LIMIT, ctl.p["limit"])
        self.trial = 0
        self.fails = 0
        self.done = False
        self.accepted = False
        self.message = "getting to know the ball"
        self.rng = np.random.default_rng(1)
        self.search = self._search()
        self.gains = next(self.search)
        self.last_ball = now
        self._settle(now)

    @property
    def total(self):
        return 1 + TRIALS + 2 * FINAL_PAIRS

    # ---------- which gains to try ----------
    def _point(self, gains):
        """Gains -> point in the unit cube (speed and integral on a log scale)."""
        G = self.ctl.p["G"]
        kp, kd, ki = gains
        w = math.sqrt(max(kp, 1e-4) * G)
        shape = np.clip((w, kd * G / (2 * w), ki * G / w ** 3), SHAPE_MIN, SHAPE_MAX)
        lo, hi = np.log(SHAPE_MIN), np.log(SHAPE_MAX)
        return (np.log(shape) - lo) / (hi - lo)

    def _gains(self, point):
        G = self.ctl.p["G"]
        lo, hi = np.log(SHAPE_MIN), np.log(SHAPE_MAX)
        w, z, c = np.exp(lo + np.asarray(point) * (hi - lo))
        return float(w * w / G), float(2 * z * w / G), float(c * w ** 3 / G)

    def _near(self, good):
        """Random points of the cube that are close enough to one that worked."""
        Q = np.vstack([self.rng.random((1500, 3)),
                       np.clip(np.repeat(good, 60, 0) + self.rng.normal(0, 0.12, (60 * len(good), 3)), 0, 1)])
        d = np.sqrt(((Q[:, None] - good[None]) ** 2).sum(-1)).min(1)
        return Q[d < STEP]

    def _search(self):
        """Generator: yields gains to try, receives the error of that trial (inf: failed)."""
        yield self.start                            # not counted: the estimator learns the ball's pattern
        self.message = "trying gains"
        X, y, ok = [], [], []
        start = self._point(self.start)
        for n in range(TRIALS):
            if n < 2:
                q = start
            elif n < 6:                             # one step in each direction first
                q = np.clip(start + STEP * 0.95 * np.array([(1, 1, 1), (1, -1, -1), (-1, 1, -1), (-1, -1, 1)][n - 2])
                            / math.sqrt(3), 0, 1)
            else:
                Q = self._near(np.array([x for x, o in zip(X, ok) if o]))
                m, s = Surface(X, y)(Q)
                q = Q[np.argmin(m - 1.0 * s)]
            gains = self.start if n < 2 else self._gains(q)
            cost = yield gains
            good = math.isfinite(cost)
            X.append(q)
            ok.append(good)
            y.append(math.log(cost) if good else max([v for v in y] + [math.log(20.0)]) + 0.3)
            if n == 1 and not any(ok):
                return                              # the ball does not even stay with the current gains
            good_X = np.array([x for x, o in zip(X, ok) if o])
            if n >= 5:
                m, _ = Surface(X, y)(good_X)
                self.best = self._gains(good_X[np.argmin(m)])
        Q = self._near(good_X)
        m, s = Surface(X, y)(Q)
        self.best = self._gains(Q[np.argmin(m + 0.5 * s)])
        self.message = "comparing with the old gains"
        old, new = [], []
        for _ in range(FINAL_PAIRS):
            old.append((yield self.start))
            new.append((yield self.best))
        a, b = float(np.mean(old)), float(np.mean(new))
        if math.isfinite(b) and b < a * (1 - FINAL_MARGIN):
            self.accepted = True
            self.gain_pct = 100 * (1 - b / a) if math.isfinite(a) else None

    # ---------- running the trials ----------
    def _apply(self, gains):
        c = self.ctl
        old_ki = c.ki
        c.p["kp"], c.p["kd"], c.p["ki"] = gains
        c.update_gains()
        # keep the tilt the integral holds, so the change of gains does not kick the ball
        if c.ki > 1e-6:
            lim = c.p["int_clip"]
            c.integ = max(-lim, min(lim, c.integ * old_ki / c.ki))

    def _settle(self, now):
        self._apply(self.best)
        self.phase, self.t0, self.near_since = "settle", now, None

    def _finish(self, now, message):
        self._apply(self.best if self.accepted else self.start)
        self.ctl.p.update(self.saved)
        self.done, self.message = True, message

    def cancel(self, now, why="stopped"):
        if not self.done:
            self.accepted = False
            self._finish(now, f"auto-tune {why}, gains unchanged")

    def _result(self, now, cost):
        """One trial is over: ask the search for the next gains."""
        self.trial += 1
        print(f"auto-tune {self.trial:2d}/{self.total}: P {self.gains[0]:.3f} I {self.gains[2]:.3f} D {self.gains[1]:.3f}  "
              + (f"error {cost:.2f} mm" if math.isfinite(cost) else "failed (ball ran away or was lost)"))
        if math.isinf(cost):
            self.fails += 1
            if self.fails >= MAX_FAILS:
                self.cancel(now, "gave up after too many failed trials")
                return
        try:
            self.gains = self.search.send(cost)
        except StopIteration:
            if self.accepted:
                self._finish(now, "auto-tune done: " + (f"{self.gain_pct:.0f}% less error" if self.gain_pct is not None
                                                        else "the old gains lost the ball, the new ones hold it"))
            elif self.trial == self.total:
                self._finish(now, "auto-tune done: the old gains are as good, nothing changed")
            else:
                self._finish(now, "auto-tune stopped: the ball does not stay on the beam with the current gains")
            return
        self._settle(now)

    def step(self, now, pos):
        """pos: measured ball position, None if it was not seen. Returns the setpoint."""
        if self.done:
            return 0.0
        if pos is not None:
            self.last_ball = now
        lost = now - self.last_ball
        if lost > GONE_S:
            self.cancel(now, "stopped: no ball")
            return 0.0

        if self.phase == "settle":
            if pos is None or abs(pos) > 10:
                self.near_since = None
            elif self.near_since is None:
                self.near_since = now
            ready = self.near_since is not None and now - self.near_since > SETTLE_S
            if ready or (now - self.t0 > SETTLE_MAX and lost < 0.2 and abs(pos or 0.0) < 40):
                self._apply(self.gains)
                self.phase, self.t0 = "trial", now
                self.track, self.hold, self.tilt, self.leg = [], [], [], None
                self.swing = [[] for _ in LEGS]
            return 0.0

        t = now - self.t0
        if t >= LEG_S * len(LEGS):
            self._result(now, self._cost())
            return 0.0
        ref = self.ctl.ref[0] if self.ctl.ref is not None else None
        if lost > LOST_S or (pos is not None and ref is not None and abs(pos - ref) > RUNAWAY):
            self._result(now, math.inf)
            return 0.0
        sp = LEGS[int(t / LEG_S)]
        if pos is not None and ref is not None:
            self.track.append(pos - ref)
            if t % LEG_S > LEG_S - HOLD_S:
                self.hold.append(pos - sp)
        self.tilt.append(self.ctl.cmd)
        if t % LEG_S > LEG_S - HOLD_S:
            self.swing[int(t / LEG_S)].append(self.ctl.cmd)
        if sp == LEGS[-1] and self.leg != sp and self.ctl.ref is not None:
            self.ctl.ref = [sp, 0.0]
        self.leg = sp
        return sp

    def _cost(self):
        """mm: error while following + twice the error while holding + what the beam swings while
        holding (deg) + a little for a twitchy beam."""
        if len(self.track) < 40 or len(self.hold) < 15:
            return math.inf
        rms = lambda v: math.sqrt(float(np.mean(np.square(v))))
        return (rms(self.track) + 2.0 * rms(self.hold) + float(np.mean([np.std(s) for s in self.swing]))
                + 2.0 * rms(np.diff(self.tilt)))
