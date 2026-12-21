"""Automatic tuning of the PID gains while the ball is balancing (no camera or serial code here).

Every trial sends the ball through the same setpoint steps with one set of gains and measures how well it
followed. The search does not move kp, kd, ki one by one, because they only work in the right proportion.
It varies the three things they stand for (G = ball acceleration per degree of tilt):
    speed    w      kp = w^2 / G
    damping  z      kd = 2 z w / G
    integral c      ki = c w^3 / G
within limits that leave a safety margin. The last setpoint of a trial is a jump without smoothing, which
shows badly damped gains that the smooth steps would hide.
A change is kept if its trial is better. At the end the winner and the original gains are run alternately a
few more times, and the winner is only used if it is better there too (single trials scatter, the ball does
not roll the same way twice). If the ball runs away in a trial, the best gains so far take over at once and
that trial counts as failed; if the tuning is stopped, the original gains come back.
"""

import math

import numpy as np

LEGS = (30.0, -30.0, 0.0)     # mm, setpoints of one trial (it starts from 0); the last one is a sudden jump
LEG_S = 4.0                   # s per setpoint
HOLD_S = 1.5                  # s at the end of each leg that count as holding still
SETTLE_S, SETTLE_MAX = 1.0, 8.0   # ball near 0 for this long before a trial starts, or give up waiting
RUNAWAY = 60.0                # mm away from the smoothed setpoint: trial failed
LOST_S = 1.0                  # s without the ball in a trial: trial failed
GONE_S = 15.0                 # s without the ball at all: stop tuning
MAX_FAILS = 6                 # failed trials before giving up
FACTORS = (1.25, 1.12)        # change per try, first and second round
MARGIN = 0.03                 # a try must be this much better to be kept
FINAL_PAIRS = 3               # winner against original, alternately
FINAL_MARGIN = 0.05
# Allowed range of (speed 1/s, damping, integral). The camera delay and the beam's reaction time leave no
# margin for more speed, and with less damping a run can look good and still start to swing at the next bump.
SHAPE_MIN = (1.5, 0.5, 0.04)
SHAPE_MAX = (4.5, 1.3, 0.45)


class AutoTuner:
    """Call step() for every picture, before the controller; it returns the setpoint to use.
    When `done` is True the controller has its final gains and `message` says what happened."""

    def __init__(self, ctl, now):
        self.ctl = ctl
        self.saved = {k: ctl.p[k] for k in ("kp", "kd", "ki", "use_lqr", "pattern_learn")}
        ctl.p["use_lqr"] = 0.0
        ctl.p["pattern_learn"] = 0.0        # the level map must not change between trials
        self.start = (ctl.kp, ctl.kd, ctl.ki)
        self.best = self.start
        self.best_cost = math.inf
        self.trial = 0
        self.fails = 0
        self.done = False
        self.accepted = False
        self.message = "auto-tune: measuring the current gains"
        self.search = self._search()
        self.gains = next(self.search)
        self.last_ball = now
        self._settle(now)

    # ---------- which gains to try ----------
    def _shape(self, gains):
        G = self.ctl.p["G"]
        kp, kd, ki = gains
        w = math.sqrt(kp * G)
        return [w, kd * G / (2 * w), ki * G / w ** 3]

    def _gains(self, shape):
        G = self.ctl.p["G"]
        w, z, c = np.clip(shape, SHAPE_MIN, SHAPE_MAX)
        return float(w * w / G), float(2 * z * w / G), float(c * w ** 3 / G)

    def _search(self):
        """Generator: yields gains to try, receives the cost of that trial."""
        for _ in range(2):                          # a second chance: one slip is not a verdict
            self.best_cost = yield self.start
            if math.isfinite(self.best_cost):
                break
        else:
            return
        self.message = "auto-tune: trying other gains"
        for factor in FACTORS:
            for i in range(3):
                for f in (factor, 1 / factor):
                    improved = False
                    while True:
                        shape = self._shape(self.best)
                        shape[i] *= f
                        cand = self._gains(shape)
                        if np.allclose(cand, self.best, rtol=1e-3):      # at a bound
                            break
                        cost = yield cand
                        if cost > self.best_cost * (1 - MARGIN):
                            break
                        self.best, self.best_cost = cand, cost
                        improved = True
                    if improved:
                        break                       # the other direction is where we came from
        if self.best == self.start:
            return
        self.message = "auto-tune: checking the result"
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
        for k in ("use_lqr", "pattern_learn"):
            if k == "pattern_learn" or not self.accepted:
                self.ctl.p[k] = self.saved[k]
        if not self.accepted:                      # the PID values as they were, also when LQR was on
            for k in ("kp", "kd", "ki"):
                self.ctl.p[k] = self.saved[k]
        self.ctl.update_gains()
        self.done, self.message = True, message

    def cancel(self, now, why="stopped"):
        if not self.done:
            self.accepted = False
            self._finish(now, f"auto-tune {why}, gains unchanged")

    def _result(self, now, cost):
        """One trial is over: ask the search for the next gains."""
        self.trial += 1
        print(f"auto-tune {self.trial}: kp {self.gains[0]:.3f} kd {self.gains[1]:.3f} ki {self.gains[2]:.3f}  "
              + (f"error {cost:.2f} mm" if math.isfinite(cost) else "failed (ball ran away or was lost)"))
        if math.isinf(cost):
            self.fails += 1
            if self.fails >= MAX_FAILS:
                self.cancel(now, "gave up: too many failed trials")
                return
        try:
            self.gains = self.search.send(cost)
        except StopIteration:
            if self.accepted:
                pct = f"{self.gain_pct:.0f}% less error" if self.gain_pct is not None else "the old gains failed"
                self._finish(now, "auto-tune done: kp {:.3f} kd {:.3f} ki {:.3f}, ".format(*self.best) + pct)
            elif math.isinf(self.best_cost):
                self._finish(now, "auto-tune stopped: the ball must stay on the beam with the current gains first")
            else:
                self._finish(now, "auto-tune done: nothing clearly better found, gains unchanged")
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
        if sp == LEGS[-1] and self.leg != sp and self.ctl.ref is not None:
            self.ctl.ref = [sp, 0.0]
        self.leg = sp
        return sp

    def _cost(self):
        """mm: error while following + error while holding + a little for a twitchy beam."""
        if len(self.track) < 40 or len(self.hold) < 15:
            return math.inf
        rms = lambda v: math.sqrt(float(np.mean(np.square(v))))
        return rms(self.track) + rms(self.hold) + 2.0 * rms(np.diff(self.tilt))
