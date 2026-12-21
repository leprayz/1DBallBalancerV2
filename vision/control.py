"""Physics model, state estimator and controller for the ball balancer (no camera or serial code here).

Ball on the beam:   x'' = -G * (theta - L(x)) - Fc * sign(x') - d * x'
  G      ball acceleration per degree of tilt (5/7 g sin(theta) for a solid ball rolling on a flat surface,
         less on two rails; fitted from runs)
  L(x)   the beam angle at which the ball stays put (level); learned slowly
  Fc     rolling friction (Coulomb), d viscous friction
Beam: the stepper follows its target with the same acceleration-limited planner as the firmware
(firmware/balancer), mirrored here, so the beam angle is known at every instant, past and future, without
waiting for the camera.
Timing: every camera frame carries the time the picture was taken; the estimate is propagated with the
real beam-angle history between pictures, so late or dropped frames are just longer steps.
"""

import math

import numpy as np

try:
    from scipy.linalg import solve_continuous_are
except ImportError:          # LQR gains then come from pole placement
    solve_continuous_are = None


class StepperModel:
    """Mirror of the firmware's motion planner (1 kHz), in beam degrees."""

    def __init__(self, vmax, accel, pos=0.0):
        self.vmax, self.accel = vmax, accel
        self.pos, self.vel, self.target = pos, 0.0, pos
        self.t = None
        self.hist = []                  # (time, angle) every step, for the estimator

    def set_target(self, t, target):
        self.advance(t)
        self.target = target

    def sync(self, t, pos):
        """The board reported its real position: take it over (keeps the mirror honest)."""
        if self.t is None:
            return
        if t >= self.t:
            self.advance(t)
            ref = self.pos
        else:
            ref = self.angle_at(t)
        if abs(pos - ref) > 0.08:            # the mirror drifted: shift it (and its recent history) by the error
            d = pos - ref
            self.pos += d
            self.target = self.target       # unchanged
            self.hist = [(tt, a + d) for tt, a in self.hist[-200:]]

    @staticmethod
    def _step(pos, vel, target, vmax, accel, dt):
        err = target - pos
        a = abs(err)
        vdes = min(vmax, math.sqrt(2 * accel * a), a * 60.0)
        if a < 0.5 / 26.67:
            vdes = 0.0
        vdes = math.copysign(vdes, err)
        dv = max(-accel * dt, min(accel * dt, vdes - vel))
        vel += dv
        return pos + vel * dt, vel

    def advance(self, t):
        if self.t is None:
            self.t = t
            self.hist.append((t, self.pos))
            return
        while self.t + 0.001 <= t:
            self.pos, self.vel = self._step(self.pos, self.vel, self.target, self.vmax, self.accel, 0.001)
            self.t += 0.001
            self.hist.append((self.t, self.pos))
        del self.hist[:-3000]

    def angle_at(self, t):
        """Beam angle at time t (past: from the history; future: simulated with the current target)."""
        if self.hist and t <= self.hist[-1][0]:
            k = max(0, min(len(self.hist) - 1, int(round((t - self.hist[0][0]) / 0.001))))
            return self.hist[k][1]
        pos, vel, tt = self.pos, self.vel, self.t if self.t is not None else t
        while tt < t:
            pos, vel = self._step(pos, vel, self.target, self.vmax, self.accel, 0.001)
            tt += 0.001
        return pos

    def future(self, t0, horizon, target, step=0.005):
        """Angles from t0 to t0 + horizon if `target` is commanded at t0 (for the controller's prediction)."""
        pos, vel = self.pos, self.vel
        tt = self.t if self.t is not None else t0
        while tt < t0:
            pos, vel = self._step(pos, vel, self.target, self.vmax, self.accel, 0.001)
            tt += 0.001
        out = []
        n = int(round(horizon / step))
        for _ in range(n):
            for _ in range(int(round(step / 0.001))):
                pos, vel = self._step(pos, vel, target, self.vmax, self.accel, 0.001)
            out.append(pos)
        return out


class LevelMap:
    """Beam angle at which the ball stays put, as a function of its position (measured on this setup: about
    0 deg in the middle but about -2 deg 50 mm out on either side). Learned while the ball is held still."""

    def __init__(self, level, values=None, lo=-150.0, hi=150.0, step=25.0):
        self.xs = np.arange(lo, hi + step / 2, step)
        v = np.array(values, float) if values is not None else None
        self.v = v if v is not None and len(v) == len(self.xs) else np.full(len(self.xs), float(level))

    def __call__(self, x):
        return float(np.interp(x, self.xs, self.v))

    def learn(self, x, level, rate):
        before = self(x)
        w = np.clip(1 - np.abs(self.xs - x) / (self.xs[1] - self.xs[0]), 0, 1)
        self.v += rate * w * (level - before)
        return self(x) - before


def friction(v, Fc, d, v0=4.0):
    """Coulomb (smoothed around zero speed) plus viscous friction, as an acceleration in mm/s^2."""
    return -Fc * math.tanh(v / v0) - d * v


class BallEstimator:
    """Extended Kalman filter on [position mm, speed mm/s, level error mm/s^2, imbalance a, b (deg)].

    The ball is not perfectly balanced: its centre of mass is a little off-centre, so as it rolls the beam
    angle at which it would stay still swings by about +-2.6 deg, once per turn of the ball (every ~104 mm
    of travel on the two rails; measured from the runs on this setup). The model includes that as
    level(x) = level map + bias + a*sin(2 pi x / C) + b*cos(2 pi x / C), and the filter learns a and b
    (the size and the phase of the imbalance) while it balances.
    Between pictures the ball is integrated with the beam-angle history from the stepper model (5 ms steps)."""

    N = 5

    def __init__(self, P, lmap=None):
        self.P_ = P
        self.lmap = lmap if lmap is not None else LevelMap(P["level"])
        self.x = None
        self.t = None
        self.bias_hold = 0.0
        self.imb_hold = (P.get("imb_a", 0.0), P.get("imb_b", 0.0))

    def reset(self):
        if self.x is not None:
            self.bias_hold = self.x[2]
            self.imb_hold = (self.x[3], self.x[4])
        self.x = None
        self.t = None

    def k(self):
        return 2 * math.pi / self.P_["ball_period"]

    def level_at(self, pos, x=None):
        x = self.x if x is None else x
        if x is None:
            b, ia, ib = self.bias_hold, self.imb_hold[0], self.imb_hold[1]
        else:
            b, ia, ib = x[2], x[3], x[4]
        k = self.k()
        return self.lmap(pos) + b / self.P_["G"] + ia * math.sin(k * pos) + ib * math.cos(k * pos)

    def accel(self, x, th):
        p = self.P_
        return -p["G"] * (th - self.level_at(x[0], x)) + friction(x[1], p["Fc"], p["damp"])

    def _propagate(self, x, P, t0, t1, angle_at, with_cov=True):
        p = self.P_
        G, k = p["G"], self.k()
        t = t0
        q = np.array([0, 0, p["bias_std"] ** 2, p["imb_std"] ** 2, p["imb_std"] ** 2])
        while t < t1 - 1e-9:
            dt = min(0.005, t1 - t)
            th = angle_at(t + dt / 2)
            a = self.accel(x, th)
            s, co = math.sin(k * x[0]), math.cos(k * x[0])
            x = np.array([x[0] + x[1] * dt + 0.5 * a * dt * dt, x[1] + a * dt, x[2], x[3], x[4]])
            if with_cov:
                # d accel / d state
                dadx = G * k * (x[3] * co - x[4] * s)
                J = np.array([dadx, -p["damp"], 1.0, G * s, G * co])
                F = np.eye(5)
                F[0, 1] = dt
                F[0, :] += 0.5 * dt * dt * J
                F[1, :] += dt * J
                g = np.array([0.5 * dt * dt, dt, 0, 0, 0])
                P = F @ P @ F.T + np.outer(g, g) * p["accel_noise"] ** 2 + np.diag(q * dt)
            t += dt
        return x, P

    def update(self, t_img, pos, angle_at):
        p = self.P_
        if self.x is None:
            self.x = np.array([pos, 0.0, self.bias_hold, self.imb_hold[0], self.imb_hold[1]])
            self.Pm = np.diag([p["meas_std"] ** 2, 300.0 ** 2, 50.0 ** 2, p["imb_init"] ** 2, p["imb_init"] ** 2])
            self.t = t_img
            return
        if t_img <= self.t:
            return
        self.x, self.Pm = self._propagate(self.x, self.Pm, self.t, t_img, angle_at)
        self.t = t_img
        r = p["meas_std"] ** 2
        S = self.Pm[0, 0] + r
        innov = pos - self.x[0]
        if abs(innov) > 6 * math.sqrt(S) + 15:          # outlier (wrong blob): ignore this picture
            return
        kg = self.Pm[:, 0] / S
        self.x = self.x + kg * innov
        self.Pm = self.Pm - np.outer(kg, self.Pm[0, :])
        lim = p["G"] * p["bias_range"]
        self.x[2] = max(-lim, min(lim, self.x[2]))
        m = math.hypot(self.x[3], self.x[4])
        if m > p["imb_max"]:
            self.x[3:5] *= p["imb_max"] / m

    def coast(self, t_img, angle_at):
        """No picture of the ball this time: only propagate."""
        if self.x is None or t_img <= self.t:
            return
        self.x, self.Pm = self._propagate(self.x, self.Pm, self.t, t_img, angle_at)
        self.t = t_img

    def predict(self, t_to, angle_at):
        """State at a later time, using the beam angles the stepper model gives for that time."""
        x, _ = self._propagate(self.x, None, self.t, t_to, angle_at, with_cov=False)
        return x

    @property
    def level(self):
        return self.level_at(self.x[0] if self.x is not None else 0.0)

    def learn_level(self, rate):
        """Ball held still: move what the bias found into the map at this spot (the total stays the same)."""
        moved = self.lmap.learn(self.x[0], self.level_at(self.x[0]), rate)
        self.x[2] -= self.P_["G"] * moved


def lqr_gains(p):
    """State feedback for the ball as a double integrator with the beam angle as input, plus an integral
    state. Weights: position error q_pos mm, speed q_vel mm/s, integral q_int mm*s, beam angle r_ang deg."""
    G = p["G"]
    A = np.array([[0, 1, 0], [0, 0, 0], [1, 0, 0]], float)
    B = np.array([[0], [-G], [0]], float)
    Q = np.diag([1 / p["q_pos"] ** 2, 1 / p["q_vel"] ** 2, 1 / p["q_int"] ** 2])
    R = np.array([[1 / p["r_ang"] ** 2]])
    if solve_continuous_are is None:
        w = 4.0
        return -w * w / G, -1.6 * w / G, -0.3 * w ** 3 / G
    S = solve_continuous_are(A, B, Q, R)
    K = np.linalg.solve(R, B.T @ S).ravel()          # u = -K x
    return -K[0], -K[1], -K[2]                        # angle = kp*e + kd*v + ki*int


class BallPatternFit:
    """Measures whether the ball has a 'favourite' orientation (dent, seam, uneven wall): wherever the ball sits
    still, the beam angle then is the level at that spot. If those levels follow a sine over one turn of the
    ball (ball_period mm of rolling) clearly enough, the fit is used as the level map; otherwise nothing changes."""

    def __init__(self, period):
        self.period = period
        self.pts = []
        self.fit = None          # (L0, a, b, r2, n)
        self.last_n = 0

    def add(self, x, level):
        self.pts.append((x, level))
        del self.pts[:-4000]

    def solve(self, min_span, min_r2, min_amp):
        if len(self.pts) - self.last_n < 25 or len(self.pts) < 100:
            return None
        self.last_n = len(self.pts)
        P = np.array(self.pts)
        if np.ptp(P[:, 0]) < min_span:
            return None
        k = 2 * math.pi / self.period
        A = np.c_[np.ones(len(P)), np.sin(k * P[:, 0]), np.cos(k * P[:, 0])]
        coef = np.linalg.lstsq(A, P[:, 1], rcond=None)[0]
        res = P[:, 1] - A @ coef
        r2 = 1 - np.sum(res ** 2) / max(np.sum((P[:, 1] - P[:, 1].mean()) ** 2), 1e-9)
        amp = math.hypot(coef[1], coef[2])
        if r2 < min_r2 or amp < min_amp:
            return None
        self.fit = (float(coef[0]), float(coef[1]), float(coef[2]), float(r2), len(P))
        return self.fit


class Controller:
    """Decides the beam angle for each picture.

    1. The estimate (taken at the picture's time) is propagated to 'now' with the beam angles the stepper
       actually had, then further over the time the beam needs to react (stepper model with the new command).
    2. LQR state feedback on the predicted state + integral of the error + level.
    3. Friction compensation: the commanded tilt is pushed out of the friction dead band (a ball at rest needs
       a little more tilt to start rolling), in the direction the controller wants the ball to accelerate.
    4. Safety: angle limited around level, ball against an end cap is rolled out with a growing tilt.
    """

    def __init__(self, p, stepper, level_map=None):
        self.p = p
        self.stepper = stepper
        self.lmap = LevelMap(p["level"], level_map)
        self.est = BallEstimator(p, self.lmap)
        self.ref = None                  # shaped setpoint: position, speed
        self.still = 0.0
        self.pattern = BallPatternFit(p["ball_period"])
        self.pattern_on = False
        self.integ = 0.0
        self.cmd = p["level"]
        self.mode = "start"
        self.last_ball = -1e9
        self.last_t = None
        self.pred = None
        self.update_gains()

    def update_gains(self):
        if self.p.get("use_lqr", 1):
            self.kp, self.kd, self.ki = lqr_gains(self.p)
        else:
            self.kp, self.kd, self.ki = self.p["kp"], self.p["kd"], self.p["ki"]

    def pause(self, now):
        self.est.reset()
        self.integ = 0.0
        self.cmd = self.est.level
        self.mode = "paused"
        self.stepper.set_target(now, self.cmd)

    def step(self, t_img, now, pos, setpoint):
        p, est, st = self.p, self.est, self.stepper
        st.advance(now)
        dt = (t_img - self.last_t) if self.last_t else 0.04
        dt = max(0.005, min(0.2, dt))
        self.last_t = t_img
        self.pred = None
        if pos is not None:
            self.last_ball = now
        lvl_known = est.level

        if pos is not None:
            est.update(t_img, pos, st.angle_at)
        elif est.x is not None and now - self.last_ball < 0.4:
            est.coast(t_img, st.angle_at)
        else:
            if est.x is not None:
                est.reset()
                self.integ = 0.0
            self.ref = None
            self._command(now, lvl_known)
            self.mode = "lost"
            return self.cmd
        if est.x is None:
            self._command(now, lvl_known)
            return self.cmd

        # where the ball is now, and where it will be once the beam reacts
        x_now = est.predict(now, st.angle_at)
        H = p["act_delay"]
        xp = x_now.copy()
        # beam during the reaction time: the angle the stepper is heading to (current command)
        fut = st.future(now, H, self.cmd)
        G = p["G"]
        tt = 0.0
        for th in fut:
            a = est.accel(xp, th)
            xp = xp.copy()
            xp[0], xp[1] = xp[0] + xp[1] * 0.005 + 0.5 * a * 2.5e-5, xp[1] + a * 0.005
            tt += 0.005
        # reference: the setpoint is not jumped to but followed along a smooth path (critically damped,
        # time constant ref_tau), whose acceleration is fed forward as beam angle
        if self.ref is None:
            self.ref = [xp[0], 0.0]
        w = 1.0 / max(p["ref_tau"], 0.05)
        r, rd = self.ref
        rdd = w * w * (setpoint - r) - 2 * w * rd
        amax = 0.5 * G * p["limit"]
        rdd = max(-amax, min(amax, rdd))
        rd += rdd * dt
        r += rd * dt
        self.ref = [r, rd]
        r_h = r + rd * H                         # reference at the prediction time
        e = xp[0] - r_h
        e_c = max(-p["err_clip"], min(p["err_clip"], e))
        level = est.level_at(xp[0], xp)
        u = self.kp * e_c + self.kd * (xp[1] - rd) + self.ki * self.integ - rdd / G
        # ball at rest: note where and at what beam angle (that is the level there)
        if pos is not None and abs(est.x[1]) < 8 and abs(rd) < 2:
            self.pattern.add(est.x[0], st.angle_at(t_img))
            if p["pattern_learn"]:
                fit = self.pattern.solve(0.8 * p["ball_period"], p["pattern_r2"], 0.4)
                if fit is not None:
                    L0, a, b = fit[:3]
                    k = 2 * math.pi / p["ball_period"]
                    self.lmap.v = L0 + a * np.sin(k * self.lmap.xs) + b * np.cos(k * self.lmap.xs)
                    est.x[2] = 0.0          # the map now holds the level; the integral starts again
                    self.integ = 0.0
                    self.pattern_on = True
        # learn the level map where the ball is held still
        if pos is not None and abs(xp[1]) < 6 and abs(setpoint - r) < 1 and abs(e) < 4:
            self.still += dt
            if self.still > 0.5 and p["map_rate"] > 0:
                est.learn_level(p["map_rate"])
        else:
            self.still = 0.0
        if abs(u) < p["limit"] - 0.3:                     # anti-windup
            self.integ += (pos - r if pos is not None else e) * dt
            self.integ = max(-p["int_clip"], min(p["int_clip"], self.integ))
        # friction compensation: inverse dead band, stronger while the ball is (almost) at rest
        fc_deg = (p["Fs"] if abs(xp[1]) < 8 else p["Fc"]) / G
        u += fc_deg * math.tanh(u / 0.15)
        u = max(-p["limit"], min(p["limit"], u))
        self.pred = xp[0]
        self._command(now, level + u)
        self.mode = "balance"
        return self.cmd

    def _command(self, now, angle):
        dt = 0.05
        step = self.p["slew"] * dt
        a = max(self.cmd - step, min(self.cmd + step, angle))
        self.cmd = max(-14.5, min(14.5, a))
        self.stepper.set_target(now, self.cmd)


DEFAULTS = {
    # identified from the logged runs on this setup
    "G": 60.0,             # mm/s^2 per degree
    "Fc": 12.0,            # mm/s^2 rolling (Coulomb) friction, about 0.3 deg
    "Fs": 12.0,            # mm/s^2 breakaway friction at rest
    "damp": 0.0,           # 1/s viscous friction
    "level": 0.0,          # deg, beam angle at which the ball stays put (camera frame); learned
    "pattern_learn": 1.0,  # measure a level pattern that repeats with each turn of the ball, use it if clear
    "pattern_r2": 0.6,     # how clear (R^2 of the sine fit) before it is used
    "map_rate": 0.0,       # how fast the level map learns while the ball is held still (off: did not help live)
    "ref_tau": 0.45,       # s, how quickly the reference follows a new setpoint
    "cam_delay": 0.037,    # s from the picture to its timestamp
    "act_delay": 0.12,     # s the beam takes to get most of the way to a new command
    # estimator
    "meas_std": 0.3,       # mm, ball position noise
    "accel_noise": 150.0,  # mm/s^2, unmodelled acceleration
    "bias_std": 6.0,       # mm/s^2 per sqrt(s), how fast the level error may change
    "bias_range": 8.0,     # deg, largest level error
    "ball_period": 104.0,  # mm the ball rolls per turn on the rails (2 pi x effective rolling radius)
    "imb_std": 0.0,        # deg per sqrt(s), how fast the imbalance estimate may change (0: off; the
                           # simulator says it helps, live it made no clear difference, so it is a slider)
    "imb_init": 0.0,       # deg, uncertainty of the imbalance at the start
    "imb_max": 4.0,        # deg, largest imbalance
    "imb_a": 0.0, "imb_b": 0.0,   # last learned imbalance (saved)
    # LQR weights
    "use_lqr": 0.0,        # 1: gains from the LQR weights below; 0: the PID gains kp, kd, ki
    "q_pos": 3.0,          # mm
    "q_vel": 40.0,         # mm/s
    "q_int": 15.0,         # mm*s
    "r_ang": 0.6,          # deg
    # PID gains on the predicted ball state (used when use_lqr is 0). Tuned in simulate.py with the
    # measured model, then live: deg per mm, deg per mm/s, deg per mm*s
    "kp": 0.116, "kd": 0.063, "ki": 0.027,
    # limits
    "limit": 4.5,          # deg around level (more launches the ball off the end)
    "err_clip": 80.0,      # mm
    "int_clip": 60.0,      # mm*s
    "slew": 40.0,          # deg/s of the command
    "vmax": 50.0,          # deg/s stepper
    "accel": 500.0,        # deg/s^2 stepper
}
