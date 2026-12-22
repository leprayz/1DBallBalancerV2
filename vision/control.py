"""Physics model, state estimator and controller for the ball balancer (no camera or serial code here).

Ball on the beam:   x'' = -G * (theta - L(x)) - Fc * sign(x') - d * x'
  G      ball acceleration per degree of tilt (3/5 g sin(theta) for a hollow ball rolling on a flat surface,
         less on two rails; fitted from runs)
  L(x)   the beam angle at which the ball stays put (level). No ball is perfectly even, so L changes a little
         as it turns; the estimator finds that out by itself while balancing
  Fc     rolling friction (Coulomb), d viscous friction
Beam: the stepper follows its target with the same acceleration-limited planner as the firmware
(firmware/balancer), mirrored here, so the beam angle is known at every instant, past and future, without
waiting for the camera.
End caps: the ball cannot roll past them, and while it leans on one its motion says nothing about the level.
Timing: every camera frame carries the time the picture was taken; the estimate is propagated with the
real beam-angle history between pictures, so late or dropped frames are just longer steps.
"""

import math

import numpy as np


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


def friction(v, Fc, d, v0=4.0):
    """Coulomb (smoothed around zero speed) plus viscous friction, as an acceleration in mm/s^2."""
    return -Fc * math.tanh(v / v0) - d * v


PUSHED = 3          # pictures in a row that do not fit: the ball was pushed
CAP_ZONE = 15.0     # mm before the end of the track where the ball may touch the end cap


class BallEstimator:
    """Extended Kalman filter on [position mm, speed mm/s, level error mm/s^2, ball pattern a, b (deg)].

    A ball is never perfectly even (seam, dent, centre of mass), so the beam angle at which it stays still
    changes as it turns, and repeats after one turn (about every 100 mm of travel on the two rails):
    level(x) = level + error + a*sin(2 pi x / C) + b*cos(2 pi x / C). The filter learns the error, a and b
    from the way the ball moves, starting from "no pattern" whenever the ball was put back on the beam.
    Between pictures the ball is integrated with the beam-angle history from the stepper model (5 ms steps)."""

    def __init__(self, P):
        self.P_ = P
        self.x = None
        self.t = None
        self.bias_hold = 0.0
        self.rejected = []               # pictures in a row that did not fit the estimate: (time, position)

    def reset(self):
        if self.x is not None:
            self.bias_hold = self.x[2]
        self.x = None
        self.t = None
        self.rejected = []

    def k(self):
        return 2 * math.pi / self.P_["ball_period"]

    def level_at(self, pos, x=None):
        x = self.x if x is None else x
        if x is None:
            return self.P_["level"] + self.bias_hold / self.P_["G"]
        k = self.k()
        return self.P_["level"] + x[2] / self.P_["G"] + x[3] * math.sin(k * pos) + x[4] * math.cos(k * pos)

    def accel(self, x, th):
        p = self.P_
        return -p["G"] * (th - self.level_at(x[0], x)) + friction(x[1], p["Fc"], p["damp"])

    def stop_at_caps(self, x):
        """The end caps hold the ball: no position beyond them, no speed into them."""
        end = self.P_["track_end"]
        if abs(x[0]) > end:
            x[0] = math.copysign(end, x[0])
            if x[0] * x[1] > 0:
                x[1] = 0.0
        return x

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
            self.stop_at_caps(x)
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
            self.x = np.array([pos, 0.0, self.bias_hold, 0.0, 0.0])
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
        if abs(innov) > 6 * math.sqrt(S) + 15:
            self._reject(t_img, pos)
            return
        self.rejected = []
        kg = self.Pm[:, 0] / S
        if abs(pos) > p["track_end"] - CAP_ZONE:        # leaning on an end cap: learn nothing about the level
            kg[2:] = 0.0
        self.x = self.x + kg * innov
        A = np.eye(5)
        A[:, 0] -= kg
        self.Pm = A @ self.Pm @ A.T + np.outer(kg, kg) * r
        lim = p["G"] * p["bias_range"]
        self.x[2] = max(-lim, min(lim, self.x[2]))
        m = math.hypot(self.x[3], self.x[4])
        if m > p["imb_max"]:
            self.x[3:5] *= p["imb_max"] / m

    def _reject(self, t_img, pos):
        """The ball is far from where it should be. Once that is a wrong blob, but several pictures in a row
        mean that somebody pushed it: go on from there, with the level and pattern learned so far."""
        self.rejected.append((t_img, pos))
        if len(self.rejected) < PUSHED:
            return
        (t0, p0), (t1, p1) = self.rejected[-2:]
        v = max(-1000.0, min(1000.0, (p1 - p0) / max(t1 - t0, 0.01)))
        self.x[:2] = pos, v
        self.stop_at_caps(self.x)
        self.Pm[:2, :] = self.Pm[:, :2] = 0.0
        self.Pm[0, 0], self.Pm[1, 1] = self.P_["meas_std"] ** 2, 300.0 ** 2
        self.rejected = []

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


NEW_PATH = 75.0     # mm between ball and path: it was pushed, plan a new path from where it is
NEAR_END = 100.0    # mm from the middle: a ball lost out here is probably at the end cap
FETCH_S = 4.0       # s the beam tilts to get it back before it goes level


class Controller:
    """Decides the beam angle for each picture.

    1. The estimate (taken at the picture's time) is propagated to 'now' with the beam angles the stepper
       actually had, then further over the time the beam needs to react (stepper model with the new command).
    2. PID on that predicted state (the speed is the D part) + level. The setpoint is followed along a smooth
       path whose acceleration is fed forward.
    3. Friction compensation: the commanded tilt is pushed out of the friction dead band (a ball at rest needs
       a little more tilt to start rolling), in the direction the controller wants the ball to accelerate.
    4. The angle is limited around level and changes at a limited rate.
    After a push the path to the setpoint starts again from the ball. If the ball is lost near an end, the
    beam tilts for a while so that it rolls back into view.
    """

    def __init__(self, p, stepper):
        self.p = p
        self.stepper = stepper
        self.est = BallEstimator(p)
        self.ref = None                  # shaped setpoint: position, speed
        self.integ = 0.0
        self.cmd = p["level"]
        self.mode = "start"
        self.last_ball = -1e9
        self.at_cap = None               # since when the ball has been at an end cap
        self.seen = []                   # last two pictures with the ball: (time, position)
        self.last_t = None
        self.pred = None
        self.update_gains()

    def update_gains(self):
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
            self.seen = [*self.seen[-1:], (t_img, pos)]
        lvl_known = est.level

        if pos is not None:
            est.update(t_img, pos, st.angle_at)
        elif est.x is not None and now - self.last_ball < 0.4:
            est.coast(t_img, st.angle_at)
        else:
            if est.x is not None:
                est.reset()
                self.integ = 0.0
            self.ref = self.at_cap = None
            back = 0.0
            if len(self.seen) == 2 and now - self.last_ball < FETCH_S:
                (t0, p0), (t1, p1) = self.seen
                gone = p1 + (p1 - p0) / max(t1 - t0, 0.01) * 0.15     # where it was heading
                if abs(gone) > NEAR_END:
                    back = math.copysign(p["limit"] + self._more_tilt(now - self.last_ball), gone)
            self._command(now, lvl_known + back)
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
        for th in fut:
            a = est.accel(xp, th)
            xp = xp.copy()
            xp[0], xp[1] = xp[0] + xp[1] * 0.005 + 0.5 * a * 2.5e-5, xp[1] + a * 0.005
            est.stop_at_caps(xp)
        # reference: the setpoint is not jumped to but followed along a smooth path (critically damped,
        # time constant ref_tau), whose acceleration is fed forward as beam angle
        if self.ref is None or abs(xp[0] - self.ref[0]) > NEW_PATH:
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
        if abs(u) < p["limit"] - 0.3:                     # anti-windup
            self.integ += (pos - r if pos is not None else e) * dt
            self.integ = max(-p["int_clip"], min(p["int_clip"], self.integ))
        # friction compensation: inverse dead band, stronger while the ball is (almost) at rest
        fc_deg = (p["Fs"] if abs(xp[1]) < 8 else p["Fc"]) / G
        u += fc_deg * math.tanh(u / 0.6)
        u = max(-p["limit"], min(p["limit"], u))
        if abs(xp[0]) < p["track_end"] - CAP_ZONE:
            self.at_cap = None
        else:
            self.at_cap = now if self.at_cap is None else self.at_cap
            u += math.copysign(self._more_tilt(now - self.at_cap), xp[0])
        self.pred = xp[0]
        self._command(now, level + u)
        self.mode = "balance"
        return self.cmd

    @staticmethod
    def _more_tilt(seconds):
        """Extra tilt (deg) for a ball that stays at an end cap although the beam tilts the other way."""
        return max(0.0, min(5.0, 3.0 * (seconds - 0.5)))

    def _command(self, now, angle):
        dt = 0.05
        step = self.p["slew"] * dt
        a = max(self.cmd - step, min(self.cmd + step, angle))
        self.cmd = max(-14.5, min(14.5, a))
        self.stepper.set_target(now, self.cmd)


DEFAULTS = {
    # identified from the logged runs on this setup
    "G": 92.0,             # mm/s^2 per degree (hollow ball: 3/5 g, a bit less because it sits between the rails)
    "Fc": 15.0,            # mm/s^2 rolling (Coulomb) friction, about 0.15 deg
    "Fs": 15.0,            # mm/s^2 breakaway friction at rest
    "damp": 0.0,           # 1/s viscous friction
    "level": 0.0,          # deg, beam angle at which the ball stays put (camera frame); learned
    "ref_tau": 0.45,       # s, how quickly the reference follows a new setpoint
    "cam_delay": 0.05,     # s from the picture to its timestamp
    "act_delay": 0.12,     # s the beam takes to get most of the way to a new command
    # estimator
    "meas_std": 0.6,       # mm, ball position noise (0.1 at rest, 0.3 and more while it rolls)
    "accel_noise": 200.0,  # mm/s^2, unmodelled acceleration
    "bias_std": 6.0,       # mm/s^2 per sqrt(s), how fast the level error may change
    "bias_range": 5.0,     # deg, largest level error
    "ball_period": 100.0,  # mm the ball rolls per turn on the rails (2 pi x effective rolling radius)
    "imb_init": 1.5,       # deg, how large the ball's level pattern may be (uncertainty when it is put on)
    "imb_std": 0.02,       # deg per sqrt(s), how fast it may change
    "imb_max": 4.0,        # deg, largest imbalance
    # PID gains on the predicted ball state. Tuned in simulate.py with the
    # measured model, then live: deg per mm, deg per mm/s, deg per mm*s
    "kp": 0.174, "kd": 0.057, "ki": 0.042,
    # limits
    "track_end": 160.0,    # mm from the middle where the ball touches an end cap
    "limit": 4.5,          # deg around level (more launches the ball off the end)
    "err_clip": 80.0,      # mm
    "int_clip": 60.0,      # mm*s
    "slew": 40.0,          # deg/s of the command
    "vmax": 50.0,          # deg/s stepper
    "accel": 500.0,        # deg/s^2 stepper
}
