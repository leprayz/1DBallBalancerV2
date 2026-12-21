"""Ball balancing: camera tracker + state estimator + controller, driving firmware/balancer over USB.

    python balance.py                    balance at the middle of the beam
    python balance.py --setpoint 50      balance 50 mm right of the middle
    python balance.py --no-display       no window, status line every second (Ctrl+C stops)

Run beam_calibrate.py once first (motor direction, zero, scale, backlash).

How it works, per camera frame (25 fps):
  1. tracker.py measures the beam angle and the ball position (sub-pixel, ~0.06 mm noise).
  2. A Kalman filter estimates ball position, ball speed and the "level error" (the beam angle at which the
     ball would stay still; it absorbs a tilted table, marker misplacement and the stepper zero).
     The ball model is  acceleration = -G * (beam angle) + bias,  G from the settings (mm/s^2 per degree).
  3. The estimate belongs to the moment the picture was taken. The camera delay, the processing time and
     the time the motor needs are bridged by predicting the ball forward with the angle already commanded.
  4. State feedback: beam angle = level + Kp * (position error) + Kd * speed, plus a slow integral.
  5. The angle goes to the stepper with the calibrated scale and offset, plus backlash compensation.

Keys in the window: A / D move the setpoint 10 mm left / right, C centre, S sine-wave setpoint on/off,
P pause (beam holds level), Q / ESC quit.
"""

import argparse
import csv
import json
import math
import os
import time
from pathlib import Path

import cv2
import numpy as np

from beam_link import BALANCE_SETTINGS, Beam, open_camera_and_calib
from common import add_camera_args, put_text
from tracker import BALL_PRESETS, BeamTracker, load_settings

DEFAULTS = {
    "G": 100.0,            # ball acceleration per degree of tilt in the model, mm/s^2/deg. Fitted from runs:
                           # 60-80, but 100 holds better (the controller then reacts a little more gently)
    "damp": 0.0,           # 1/s, rolling resistance in the model (fitted 0.4-0.6; 0 held better)
    "kp": 0.16,            # deg per mm
    "kd": 0.07,            # deg per mm/s
    "ki": 0.02,            # deg per mm*s
    "cam_delay": 0.037,    # s from the picture to the frame's timestamp
    "act_delay": 0.030,    # s the stepper needs to follow (acceleration limited)
    "limit": 6.0,          # deg, largest commanded beam angle around level
    "err_clip": 80.0,      # mm, position error used by the P term is clipped to this
    "vmax": 60.0,          # deg/s stepper top speed
    "accel": 800.0,        # deg/s^2 stepper acceleration
    "slew": 60.0,          # deg/s, fastest change of the commanded angle
    "end_zone": 135.0,     # mm, ball further out than this counts as lying against an end cap
    "recover_tilt": 1.5,   # deg, tilt that rolls the ball out of an end
    "backlash_comp": 1.0,  # fraction of the measured backlash that is compensated
    "bias_std": 8.0,       # mm/s^2 per sqrt(s): how fast the level estimate may change
    "map_rate": 0.0,       # how fast the level map learns (per frame while the ball is held still); off:
                           # on this track it learned bumps and stick-slip and made holding worse
}


class LevelMap:
    """The beam angle at which the ball stays still, as a function of where it is.

    On this beam it is not one number: measured -2.6 deg in the middle but about 0 deg 60 mm out on
    either side, so the track is a shallow valley (rails not quite straight or parallel). The map is learned
    while balancing: whenever the ball is held still somewhere, the level found there is stored."""

    def __init__(self, level0, values=None, lo=-150.0, hi=150.0, step=15.0):
        self.xs = np.arange(lo, hi + step / 2, step)
        self.v = np.full(len(self.xs), float(level0)) if values is None else np.array(values, float)
        if len(self.v) != len(self.xs):
            self.v = np.full(len(self.xs), float(level0))

    def __call__(self, x):
        return float(np.interp(x, self.xs, self.v))

    def learn(self, x, level, rate):
        """Move the map near x toward `level`. Returns how much the map changed at x."""
        before = self(x)
        w = np.clip(1 - np.abs(self.xs - x) / (self.xs[1] - self.xs[0]), 0, 1)   # the two nearest points
        self.v += rate * w * (level - before)
        return self(x) - before


class BallEstimator:
    """Kalman filter, state [position mm, speed mm/s, bias mm/s^2], input = beam angle in degrees.
    Ball model: acceleration = -G * (beam angle - level map at the ball) + bias."""

    def __init__(self, G, level0=0.0, meas_std=0.3, accel_std=300.0, bias_std=8.0, level_range=3.0, lmap=None):
        self.lmap = lmap if lmap is not None else LevelMap(level0)
        self.G = G
        self.damp = 0.0
        self.r = meas_std ** 2
        self.qa = accel_std ** 2
        self.qb = bias_std ** 2
        self.level0 = level0
        self.level_range = level_range
        self.x = None
        self.t = None
        self.last_bias = None

    def reset(self):
        if self.x is not None:
            self.last_bias = self.x[2]
        self.x = None
        self.t = None

    def predict(self, t, angle):
        if self.x is None:
            return
        dt = max(t - self.t, 1e-4)
        d = self.damp
        F = np.array([[1, dt - 0.5 * d * dt * dt, 0.5 * dt * dt], [0, 1 - d * dt, dt], [0, 0, 1]])
        u = np.array([-0.5 * dt * dt, -dt, 0]) * self.G * (angle - self.lmap(self.x[0]))
        self.x = F @ self.x + u
        G = np.array([0.5 * dt * dt, dt, 0])
        Q = np.outer(G, G) * self.qa + np.diag([0, 0, self.qb * dt])
        self.P = F @ self.P @ F.T + Q
        self.t = t

    def update(self, t, pos, angle):
        if self.x is None:
            # start with the ball at rest and the level known so far (or the beam angle now, the first time)
            bias = 0.0 if self.last_bias is None else self.last_bias
            self.x = np.array([pos, 0.0, bias])
            self.P = np.diag([self.r, 400.0 ** 2, 300.0 ** 2])
            self.t = t
            return
        self.predict(t, angle)
        S = self.P[0, 0] + self.r
        k = self.P[:, 0] / S
        self.x = self.x + k * (pos - self.x[0])
        self.P = self.P - np.outer(k, self.P[0, :])
        # the level can only be a few degrees away from what is known: keeps a stuck ball from dragging it off
        lim = self.G * self.level_range
        self.x[2] = min(lim, max(-lim, self.x[2]))

    def ahead(self, horizon, angle):
        """Position and speed after `horizon` seconds with the beam at `angle`."""
        p, v, b = self.x
        a = -self.G * (angle - self.lmap(p)) + b - self.damp * v
        return p + v * horizon + 0.5 * a * horizon * horizon, v + a * horizon

    def level_at(self, x):
        """Beam angle at which the ball at x would not accelerate."""
        return self.lmap(x) + self.x[2] / self.G

    @property
    def level(self):
        return self.level_at(self.x[0])

    def learn_level(self, rate):
        """Ball held still: move what the bias has found into the map (the total stays the same)."""
        x = self.x[0]
        moved = self.lmap.learn(x, self.level_at(x), rate)
        self.x[2] -= self.G * moved


class BeamOutput:
    """Beam angle (camera frame) -> stepper target, with calibration and backlash compensation."""

    def __init__(self, beam, cal, comp):
        self.beam = beam
        self.scale = cal.get("scale", 1.0)
        self.offset = cal.get("offset_deg", 0.0)
        self.half_backlash = 0.5 * cal.get("backlash_deg", 0.0) * comp
        self.dir = 0
        self.last = None
        self.cmd = 0.0

    def set(self, angle):
        base = (angle - self.offset) / self.scale
        if self.last is not None:
            d = base - self.last
            if d > 0.01:
                self.dir = 1
            elif d < -0.01:
                self.dir = -1
        self.last = base
        # moving up the beam ends up lower than commanded and moving down higher (camera saw down - up > 0):
        # aim a little past the target in the direction of motion
        self.cmd = base + self.dir * self.half_backlash / self.scale
        self.beam.target(self.cmd)

    def angle_now(self):
        """Beam angle (camera frame) from the stepper position the board last reported."""
        with self.beam.lock:
            pos = self.beam.pos_deg
        if pos is None:
            return None
        return self.scale * pos - self.dir * self.half_backlash + self.offset


class Controller:
    """Everything between a measurement and the commanded beam angle. Used by main() and by simulate.py."""

    def __init__(self, p, level0=0.0, level_map=None):
        self.p = p
        self.level0 = level0
        self.lmap = LevelMap(level0, level_map)
        self.est = BallEstimator(p["G"], level0, lmap=self.lmap, bias_std=p["bias_std"], level_range=5.0)
        self.est.damp = p["damp"]
        self.last_x = 0.0
        self.integ = 0.0
        self.cmd = level0
        self.pred = None
        self.last_ball = -1e9
        self.last_t = None
        self.mode = "start"
        self.end_since = 0.0

    def known_level(self):
        e = self.est
        if e.x is not None:
            return e.level
        b = e.last_bias / e.G if e.last_bias is not None else 0.0
        return self.lmap(self.last_x) + max(-1.0, min(1.0, b))

    def pause(self):
        if self.est.x is not None:
            self.est.reset()
        self.cmd = self.known_level()
        self.mode = "paused"

    def step(self, t_img, now, pos, beam_angle, setpoint):
        """pos: ball position in mm or None; beam_angle: the beam angle at the picture's time."""
        p, est = self.p, self.est
        dt = (t_img - self.last_t) if self.last_t else 0.04
        self.last_t = t_img
        self.pred = None
        if pos is not None:
            self.last_ball = now
            self.last_x = pos
        if pos is not None and abs(pos) > p["end_zone"]:
            # ball against an end cap: the ball model does not hold there (the cap pushes back), so don't
            # learn from it; tilt gently so it rolls out toward the middle, then balance again
            if est.x is not None:
                est.reset()
                self.integ = 0.0
            if self.mode != "end":
                self.end_since = now
            tilt = min(p["limit"], p["recover_tilt"] * (1 + (now - self.end_since)))   # grows while stuck
            # relative to the level map only: a bias learned while the ball was pinned can be far off
            self.cmd = self._slew(self.lmap(pos) + math.copysign(tilt, pos), dt)
            self.mode = "end"
            return self.cmd
        if beam_angle is not None and (pos is not None or (est.x is not None and now - self.last_ball < 0.3)):
            # with a measurement: update; without one (ball or a marker briefly lost): only predict
            if pos is not None:
                est.update(t_img, pos, beam_angle)
            else:
                est.predict(t_img, beam_angle)
            horizon = (now - t_img) + p["act_delay"]
            x_pred, v_pred = est.ahead(horizon, self.cmd)
            e = x_pred - setpoint
            if abs(self.cmd - est.level) < p["limit"] - 0.5:           # anti-windup
                self.integ += p["ki"] * e * dt
            self.integ = max(-3.0, min(3.0, self.integ))
            e_p = max(-p["err_clip"], min(p["err_clip"], e))
            if pos is not None and abs(est.x[1]) < 15 and abs(pos - setpoint) < 10:
                est.learn_level(p["map_rate"])          # held still here: remember the level at this spot
            new = est.level_at(x_pred) + p["kp"] * e_p + p["kd"] * v_pred + self.integ
            new = max(est.level - p["limit"], min(est.level + p["limit"], new))
            self.cmd = self._slew(new, dt)
            self.pred = x_pred
            self.mode = "balance"
            return self.cmd
        # ball lost for longer: hold the beam at the level known so far
        if est.x is not None:
            est.reset()
            self.integ = 0.0
        self.cmd = self._slew(self.known_level(), dt)
        self.mode = "lost"
        return self.cmd

    def _slew(self, new, dt):
        step = self.p["slew"] * dt
        c = max(self.cmd - step, min(self.cmd + step, new))
        return max(-14.5, min(14.5, c))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_camera_args(ap)
    ap.add_argument("--port", default="COM6")
    ap.add_argument("--marker-mm", type=float, default=20.0)
    ap.add_argument("--setpoint", type=float, default=0.0, help="ball position to hold, mm from the middle")
    ap.add_argument("--sine", type=float, nargs=2, metavar=("AMP_MM", "PERIOD_S"),
                    help="move the setpoint as a sine wave")
    ap.add_argument("--seconds", type=float, help="stop after this long")
    ap.add_argument("--log", help="CSV log of every frame")
    ap.add_argument("--no-display", action="store_true")
    ap.add_argument("--live", metavar="JSON",
                    help="file with parameters (and optionally 'setpoint') that is read again whenever it changes: "
                         "tune while it runs")
    for k, v in DEFAULTS.items():
        ap.add_argument(f"--{k.replace('_', '-')}", type=float, help=f"default {v} (or balance_settings.json)")
    args = ap.parse_args()

    cal = json.loads(BALANCE_SETTINGS.read_text()) if BALANCE_SETTINGS.exists() else {}
    if "scale" not in cal:
        raise SystemExit("Run beam_calibrate.py first.")
    p = {k: cal.get(k, v) for k, v in DEFAULTS.items()}
    for k in DEFAULTS:
        if getattr(args, k) is not None:
            p[k] = getattr(args, k)
    print("parameters:", ", ".join(f"{k} {v:g}" for k, v in p.items()))

    grabber, seq, K, dist = open_camera_and_calib(args)
    s = load_settings()
    trk = BeamTracker(K, dist, args.marker_mm, [0, 1, 2, 3], s.get("ball_hsv", BALL_PRESETS["orange"]), 330)
    trk.use_filter = False
    trk.load_model_state(cal.get("beam_model"))
    beam = Beam(args.port)
    beam.send(f"V{p['vmax']:g}")
    beam.send(f"A{p['accel']:g}")
    beam.send(f"I{1 if cal.get('invert') else 0}")
    beam.send("W300")
    out = BeamOutput(beam, cal, p["backlash_comp"])

    ctl = Controller(p, cal.get("level_deg", 0.0), cal.get("level_map"))
    est = ctl.est
    setpoint = args.setpoint
    sine = args.sine
    paused = False
    integ = 0.0
    cmd = None
    t_start = time.perf_counter()
    writer = None
    if args.log:
        f_log = open(args.log, "w", newline="")
        writer = csv.writer(f_log)
        writer.writerow(["t", "ball_mm", "beam_deg", "est_mm", "est_speed", "level_deg", "setpoint", "cmd_deg",
                         "pred_mm", "latency_ms"])
    print("warming up the tracker (4 s, keep the beam still) ...")
    beam.send("E")
    warm_end = time.perf_counter() + 4.0
    warm_angles = []
    model_frames = 0
    last_ball = 0.0
    last_t = None
    all_errs = []
    last_live, live_mtime = 0.0, None
    last_print = last_draw = time.perf_counter()
    errs = []
    try:
        while True:
            got = grabber.read(seq)
            if got is None:
                print("camera stopped")
                break
            frame, t_cap, seq = got
            ext = out.angle_now() if cmd is not None else None
            res = trk.process(frame, t_cap, ext)
            now = time.perf_counter()
            if args.seconds and now - t_start > args.seconds:
                break
            angle, pos = res["angle_raw"], res["ball_meas"]
            fresh = angle is not None and all(m["source"] != "held" for m in res["markers"].values())
            if fresh and any(m["source"] == "model" for m in res["markers"].values()):
                model_frames += 1

            if now < warm_end:
                if fresh and now > warm_end - 1.0:
                    warm_angles.append(angle)
                continue
            if cmd is None:
                # opening the port resets the board, so its step counter starts at 0 wherever the beam is:
                # tell it the real angle (camera, converted to stepper degrees) and hold there
                if not warm_angles:
                    raise SystemExit("camera does not see all four markers")
                cmd = float(np.median(warm_angles))
                beam.send(f"Z{(cmd - out.offset) / out.scale:.4f}")
                time.sleep(0.02)
                out.set(cmd)
                ctl.cmd = cmd
                print(f"beam at {cmd:+.2f} deg, balancing")

            t_img = t_cap - p["cam_delay"]
            if sine:
                setpoint = args.setpoint + sine[0] * math.sin(2 * math.pi * (now - warm_end) / sine[1])
            # the stepper knows the beam angle exactly and without delay or glare problems; the camera angle
            # is the fallback before the stepper position is known
            beam_angle = ext if ext is not None else (angle if fresh else None)
            have_ball = fresh and pos is not None
            if paused:
                ctl.pause()
            else:
                ctl.step(t_img, now, pos if have_ball else None, beam_angle, setpoint)
            cmd = ctl.cmd
            out.set(cmd)
            pred = ctl.pred
            est = ctl.est
            integ = ctl.integ
            if have_ball and not paused:
                errs.append(pos - setpoint)
                all_errs.append((now, pos - setpoint))

            if writer:
                def fmt(v, d=3):
                    return "" if v is None else f"{v:.{d}f}"
                writer.writerow([f"{t_cap - t_start:.4f}", fmt(pos, 2), fmt(angle), fmt(est.x[0] if est.x is not None else None, 2),
                                 fmt(est.x[1] if est.x is not None else None, 1),
                                 fmt(est.level if est.x is not None else None), f"{setpoint:.1f}", fmt(cmd),
                                 fmt(pred, 2), f"{(now - t_cap) * 1000:.1f}"])

            if args.live and now - last_live >= 0.5:
                last_live = now
                try:
                    mt = os.path.getmtime(args.live)
                    if mt != live_mtime:
                        live_mtime = mt
                        new = json.loads(Path(args.live).read_text())
                        if "setpoint" in new:
                            setpoint = float(new.pop("setpoint"))
                            args.setpoint = setpoint
                        if "sine" in new:
                            sine = new.pop("sine")
                        p.update({k: float(v) for k, v in new.items() if k in DEFAULTS})
                        ctl.est.G = p["G"]
                        ctl.est.damp = p["damp"]
                        ctl.est.qb = p["bias_std"] ** 2
                        print("live:", new, "setpoint", setpoint)
                except (OSError, ValueError) as ex:
                    print("live file:", ex)
            if now - last_print >= 1.0:
                last_print = now
                rms = math.sqrt(np.mean(np.square(errs))) if errs else float("nan")
                lvl = f"{est.level:+.2f}" if est.x is not None else "  -  "
                ball = f"{pos:+6.1f}" if pos is not None else "  --- "
                print(f"ball {ball} mm  setpoint {setpoint:+6.1f}  error rms {rms:5.2f} mm  beam {angle if angle is not None else float('nan'):+6.2f}"
                      f"  level {lvl}  integ {integ:+.2f}  {'PAUSED' if paused else ''}")
                errs = []
            if args.no_display or now - last_draw < 1 / 15:
                continue
            last_draw = now
            view = trk.draw(frame, res)
            if res["markers"].get(0) is not None and res["markers"].get(1) is not None and res.get("frame3d"):
                pass
            put_text(view, f"setpoint {setpoint:+.0f} mm   {'PAUSED' if paused else ''}", (10, 90), 0.7, (0, 255, 255))
            put_text(view, "A/D setpoint  C centre  S sine  P pause  Q quit", (10, view.shape[0] - 15), 0.5)
            cv2.imshow("balance", view)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key == ord("a"):
                setpoint -= 10
            elif key == ord("d"):
                setpoint += 10
            elif key == ord("c"):
                setpoint = 0
                sine = None
            elif key == ord("s"):
                sine = None if sine else (60.0, 6.0)
            elif key == ord("p"):
                paused = not paused
    except KeyboardInterrupt:
        pass
    finally:
        if est.x is not None:
            out.set(est.level)        # leave the beam level and holding
        time.sleep(0.3)
        beam.close()
        model = trk.model_state()
        if model:
            data = json.loads(BALANCE_SETTINGS.read_text())
            data["beam_model"] = model
            lvl = est.level if est.x is not None else (est.last_bias / est.G if est.last_bias is not None else None)
            recent = [e for t, e in all_errs if t > all_errs[-1][0] - 10] if all_errs else []
            # keep the level only from a run that ended with the ball held well (not pinned at an end)
            if lvl is not None and len(recent) > 150 and np.sqrt(np.mean(np.square(recent))) < 5:
                data["level_deg"] = round(float(lvl), 3)
                data["level_map"] = [round(float(v), 3) for v in ctl.lmap.v]
            BALANCE_SETTINGS.write_text(json.dumps(data, indent=2))
        if all_errs:
            e = np.array([v for t, v in all_errs if t > all_errs[0][0] + 5])
            if len(e):
                print(f"after the first 5 s: error rms {np.sqrt(np.mean(e * e)):.2f} mm, mean {e.mean():+.2f} mm, "
                      f"max {np.abs(e).max():.1f} mm   (one end-cap marker modelled in {model_frames} frames)")
        grabber.stop()
        if writer:
            f_log.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
