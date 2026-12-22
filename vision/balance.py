"""Ball balancing: camera tracker + model-based estimator + PID, driving firmware/balancer.

    python balance.py                    dashboard window, balance at the middle
    python balance.py --setpoint 50      start 50 mm right of the middle
    python balance.py --no-display       no window, status line every second (Ctrl+C stops)

Run beam_calibrate.py once first. The model and the controller are in control.py, the window in ui.py.

Dashboard: click on the beam (or drag the setpoint slider) to move the ball; Pause holds the beam level;
Sine / Step demo move the setpoint automatically; the sliders tune the controller live (they are saved
when you quit). Auto-tune finds P, I and D by itself (a few minutes of setpoint steps); touching any
control stops it. Keys: A / D setpoint -/+ 10 mm, C centre, P pause, F full screen on / off, Q / ESC quit.
"""

import argparse
import csv
import json
import math
import os
import time
from pathlib import Path

import numpy as np

from autotune import AutoTuner
from beam_link import BALANCE_SETTINGS, Beam, open_camera_and_calib
from common import add_camera_args
from control import DEFAULTS, Controller, StepperModel
from tracker import BALL_PRESETS, BeamTracker, load_settings

SAVED_PARAMS = ("kp", "kd", "ki", "ref_tau", "limit", "level")
SETTLE = 2.5    # s after a setpoint change until the holding error counts


class Demo:
    def __init__(self, kind, t0):
        self.kind, self.t0 = kind, t0

    def setpoint(self, now):
        t = now - self.t0
        if self.kind == "sine":
            return 70.0 * math.sin(2 * math.pi * t / 8.0)
        seq = (0, 60, 0, -60, 30, -30)
        return seq[int(t / 5.0) % len(seq)]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_camera_args(ap)
    ap.add_argument("--port", default="COM6")
    ap.add_argument("--marker-mm", type=float, default=20.0)
    ap.add_argument("--setpoint", type=float, default=0.0, help="ball position to hold, mm from the middle")
    ap.add_argument("--demo", choices=["sine", "steps"], help="start with a moving setpoint")
    ap.add_argument("--auto-tune", action="store_true", help="tune the PID gains right after the start")
    ap.add_argument("--seconds", type=float, help="stop after this long")
    ap.add_argument("--log", help="CSV log of every frame")
    ap.add_argument("--no-display", action="store_true")
    ap.add_argument("--live", metavar="JSON", help="parameter file re-read whenever it changes (tuning)")
    for k, v in DEFAULTS.items():
        ap.add_argument(f"--{k.replace('_', '-')}", type=float, help=f"default {v}")
    args = ap.parse_args()

    cal = json.loads(BALANCE_SETTINGS.read_text()) if BALANCE_SETTINGS.exists() else {}
    if "scale" not in cal:
        raise SystemExit("Run beam_calibrate.py first.")
    p = dict(DEFAULTS)
    p.update({k: v for k, v in cal.get("params", {}).items() if k in SAVED_PARAMS})
    for k in DEFAULTS:
        if getattr(args, k) is not None:
            p[k] = getattr(args, k)
    p["ref_tau"] = max(p["ref_tau"], 0.3)       # the beam cannot follow a faster setpoint, the ball would overshoot
    scale, offset = cal["scale"], cal["offset_deg"]
    print("parameters:", ", ".join(f"{k} {v:g}" for k, v in p.items()))

    grabber, seq, K, dist = open_camera_and_calib(args)
    s = load_settings()
    trk = BeamTracker(K, dist, args.marker_mm, [0, 1, 2, 3], s.get("ball_hsv", BALL_PRESETS["green"]), 330)
    trk.use_filter = False
    trk.load_model_state(cal.get("beam_model"))
    beam = Beam(args.port)
    beam.send(f"V{p['vmax'] / scale:g}")
    beam.send(f"A{p['accel'] / scale:g}")
    beam.send(f"I{1 if cal.get('invert') else 0}")
    beam.send("W300")
    beam.send("E")

    def to_stepper(a):
        return (a - offset) / scale

    def from_stepper(d):
        return scale * d + offset

    stepper = StepperModel(p["vmax"], p["accel"])
    ctl = None
    setpoint = args.setpoint
    demo = Demo(args.demo, time.perf_counter()) if args.demo else None
    paused = False
    tuner = None
    note = None                      # last message of the auto-tuner
    dash = None
    if not args.no_display:
        from ui import Dashboard
        dash = Dashboard()
    writer = None
    if args.log:
        f_log = open(args.log, "w", newline="")
        writer = csv.writer(f_log)
        writer.writerow(["t", "ball_mm", "beam_deg", "est_mm", "est_speed", "level_deg", "setpoint", "cmd_deg",
                         "pred_mm", "latency_ms", "mode", "pattern_a", "pattern_b", "kp", "kd", "ki"])
    t_start = time.perf_counter()
    warm_end = t_start + 4.0
    warm = []
    errs, held, settled = [], None, 0.0
    fps = 0.0
    last_done = last_print = last_live = t_start
    live_mtime = None
    print("warming up the tracker (4 s, keep the beam still) ...")
    try:
        while True:
            got = grabber.read(seq)
            if got is None:
                print("camera stopped")
                break
            frame, t_cap, seq = got
            t_img = t_cap - p["cam_delay"]
            now0 = time.perf_counter()
            if ctl is not None:
                with beam.lock:
                    rep, rep_t = beam.pos_deg, beam.pos_time
                if rep is not None:
                    stepper.sync(rep_t, from_stepper(rep))
                stepper.advance(now0)
            ext = stepper.angle_at(t_img) if ctl is not None else None
            res = trk.process(frame, t_cap, ext)
            now = time.perf_counter()
            if args.seconds and now - t_start > args.seconds:
                break
            angle, pos = res["angle_raw"], res["ball_meas"]
            fresh = angle is not None and all(m["source"] != "held" for m in res["markers"].values())

            if ctl is None:
                if now < warm_end:
                    if fresh and now > warm_end - 1.0:
                        warm.append(angle)
                    if dash is not None:
                        dash.draw(frame, res, {"mode": "starting", "ball": pos, "rms": None, "cmd": 0,
                                                         "level": p["level"], "fps": 0, "latency": 0,
                                                         "setpoint": setpoint}, p)
                    continue
                if not warm:
                    raise SystemExit("the camera does not see the beam markers")
                a0 = float(np.median(warm))
                # opening the port reset the board: its step counter is 0 wherever the beam is. Tell it the angle.
                beam.send(f"Z{to_stepper(a0):.4f}")
                time.sleep(0.02)
                stepper = StepperModel(p["vmax"], p["accel"], a0)
                stepper.advance(now)
                ctl = Controller(p, stepper)
                ctl.cmd = a0
                print(f"beam at {a0:+.2f} deg, balancing")
                if args.auto_tune:
                    tuner, demo = AutoTuner(ctl, now), None
                continue

            if demo is not None:
                setpoint = demo.setpoint(now)
            if tuner is not None:
                setpoint = tuner.step(now, pos if fresh else None)
                note = tuner.message if tuner.done else f"{tuner.message}, {tuner.trial + 1} of {tuner.total}"
                if tuner.done:
                    print(note)
                    tuner = None
            if paused:
                ctl.pause(now)
            else:
                ctl.step(t_img, now, pos if (fresh and pos is not None) else None, setpoint)
            beam.target(to_stepper(ctl.cmd))
            # error while holding: starts again a moment after the setpoint moved
            if setpoint != held:
                held, errs, settled = setpoint, [], now + SETTLE
            if ctl.mode == "balance" and pos is not None and now > settled:
                errs.append((now, pos - setpoint))
            errs = [e for e in errs if e[0] > now - 10]
            rms = math.sqrt(np.mean([e * e for _, e in errs])) if errs else None
            done = time.perf_counter()
            fps = 0.9 * fps + 0.1 / max(done - last_done, 1e-3)
            last_done = done
            est = ctl.est

            if writer:
                def fmt(v, d=3):
                    return "" if v is None else f"{v:.{d}f}"
                writer.writerow([f"{t_cap - t_start:.4f}", fmt(pos, 2), fmt(angle), fmt(est.x[0] if est.x is not None else None, 2),
                                 fmt(est.x[1] if est.x is not None else None, 1), fmt(est.level), f"{setpoint:.1f}",
                                 fmt(ctl.cmd), fmt(ctl.pred, 2), f"{(done - t_cap) * 1000:.1f}", ctl.mode,
                                 *(fmt(est.x[i] if est.x is not None else None) for i in (3, 4)),
                                 *(f"{g:.4f}" for g in (ctl.kp, ctl.kd, ctl.ki))])

            if args.live and now - last_live > 0.5:
                last_live = now
                try:
                    mt = os.path.getmtime(args.live)
                    if mt != live_mtime:
                        live_mtime = mt
                        new = json.loads(Path(args.live).read_text())
                        if tuner is not None:
                            tuner.cancel(now)
                            tuner, note = None, tuner.message
                        if "setpoint" in new:
                            setpoint = float(new.pop("setpoint"))
                        if "demo" in new:
                            d = new.pop("demo")
                            demo = Demo(d, now) if d else None
                        p.update({k: float(v) for k, v in new.items() if k in DEFAULTS})
                        ctl.update_gains()
                        stepper.vmax, stepper.accel = p["vmax"], p["accel"]
                        beam.send(f"V{p['vmax'] / scale:g}")
                        beam.send(f"A{p['accel'] / scale:g}")
                        print("live:", new, "setpoint", setpoint, "gains", ctl.kp, ctl.kd, ctl.ki)
                except (OSError, ValueError) as ex:
                    print("live file:", ex)

            if now - last_print >= 1.0:
                last_print = now
                ball = f"{pos:+6.1f}" if pos is not None else "  --- "
                hold = f"{rms:5.2f}" if rms is not None else "  ---"
                print(f"{ctl.mode:8s} ball {ball} mm  setpoint {setpoint:+6.1f}  rms(10 s) {hold} mm  "
                      f"beam {ctl.cmd:+6.2f}  level {est.level:+.2f}  {fps:4.1f} fps")

            if dash is None:
                continue
            dash.add(now - t_start, pos, setpoint, ctl.cmd, angle)
            if 0 in res["markers"] and 1 in res["markers"]:
                if trk.beam_len:
                    dash.beam_len = trk.beam_len
                dash.to_mm = lambda px, r=res: trk.ball_position({"center_px": px}, r["markers"], r["frame3d"])
                dash.beam_line = (res["markers"][0]["center_px"], res["markers"][1]["center_px"])
            key, closed = dash.draw(frame, res, {
                "mode": ctl.mode, "ball": pos, "rms": rms, "cmd": ctl.cmd, "level": est.level, "fps": fps,
                "latency": (done - t_img) * 1000, "setpoint": setpoint, "pred": ctl.pred,
                "demo": demo.kind if demo else None, "gains": (ctl.kp, ctl.kd, ctl.ki),
                "tuning": tuner is not None, "note": note}, p)
            if closed or key in (ord("q"), 27):
                break
            events = dash.poll()
            if tuner is not None and (events or key in (ord("a"), ord("d"), ord("c"), ord("p"))):
                tuner.cancel(now)                 # any control stops the tuning
                tuner, note = None, tuner.message
                print(note)
                events = [e for e in events if e != ("button", "tune")]
            for kind, val in events:
                if kind == "setpoint":
                    setpoint, demo = max(-120.0, min(120.0, val)), None
                elif kind == "param":
                    p[val[0]] = val[1]
                    ctl.update_gains()
                elif kind == "button":
                    if val == "quit":
                        key = ord("q")
                    elif val == "pause":
                        paused = not paused
                    elif val == "center":
                        setpoint, demo = 0.0, None
                    elif val in ("sine", "steps"):
                        demo = None if (demo and demo.kind == val) else Demo(val, now)
                    elif val == "tune":
                        paused, demo, tuner = False, None, AutoTuner(ctl, now)
            if key == ord("q"):
                break
            if key == ord("a"):
                setpoint, demo = max(-120.0, setpoint - 10), None
            elif key == ord("d"):
                setpoint, demo = min(120.0, setpoint + 10), None
            elif key == ord("c"):
                setpoint, demo = 0.0, None
            elif key == ord("p"):
                paused = not paused
    except KeyboardInterrupt:
        pass
    finally:
        if tuner is not None:
            tuner.cancel(time.perf_counter())     # do not save gains that were only being tried
        if ctl is not None:
            beam.target(to_stepper(ctl.est.level))
            time.sleep(0.3)
            data = json.loads(BALANCE_SETTINGS.read_text())
            model = trk.model_state()
            if model:
                data["beam_model"] = model
            if errs and len(errs) > 100 and math.sqrt(np.mean([e * e for _, e in errs])) < 5:
                e_ = ctl.est
                if e_.x is not None:
                    p["level"] = round(float(p["level"] + e_.x[2] / p["G"]), 3)   # a good run: keep what it found
            data["params"] = {k: round(float(p[k]), 4) for k in SAVED_PARAMS}
            BALANCE_SETTINGS.write_text(json.dumps(data, indent=2))
        beam.close()
        grabber.stop()
        if writer:
            f_log.close()
        if dash is not None:
            dash.close()


if __name__ == "__main__":
    main()
