"""Offline simulation of the balancer, to try controller settings without the hardware.

The "real" system here has what was measured on the setup: ball gain, rolling and breakaway friction, a
level that is off, the stepper's acceleration-limited motion, a picture 37 ms older than its timestamp,
10 ms processing, 20-25 fps with jitter, dropped frames and position noise. It runs control.Controller,
the same code as balance.py.

    python simulate.py                    defaults, prints the numbers
    python simulate.py --q-pos 3 --r-ang 1.5
    python simulate.py --auto-tune        runs the dashboard's auto-tune on the simulated ball
"""

import argparse
import math

import numpy as np

from autotune import AutoTuner
from control import DEFAULTS, Controller, StepperModel


def simulate(p, seconds=40.0, G_true=60.0, level_true=0.7, Fc=17.0, Fs=30.0, x0=110.0, noise=0.15,
             fps=22.0, drop=0.05, cam_delay=0.037, proc=0.010, seed=1, imb=2.6, period=104.0, phase=0.7, steps=((14, 0), (22, 50), (30, -50), (36, 0)),
             push=(18.0, 120.0), tune=False):
    """tune: run the auto-tuner instead of the setpoint steps; returns the tuner."""
    rng = np.random.default_rng(seed)
    real = StepperModel(p["vmax"], p["accel"], 0.0)     # the real beam
    mirror = StepperModel(p["vmax"], p["accel"], 0.0)   # the controller's copy
    ctl = Controller(dict(p), mirror)
    x, v = x0, 0.0
    dt = 0.001
    t = 0.0
    real.advance(0.0)
    mirror.advance(0.0)
    frames = []
    nxt = 0.0
    log = []
    setpoint = 0.0
    pushed = False
    tuner = None
    while t < seconds:
        real.target = mirror.target
        real.advance(t)
        th = real.pos
        a_drive = -G_true * (th - level_true - imb * math.sin(2 * math.pi * x / period + phase))
        if abs(v) < 0.5 and abs(a_drive) < Fs:          # stuck
            v = 0.0
        else:
            v += (a_drive - Fc * math.copysign(1, v if abs(v) > 0.5 else a_drive)) * dt
            x += v * dt
        if abs(x) > 160:
            x, v = math.copysign(160, x), -0.2 * v
        if push and not pushed and t >= push[0]:
            v += push[1]
            pushed = True
        # camera: picture at nxt, delivered cam_delay + proc later (+ jitter), some dropped
        if t >= nxt:
            if rng.random() > drop:
                frames.append((nxt, x + rng.normal(0, noise), nxt + cam_delay + proc + abs(rng.normal(0, 0.004))))
            nxt += 1.0 / fps * (1 + rng.normal(0, 0.08))
        while frames and frames[0][2] <= t:
            t_img, meas, _ = frames.pop(0)
            for ts, sp in steps:
                if t >= ts:
                    setpoint = sp
            if tune and t > 3.0:
                if tuner is None:
                    tuner = AutoTuner(ctl, t)
                setpoint = tuner.step(t, meas)
                if tuner.done:
                    tuner.seconds, tuner.params = t, ctl.p
                    return tuner
            ctl.step(t_img, t, meas, setpoint)
            log.append((t, x, setpoint, ctl.cmd))
        t += dt
    return tuner if tune else np.array(log)


def score(log, steps=((14, 0), (22, 50), (30, -50), (36, 0)), push=18.0):
    t, x, sp, cmd = log.T
    e = x - sp
    hold = (t > 9) & (t < push)
    rms = math.sqrt(np.mean(e[hold] ** 2))
    after = (t > push) & (t < steps[1][0])
    peak = np.abs(e[after]).max()
    st = []
    for (t0, s), (t1, _) in zip(steps[1:], list(steps[2:]) + [(t[-1], 0)]):
        sel = (t > t0) & (t < t1)
        out = np.where(np.abs(e[sel]) > 5)[0]
        st.append(t[sel][out[-1]] - t0 if len(out) else 0.0)
    return rms, peak, st


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for k, v in DEFAULTS.items():
        ap.add_argument(f"--{k.replace('_', '-')}", type=float, default=v)
    ap.add_argument("--auto-tune", action="store_true")
    args = ap.parse_args()
    p = {k: getattr(args, k) for k in DEFAULTS}
    if args.auto_tune:
        tuner = simulate(p, seconds=1200, imb=0.7, push=None, tune=True)
        print(f"{tuner.message} ({tuner.trial} trials, {tuner.seconds / 60:.1f} min)")
        return
    for G_true, Fs in ((45, 30), (60, 30), (75, 30), (60, 50)):
        log = simulate(p, G_true=G_true, Fs=Fs)
        rms, peak, st = score(log)
        print(f"ball gain {G_true}, breakaway {Fs}: hold rms {rms:5.2f} mm, push 120 mm/s peak {peak:5.1f} mm, "
              f"setpoint steps settle (within 5 mm) in {', '.join(f'{s:.1f}' for s in st)} s")


if __name__ == "__main__":
    main()
