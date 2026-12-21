"""Offline simulation of the balancer, to try controller settings without the hardware.

Models what was measured on the real setup: 25 fps camera, picture 37 ms older than its timestamp,
6 ms processing, an acceleration-limited stepper, backlash, ball position noise, an unknown level error
and an unknown ball gain. Runs the same Controller as balance.py.

    python simulate.py                      default settings, prints error numbers
    python simulate.py --kp 0.2 --kd 0.08   try other gains (same options as balance.py)
"""

import argparse
import math

import numpy as np

from balance import DEFAULTS, Controller


def simulate(p, seconds=30.0, G_true=95.0, level_true=0.6, x0=120.0, noise=0.1, push_at=(15.0,), push_speed=150.0,
             cam_delay=0.037, proc=0.006, fps=25.0, backlash=0.15, seed=1, setpoint=lambda t: 0.0):
    rng = np.random.default_rng(seed)
    ctl = Controller(p, 0.0)
    dt = 0.0005
    x, v = x0, 0.0
    beam, beam_v = 0.0, 0.0           # stepper angle (deg) and speed
    real = 0.0                        # beam angle after the backlash
    target = 0.0
    hist = []                         # (t, x, beam) for the delayed camera
    next_frame = 0.0
    log = []
    t = 0.0
    pushes = list(push_at)
    while t < seconds:
        # stepper: acceleration-limited motion to the target (like the firmware's planner)
        err = target - beam
        vdes = math.copysign(min(p["vmax"], math.sqrt(2 * p["accel"] * abs(err)), abs(err) * 60), err)
        dv = max(-p["accel"] * dt, min(p["accel"] * dt, vdes - beam_v))
        beam_v += dv
        beam += beam_v * dt
        # ball, with the end caps
        real = min(beam + backlash / 2, max(beam - backlash / 2, real))
        a = -G_true * (real - level_true)
        v += a * dt
        x += v * dt
        if abs(x) > 165:
            x = math.copysign(165, x)
            v = -0.3 * v
        if pushes and t >= pushes[0]:
            v += push_speed
            pushes.pop(0)
        hist.append((t, x, real))
        t += dt
        if t >= next_frame + cam_delay + proc:
            # the frame taken at next_frame arrives now
            ti = next_frame
            k = int(ti / dt)
            _, xm, bm = hist[min(k, len(hist) - 1)]
            meas = xm + rng.normal(0, noise)
            t_cap = ti + cam_delay
            cmd = ctl.step(t_cap - p["cam_delay"], t, meas, bm, setpoint(t))
            # backlash: the beam lags the stepper by half the backlash in the direction of motion
            target = cmd
            log.append((t, x, cmd, ctl.mode, setpoint(t)))
            next_frame += 1.0 / fps
    return np.array([(a, b, c, e) for a, b, c, d, e in log]), [d for *_, d, _ in log]


def report(log, pushes=(15.0,)):
    t, x, cmd, sp = log.T
    settle = (t > 8) & (t < pushes[0] if pushes else t > 8)
    err = x - sp
    rms = np.sqrt(np.mean(err[settle] ** 2))
    after = (t > pushes[0]) & (t < pushes[0] + 6) if pushes else t < 0
    peak = np.abs(err[after]).max() if after.any() else float("nan")
    ea, ta = np.abs(err[after]), t[after]
    outside = np.where(ea >= 5)[0]
    rec = ta[outside[-1]] - pushes[0] if len(outside) else 0.0
    return rms, peak, rec


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for k, v in DEFAULTS.items():
        ap.add_argument(f"--{k.replace('_', '-')}", type=float, default=v)
    ap.add_argument("--G-true", type=float, default=95.0)
    args = ap.parse_args()
    p = {k: getattr(args, k) for k in DEFAULTS}
    for G_true in (args.G_true * 0.7, args.G_true, args.G_true * 1.3):
        log, modes = simulate(p, G_true=G_true)
        rms, peak, rec = report(log)
        print(f"ball gain {G_true:5.1f}: hold error rms {rms:5.2f} mm   push 150 mm/s: peak {peak:5.1f} mm, "
              f"back within 5 mm after {rec:4.2f} s   modes {sorted(set(modes))}")


if __name__ == "__main__":
    main()
