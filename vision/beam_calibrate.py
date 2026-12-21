"""Match the stepper angle to the camera angle: motor direction, zero, scale and backlash.

The beam is driven slowly to a few angles (within +-10 deg) and each time the camera angle is averaged.
The result goes to balance_settings.json, which balance.py reads.

    python beam_calibrate.py --port COM6
"""

import argparse
import json
import time

import numpy as np

from beam_link import BALANCE_SETTINGS, Beam, open_camera_and_calib
from common import add_camera_args
from tracker import BALL_PRESETS, BeamTracker, load_settings


class CameraAngle:
    def __init__(self, args):
        self.grabber, self.seq, K, dist = open_camera_and_calib(args)
        s = load_settings()
        self.tracker = BeamTracker(K, dist, args.marker_mm, [0, 1, 2, 3], s.get("ball_hsv", BALL_PRESETS["orange"]), 330)
        self.tracker.use_filter = False

    def frame(self):
        got = self.grabber.read(self.seq)
        frame, t, self.seq = got
        return self.tracker.process(frame, t)

    def angle(self, frames=15):
        vals = []
        tries = 0
        while len(vals) < frames and tries < frames * 4:
            tries += 1
            r = self.frame()
            if r["angle_raw"] is not None and all(m["source"] != "held" for m in r["markers"].values()):
                vals.append(r["angle_raw"])
        if len(vals) < frames // 2:
            return None, None
        return float(np.mean(vals)), float(np.std(vals))

    def warm_up(self, seconds=5.0):
        end = time.time() + seconds
        while time.time() < end:
            self.frame()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_camera_args(ap)
    ap.add_argument("--port", default="COM6")
    ap.add_argument("--marker-mm", type=float, default=20.0)
    ap.add_argument("--range", type=float, default=8.0, help="largest angle moved to (default 8 deg)")
    args = ap.parse_args()

    cam = CameraAngle(args)
    beam = Beam(args.port)
    beam.send("W0")                 # no watchdog while single moves are sent
    beam.send("V20")
    beam.send("A200")
    beam.send("I0")
    beam.send("E")
    print("camera warm-up (keep the beam still) ...")
    cam.warm_up(5.0)

    a0, sd = cam.angle(30)
    if a0 is None:
        # an end-cap marker is not seen (glare at some angles): lift the right end slowly until it is.
        # The real angle is unknown here, so the step counter is first set to -12: the firmware's +-15 deg
        # limit then allows at most 20 deg of travel, and the search stops as soon as both ends are found.
        print("markers not seen at this angle: lifting the right end slowly until they are ...")
        beam.send("Z-12")
        time.sleep(0.1)
        p = -12.0
        while a0 is None and p < 8.0:
            p += 0.5
            beam.target(p)
            beam.wait_still()
            a0, sd = cam.angle(8)
        if a0 is not None:
            a0, sd = cam.angle(30)
    if a0 is None:
        raise SystemExit("The camera does not see the beam markers (glare on an end-cap marker?). Tilt the beam by "
                         "hand until both end caps are found, or change the lighting, and start again.")
    print(f"camera angle now {a0:+.3f} deg (std {sd:.4f})")
    beam.send(f"Z{a0:.4f}")
    time.sleep(0.1)

    # direction
    beam.target(a0 + 3)
    beam.wait_still()
    time.sleep(0.4)
    a1, _ = cam.angle()
    if a1 is None:
        raise SystemExit("markers lost at +3 deg (glare?): change the lighting and start again")
    invert = (a1 - a0) < 0
    print(f"stepper +3 deg -> camera {a1 - a0:+.3f} deg: direction {'inverted' if invert else 'normal'}")
    beam.target(a0)
    beam.wait_still()
    if invert:
        beam.send("I1")
        time.sleep(0.1)
        a0, _ = cam.angle(30)
        beam.send(f"Z{a0:.4f}")

    # sweep up and down
    rng = args.range
    pts = np.linspace(-rng, rng, 9)
    rows = []
    for direction, seq in (("up", pts), ("down", pts[::-1])):
        beam.target(seq[0] - (1.5 if direction == "up" else -1.5))
        beam.wait_still()
        for p in seq:
            beam.target(p)
            st = beam.wait_still()
            time.sleep(0.35)
            a, s = cam.angle()
            if a is None:
                print(f"  {direction:4s} stepper {st['pos']:+7.3f}  camera: markers not seen, skipped")
                continue
            rows.append((direction, st["pos"], a))
            print(f"  {direction:4s} stepper {st['pos']:+7.3f}  camera {a:+7.3f}  diff {a - st['pos']:+.3f}")
    up = {round(p, 2): a for d, p, a in rows if d == "up"}
    dn = {round(p, 2): a for d, p, a in rows if d == "down"}
    both = sorted(set(up) & set(dn))
    allp = np.array([(p, a) for _, p, a in rows])
    slope, offset = np.polyfit(allp[:, 0], allp[:, 1], 1)
    backlash = float(np.mean([dn[k] - up[k] for k in both])) if both else 0.0
    resid = allp[:, 1] - (slope * allp[:, 0] + offset)
    print(f"camera = {slope:.4f} * stepper {offset:+.3f} deg   backlash (down - up) {backlash:+.3f} deg   "
          f"fit residual {resid.std():.3f} deg")
    beam.target(0)
    beam.wait_still()

    data = json.loads(BALANCE_SETTINGS.read_text()) if BALANCE_SETTINGS.exists() else {}
    model = cam.tracker.model_state()
    if model:
        data["beam_model"] = model
    data.update({"invert": bool(invert), "scale": float(slope), "offset_deg": float(offset), "backlash_deg": backlash,
                 "calibrated": time.strftime("%Y-%m-%d %H:%M")})
    BALANCE_SETTINGS.write_text(json.dumps(data, indent=2))
    print(f"saved to {BALANCE_SETTINGS.name}")
    beam.close()
    cam.grabber.stop()


if __name__ == "__main__":
    main()
