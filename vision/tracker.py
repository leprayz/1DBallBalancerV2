"""Live beam tracker: ArUco markers on the beam and the base, beam angle and ball position.

Markers (DICT_4X4_50, 20 mm, printed upright, facing the camera):
  ID 0  left end cap      ID 1  right end cap
  ID 2  base, left        ID 3  base, right

The beam angle is the angle between the line 0->1 and the line 2->3, measured in
3D with the camera calibration, so the camera may look at the beam at an angle.
Positive = right end (ID 1) higher. The ball is found by colour between the end
caps; its position is given in mm from the middle of the beam, positive toward ID 1.

Keys:  Z set current angle as zero   X clear zero   T ball colour tuning
       S save settings               Q / ESC quit
"""

import argparse
import csv
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np

from common import (DEFAULT_CAMERA, HERE, FrameGrabber, add_camera_args, calib_path, choose_mode, list_cameras,
                    load_calibration, open_camera, put_text)

SETTINGS_FILE = HERE / "tracker_settings.json"
LEGACY_CALIB = HERE / "camera_calib.json"   # name used before calibrations were stored per resolution

BALL_PRESETS = {
    # HSV ranges (OpenCV: H 0-179, S and V 0-255)
    "orange": {"h_min": 5, "h_max": 25, "s_min": 120, "s_max": 255, "v_min": 120, "v_max": 255},
    "white": {"h_min": 0, "h_max": 179, "s_min": 0, "s_max": 60, "v_min": 170, "v_max": 255},
}


def marker_object_points(size_mm):
    """Corner order as returned by the ArUco detector: top-left, top-right, bottom-right, bottom-left."""
    h = size_mm / 2.0
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)


def detector_params():
    """Detector settings for small markers (20 mm, often only 15-30 px wide)."""
    p = cv2.aruco.DetectorParameters()
    # more threshold window sizes: finds markers under uneven light and at different sizes
    p.adaptiveThreshWinSizeMin = 3
    p.adaptiveThreshWinSizeMax = 33
    p.adaptiveThreshWinSizeStep = 10
    p.adaptiveThreshConstant = 5
    # accept small markers and markers close to each other or to the image edge
    p.minMarkerPerimeterRate = 0.01
    p.minCornerDistanceRate = 0.02
    p.minDistanceToBorder = 1
    p.polygonalApproxAccuracyRate = 0.05
    # read the bits more carefully
    p.perspectiveRemovePixelPerCell = 8
    p.perspectiveRemoveIgnoredMarginPerCell = 0.25
    p.maxErroneousBitsInBorderRate = 0.5
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p.cornerRefinementWinSize = 3
    return p


def unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-9 else v


class BeamTracker:
    def __init__(self, K, dist, marker_mm, ids, hsv, track_mm, hold_base_s=2.0, hold_beam_s=0.1):
        self.K, self.dist = K, dist
        self.obj = marker_object_points(marker_mm)
        self.marker_mm = marker_mm
        self.id_left, self.id_right, self.id_base_l, self.id_base_r = ids
        self.hsv = dict(hsv)
        self.track_mm = track_mm
        self.zero_offset = 0.0
        self.wanted = set(ids)
        self.hold = {i: hold_base_s for i in ids[2:]}
        self.hold.update({i: hold_beam_s for i in ids[:2]})
        self.last = {}        # id -> (corners, time) of the last real detection
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector = cv2.aruco.ArucoDetector(dictionary, detector_params())

    # ---------- markers ----------

    def reset(self):
        """Forget the last positions (no ROI search, nothing held)."""
        self.last.clear()

    def enhance(self, gray):
        """Local contrast boost (CLAHE) for dark or unevenly lit markers; the light blur keeps noise down."""
        return self.clahe.apply(cv2.GaussianBlur(gray, (3, 3), 0))

    def _find(self, gray):
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return {}
        return {int(i): c.reshape(4, 2).astype(np.float64)
                for c, i in zip(corners, ids.ravel()) if int(i) in self.wanted}

    def _find_in_roi(self, gray, i):
        """Search in a small window around the last position, enlarged if the marker is small,
        and once more with a contrast boost if needed."""
        c = self.last[i][0]
        side = max(np.linalg.norm(c[0] - c[2]), 8)
        x0, y0 = np.int32(c.min(axis=0) - side)
        x1, y1 = np.int32(c.max(axis=0) + side)
        h, w = gray.shape
        x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, w), min(y1, h)
        if x1 - x0 < 8 or y1 - y0 < 8:
            return None
        roi = gray[y0:y1, x0:x1]
        scale = max(1.0, min(4.0, 80.0 / side))     # bring the marker to about 80 px
        if scale > 1:
            roi = cv2.resize(roi, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
        for img in (roi, self.enhance(roi)):
            found = self._find(img)
            if i in found:
                return found[i] / scale + (x0, y0)
        return None

    def detect(self, frame, now=None):
        """Find the wanted markers. Each marker gets a 'source': roi (near its last position), full, contrast or held."""
        now = time.perf_counter() if now is None else now
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        found = {}
        # fast path: when every marker was seen a moment ago, search only small windows around them
        if all(i in self.last and now - self.last[i][1] < 0.2 for i in self.wanted):
            for i in self.wanted:
                c = self._find_in_roi(gray, i)
                if c is not None:
                    found[i] = (c, "roi")
        if len(found) < len(self.wanted):            # whole image
            for i, c in self._find(gray).items():
                found.setdefault(i, (c, "full"))
        if len(found) < len(self.wanted):            # second pass on a contrast-enhanced image
            for i, c in self._find(self.enhance(gray)).items():
                found.setdefault(i, (c, "contrast"))
        for i in self.wanted - set(found):           # third pass around the last known position
            if i in self.last and now - self.last[i][1] < 1.0:
                c = self._find_in_roi(gray, i)
                if c is not None:
                    found[i] = (c, "roi")
        for i, (c, _) in found.items():
            self.last[i] = (c, now)
        for i in self.wanted - set(found):           # brief drop-out: keep the last position
            if i in self.last and now - self.last[i][1] <= self.hold[i]:
                found[i] = (self.last[i][0], "held")

        markers = {}
        for i, (c, source) in found.items():
            m = {"corners": c, "center_px": c.mean(axis=0), "source": source,
                 "age": now - self.last[i][1]}
            if self.K is not None:
                # a small flat marker has two poses that fit almost equally well (mirror ambiguity);
                # keep both and pick below
                n, rvecs, tvecs, errs = cv2.solvePnPGeneric(self.obj, c, self.K, self.dist,
                                                            flags=cv2.SOLVEPNP_IPPE_SQUARE)
                m["poses"] = [(r, t, cv2.Rodrigues(r)[0]) for r, t in zip(rvecs[:n], tvecs[:n])]
            markers[i] = m
        if self.K is not None:
            self.resolve_ambiguity(markers)
        return markers

    @staticmethod
    def resolve_ambiguity(markers):
        """All markers face the camera in parallel planes, so choose for each the pose whose normal
        agrees with the others. The reference normal is the candidate most other markers agree with."""
        cands = [P[2][:, 2] for m in markers.values() for P in m["poses"]]
        if not cands:
            return
        def support(nrm):
            return sum(max(np.dot(nrm, P[2][:, 2]) for P in m["poses"]) for m in markers.values())
        ref = max(cands, key=support)
        for m in markers.values():
            r, t, R = max(m["poses"], key=lambda P: np.dot(ref, P[2][:, 2]))
            m.update(rvec=r, tvec=t, R=R, p=t.ravel())

    def beam_angle(self, markers):
        """Signed beam angle in degrees relative to the base, or None. Also returns the 3D frame used."""
        need = (self.id_left, self.id_right, self.id_base_l, self.id_base_r)
        if not all(i in markers for i in need):
            return None, None
        ml, mr, bl, br = (markers[i] for i in need)
        if all("p" in m for m in (ml, mr, bl, br)):
            # The depth of a single small marker is the noisiest part of its pose. All markers face the
            # camera in parallel planes, so take the common plane normal from all four and put each
            # marker centre where its camera ray meets the plane of its group (beam or base).
            n = unit(sum(m["R"][:, 2] for m in (ml, mr, bl, br)))
            rays = {i: self.ray(markers[i]["center_px"]) for i in need}
            def on_plane(group):
                d = np.mean([np.dot(n, markers[i]["p"]) for i in group])
                return [rays[i] * d / np.dot(n, rays[i]) for i in group]
            p_l, p_r = on_plane((self.id_left, self.id_right))
            p_bl, p_br = on_plane((self.id_base_l, self.id_base_r))
            x = unit(p_br - p_bl)                            # along the base, left -> right
            up = unit(np.cross(n, x))                         # in the marker plane, perpendicular to the base
            if np.dot(up, bl["R"][:, 1] + br["R"][:, 1]) < 0:  # marker y axis = marker top
                up = -up
            b = p_r - p_l
            ang = math.degrees(math.atan2(np.dot(b, up), np.dot(b, x)))
            return ang, {"p_left": p_l, "p_right": p_r}
        # no calibration: plain angle in the image (only correct if the camera looks straight at the beam)
        bx, by = mr["center_px"] - ml["center_px"]
        sx, sy = br["center_px"] - bl["center_px"]
        ang = math.degrees(math.atan2(-by, bx) - math.atan2(-sy, sx))
        ang = (ang + 180) % 360 - 180
        return ang, None

    def ray(self, px):
        """Unit direction of the camera ray through an image point."""
        pt = cv2.undistortPoints(np.asarray(px, np.float64).reshape(1, 1, 2), self.K, self.dist).ravel()
        return unit(np.array([pt[0], pt[1], 1.0]))

    # ---------- ball ----------

    def ball_mask(self, frame, markers):
        """Colour mask, limited to a band around the line between the end-cap markers.
        Only the part of the image around the band is processed. Returns the mask and its (x, y) offset."""
        x0 = y0 = 0
        band = None
        if self.id_left in markers and self.id_right in markers:
            a, b = markers[self.id_left]["center_px"], markers[self.id_right]["center_px"]
            side = np.linalg.norm(markers[self.id_left]["corners"][0] - markers[self.id_left]["corners"][1])
            width = max(3, int(side * 4))   # ball (40 mm) sits above the marker centres: about 4 marker sizes
            h, w = frame.shape[:2]
            x0, y0 = np.int32(np.maximum(np.minimum(a, b) - width, 0))
            x1, y1 = np.int32(np.minimum(np.maximum(a, b) + width, (w, h)))
            frame = frame[y0:y1, x0:x1]
            band = np.zeros(frame.shape[:2], np.uint8)
            cv2.line(band, tuple(np.int32(a - (x0, y0))), tuple(np.int32(b - (x0, y0))), 255, width)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        s = self.hsv
        lo = np.array([s["h_min"], s["s_min"], s["v_min"]], np.uint8)
        hi = np.array([s["h_max"], s["s_max"], s["v_max"]], np.uint8)
        if s["h_min"] <= s["h_max"]:
            mask = cv2.inRange(hsv, lo, hi)
        else:  # hue range wrapping round red
            mask = cv2.inRange(hsv, np.array([0, lo[1], lo[2]], np.uint8), np.array([s["h_max"], hi[1], hi[2]], np.uint8))
            mask |= cv2.inRange(hsv, np.array([s["h_min"], lo[1], lo[2]], np.uint8), np.array([179, hi[1], hi[2]], np.uint8))
        if band is not None:
            mask &= band
            for m in markers.values():  # white marker borders must not count as ball
                cv2.fillConvexPoly(mask, np.int32(m["corners"] - (x0, y0)), 0)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        return mask, (int(x0), int(y0))

    def find_ball(self, frame, markers):
        mask, offset = self.ball_mask(frame, markers)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        for c in contours:
            area = cv2.contourArea(c)
            if area < 30:
                continue
            (cx, cy), r = cv2.minEnclosingCircle(c)
            roundness = area / (math.pi * r * r)
            if roundness < 0.5:
                continue
            if best is None or area > best[0]:
                best = (area, (cx, cy), r)
        if best is None:
            return None, (mask, offset)
        return {"center_px": np.array(best[1]) + offset, "radius_px": best[2]}, (mask, offset)

    def ball_position(self, ball, markers, frame3d):
        """Ball position along the beam in mm from the beam middle (positive toward the right end cap)."""
        a, b = markers[self.id_left], markers[self.id_right]
        if frame3d is not None:
            # closest point between the camera ray through the ball and the 3D line through the end-cap markers
            ray = self.ray(ball["center_px"])
            p0, p1 = frame3d["p_left"], frame3d["p_right"]
            d = unit(p1 - p0)
            w0 = p0                                   # camera at origin
            bb = np.dot(ray, d)
            denom = 1 - bb * bb
            if denom < 1e-9:
                return None
            t_line = (bb * np.dot(ray, w0) - np.dot(d, w0)) / denom
            mid = np.linalg.norm(p1 - p0) / 2
            return t_line - mid
        # no calibration: fraction along the line between the markers, scaled with the nominal track length
        ab = b["center_px"] - a["center_px"]
        f = np.dot(ball["center_px"] - a["center_px"], ab) / np.dot(ab, ab)
        return (f - 0.5) * self.track_mm

    # ---------- one frame ----------

    def process(self, frame, t_capture=None):
        """Everything for one frame. t_capture: time.perf_counter() when the frame arrived."""
        t_capture = time.perf_counter() if t_capture is None else t_capture
        markers = self.detect(frame, t_capture)
        raw, frame3d = self.beam_angle(markers)
        angle = None if raw is None else raw - self.zero_offset
        ball, mask = self.find_ball(frame, markers)
        pos = None
        if ball is not None and self.id_left in markers and self.id_right in markers:
            pos = self.ball_position(ball, markers, frame3d)
        return {"markers": markers, "angle_raw": raw, "angle": angle, "ball": ball, "ball_mm": pos,
                "mask": mask, "frame3d": frame3d, "t_capture": t_capture}

    def draw(self, frame, res):
        view = frame.copy()
        names = {self.id_left: "L", self.id_right: "R", self.id_base_l: "BL", self.id_base_r: "BR"}
        for i, m in res["markers"].items():
            col = (0, 165, 255) if m["source"] == "held" else (0, 255, 0)
            cv2.polylines(view, [np.int32(m["corners"])], True, col, 2, cv2.LINE_AA)
            if "rvec" in m:
                cv2.drawFrameAxes(view, self.K, self.dist, m["rvec"], m["tvec"], self.marker_mm * 0.75, 2)
            put_text(view, f"{i} {names.get(i, '')}", tuple(np.int32(m["corners"][0] + (0, -6))), 0.5, col)
        mk = res["markers"]
        for a, b, col in ((self.id_left, self.id_right, (0, 200, 255)), (self.id_base_l, self.id_base_r, (255, 200, 0))):
            if a in mk and b in mk:
                cv2.line(view, tuple(np.int32(mk[a]["center_px"])), tuple(np.int32(mk[b]["center_px"])), col, 2, cv2.LINE_AA)
        if res["ball"] is not None:
            c, r = res["ball"]["center_px"], res["ball"]["radius_px"]
            cv2.circle(view, tuple(np.int32(c)), int(r), (255, 0, 255), 2, cv2.LINE_AA)

        # detection status per marker, top right
        colors = {"full": (0, 255, 0), "contrast": (0, 255, 0), "roi": (0, 255, 255), "held": (0, 165, 255)}
        x = view.shape[1] - 230
        for k, i in enumerate((self.id_left, self.id_right, self.id_base_l, self.id_base_r)):
            m = mk.get(i)
            if m is None:
                text, col = "missing", (0, 0, 255)
            elif m["source"] == "held":
                text, col = f"held {m['age']:.1f} s", colors["held"]
            else:
                text, col = m["source"], colors[m["source"]]
            put_text(view, f"{i} {names[i]:>2}: {text}", (x, 60 + 22 * k), 0.55, col)

        y = 30
        if res["angle"] is None:
            missing = [str(i) for i in names if i not in mk]
            put_text(view, f"angle: markers missing ({', '.join(missing)})", (10, y), 0.7, (0, 0, 255))
        else:
            mode = "3D" if res["frame3d"] is not None else "2D image (no calibration)"
            zero = f"  (zero {self.zero_offset:+.2f})" if self.zero_offset else ""
            put_text(view, f"angle {res['angle']:+6.2f} deg  [{mode}]{zero}", (10, y), 0.8, (0, 255, 0))
        y += 30
        if res["ball_mm"] is not None:
            put_text(view, f"ball {res['ball_mm']:+6.1f} mm from middle", (10, y), 0.8, (255, 0, 255))
        else:
            put_text(view, "ball: not found", (10, y), 0.7, (0, 0, 255))
        return view


# ---------- settings / tuning UI ----------

def load_settings():
    if SETTINGS_FILE.exists():
        return json.loads(SETTINGS_FILE.read_text())
    return {}


def save_settings(tracker):
    data = {"zero_offset_deg": tracker.zero_offset, "ball_hsv": tracker.hsv}
    SETTINGS_FILE.write_text(json.dumps(data, indent=2))
    print(f"settings saved to {SETTINGS_FILE}")


def open_tuning(tracker):
    cv2.namedWindow("ball tuning", cv2.WINDOW_NORMAL)
    for key, maxval in (("h_min", 179), ("h_max", 179), ("s_min", 255), ("s_max", 255), ("v_min", 255), ("v_max", 255)):
        cv2.createTrackbar(key, "ball tuning", int(tracker.hsv[key]), maxval, lambda v: None)


def window_open(name):
    """False once the user has closed the window with its X button."""
    try:
        return cv2.getWindowProperty(name, cv2.WND_PROP_VISIBLE) >= 1
    except cv2.error:
        return False


def read_tuning(tracker):
    """Read the sliders. Returns False if the window is gone."""
    try:
        values = {key: cv2.getTrackbarPos(key, "ball tuning") for key in tracker.hsv}
    except cv2.error:
        return False
    tracker.hsv.update(values)
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_camera_args(ap)
    ap.add_argument("--calib", help="calibration file (default camera_calib_<W>x<H>.json for the camera's resolution)")
    ap.add_argument("--no-calib", action="store_true", help="run without calibration (2D image angle only)")
    ap.add_argument("--marker-mm", type=float, default=20.0, help="printed marker size, black square edge (default 20)")
    ap.add_argument("--ids", type=int, nargs=4, default=[0, 1, 2, 3], metavar=("LEFT", "RIGHT", "BASE_L", "BASE_R"))
    ap.add_argument("--ball", choices=sorted(BALL_PRESETS), default="orange", help="ball colour preset")
    ap.add_argument("--track-mm", type=float, default=330.0, help="track length, only used without calibration")
    ap.add_argument("--hold-base", type=float, default=2.0,
                    help="seconds a base marker keeps its last position when it is not seen (default 2)")
    ap.add_argument("--hold-beam", type=float, default=0.1,
                    help="seconds an end-cap marker keeps its last position when it is not seen (default 0.1)")
    ap.add_argument("--log", help="write capture time, latency, angle and ball position to this CSV file")
    ap.add_argument("--display-fps", type=float, default=15,
                    help="how often the window is redrawn (default 15). Drawing costs time; "
                         "measuring always runs at the camera's full rate")
    ap.add_argument("--no-display", action="store_true",
                    help="no window at all (lowest delay); prints a status line every second, Ctrl+C quits")
    args = ap.parse_args()
    if args.list_cameras:
        list_cameras(args.backend)
        return

    width, height, fps = choose_mode(args)
    cap = open_camera(args.camera, width, height, fps, args.format, args.exposure, args.camera_settings,
                      args.backend)
    grabber = FrameGrabber(cap)
    first = grabber.read()
    if first is None:
        raise SystemExit("Camera stopped delivering frames.")
    frame, _, seq = first
    size = (frame.shape[1], frame.shape[0])

    K = dist = None
    if not args.no_calib:
        path = Path(args.calib) if args.calib else calib_path(size)
        if not path.exists() and not args.calib and LEGACY_CALIB.exists() and load_calibration(LEGACY_CALIB)[2] == size:
            path = LEGACY_CALIB
        if not path.exists():
            grabber.stop()
            cmd = "python calibrate.py"
            if args.camera != DEFAULT_CAMERA:
                cmd += f" --camera {args.camera}"
            if args.backend != "auto":
                cmd += f" --backend {args.backend}"
            if args.resolution:
                cmd += f" --resolution {args.resolution}"
            raise SystemExit(f"No calibration for {size[0]}x{size[1]} ({path.name}). Every resolution needs its own "
                             f"calibration. Run:\n    {cmd}\nor start the tracker with --no-calib.")
        K, dist, calib_size = load_calibration(path)
        if tuple(calib_size) != size:
            grabber.stop()
            raise SystemExit(f"Camera delivers {size[0]}x{size[1]} but {path.name} was made at "
                             f"{calib_size[0]}x{calib_size[1]}. Calibrate at this resolution.")
        print(f"calibration: {path.name}")

    settings = load_settings()
    hsv = settings.get("ball_hsv", BALL_PRESETS[args.ball])
    if "ball_hsv" in settings:
        print("ball colour from tracker_settings.json (delete it to use the --ball preset)")
    tracker = BeamTracker(K, dist, args.marker_mm, args.ids, hsv, args.track_mm, args.hold_base, args.hold_beam)
    tracker.zero_offset = settings.get("zero_offset_deg", 0.0)

    log_file = writer = None
    if args.log:
        log_file = open(args.log, "w", newline="")
        writer = csv.writer(log_file)
        writer.writerow(["t_capture_s", "latency_ms", "angle_deg", "ball_mm"])

    print(__doc__)
    if args.no_display:
        print("Running without a window. Ctrl+C quits.")
    tuning = False
    t0 = time.perf_counter()
    fps = latency_ms = 0.0
    last_done = last_draw = last_print = t0
    skipped = 0
    try:
        while True:
            got = grabber.read(seq)
            if got is None:
                print("Camera stopped delivering frames.")
                break
            frame, t_cap, new_seq = got
            skipped += new_seq - seq - 1       # frames that arrived while we were busy, never processed
            seq = new_seq
            if tuning and not (window_open("ball tuning") and read_tuning(tracker)):
                tuning = False  # closed with the X button; the values set so far are kept

            res = tracker.process(frame, t_cap)
            done = time.perf_counter()
            # latency = from the frame arriving from the camera driver until the result is ready
            latency_ms = 0.9 * latency_ms + 0.1 * (done - t_cap) * 1000
            fps = 0.9 * fps + 0.1 / max(done - last_done, 1e-6)
            last_done = done
            if writer:
                writer.writerow([f"{t_cap - t0:.4f}", f"{(done - t_cap) * 1000:.1f}",
                                 "" if res["angle"] is None else f"{res['angle']:.3f}",
                                 "" if res["ball_mm"] is None else f"{res['ball_mm']:.1f}"])
            sides = [np.linalg.norm(m["corners"][0] - m["corners"][2]) / math.sqrt(2)
                     for m in res["markers"].values()]
            marker_px = float(np.median(sides)) if sides else 0.0
            status = (f"camera {grabber.fps:4.1f} fps  measured {fps:4.1f} fps  "
                      f"latency {latency_ms:4.1f} ms  skipped {skipped}  markers {marker_px:3.0f} px")

            if args.no_display:
                if done - last_print >= 1.0:
                    ang = "  ---  " if res["angle"] is None else f"{res['angle']:+6.2f}"
                    ball = "  ---  " if res["ball_mm"] is None else f"{res['ball_mm']:+6.1f}"
                    warn = "  (markers below 20 px!)" if 0 < marker_px < 20 else ""
                    print(f"angle {ang} deg  ball {ball} mm  |  {status}{warn}")
                    last_print = done
                continue
            if done - last_draw < 1.0 / args.display_fps:
                continue
            last_draw = done

            view = tracker.draw(frame, res)
            put_text(view, status, (10, view.shape[0] - 40), 0.55)
            if 0 < marker_px < 20:
                put_text(view, "markers below 20 px: move the camera closer or use a higher --resolution",
                         (10, view.shape[0] - 65), 0.55, (0, 0, 255))
            put_text(view, "Z zero  X clear  T tune ball  S save  Q quit", (10, view.shape[0] - 15), 0.5)
            cv2.imshow("tracker", view)
            if tuning:
                mask, (mx, my) = res["mask"]
                full = np.zeros(frame.shape[:2], np.uint8)
                full[my:my + mask.shape[0], mx:mx + mask.shape[1]] = mask
                cv2.imshow("ball tuning", full)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27) or not window_open("tracker"):
                break
            elif key == ord("z") and res["angle_raw"] is not None:
                tracker.zero_offset = res["angle_raw"]
                print(f"zero set: {tracker.zero_offset:+.3f} deg (S to keep it)")
            elif key == ord("x"):
                tracker.zero_offset = 0.0
            elif key == ord("s"):
                save_settings(tracker)
            elif key == ord("t"):
                tuning = not tuning
                if tuning:
                    open_tuning(tracker)
                elif window_open("ball tuning"):
                    cv2.destroyWindow("ball tuning")
    except KeyboardInterrupt:
        pass

    if log_file:
        log_file.close()
    grabber.stop()
    if not args.no_display:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
