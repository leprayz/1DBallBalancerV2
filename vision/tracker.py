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


def marker_center(c):
    """Intersection of the diagonals: the true centre of the square, also under perspective."""
    p1, p2, p3, p4 = c
    d1, d2 = p3 - p1, p4 - p2
    den = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(den) < 1e-9:
        return c.mean(axis=0)
    t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / den
    return p1 + t * d1


class CVFilter:
    """Kalman filter with a constant-velocity model, for one value (angle or ball position).

    meas_std: noise of one raw measurement (what the screen shows as std while nothing moves).
    accel_std: how hard the real value can accelerate; larger = follows faster, smaller = smoother."""

    def __init__(self, meas_std, accel_std):
        self.r = meas_std ** 2
        self.q = accel_std ** 2
        self.x = None
        self.t = None
        self.t_meas = None

    def predict(self, t):
        if self.x is None:
            return
        dt = max(t - self.t, 1e-4)
        F = np.array([[1, dt], [0, 1]])
        G = np.array([[0.5 * dt * dt], [dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + G @ G.T * self.q
        self.t = t

    def update(self, z, t):
        self.t_meas = t
        if self.x is None or self.t is None:
            self.x, self.P, self.t = np.array([z, 0.0]), np.diag([self.r, 1e4]), t
            return
        self.predict(t)
        S = self.P[0, 0] + self.r
        k = self.P[:, 0] / S
        self.x = self.x + k * (z - self.x[0])
        self.P = self.P - np.outer(k, self.P[0, :])

    def reset(self):
        self.x = None
        self.t = None
        self.t_meas = None

    @property
    def value(self):
        return None if self.x is None else float(self.x[0])

    @property
    def rate(self):
        return None if self.x is None else float(self.x[1])


class RollingStd:
    """Standard deviation of the last n values (the noise while nothing moves)."""

    def __init__(self, n=60):
        self.buf = []
        self.n = n

    def add(self, v):
        if v is None:
            return
        self.buf.append(v)
        del self.buf[:-self.n]

    @property
    def std(self):
        return float(np.std(self.buf)) if len(self.buf) >= 10 else None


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
        self.geom = None      # averaged plane normal, plane distances and base direction
        self.geom_alpha = 0.03
        self.angle_filter = CVFilter(0.05, 300.0)      # deg, deg/s^2
        self.ball_filter = CVFilter(0.5, 2000.0)       # mm, mm/s^2 (ball on 15 deg: about 1800 mm/s^2)
        self.angle_noise = RollingStd()
        self.use_filter = True
        self.ball_noise = RollingStd()
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector = cv2.aruco.ArucoDetector(dictionary, detector_params())

    # ---------- markers ----------

    def reset(self):
        """Forget the last positions (no ROI search, nothing held) and the averaged geometry."""
        self.last.clear()
        self.geom = None
        self.angle_filter.reset()
        self.ball_filter.reset()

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
            m = {"corners": c, "center_px": marker_center(c), "source": source,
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
            g = self.update_geometry(markers)
            # Only the two end-cap centres change from frame to frame. Their image positions are put on
            # the (averaged) beam plane; everything else comes from the slowly averaged geometry.
            n = g["n"]
            p_l, p_r = (self.ray(m["center_px"]) * g["d_beam"] / np.dot(n, self.ray(m["center_px"])) for m in (ml, mr))
            b = p_r - p_l
            ang = math.degrees(math.atan2(np.dot(b, g["up"]), np.dot(b, g["x"])))
            return ang, {"p_left": p_l, "p_right": p_r}
        # no calibration: plain angle in the image (only correct if the camera looks straight at the beam)
        bx, by = mr["center_px"] - ml["center_px"]
        sx, sy = br["center_px"] - bl["center_px"]
        ang = math.degrees(math.atan2(-by, bx) - math.atan2(-sy, sx))
        ang = (ang + 180) % 360 - 180
        return ang, None

    def update_geometry(self, markers):
        """The camera and the base don't move, and the beam turns in its own plane, so the plane normal,
        the plane distances and the base direction are constant. They are taken from the noisy
        per-marker poses but averaged over about the last second, which removes most of the jitter."""
        ml, mr, bl, br = (markers[i] for i in (self.id_left, self.id_right, self.id_base_l, self.id_base_r))
        n = unit(sum(m["R"][:, 2] for m in (ml, mr, bl, br)))
        g = self.geom
        if g is not None and np.dot(n, g["n"]) < 0:
            n = -n
        d_beam = np.mean([np.dot(n, m["p"]) for m in (ml, mr)])
        d_base = np.mean([np.dot(n, m["p"]) for m in (bl, br)])
        n_avg = n if g is None else unit(g["n"] + self.geom_alpha * (n - g["n"]))
        if g is not None:
            d_beam = g["d_beam"] + self.geom_alpha * (d_beam - g["d_beam"])
            d_base = g["d_base"] + self.geom_alpha * (d_base - g["d_base"])
        # base direction from the base marker centres on the averaged base plane
        p_bl, p_br = (self.ray(m["center_px"]) * d_base / np.dot(n_avg, self.ray(m["center_px"])) for m in (bl, br))
        x = unit(p_br - p_bl)
        if g is not None:
            x = g["x"] + self.geom_alpha * (x - g["x"])
        x = unit(x - np.dot(x, n_avg) * n_avg)
        up = unit(np.cross(n_avg, x))
        if np.dot(up, bl["R"][:, 1] + br["R"][:, 1]) < 0:    # marker y axis = marker top
            up = -up
        self.geom = {"n": n_avg, "d_beam": d_beam, "d_base": d_base, "x": x, "up": up}
        return self.geom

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
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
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
                mo = cv2.moments(c)          # area centroid: sub-pixel, steadier than the enclosing circle
                if mo["m00"] > 0:
                    cx, cy = mo["m10"] / mo["m00"], mo["m01"] / mo["m00"]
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
        # filter: update only with fresh measurements (a held end-cap marker is not new information)
        beam_fresh = all(markers.get(i, {}).get("source") not in (None, "held") for i in (self.id_left, self.id_right))
        for f, v, noise in ((self.angle_filter, angle, self.angle_noise), (self.ball_filter, pos, self.ball_noise)):
            if f.t_meas is not None and t_capture - f.t_meas > 0.5:   # lost for a while: start again
                f.reset()
            if not self.use_filter:
                f.x, f.t = (None, None) if v is None else (np.array([v, 0.0]), t_capture)
                noise.add(v)
            elif v is not None and beam_fresh:
                f.update(v, t_capture)
                noise.add(v)
            else:
                f.predict(t_capture)
        return {"markers": markers, "angle_raw": raw, "angle_meas": angle, "ball_meas": pos, "ball": ball,
                "angle": self.angle_filter.value if angle is not None else None,
                "angle_rate": self.angle_filter.rate,
                "ball_mm": self.ball_filter.value if pos is not None else None,
                "ball_speed": self.ball_filter.rate,
                "angle_std": self.angle_noise.std, "ball_std": self.ball_noise.std,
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
            if res["angle_std"] is not None:
                put_text(view, f"raw {res['angle_meas']:+6.2f}  std(1 s) {res['angle_std']:.3f} deg",
                         (430, y), 0.5, (0, 255, 0))
        y += 30
        if res["ball_mm"] is not None:
            put_text(view, f"ball {res['ball_mm']:+6.1f} mm from middle", (10, y), 0.8, (255, 0, 255))
            if res["ball_std"] is not None:
                put_text(view, f"raw {res['ball_meas']:+6.1f}  std(1 s) {res['ball_std']:.2f} mm",
                         (430, y), 0.5, (255, 0, 255))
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
    ap.add_argument("--no-filter", action="store_true", help="show the raw measurements, no Kalman filter")
    ap.add_argument("--angle-noise", type=float, default=0.05,
                    help="noise of one raw angle reading in deg (default 0.05): set it to the std shown while "
                         "nothing moves. Larger = smoother, slower")
    ap.add_argument("--ball-noise", type=float, default=0.5,
                    help="noise of one raw ball reading in mm (default 0.5), like --angle-noise")
    ap.add_argument("--angle-accel", type=float, default=300.0,
                    help="largest expected beam acceleration in deg/s^2 (default 300). Larger = follows faster, noisier")
    ap.add_argument("--ball-accel", type=float, default=2000.0,
                    help="largest expected ball acceleration in mm/s^2 (default 2000, the ball can't exceed ~1800 at 15 deg)")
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
    tracker.use_filter = not args.no_filter
    tracker.angle_filter = CVFilter(args.angle_noise, args.angle_accel)
    tracker.ball_filter = CVFilter(args.ball_noise, args.ball_accel)

    log_file = writer = None
    if args.log:
        log_file = open(args.log, "w", newline="")
        writer = csv.writer(log_file)
        writer.writerow(["t_capture_s", "latency_ms", "angle_deg", "angle_raw_deg", "angle_rate_dps",
                         "ball_mm", "ball_raw_mm", "ball_speed_mms"])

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
                def f(v, d):
                    return "" if v is None else f"{v:.{d}f}"
                writer.writerow([f"{t_cap - t0:.4f}", f"{(done - t_cap) * 1000:.1f}",
                                 f(res["angle"], 3), f(res["angle_meas"], 3), f(res["angle_rate"], 2),
                                 f(res["ball_mm"], 2), f(res["ball_meas"], 2), f(res["ball_speed"], 1)])
            sides = [np.linalg.norm(m["corners"][0] - m["corners"][2]) / math.sqrt(2)
                     for m in res["markers"].values()]
            marker_px = float(np.median(sides)) if sides else 0.0
            status = (f"camera {grabber.fps:4.1f} fps  measured {fps:4.1f} fps  "
                      f"latency {latency_ms:4.1f} ms  skipped {skipped}  markers {marker_px:3.0f} px")

            if args.no_display:
                if done - last_print >= 1.0:
                    ang = "  ---  " if res["angle"] is None else f"{res['angle']:+6.2f}"
                    ball = "  ---  " if res["ball_mm"] is None else f"{res['ball_mm']:+6.1f}"
                    if res["angle_std"] is not None:
                        ang += f" (std {res['angle_std']:.3f})"
                    if res["ball_std"] is not None:
                        ball += f" (std {res['ball_std']:.2f})"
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
            elif key == ord("z") and res["angle"] is not None:
                tracker.zero_offset += res["angle"]   # filtered value: a steadier zero
                tracker.angle_filter.reset()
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
