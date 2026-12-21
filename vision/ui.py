"""Dashboard window for balance.py: camera view with overlays, live plots, stats, buttons and sliders.
Everything is drawn with OpenCV into one 1280x720 image; the mouse works on all of it."""

import collections
import math
import time

import cv2
import numpy as np

W, H = 1280, 720
BG = (24, 24, 28)
PANEL = (36, 37, 43)
GRID = (58, 60, 68)
TEXT = (225, 225, 230)
DIM = (140, 142, 150)
ACCENT = (255, 170, 60)       # setpoint (BGR: blue-ish orange)
BALL = (90, 220, 120)
BEAM = (60, 180, 255)
CMD = (200, 120, 255)
WARN = (60, 80, 255)


def text(img, s, org, scale=0.5, color=TEXT, thick=1):
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


class Slider:
    def __init__(self, name, key, lo, hi, fmt="{:.2f}", log=False):
        self.name, self.key, self.lo, self.hi, self.fmt, self.log = name, key, lo, hi, fmt, log
        self.rect = None

    def frac(self, v):
        if self.log:
            return (math.log(v) - math.log(self.lo)) / (math.log(self.hi) - math.log(self.lo))
        return (v - self.lo) / (self.hi - self.lo)

    def value(self, f):
        f = min(1.0, max(0.0, f))
        if self.log:
            return math.exp(math.log(self.lo) + f * (math.log(self.hi) - math.log(self.lo)))
        return self.lo + f * (self.hi - self.lo)


class Dashboard:
    def __init__(self, name="Ball balancer"):
        self.name = name
        cv2.namedWindow(name, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(name, self._mouse)
        self.hist = collections.deque(maxlen=600)     # (t, ball, setpoint, cmd, beam)
        self.buttons = {}
        self.events = []
        self.drag = None
        self.sliders = [
            Slider("P  (deg per mm)", "kp", 0.03, 0.6, "{:.3f}", log=True),
            Slider("D  (deg per mm/s)", "kd", 0.01, 0.25, "{:.3f}", log=True),
            Slider("I  (deg per mm*s)", "ki", 0.0, 0.25, "{:.3f}"),
            Slider("setpoint smoothing", "ref_tau", 0.1, 1.5, "{:.2f} s"),
            Slider("max tilt", "limit", 2.0, 10.0, "{:.1f} deg"),
            Slider("unbalance learning", "imb_std", 0.0, 1.0, "{:.2f}"),
        ]
        self.sp_slider = Slider("setpoint", "setpoint", -120.0, 120.0, "{:+.0f} mm")
        self.beam_line = None                         # image points of the left and right end, for clicks
        self.beam_len = 400.0
        self.cam_rect = (16, 16, 640, 480)

    # ---------- input ----------
    def _mouse(self, ev, x, y, flags, _):
        if ev == cv2.EVENT_LBUTTONDOWN:
            for key, (x0, y0, x1, y1) in self.buttons.items():
                if x0 <= x <= x1 and y0 <= y <= y1:
                    self.events.append(("button", key))
                    return
            for s in self.sliders + [self.sp_slider]:
                if s.rect and s.rect[0] - 6 <= x <= s.rect[2] + 6 and s.rect[1] - 10 <= y <= s.rect[3] + 10:
                    self.drag = s
                    self._slide(s, x)
                    return
            cx, cy, cw, ch = self.cam_rect
            if cx <= x < cx + cw and cy <= y < cy + ch and self.beam_line is not None:
                a, b = self.beam_line
                p = np.array([x - cx, y - cy], float)
                f = np.dot(p - a, b - a) / max(np.dot(b - a, b - a), 1e-6)
                self.events.append(("setpoint", (f - 0.5) * self.beam_len))
        elif ev == cv2.EVENT_MOUSEMOVE and self.drag is not None and flags & cv2.EVENT_FLAG_LBUTTON:
            self._slide(self.drag, x)
        elif ev == cv2.EVENT_LBUTTONUP:
            self.drag = None

    def _slide(self, s, x):
        x0, _, x1, _ = s.rect
        self.events.append(("param", (s.key, s.value((x - x0) / (x1 - x0)))))

    def poll(self):
        ev, self.events = self.events, []
        return ev

    # ---------- drawing ----------
    def add(self, t, ball, setpoint, cmd, beam):
        self.hist.append((t, ball, setpoint, cmd, beam))

    def _button(self, img, key, label, x, y, w, h=34, active=False, color=None):
        col = color or ((70, 110, 70) if active else (60, 62, 72))
        cv2.rectangle(img, (x, y), (x + w, y + h), col, -1, cv2.LINE_AA)
        cv2.rectangle(img, (x, y), (x + w, y + h), GRID, 1, cv2.LINE_AA)
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        text(img, label, (x + (w - tw) // 2, y + (h + th) // 2), 0.5, TEXT)
        self.buttons[key] = (x, y, x + w, y + h)

    def _slider(self, img, s, v, x, y, w):
        s.rect = (x, y, x + w, y + 4)
        text(img, s.name, (x, y - 8), 0.42, DIM)
        val = s.fmt.format(v)
        (tw, _), _ = cv2.getTextSize(val, cv2.FONT_HERSHEY_SIMPLEX, 0.42, 1)
        text(img, val, (x + w - tw, y - 8), 0.42, TEXT)
        cv2.rectangle(img, (x, y), (x + w, y + 4), GRID, -1)
        f = min(1, max(0, s.frac(v)))
        cv2.rectangle(img, (x, y), (x + int(f * w), y + 4), ACCENT, -1)
        cv2.circle(img, (x + int(f * w), y + 2), 7, TEXT, -1, cv2.LINE_AA)

    def _plot(self, img, rect, series, lo, hi, title, unit, span=12.0, legend=()):
        x0, y0, w, h = rect
        cv2.rectangle(img, (x0, y0), (x0 + w, y0 + h), PANEL, -1)
        text(img, title, (x0 + 10, y0 + 20), 0.5, TEXT)
        lx = x0 + 300
        for name, color in legend:
            cv2.line(img, (lx, y0 + 15), (lx + 18, y0 + 15), color, 3, cv2.LINE_AA)
            text(img, name, (lx + 24, y0 + 20), 0.42, DIM)
            lx += 34 + 8 * len(name)
        if not self.hist:
            return
        t_end = self.hist[-1][0]
        for v in np.linspace(lo, hi, 5):
            yy = int(y0 + h - 12 - (v - lo) / (hi - lo) * (h - 40))
            cv2.line(img, (x0 + 46, yy), (x0 + w - 8, yy), GRID, 1)
            text(img, f"{v:+.0f}", (x0 + 6, yy + 4), 0.38, DIM)
        text(img, unit, (x0 + w - 60, y0 + 20), 0.4, DIM)
        for idx, color, thick in series:
            pts = []
            for row in self.hist:
                t, v = row[0], row[idx]
                if v is None or t < t_end - span:
                    if pts:
                        cv2.polylines(img, [np.int32(pts)], False, color, thick, cv2.LINE_AA)
                        pts = []
                    continue
                xx = x0 + 46 + (t - (t_end - span)) / span * (w - 54)
                yy = y0 + h - 12 - (min(hi, max(lo, v)) - lo) / (hi - lo) * (h - 40)
                pts.append((xx, yy))
            if len(pts) > 1:
                cv2.polylines(img, [np.int32(pts)], False, color, thick, cv2.LINE_AA)

    def draw(self, view, st, params):
        """view: camera image with the tracker's overlay; st: dict of numbers to show."""
        img = np.full((H, W, 3), BG, np.uint8)
        self.buttons = {}
        cx, cy, cw, ch = self.cam_rect
        v = view
        if v.shape[1] != cw or v.shape[0] != ch:
            v = cv2.resize(v, (cw, ch))
        img[cy:cy + ch, cx:cx + cw] = v
        cv2.rectangle(img, (cx - 1, cy - 1), (cx + cw, cy + ch), GRID, 1)

        # setpoint and prediction on the beam in the camera view
        if self.beam_line is not None:
            a, b = self.beam_line
            def at(mm):
                f = mm / self.beam_len + 0.5
                return tuple(np.int32(a + f * (b - a) + (cx, cy)))
            sp = at(st["setpoint"])
            cv2.drawMarker(img, (sp[0], sp[1] - 34), ACCENT, cv2.MARKER_TRIANGLE_DOWN, 18, 2, cv2.LINE_AA)
            text(img, "setpoint", (sp[0] - 30, sp[1] - 46), 0.45, ACCENT)
            if st.get("pred") is not None:
                pp = at(st["pred"])
                cv2.circle(img, (pp[0], pp[1] - 22), 5, BALL, 1, cv2.LINE_AA)
        text(img, "click on the beam to move the setpoint", (cx + 8, cy + ch - 10), 0.45, (230, 230, 230))

        # header stats
        x = 676
        state = st["mode"]
        col = {"balance": BALL, "end": ACCENT, "lost": WARN, "paused": DIM}.get(state, DIM)
        cv2.rectangle(img, (x, 16), (W - 16, 92), PANEL, -1)
        text(img, "BALANCING" if state == "balance" else state.upper(), (x + 14, 50), 0.9, col, 2)
        text(img, f"ball {st['ball']:+6.1f} mm" if st["ball"] is not None else "ball  ---", (x + 14, 78), 0.55, TEXT)
        text(img, f"error rms (10 s) {st['rms']:.2f} mm", (x + 200, 50), 0.55, TEXT)
        text(img, f"beam {st['cmd']:+5.2f} deg   level {st['level']:+5.2f} deg", (x + 200, 78), 0.5, DIM)
        text(img, f"{st['fps']:4.1f} fps   {st['latency']:3.0f} ms", (W - 150, 50), 0.5, DIM)

        self._plot(img, (x, 104, W - 16 - x, 200), [(2, ACCENT, 1), (1, BALL, 2)], -150, 150,
                   "ball position", "mm", legend=(("ball", BALL), ("setpoint", ACCENT)))
        self._plot(img, (x, 314, W - 16 - x, 180), [(3, CMD, 1), (4, BEAM, 1)], -8, 8,
                   "beam angle", "deg", legend=(("commanded", CMD), ("camera", BEAM)))

        # setpoint slider and buttons under the camera
        self._slider(img, self.sp_slider, st["setpoint"], 30, 540, 612)
        bx, by = 16, 570
        self._button(img, "pause", "Pause" if state != "paused" else "Start", bx, by, 70, active=state != "paused")
        self._button(img, "center", "Centre", bx + 78, by, 74)
        self._button(img, "sine", "Sine demo", bx + 160, by, 98, active=st.get("demo") == "sine")
        self._button(img, "steps", "Step demo", bx + 266, by, 98, active=st.get("demo") == "steps")
        self._button(img, "learn", "Learn ball", bx + 372, by, 98, active=st.get("demo") == "learn")
        self._button(img, "tune", "Stop tuning" if st.get("tuning") else "Auto-tune", bx + 478, by, 104,
                     active=bool(st.get("tuning")))
        self._button(img, "quit", "Quit", bx + 590, by, 50, color=(50, 50, 110))
        text(img, "keys: A/D setpoint  C centre  P pause  Q quit", (bx, by + 60), 0.45, DIM)
        pat = st.get("pattern")
        if pat:
            text(img, f"ball pattern measured: +-{math.hypot(pat[1], pat[2]):.2f} deg per turn (R2 {pat[3]:.2f}), "
                      "compensated", (bx, by + 90), 0.45, BALL)
        else:
            text(img, "ball pattern: not measured (press Learn ball)", (bx, by + 90), 0.45, DIM)

        if st.get("note"):
            text(img, st["note"], (bx, by + 120), 0.45, ACCENT if st.get("tuning") else BALL)

        # tuning sliders
        cv2.rectangle(img, (x, 506), (W - 16, H - 16), PANEL, -1)
        text(img, "PID controller", (x + 14, 530), 0.5, TEXT)
        k = st.get("gains")
        if k:
            text(img, f"kp {k[0]:.3f}  kd {k[1]:.3f}  ki {k[2]:.4f}", (x + 330, 530), 0.42, DIM)
        for j, s in enumerate(self.sliders):
            col_x = x + 14 + (j % 2) * 300
            row_y = 568 + (j // 2) * 50
            self._slider(img, s, params[s.key], col_x, row_y, 270)

        cv2.imshow(self.name, img)
        key = cv2.waitKey(1) & 0xFF
        try:
            closed = cv2.getWindowProperty(self.name, cv2.WND_PROP_VISIBLE) < 1
        except cv2.error:
            closed = True
        return key, closed
