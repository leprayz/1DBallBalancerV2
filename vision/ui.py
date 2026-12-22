"""Full-screen dashboard for balance.py: camera view, live plots, buttons and sliders.
Everything is drawn with OpenCV into one image of the screen's own resolution, so it stays sharp; all sizes
below are for a 1920x1080 screen and are scaled to the real one. The mouse works on all of it.
The window lives in its own thread, so drawing never delays the controller."""

import collections
import ctypes
import math
import sys
import threading

import cv2
import numpy as np

BG = (24, 24, 28)
PANEL = (36, 37, 43)
GRID = (58, 60, 68)
TEXT = (225, 225, 230)
DIM = (150, 152, 160)
ACCENT = (255, 170, 60)       # setpoint (BGR)
BALL = (90, 220, 120)
BEAM = (60, 180, 255)
CMD = (200, 120, 255)
WARN = (60, 80, 255)
FONT = cv2.FONT_HERSHEY_SIMPLEX


def screen_size():
    if sys.platform == "win32":
        try:
            ctypes.windll.shcore.SetProcessDpiAwareness(2)    # real pixels, also with display scaling
        except (AttributeError, OSError):
            ctypes.windll.user32.SetProcessDPIAware()
        w, h = ctypes.windll.user32.GetSystemMetrics(0), ctypes.windll.user32.GetSystemMetrics(1)
        if w > 0 and h > 0:
            return w, h
    return 1920, 1080


class Slider:
    def __init__(self, name, key, lo, hi, fmt="{:.2f}", log=False):
        self.name, self.key, self.lo, self.hi, self.fmt, self.log = name, key, lo, hi, fmt, log
        self.rect = None

    def frac(self, v):
        if self.log:
            v = max(v, self.lo)
            f = (math.log(v) - math.log(self.lo)) / (math.log(self.hi) - math.log(self.lo))
        else:
            f = (v - self.lo) / (self.hi - self.lo)
        return min(1.0, max(0.0, f))

    def value(self, f):
        f = min(1.0, max(0.0, f))
        if self.log:
            return math.exp(math.log(self.lo) + f * (math.log(self.hi) - math.log(self.lo)))
        return self.lo + f * (self.hi - self.lo)


class Dashboard:
    def __init__(self, name="Ball balancer", size=None):
        self.name = name
        self.w, self.h = size or screen_size()
        self.s = min(self.w / 1920, self.h / 1080)
        self.hist = collections.deque(maxlen=600)     # (t, ball, setpoint, cmd, beam)
        self.buttons = {}
        self.events = []
        self.drag = None
        self.sliders = [
            Slider("P", "kp", 0.03, 0.6, "{:.3f}", log=True),
            Slider("I", "ki", 0.0, 0.25, "{:.3f}"),
            Slider("D", "kd", 0.01, 0.25, "{:.3f}", log=True),
            Slider("setpoint smoothing", "ref_tau", 0.3, 1.5, "{:.2f} s"),
            Slider("max tilt", "limit", 2.0, 10.0, "{:.1f} deg"),
        ]
        self.sp_slider = Slider("setpoint", "setpoint", -120.0, 120.0, "{:+.0f} mm")
        self.beam_line = None                         # image points of the left and right end, for clicks
        self.beam_len = 400.0
        self.to_mm = None                             # image point -> position along the beam in mm
        self.cam_rect = None                          # where the camera picture is: x, y, w, h
        self.cam_scale = 1.0
        self.full = False
        self.image = None                             # the last picture shown
        self.latest = None                            # what to show next, set by draw()
        self.keys = []
        self.closed = self.stop = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def toggle_full(self):
        self.full = not self.full
        cv2.setWindowProperty(self.name, cv2.WND_PROP_FULLSCREEN,
                              cv2.WINDOW_FULLSCREEN if self.full else cv2.WINDOW_NORMAL)
        if not self.full:
            cv2.resizeWindow(self.name, self.w * 2 // 3, self.h * 2 // 3)

    # ---------- input ----------
    def _mouse(self, ev, x, y, flags, _):
        if ev == cv2.EVENT_LBUTTONDOWN:
            for key, (x0, y0, x1, y1) in self.buttons.items():
                if x0 <= x <= x1 and y0 <= y <= y1:
                    self.events.append(("button", key))
                    return
            m = self.px(16)
            for s in self.sliders + [self.sp_slider]:
                if s.rect and s.rect[0] - m <= x <= s.rect[2] + m and s.rect[1] - m <= y <= s.rect[3] + m:
                    self.drag = s
                    self._slide(s, x)
                    return
            if self.cam_rect is None or self.beam_line is None:
                return
            cx, cy, cw, ch = self.cam_rect
            if cx <= x < cx + cw and cy <= y < cy + ch:
                mm = self.to_mm(np.array([x - cx, y - cy], float) / self.cam_scale)
                if mm is not None:
                    self.events.append(("setpoint", mm))
        elif ev == cv2.EVENT_MOUSEMOVE and self.drag is not None and flags & cv2.EVENT_FLAG_LBUTTON:
            self._slide(self.drag, x)
        elif ev == cv2.EVENT_LBUTTONUP:
            self.drag = None

    def _slide(self, s, x):
        x0, _, x1, _ = s.rect
        v = s.value((x - x0) / (x1 - x0))
        self.events.append(("setpoint", v) if s is self.sp_slider else ("param", (s.key, v)))

    def poll(self):
        ev, self.events = self.events, []
        return ev

    # ---------- drawing ----------
    def add(self, t, ball, setpoint, cmd, beam):
        self.hist.append((t, ball, setpoint, cmd, beam))

    def px(self, v):
        return int(round(v * self.s))

    def _text(self, img, s, x, y, scale=0.7, color=TEXT, thick=1, right=False):
        scale, thick = scale * self.s, max(1, self.px(thick))
        if right:
            x -= cv2.getTextSize(s, FONT, scale, thick)[0][0]
        cv2.putText(img, s, (int(x), int(y)), FONT, scale, color, thick, cv2.LINE_AA)

    def _button(self, img, key, label, x, y, w, h, active=False, color=None):
        cv2.rectangle(img, (x, y), (x + w, y + h), color or ((70, 110, 70) if active else (60, 62, 72)), -1)
        scale = 0.7 * self.s
        (tw, th), _ = cv2.getTextSize(label, FONT, scale, 1)
        cv2.putText(img, label, (x + (w - tw) // 2, y + (h + th) // 2), FONT, scale, TEXT, 1, cv2.LINE_AA)
        self.buttons[key] = (x, y, x + w, y + h)

    def _slider(self, img, s, v, x, y, w):
        t = max(2, self.px(5))
        s.rect = (x, y, x + w, y + t)
        self._text(img, s.name, x, y - self.px(16), 0.6, DIM)
        self._text(img, s.fmt.format(v), x + w, y - self.px(16), 0.6, TEXT, right=True)
        cv2.rectangle(img, (x, y), (x + w, y + t), GRID, -1)
        f = int(s.frac(v) * w)
        cv2.rectangle(img, (x, y), (x + f, y + t), ACCENT, -1)
        cv2.circle(img, (x + f, y + t // 2), self.px(10), TEXT, -1, cv2.LINE_AA)

    def _plot(self, img, x0, y0, w, h, lo, hi, title, series, span=15.0):
        cv2.rectangle(img, (x0, y0), (x0 + w, y0 + h), PANEL, -1)
        p = self.px
        self._text(img, title, x0 + p(18), y0 + p(32), 0.65)
        lx = x0 + w - p(18)
        for _, color, name in reversed(series):
            (tw, _), _ = cv2.getTextSize(name, FONT, 0.55 * self.s, 1)
            self._text(img, name, lx - tw, y0 + p(32), 0.55, DIM)
            cv2.line(img, (lx - tw - p(34), y0 + p(26)), (lx - tw - p(10), y0 + p(26)), color, max(2, p(3)))
            lx -= tw + p(60)
        left, right, top, bot = x0 + p(70), x0 + w - p(18), y0 + p(58), y0 + h - p(20)
        for v in np.linspace(lo, hi, 5):
            yy = int(bot - (v - lo) / (hi - lo) * (bot - top))
            cv2.line(img, (left, yy), (right, yy), GRID, 1)
            self._text(img, f"{v:+.0f}", left - p(10), yy + p(6), 0.5, DIM, right=True)
        if not self.hist:
            return
        t_end = self.hist[-1][0]
        rows = [r for r in list(self.hist) if r[0] >= t_end - span]
        for idx, color, _ in series:
            pts = []
            for row in rows + [(t_end, None, None, None, None)]:
                v = row[idx]
                if v is None:
                    if len(pts) > 1:
                        cv2.polylines(img, [np.int32(pts)], False, color, max(1, p(2)), cv2.LINE_AA)
                    pts = []
                    continue
                pts.append((left + (row[0] - t_end + span) / span * (right - left),
                            bot - (min(hi, max(lo, v)) - lo) / (hi - lo) * (bot - top)))

    def _camera(self, img, frame, res, st, x, y, w, h):
        fh, fw = frame.shape[:2]
        k = min(w / fw, h / fh)
        cw, ch = int(fw * k), int(fh * k)
        x, y = x + (w - cw) // 2, y + (h - ch) // 2
        self.cam_rect, self.cam_scale = (x, y, cw, ch), k
        view = img[y:y + ch, x:x + cw]
        cv2.resize(frame, (cw, ch), dst=view, interpolation=cv2.INTER_LINEAR)
        thick = max(1, self.px(2))
        for m in res["markers"].values():
            if "corners" in m:
                cv2.polylines(view, [np.int32(np.asarray(m["corners"]) * k)], True,
                              WARN if m["source"] == "held" else BALL, thick, cv2.LINE_AA)
        if res.get("ball") is not None:
            cv2.circle(view, tuple(np.int32(np.asarray(res["ball"]["center_px"]) * k)),
                       int(res["ball"]["radius_px"] * k), BALL, thick, cv2.LINE_AA)
        if self.beam_line is not None:
            a, b = self.beam_line
            cv2.line(view, tuple(np.int32(a * k)), tuple(np.int32(b * k)), BEAM, 1, cv2.LINE_AA)
            # the setpoint, a little above the ball: moved along the beam until the tracker would read that position
            # there (the camera looks at an angle, so the middle in mm is not the middle in the picture)
            sp = (a + b) / 2 - (0, self.px(115) / k)
            for _ in range(4):
                mm = self.to_mm(sp)
                if mm is None:
                    break
                sp = sp + (st["setpoint"] - mm) / self.beam_len * (b - a)
            cv2.drawMarker(view, tuple(np.int32(sp * k)), ACCENT, cv2.MARKER_TRIANGLE_DOWN,
                           self.px(26), max(2, self.px(3)), cv2.LINE_AA)

    def render(self, frame, res, st, params):
        """The dashboard as an image. frame: camera picture; res: what the tracker found in it;
        st: numbers to show; params: values of the sliders."""
        p, W, H = self.px, self.w, self.h
        img = np.full((H, W, 3), BG, np.uint8)
        self.buttons = {}
        gap = p(24)
        ctl_h = p(150)                                      # setpoint slider and buttons
        cam_h = H - 3 * gap - ctl_h
        cam_w = min(int(cam_h * 4 / 3), int(0.62 * W))
        self._camera(img, frame, res, st, gap, gap, cam_w, cam_h)

        # under the camera
        y = H - gap - ctl_h
        self._slider(img, self.sp_slider, st["setpoint"], gap + p(10), y + p(44), cam_w - p(20))
        demo, tuning, paused = st.get("demo"), st.get("tuning"), st["mode"] == "paused"
        labels = [("pause", "Start" if paused else "Pause", False), ("center", "Centre", False),
                  ("sine", "Sine", demo == "sine"), ("steps", "Steps", demo == "steps"),
                  ("tune", "Stop tuning" if tuning else "Auto-tune", tuning), ("quit", "Quit", False)]
        bw = (cam_w - (len(labels) - 1) * p(12)) // len(labels)
        for i, (key, label, active) in enumerate(labels):
            self._button(img, key, label, gap + i * (bw + p(12)), y + p(86), bw, p(64), bool(active),
                         (50, 50, 110) if key == "quit" else None)

        # right side: state, plots, sliders
        x = 2 * gap + cam_w
        w = W - gap - x
        y = gap
        mode = "tuning" if tuning else {"balance": "balancing", "lost": "no ball"}.get(st["mode"], st["mode"])
        col = {"balancing": BALL, "tuning": ACCENT, "no ball": WARN}.get(mode, DIM)
        cv2.rectangle(img, (x, y), (x + w, y + p(150)), PANEL, -1)
        self._text(img, mode.capitalize(), x + p(18), y + p(56), 1.3, col, 2)
        self._text(img, f"{st['fps']:.0f} fps  {st['latency']:.0f} ms", x + w - p(18), y + p(48), 0.55, DIM, right=True)
        ball = f"ball {st['ball']:+.1f} mm" if st["ball"] is not None else "ball ---"
        if st["rms"] is not None:
            ball += f"    holding error {st['rms']:.1f} mm rms"
        self._text(img, ball, x + p(18), y + p(96), 0.7)
        if st.get("note"):
            self._text(img, st["note"], x + p(18), y + p(130), 0.55, ACCENT if tuning else DIM)
        y += p(150) + gap
        sl_h = p(270)
        ph = (H - gap - y - sl_h - 2 * gap) // 2
        self._plot(img, x, y, w, ph, -150, 150, "position (mm)", [(2, ACCENT, "setpoint"), (1, BALL, "ball")])
        y += ph + gap
        self._plot(img, x, y, w, ph, -8, 8, "beam angle (deg)", [(3, CMD, "command"), (4, BEAM, "camera")])
        y += ph + gap
        cv2.rectangle(img, (x, y), (x + w, H - gap), PANEL, -1)
        for row, group in enumerate((self.sliders[:3], self.sliders[3:])):
            n = len(group)
            sw = (w - (n + 1) * p(24)) // n
            for i, s in enumerate(group):
                self._slider(img, s, params[s.key], x + p(24) + i * (sw + p(24)), y + p(80) + row * p(110), sw)
        return img

    # ---------- window thread ----------
    def _run(self):
        cv2.namedWindow(self.name, cv2.WINDOW_NORMAL)
        self.toggle_full()
        cv2.setMouseCallback(self.name, self._mouse)
        shown = False
        while not self.stop:
            job, self.latest = self.latest, None
            if job is not None:
                self.image = self.render(*job)
                cv2.imshow(self.name, self.image)
                shown = True
            key = cv2.waitKey(15) & 0xFF
            if key == ord("f"):
                self.toggle_full()
            elif key != 255:
                self.keys.append(key)
            if shown and cv2.getWindowProperty(self.name, cv2.WND_PROP_VISIBLE) < 1:
                self.closed = True
                break
        cv2.destroyAllWindows()

    def draw(self, frame, res, st, params):
        """Hands the newest numbers to the window; returns the pressed key (255: none) and whether the
        window was closed."""
        self.latest = (frame, res, st, dict(params))
        if not self.thread.is_alive():
            self.closed = True
        return (self.keys.pop(0) if self.keys else 255), self.closed

    def close(self):
        self.stop = True
        self.thread.join(2.0)
