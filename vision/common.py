"""Shared helpers for the vision scripts: opening the webcam and loading the calibration."""

import json
import os
import sys
import threading
import time
from pathlib import Path

# Media Foundation opens cameras much faster without hardware transforms; must be set before cv2 loads
os.environ.setdefault("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0")

import cv2  # noqa: E402
import numpy as np

HERE = Path(__file__).resolve().parent
DEFAULT_CAMERA = 1  # external USB webcam; 0 is usually the built-in laptop camera


BACKENDS = {"dshow": cv2.CAP_DSHOW, "msmf": cv2.CAP_MSMF, "any": cv2.CAP_ANY}


def _backends(name):
    """Capture backends to try, in order. On Windows "auto" tries DirectShow first, then Media Foundation
    (some virtual cameras, e.g. newer versions of Canon EOS Webcam Utility, only show up in one of them)."""
    if name != "auto":
        return [name]
    return ["dshow", "msmf"] if sys.platform.startswith("win") else ["any"]


def _quiet():
    cv2.utils.logging.setLogLevel(cv2.utils.logging.LOG_LEVEL_ERROR)  # no warnings for missing indices


def device_names():
    """DirectShow device names in index order (Windows, needs the optional pygrabber package)."""
    if not sys.platform.startswith("win"):
        return []
    try:
        from pygrabber.dshow_graph import FilterGraph
        return FilterGraph().get_input_devices()
    except Exception:
        return []


def list_cameras(backend="auto", max_index=6):
    """Try camera indices 0..max_index-1 with each backend and print the ones that deliver frames."""
    _quiet()
    names = device_names()
    if names:
        print("Video devices known to Windows (DirectShow order):")
        for i, n in enumerate(names):
            print(f"  {i}: {n}")
    elif sys.platform.startswith("win"):
        print("(pip install pygrabber to see the device names)")
    print("Looking for cameras that deliver frames ...")
    found = 0
    for be in _backends(backend):
        for i in range(max_index):
            cap = cv2.VideoCapture(i, BACKENDS[be])
            ok = cap.isOpened() and cap.read()[0]
            if ok:
                w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                name = f"  ({names[i]})" if be == "dshow" and i < len(names) else ""
                print(f"  --backend {be} --camera {i}: {w}x{h}{name}")
                found += 1
            cap.release()
    if not found:
        print("  no camera found. If you use a virtual camera (e.g. EOS Webcam Utility), make sure its app is "
              "running, the camera is on, and no other program (Zoom, Teams, browser) is using it.")


def add_camera_args(ap):
    """Command-line options for the camera, shared by all scripts."""
    ap.add_argument("--camera", type=int, default=DEFAULT_CAMERA,
                    help=f"camera index (default {DEFAULT_CAMERA}, the external webcam; 0 is usually the laptop camera)")
    ap.add_argument("--backend", choices=["auto", "dshow", "msmf", "any"], default="auto",
                    help="capture backend (default auto: on Windows DirectShow, then Media Foundation)")
    ap.add_argument("--list-cameras", action="store_true", help="list the available cameras and exit")
    ap.add_argument("--resolution", metavar="WxH",
                    help="camera resolution, e.g. 640x480. Default: the fastest mode of the camera, "
                         "measured once and stored in camera_modes.json")
    ap.add_argument("--probe", action="store_true", help="measure the camera's modes again")
    ap.add_argument("--fps", type=float, help="requested frame rate (default: the most the mode gives)")
    ap.add_argument("--format", default="MJPG",
                    help="pixel format requested from the camera (default MJPG; YUY2 is uncompressed and "
                         "often only 5-10 fps at 1280x720 over USB 2.0). 'none' leaves the camera's default")
    ap.add_argument("--exposure", type=float,
                    help="manual exposure. On Windows a power of two in seconds: -5 = 1/32 s, -6 = 1/64 s, "
                         "-7 = 1/128 s. Shorter exposure = sharper and faster, but darker. Default: automatic")
    ap.add_argument("--camera-settings", action="store_true",
                    help="open the camera driver's settings dialog (Windows), e.g. to switch off auto exposure")


def fourcc_str(cap):
    code = int(cap.get(cv2.CAP_PROP_FOURCC))
    s = "".join(chr((code >> 8 * k) & 0xFF) for k in range(4))
    return s if s.isprintable() and s.strip() else f"0x{code:08x}"


def _apply_mode(cap, width, height, fps, pixel_format):
    """Format first, then size, then frame rate: the order DirectShow needs."""
    if pixel_format and pixel_format.lower() != "none":
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*pixel_format[:4].ljust(4)))
    if width and height:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if fps:
        cap.set(cv2.CAP_PROP_FPS, fps)


def _try_open(index, be, width, height, fps, pixel_format):
    cap = cv2.VideoCapture(index, BACKENDS[be])
    if not cap.isOpened():
        return None
    _apply_mode(cap, width, height, fps, pixel_format)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # keep no old frames in the driver queue (not every backend obeys)
    for _ in range(5):          # virtual cameras sometimes need a few reads before the first frame
        if cap.read()[0]:
            return cap
        time.sleep(0.1)
    cap.release()
    return None


def _open_any(index, backend, width, height, fps, pixel_format):
    """Try each backend; per backend first everything requested, then without the frame rate,
    then with the camera's own format (some cameras refuse a forced format or rate)."""
    stages = [(fps, pixel_format), (None, pixel_format), (None, None)]
    for be in _backends(backend):
        for k, (f, fmt) in enumerate(stages):
            cap = _try_open(index, be, width, height, f, fmt)
            if cap is not None:
                if k:
                    print(f"  camera refused {'frame rate ' + format(fps, 'g') if k == 1 else 'format ' + str(pixel_format)}, "
                          "using its default")
                return cap, be
    raise SystemExit(f"Camera {index} gives no frames (backend {backend}). Run with --list-cameras to see "
                     "which cameras work, then use --camera and --backend as listed.")


def measure_fps(cap, frames=20, max_s=2.0):
    n, t0 = 0, time.perf_counter()
    while n < frames and time.perf_counter() - t0 < max_s and cap.read()[0]:
        n += 1
    return n / max(time.perf_counter() - t0, 1e-6)


def open_camera(index=DEFAULT_CAMERA, width=None, height=None, fps=30, pixel_format="MJPG",
                exposure=None, settings_dialog=False, backend="auto"):
    """Open a camera with the given mode.

    Many USB webcams only reach 30 fps at 1280x720 with compressed MJPG;
    uncompressed YUY2 at that size is limited by USB 2.0 to about 10 fps."""
    _quiet()
    cap, be = _open_any(index, backend, width, height, fps, pixel_format)
    if exposure is not None:
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)   # 0.25 = manual (0.75 = automatic)
        cap.set(cv2.CAP_PROP_EXPOSURE, exposure)
    if settings_dialog:
        cap.set(cv2.CAP_PROP_SETTINGS, 1)
    ok, frame = cap.read()
    h, w = frame.shape[:2]
    measured = measure_fps(cap)
    reported = cap.get(cv2.CAP_PROP_FPS)
    exp = "auto" if exposure is None else f"{cap.get(cv2.CAP_PROP_EXPOSURE):g}"
    print(f"Camera {index} ({be}): {w}x{h}, format {fourcc_str(cap)}, {reported:.0f} fps reported, "
          f"{measured:.1f} fps measured, exposure {exp}")
    if width and height and (w, h) != (width, height):
        print(f"  asked for {width}x{height}, the camera delivers {w}x{h}")
    if reported > 0 and measured < 0.75 * reported:
        print("  The camera delivers fewer frames than it reports. Usual cause: the exposure is too long "
              "in dim light (more light, or --exposure -6).")
    return cap


# ---------- choosing the fastest mode ----------

MODES_FILE = HERE / "camera_modes.json"
# common webcam sizes, small to large
CANDIDATE_SIZES = [(320, 240), (424, 240), (640, 360), (640, 480), (800, 448), (800, 600),
                   (848, 480), (960, 540), (1024, 576), (1280, 720)]


def calib_path(size):
    """Each resolution needs its own calibration: other resolutions are often a crop, not a scaled copy."""
    return HERE / f"camera_calib_{size[0]}x{size[1]}.json"


def parse_resolution(text):
    try:
        w, h = (int(v) for v in text.lower().split("x"))
        return w, h
    except ValueError:
        raise SystemExit(f"--resolution must look like 640x480, not {text!r}")


def probe_modes(index, backend, pixel_format, exposure):
    """Try each candidate size at the highest frame rate and measure what the camera really delivers."""
    _quiet()
    cap, be = _open_any(index, backend, None, None, None, pixel_format)
    if exposure is not None:
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
        cap.set(cv2.CAP_PROP_EXPOSURE, exposure)
    print(f"Measuring the modes of camera {index} ({be}), this takes a few seconds ...")
    modes = {}
    for w, h in CANDIDATE_SIZES:
        _apply_mode(cap, w, h, 120, pixel_format)
        ok = False
        for _ in range(5):                       # let the camera settle after the switch
            ok, frame = cap.read()
        if not ok:
            continue
        size = (frame.shape[1], frame.shape[0])
        if size != (w, h):
            continue                             # size not supported, camera picked another one
        fps = measure_fps(cap, 30, 2.0)
        modes[size] = {"width": w, "height": h, "fps": round(fps, 1), "format": fourcc_str(cap),
                       "reported_fps": round(cap.get(cv2.CAP_PROP_FPS), 1)}
        print(f"  {w}x{h}  {fps:5.1f} fps measured  ({modes[size]['format']}, {modes[size]['reported_fps']:g} reported)")
    cap.release()
    if not modes:
        raise SystemExit("Could not measure any mode. Use --resolution to choose one yourself.")
    modes = list(modes.values())
    # highest frame rate wins; among modes within 10 % of it, the largest image (bigger markers, better angle)
    top = max(m["fps"] for m in modes)
    best = max((m for m in modes if m["fps"] >= 0.9 * top), key=lambda m: m["width"] * m["height"])
    return modes, best


def choose_mode(args):
    """Resolution and frame rate to request: from --resolution, or the fastest measured mode
    (measured once and stored in camera_modes.json; --probe measures again)."""
    if args.resolution:
        w, h = parse_resolution(args.resolution)
        return w, h, args.fps or 120          # 120: ask for the most, the driver gives what it can
    key = f"{args.backend}:{args.camera}"
    data = json.loads(MODES_FILE.read_text()) if MODES_FILE.exists() else {}
    if args.probe or key not in data:
        modes, best = probe_modes(args.camera, args.backend, args.format, args.exposure)
        data[key] = {"modes": modes, "best": best}
        MODES_FILE.write_text(json.dumps(data, indent=2))
    best = data[key]["best"]
    print(f"Fastest mode: {best['width']}x{best['height']} at {best['fps']:g} fps "
          "(from camera_modes.json; --probe to measure again, --resolution WxH to choose)")
    return best["width"], best["height"], args.fps or round(best["fps"])


class FrameGrabber:
    """Reads the camera in a background thread and keeps only the newest frame.

    The processing loop never gets an old frame from a queue: if it is slower than the camera,
    frames are skipped instead of piling up and adding delay. Each frame carries the
    time.perf_counter() timestamp of the moment it arrived from the driver."""

    def __init__(self, cap):
        self.cap = cap
        self.cond = threading.Condition()
        self.frame, self.t, self.seq = None, 0.0, 0
        self.fps = 0.0
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        last = None
        while self.running:
            ok, frame = self.cap.read()
            t = time.perf_counter()
            with self.cond:
                if not ok:
                    self.running = False
                else:
                    self.frame, self.t, self.seq = frame, t, self.seq + 1
                    if last is not None:
                        self.fps = 0.9 * self.fps + 0.1 / max(t - last, 1e-6)
                    last = t
                self.cond.notify_all()

    def read(self, after_seq=0, timeout=2.0):
        """Wait for a frame newer than after_seq. Returns (frame, t_capture, seq) or None if the camera stopped."""
        with self.cond:
            if not self.cond.wait_for(lambda: self.seq > after_seq or not self.running, timeout):
                return None
            if self.seq <= after_seq:
                return None
            return self.frame, self.t, self.seq

    def stop(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.cap.release()


def save_calibration(path, camera_matrix, dist_coeffs, image_size, rms, n_frames, board):
    data = {
        "image_width": int(image_size[0]),
        "image_height": int(image_size[1]),
        "camera_matrix": np.asarray(camera_matrix).tolist(),
        "dist_coeffs": np.asarray(dist_coeffs).ravel().tolist(),
        "rms_reprojection_error_px": float(rms),
        "frames_used": int(n_frames),
        "board": board,
    }
    Path(path).write_text(json.dumps(data, indent=2))


def load_calibration(path):
    path = Path(path)
    if not path.exists():
        raise SystemExit(f"No calibration file at {path}. Run calibrate.py first.")
    data = json.loads(path.read_text())
    K = np.array(data["camera_matrix"], dtype=np.float64)
    dist = np.array(data["dist_coeffs"], dtype=np.float64)
    size = (data["image_width"], data["image_height"])
    return K, dist, size


def put_text(img, text, org, scale=0.6, color=(255, 255, 255)):
    """Text with a dark outline so it stays readable on any background."""
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)
