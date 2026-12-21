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
DEFAULT_CALIB = HERE / "camera_calib.json"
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
    ap.add_argument("--fps", type=float, default=30, help="requested frame rate (default 30)")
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


def _try_open(index, be, width, height, fps, pixel_format, force):
    cap = cv2.VideoCapture(index, BACKENDS[be])
    if not cap.isOpened():
        return None
    if force and pixel_format and pixel_format.lower() != "none":
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*pixel_format[:4].ljust(4)))
    if width and height:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if force and fps:
        cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # keep no old frames in the driver queue (not every backend obeys)
    for _ in range(5):          # virtual cameras sometimes need a few reads before the first frame
        if cap.read()[0]:
            return cap
        time.sleep(0.1)
    cap.release()
    return None


def open_camera(index=DEFAULT_CAMERA, width=None, height=None, fps=30, pixel_format="MJPG",
                exposure=None, settings_dialog=False, backend="auto"):
    """Open a camera. Tries each backend, first with the requested format and frame rate, then with
    the camera's own defaults (virtual cameras often refuse a forced format).

    The pixel format is set before the size: many USB webcams only reach 30 fps at 1280x720
    with compressed MJPG; uncompressed YUY2 at that size is limited by USB 2.0 to about 10 fps."""
    _quiet()
    cap = None
    for be in _backends(backend):
        for force in (True, False):
            cap = _try_open(index, be, width, height, fps, pixel_format, force)
            if cap is not None:
                break
        if cap is not None:
            break
    if cap is None:
        raise SystemExit(f"Camera {index} gives no frames (backend {backend}). Run with --list-cameras to see "
                         "which cameras work, then use --camera and --backend as listed.")
    if not force:
        print(f"  camera did not accept format {pixel_format} / {fps:g} fps, using its defaults")
    if exposure is not None:
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)   # 0.25 = manual (0.75 = automatic)
        cap.set(cv2.CAP_PROP_EXPOSURE, exposure)
    if settings_dialog:
        cap.set(cv2.CAP_PROP_SETTINGS, 1)
    ok, frame = cap.read()
    h, w = frame.shape[:2]

    # measure what the camera really delivers
    n, t0 = 0, time.perf_counter()
    while n < 20 and cap.read()[0]:
        n += 1
    measured = n / max(time.perf_counter() - t0, 1e-6)
    exp = "auto" if exposure is None else f"{cap.get(cv2.CAP_PROP_EXPOSURE):g}"
    print(f"Camera {index} ({be}): {w}x{h}, format {fourcc_str(cap)}, {cap.get(cv2.CAP_PROP_FPS):.0f} fps "
          f"requested/reported, {measured:.1f} fps measured, exposure {exp}")
    if width and height and (w, h) != (width, height):
        print(f"  asked for {width}x{height}, the camera delivers {w}x{h}")
    if measured < 0.75 * (fps or 30):
        print("  The camera delivers fewer frames than requested. Usual causes: the format is not MJPG "
              "(try --format MJPG), or the exposure is too long in dim light (more light, or --exposure -6).")
    return cap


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
