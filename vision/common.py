"""Shared helpers for the vision scripts: opening the webcam and loading the calibration."""

import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
DEFAULT_CALIB = HERE / "camera_calib.json"
DEFAULT_CAMERA = 1  # external USB webcam; 0 is usually the built-in laptop camera


def _backend():
    return cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY


def list_cameras(max_index=6):
    """Try camera indices 0..max_index-1 and print the ones that deliver frames."""
    print("Looking for cameras ...")
    cv2.utils.logging.setLogLevel(cv2.utils.logging.LOG_LEVEL_ERROR)  # no warnings for missing indices
    found = 0
    for i in range(max_index):
        cap = cv2.VideoCapture(i, _backend())
        ok = cap.isOpened() and cap.read()[0]
        if ok:
            w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            print(f"  camera {i}: {w}x{h}")
            found += 1
        cap.release()
    if not found:
        print("  no camera found")
    print("Use --camera <number>. To see which one is which, start a script with each number.")


def add_camera_args(ap):
    """Command-line options for the camera, shared by all scripts."""
    ap.add_argument("--camera", type=int, default=DEFAULT_CAMERA,
                    help=f"camera index (default {DEFAULT_CAMERA}, the external webcam; 0 is usually the laptop camera)")
    ap.add_argument("--list-cameras", action="store_true", help="list the available cameras and exit")
    ap.add_argument("--fps", type=float, default=30, help="requested frame rate (default 30)")
    ap.add_argument("--format", default="MJPG",
                    help="pixel format requested from the camera (default MJPG; YUY2 is uncompressed and "
                         "often only 5-10 fps at 1280x720 over USB 2.0)")
    ap.add_argument("--exposure", type=float,
                    help="manual exposure. On Windows a power of two in seconds: -5 = 1/32 s, -6 = 1/64 s, "
                         "-7 = 1/128 s. Shorter exposure = sharper and faster, but darker. Default: automatic")
    ap.add_argument("--camera-settings", action="store_true",
                    help="open the camera driver's settings dialog (Windows), e.g. to switch off auto exposure")


def fourcc_str(cap):
    code = int(cap.get(cv2.CAP_PROP_FOURCC))
    s = "".join(chr((code >> 8 * k) & 0xFF) for k in range(4))
    return s if s.isprintable() and s.strip() else f"0x{code:08x}"


def open_camera(index=DEFAULT_CAMERA, width=None, height=None, fps=30, pixel_format="MJPG",
                exposure=None, settings_dialog=False):
    """Open a webcam. On Windows DirectShow is used, which opens faster and lets us choose the format.

    The pixel format is set before the size: many USB webcams only reach 30 fps at 1280x720
    with compressed MJPG; uncompressed YUY2 at that size is limited by USB 2.0 to about 10 fps."""
    cap = cv2.VideoCapture(index, _backend())
    if not cap.isOpened():
        cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise SystemExit(f"Could not open camera {index}. Run with --list-cameras to see which exist.")
    if pixel_format:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*pixel_format[:4].ljust(4)))
    if width and height:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if fps:
        cap.set(cv2.CAP_PROP_FPS, fps)
    if exposure is not None:
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)   # 0.25 = manual (0.75 = automatic)
        cap.set(cv2.CAP_PROP_EXPOSURE, exposure)
    if settings_dialog:
        cap.set(cv2.CAP_PROP_SETTINGS, 1)
    ok, frame = cap.read()
    if not ok:
        raise SystemExit(f"Camera {index} opened but delivers no frames.")
    h, w = frame.shape[:2]

    # measure what the camera really delivers
    n, t0 = 0, time.perf_counter()
    while n < 20 and cap.read()[0]:
        n += 1
    measured = n / max(time.perf_counter() - t0, 1e-6)
    exp = "auto" if exposure is None else f"{cap.get(cv2.CAP_PROP_EXPOSURE):g}"
    print(f"Camera {index}: {w}x{h}, format {fourcc_str(cap)}, {cap.get(cv2.CAP_PROP_FPS):.0f} fps requested/reported, "
          f"{measured:.1f} fps measured, exposure {exp}")
    if measured < 0.75 * (fps or 30):
        print("  The camera delivers fewer frames than requested. Usual causes: the format is not MJPG "
              "(try --format MJPG), or the exposure is too long in dim light (more light, or --exposure -6).")
    return cap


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
