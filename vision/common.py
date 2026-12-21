"""Shared helpers for the vision scripts: opening the webcam and loading the calibration."""

import json
import sys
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


def open_camera(index=DEFAULT_CAMERA, width=None, height=None, fps=None):
    """Open a webcam. On Windows DirectShow is used, which opens much faster than the default backend."""
    cap = cv2.VideoCapture(index, _backend())
    if not cap.isOpened():
        cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise SystemExit(f"Could not open camera {index}. Run with --list-cameras to see which exist.")
    if width and height:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if fps:
        cap.set(cv2.CAP_PROP_FPS, fps)
    ok, frame = cap.read()
    if not ok:
        raise SystemExit(f"Camera {index} opened but delivers no frames.")
    h, w = frame.shape[:2]
    print(f"Camera {index}: {w}x{h} @ {cap.get(cv2.CAP_PROP_FPS):.0f} fps (reported)")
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
