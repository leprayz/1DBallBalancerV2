"""Serial link to the beam actuator firmware (firmware/balancer) and the camera setup shared by the scripts."""

import re
import threading
import time
from pathlib import Path

import serial

from common import FrameGrabber, calib_path, choose_mode, list_cameras, load_calibration, open_camera

USTEPS_PER_DEG = 200 * 16 * 3 / 360.0


class Beam:
    """Talks to firmware/balancer. Commands are fire-and-forget; a reader thread keeps the latest
    reported stepper position, so sending a target never waits for the board."""

    def __init__(self, port, baud=250000):
        # opening the port resets the board (on the MKS Gen L the CH340's DTR line holds it in reset when
        # low, so there is no way around it): the driver starts off and the step counter at 0
        self.s = serial.Serial(port, baud, timeout=0.05)
        time.sleep(1.2)                                     # bootloader
        self.lock = threading.Lock()
        self.pos_deg = None
        self.pos_time = None
        self.status = None
        self.messages = []
        self._stop = False
        self._ready = threading.Event()
        self._status_evt = threading.Event()
        threading.Thread(target=self._reader, daemon=True).start()
        for _ in range(8):
            self.send("?")
            if self._ready.wait(0.5):
                break
        if not self._ready.is_set():
            raise SystemExit(f"no answer from the balancer firmware on {port} (is firmware/balancer uploaded?)")

    def _reader(self):
        buf = b""
        while not self._stop:
            try:
                buf += self.s.read(max(1, self.s.in_waiting))
            except serial.SerialException:
                break
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode(errors="replace").strip()
                if not text:
                    continue
                now = time.perf_counter()
                if text.startswith("P "):
                    parts = text.split()
                    with self.lock:
                        self.pos_deg = int(parts[1]) / USTEPS_PER_DEG
                        self.pos_time = now
                elif text.startswith("S "):
                    vals = dict(re.findall(r"(\w+) (-?[\d.]+)", text[2:]))
                    with self.lock:
                        self.status = {k: float(v) for k, v in vals.items()}
                        self.pos_deg = self.status["pos"]
                        self.pos_time = now
                    self._status_evt.set()
                    self._ready.set()
                else:
                    if "ready" in text:
                        self._ready.set()
                    self.messages.append(text)

    def send(self, line):
        self.s.write((line + "\n").encode())

    def target(self, deg):
        self.send(f"T{deg:.3f}")

    def query(self, timeout=1.0):
        self._status_evt.clear()
        self.send("?")
        if not self._status_evt.wait(timeout):
            raise TimeoutError("no status from the board")
        with self.lock:
            return dict(self.status)

    def wait_still(self, tol=0.02, timeout=10.0):
        """Wait until the stepper has reached its target."""
        end = time.time() + timeout
        while time.time() < end:
            st = self.query()
            if abs(st["pos"] - st["target"]) < tol:
                return st
            time.sleep(0.05)
        raise TimeoutError("beam did not reach its target")

    def close(self, disable=False):
        if disable:
            self.send("D")
            time.sleep(0.05)
        self._stop = True
        time.sleep(0.1)
        self.s.close()


def open_camera_and_calib(args):
    """Camera, frame grabber and calibration (K, dist) the way tracker.py opens them."""
    if args.list_cameras:
        list_cameras(args.backend)
        raise SystemExit
    width, height, fps = choose_mode(args)
    cap = open_camera(args.camera, width, height, fps, args.format, args.exposure, args.camera_settings,
                      args.backend)
    grabber = FrameGrabber(cap)
    first = grabber.read()
    if first is None:
        raise SystemExit("Camera stopped delivering frames.")
    frame, _, seq = first
    size = (frame.shape[1], frame.shape[0])
    path = calib_path(size)
    if not path.exists():
        grabber.stop()
        raise SystemExit(f"No calibration for {size[0]}x{size[1]} ({path.name}). Run calibrate.py first.")
    K, dist, _ = load_calibration(path)
    return grabber, seq, K, dist


BALANCE_SETTINGS = Path(__file__).parent / "balance_settings.json"
