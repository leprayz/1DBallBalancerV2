"""Camera calibration with a checkerboard, captured live from the webcam.

Hold the printed checkerboard (docs/print/checkerboard.pdf) in front of the camera. When the corners are found
the overlay turns green; press SPACE to keep that frame. Collect 15-25 frames
from different angles and distances (tilted, near the corners of the image),
then press C to calibrate. The result is written to camera_calib_<W>x<H>.json.

Keys:  SPACE capture   C calibrate and save   U undo last   Q / ESC quit
"""

import argparse
import time
from pathlib import Path

import cv2
import numpy as np

from common import HERE, add_camera_args, calib_path, choose_mode, list_cameras, open_camera, put_text, save_calibration

MIN_FRAMES = 10


def board_points(cols, rows, square_mm):
    """3D corner positions of the board in mm, z = 0."""
    obj = np.zeros((cols * rows, 3), np.float32)
    obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_mm
    return obj


def find_corners_fast(gray, pattern, max_width=640):
    """Quick search on a downscaled image for the live preview. Returns corners in full-size pixels."""
    scale = min(1.0, max_width / gray.shape[1])
    small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1 else gray
    found, corners = cv2.findChessboardCornersSB(small, pattern)
    if not found:
        return None
    return (corners.reshape(-1, 1, 2) / scale).astype(np.float32)


def find_corners_accurate(gray, pattern):
    """Full-resolution search with sub-pixel accuracy, used for the frames that are kept."""
    flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    found, corners = cv2.findChessboardCornersSB(gray, pattern, flags=flags)
    if not found:
        return None
    return corners.reshape(-1, 1, 2).astype(np.float32)


def calibrate(obj_points, img_points, image_size):
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(obj_points, img_points, image_size, None, None)
    # RMS error of each frame, to spot bad captures
    per_frame = []
    for obj, img, r, t in zip(obj_points, img_points, rvecs, tvecs):
        proj, _ = cv2.projectPoints(obj, r, t, K, dist)
        d = proj.reshape(-1, 2) - img.reshape(-1, 2)
        per_frame.append(float(np.sqrt(np.mean(np.sum(d * d, axis=1)))))
    return rms, K, dist, per_frame


def calibrate_robust(obj_points, img_points, image_size, max_rounds=5):
    """Calibrate, drop frames that fit much worse than the rest, and calibrate again.
    Returns rms, K, dist, per-frame errors of the kept frames and the indices of the kept frames."""
    keep = list(range(len(img_points)))
    for _ in range(max_rounds):
        rms, K, dist, per_frame = calibrate([obj_points[i] for i in keep], [img_points[i] for i in keep], image_size)
        limit = max(3 * float(np.median(per_frame)), 0.5)
        bad = [k for k, e in zip(keep, per_frame) if e > limit]
        if not bad or len(keep) - len(bad) < MIN_FRAMES:
            return rms, K, dist, per_frame, keep
        print(f"dropping frame(s) {', '.join(f'#{i + 1}' for i in bad)} (error above {limit:.2f} px)")
        keep = [k for k in keep if k not in bad]
    return rms, K, dist, per_frame, keep


def run_calibration(obj_points, img_points, image_size, args):
    rms, K, dist, per_frame, keep = calibrate_robust(obj_points, img_points, image_size)
    board = {"inner_corners": [args.cols, args.rows], "square_mm": args.square}
    save_calibration(args.out, K, dist, image_size, rms, len(keep), board)
    print(f"\nRMS reprojection error: {rms:.3f} px  ({len(keep)} of {len(img_points)} frames, "
          f"{image_size[0]}x{image_size[1]})")
    print(f"fx={K[0,0]:.1f} fy={K[1,1]:.1f} cx={K[0,2]:.1f} cy={K[1,2]:.1f}")
    worst = sorted(range(len(keep)), key=lambda j: -per_frame[j])[:3]
    print("worst frames kept: " + ", ".join(f"#{keep[j] + 1} {per_frame[j]:.2f} px" for j in worst))
    print(f"saved to {args.out}")
    if rms > 0.5:
        print("RMS above 0.5 px: keep the board flat and still, light it evenly, and check the square size.")
    return rms


def load_frames(folder, pattern, obj):
    """Detect the board again in frames saved by an earlier run."""
    files = sorted(Path(folder).glob("*.png"))
    if not files:
        raise SystemExit(f"No .png frames in {folder}")
    obj_points, img_points, size = [], [], None
    for f in files:
        img = cv2.imread(str(f))
        size = (img.shape[1], img.shape[0])
        corners = find_corners_accurate(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), pattern)
        if corners is None:
            print(f"  {f.name}: board not found, skipped")
            continue
        obj_points.append(obj)
        img_points.append(corners)
    print(f"{len(img_points)} of {len(files)} frames usable")
    return obj_points, img_points, size


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_camera_args(ap)
    ap.add_argument("--cols", type=int, default=9, help="inner corners along the long side (default 9)")
    ap.add_argument("--rows", type=int, default=6, help="inner corners along the short side (default 6)")
    ap.add_argument("--square", type=float, default=25.0, help="square size in mm (default 25)")
    ap.add_argument("--out", help="output file (default camera_calib_<W>x<H>.json, which the tracker picks up "
                                  "automatically at that resolution)")
    ap.add_argument("--from-frames", metavar="FOLDER",
                    help="calibrate from frames saved by an earlier run (calib_frames/<time>) instead of the camera")
    args = ap.parse_args()
    if args.list_cameras:
        list_cameras(args.backend)
        return

    pattern = (args.cols, args.rows)
    obj = board_points(args.cols, args.rows, args.square)

    if args.from_frames:
        obj_points, img_points, size = load_frames(args.from_frames, pattern, obj)
        args.out = args.out or str(calib_path(size))
        if len(img_points) < MIN_FRAMES:
            raise SystemExit(f"need at least {MIN_FRAMES} usable frames")
        run_calibration(obj_points, img_points, size, args)
        return

    # every captured frame is saved, so a calibration can be redone later with --from-frames
    frame_dir = HERE / "calib_frames" / time.strftime("%Y%m%d_%H%M%S")
    width, height, fps = choose_mode(args)
    cap = open_camera(args.camera, width, height, fps, args.format, args.exposure, args.camera_settings,
                      args.backend)
    ok, frame = cap.read()
    args.out = args.out or str(calib_path((frame.shape[1], frame.shape[0])))
    print(f"Calibrating at {frame.shape[1]}x{frame.shape[0]}, result goes to {args.out}")

    obj_points, img_points, frames = [], [], []
    image_size = None
    message, message_until = "", 0.0
    print(__doc__)

    while True:
        ok, frame = cap.read()
        if not ok:
            print("Camera stopped delivering frames.")
            break
        image_size = (frame.shape[1], frame.shape[0])
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners = find_corners_fast(gray, pattern)

        view = frame.copy()
        # show where earlier captures were, to help cover the whole image
        for pts in img_points:
            hull = cv2.convexHull(pts.astype(np.int32))
            cv2.polylines(view, [hull], True, (255, 160, 0), 1, cv2.LINE_AA)
        if corners is not None:
            cv2.drawChessboardCorners(view, pattern, corners, True)
        status = "board found - SPACE to capture" if corners is not None else "board not found"
        put_text(view, f"{len(img_points)} frames | {status}", (10, 25),
                 color=(0, 255, 0) if corners is not None else (0, 0, 255))
        put_text(view, "SPACE capture  C calibrate  U undo  Q quit", (10, image_size[1] - 15), 0.5)
        if time.time() < message_until:
            put_text(view, message, (10, 55), 0.7, (0, 255, 255))
        cv2.imshow("calibrate", view)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27) or cv2.getWindowProperty("calibrate", cv2.WND_PROP_VISIBLE) < 1:
            break
        elif key == ord(" "):
            if corners is not None:
                corners = find_corners_accurate(gray, pattern)
            if corners is None:
                message = "no board in view"
            else:
                obj_points.append(obj)
                img_points.append(corners)
                frame_dir.mkdir(parents=True, exist_ok=True)
                path = frame_dir / f"frame_{len(img_points):02d}.png"
                cv2.imwrite(str(path), frame)
                frames.append(path)
                message = f"captured frame {len(img_points)}"
            message_until = time.time() + 1.5
        elif key == ord("u") and img_points:
            obj_points.pop(); img_points.pop(); frames.pop().unlink(missing_ok=True)
            message, message_until = f"removed, {len(img_points)} left", time.time() + 1.5
        elif key == ord("c"):
            if len(img_points) < MIN_FRAMES:
                message = f"need at least {MIN_FRAMES} frames, have {len(img_points)}"
                message_until = time.time() + 2
                continue
            put_text(view, "calibrating ...", (10, 85), 0.8, (0, 255, 255))
            cv2.imshow("calibrate", view)
            cv2.waitKey(1)
            rms = run_calibration(obj_points, img_points, image_size, args)
            print(f"frames kept in {frame_dir}")
            message, message_until = f"saved, RMS {rms:.2f} px - Q to quit or keep adding", time.time() + 5

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
