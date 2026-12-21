# Vision

Python scripts for the webcam: camera calibration and a live tracker for the beam angle and the ball position.

## Setup (Windows)

Python 3.10 or newer. In a terminal in this folder:

```
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

If OpenCV was installed before, `pip uninstall opencv-python` first, so only one OpenCV package is installed.

## Choosing the camera

```
python calibrate.py --list-cameras
```

lists the video devices by name and every camera that delivers frames, with the options to use, for example `--backend msmf --camera 0`. Pass the same `--camera` and `--backend` to both scripts.

A DSLR through Canon EOS Webcam Utility (or another virtual camera) works too: start the utility and switch the camera on first, and close every other program that might use it. Virtual cameras sometimes appear only with `--backend msmf`. If one doesn't accept MJPG or 30 fps, the script falls back to its defaults and says so.

## Frame rate

At startup both scripts print what the camera really delivers, for example `1280x720, format MJPG, 30 fps requested/reported, 29.8 fps measured`. The tracker shows `camera wait` and `processing` time per frame: if camera wait is the big number, the camera is the limit, not the computer.

- The scripts ask for MJPG at 30 fps. Uncompressed YUY2 at 1280x720 only reaches about 10 fps over USB 2.0.
- In dim light webcams lengthen the exposure and drop to 15 fps or less. More light helps; `--exposure -6` (1/64 s) or `-7` fixes the exposure, `--camera-settings` opens the driver dialog.
- Lower resolution is faster too (`--width 640 --height 480`), but needs its own calibration.

## 1. Calibrate the camera

Printed checkerboard: 7 x 10 squares of 25 mm, that is 9 x 6 inner corners (the defaults). Glue it to something flat.

```
python calibrate.py
```

- The corners turn coloured when the board is found. Press **SPACE** to keep the frame.
- Collect 15 to 25 frames: board tilted in different directions, near and far, in all corners of the image. The blue outlines show where you already have frames.
- Hold the board still while capturing, motion blur spoils the result. **U** removes the last frame.
- Press **C** to calibrate. Frames that fit much worse than the rest are dropped automatically before the final result is written to `camera_calib.json`. An RMS error below about 0.5 px is good, above 1 px something is wrong (square size, bent board, blur).
- Every captured frame is saved in `calib_frames/<date_time>/`. To redo the calculation without capturing again: `python calibrate.py --from-frames calib_frames\<date_time>`.
- **Q** quits.

Both scripts use camera 1 by default, which is normally the external USB webcam (0 is the built-in laptop camera). `python calibrate.py --list-cameras` shows which cameras exist; pick another one with `--camera 2` and so on. Other resolution: `--width 640 --height 480`. The tracker has to run at the same resolution as the calibration, so calibrate again if you change it. Moving the camera does not need a new calibration, changing the focus or zoom does.

## 2. Run the tracker

Marker detection is most reliable when each marker is at least about 25 px wide in the image (20 mm markers: camera within about 75 cm at 1280x720), evenly lit without glare on the paper, and sharp. Webcams with auto exposure blur moving markers in dim light, so more light helps more than anything else.

ArUco markers, dictionary DICT_4X4_50, 20 mm black square, printed upright and facing the camera:

| ID | Place |
|---|---|
| 0 | left end cap |
| 1 | right end cap |
| 2 | base, left |
| 3 | base, right |

```
python tracker.py
```

- Top right shows each marker: **full** / **contrast** (found in the image), **roi** (found again near its last position), **held** (not seen, last position kept: up to 2 s for the base markers, 0.1 s for the end caps; change with `--hold-base` and `--hold-beam`), **missing**.
- **angle**: beam angle relative to the base in degrees, positive when the right end (ID 1) is higher. It is measured in 3D with the calibration, so the camera may look at the beam from an angle.
- Level the beam (spirit level, or by eye) and press **Z** to set that as zero, then **S** to save it in `tracker_settings.json`. This takes out small errors in where the markers are glued.
- **ball**: position in mm from the middle between the end-cap markers, positive toward the right end. The ball is found by colour (`--ball orange` default, or `--ball white`). If it is not found, press **T**: a second window shows the colour mask and has sliders for the HSV range. Move them until only the ball is white, then **S** to save.
- `--log run.csv` writes, for every frame, the capture time, the latency, the angle and the ball position.
- Low delay: the camera is read in a background thread and only the newest frame is processed, so frames are skipped rather than queued. Markers are searched only near their last position, the ball only along the beam. The bottom line shows the camera rate, the measured rate, the latency (frame arrival to result) and the number of skipped frames. The window is redrawn 15 times a second (`--display-fps`); `--no-display` runs without a window and prints a status line every second instead. The delay inside the camera and its driver (and EOS Webcam Utility) comes on top and cannot be seen by the software.
- `--no-calib` runs without a calibration file. The angle is then measured in the image and is only right when the camera looks straight at the beam.

All options: `python tracker.py --help`.

## Files

| File | Content |
|---|---|
| `calibrate.py` | checkerboard calibration from the live camera |
| `tracker.py` | marker detection, beam angle, ball position |
| `common.py` | opening the camera, reading and writing the calibration |
| `camera_calib.json` | calibration result (not in git, it belongs to one camera) |
| `tracker_settings.json` | zero offset and ball colour (not in git) |
