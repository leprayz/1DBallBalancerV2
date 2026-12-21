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

A DSLR through Canon EOS Webcam Utility (or another virtual camera) works too: start the utility and switch the camera on first, and close every other program that might use it. Virtual cameras sometimes appear only with `--backend msmf`. If one doesn't accept MJPG or the frame rate, the script falls back to its defaults and says so.

## Resolution and frame rate

By default both scripts use the camera's fastest mode. The first start measures every common resolution (MJPG, as many fps as the camera gives) and stores the result in `camera_modes.json`; after that the stored mode is used. The highest frame rate wins, and among modes with about the same rate the largest image. `--probe` measures again, `--resolution 1280x720` picks one yourself.

- Every resolution needs its own calibration (`camera_calib_<W>x<H>.json`), because many webcams crop the image at some resolutions instead of scaling it. `calibrate.py` uses the same mode as the tracker, so running it once is enough. The tracker tells you the exact command if a calibration is missing.
- Lower resolution means smaller markers in the image. The tracker shows the marker size in px and warns below 20 px: then move the camera closer or choose a larger `--resolution`.
- In dim light webcams lengthen the exposure and lose frames. More light helps; `--exposure -6` (1/64 s) or `-7` fixes the exposure, `--camera-settings` opens the driver dialog.
- At startup the scripts print the mode the camera really delivers and the measured fps.

## 1. Calibrate the camera

Printed checkerboard: 7 x 10 squares of 25 mm, that is 9 x 6 inner corners (the defaults). Glue it to something flat.

```
python calibrate.py
```

- The corners turn coloured when the board is found. Press **SPACE** to keep the frame.
- Collect 15 to 25 frames: board tilted in different directions, near and far, in all corners of the image. The blue outlines show where you already have frames.
- Hold the board still while capturing, motion blur spoils the result. **U** removes the last frame.
- Press **C** to calibrate. Frames that fit much worse than the rest are dropped automatically before the final result is written to `camera_calib_<W>x<H>.json`. An RMS error below about 0.5 px is good, above 1 px something is wrong (square size, bent board, blur).
- Every captured frame is saved in `calib_frames/<date_time>/`. To redo the calculation without capturing again: `python calibrate.py --from-frames calib_frames\<date_time>`.
- **Q** quits.

Both scripts use camera 0 by default. `python calibrate.py --list-cameras` shows which cameras exist; pick another one with `--camera 2` and so on. The tracker has to run at the same resolution as the calibration. Moving the camera does not need a new calibration, changing the focus or zoom does.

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

- Top right shows each marker: **track** (followed with sub-pixel template tracking, the normal case), **full** / **contrast** (found in the image), **roi** (found again near its last position), **held** (not seen, last position kept: up to 2 s for the base markers, 0.1 s for the end caps; change with `--hold-base` and `--hold-beam`), **missing**.
- **angle**: beam angle relative to the base in degrees, positive when the right end (ID 1) is higher. It is measured in 3D with the calibration, so the camera may look at the beam from an angle.
- Level the beam (spirit level, or by eye) and press **Z** to set that as zero, then **S** to save it in `tracker_settings.json`. This takes out small errors in where the markers are glued.
- **ball**: position in mm from the middle between the end-cap markers, positive toward the right end. The ball is found by colour (`--ball orange` default, or `--ball white`). If it is not found, press **T**: a second window shows the colour mask and has sliders for the HSV range. Move them until only the ball is white, then **S** to save.
- Tracking: the ArUco detector's corners jump between a few pixel positions from frame to frame (0.2-0.3 px on small markers), which made the angle jitter by tenths of a degree. So the detector only finds a marker; from then on a patch of the image around it is followed with ECC image alignment (shift and rotation), which uses every pixel of the marker: about 0.005 px of jitter and well under 1 ms per marker. During the first 4 s the detector's corners are averaged into each template, so keep the beam still right after starting. The detector still checks every tracked marker now and then and takes a new template if they disagree. Measured on the real setup at 640x480, nothing moving: angle noise 0.001 deg (was 0.5 deg), ball 0.06 mm (was 3.7 mm), full camera rate, 6 ms processing. `--no-tracking` switches it off for comparison.
- Noise: the plane of the markers, its distance and the base direction don't change, so they are averaged over about a second; only the two end-cap centres are measured fresh each frame. Angle and ball position then go through a Kalman filter that also gives their rates. Next to each value the screen shows the raw reading and its std over the last second: with nothing moving, that is the noise. Set `--angle-noise` / `--ball-noise` to those numbers; larger values smooth more but react later. `--no-filter` shows the raw readings.
- `--log run.csv` writes, for every frame, the capture time, the latency, the angle and the ball position.
- Low delay: the camera is read in a background thread and only the newest frame is processed, so frames are skipped rather than queued. Markers are searched only near their last position, the ball only along the beam. The bottom line shows the camera rate, the measured rate, the latency (frame arrival to result) and the number of skipped frames. The window is redrawn 15 times a second (`--display-fps`); `--no-display` runs without a window and prints a status line every second instead. The delay inside the camera and its driver (and EOS Webcam Utility) comes on top and cannot be seen by the software.
- `--no-calib` runs without a calibration file. The angle is then measured in the image and is only right when the camera looks straight at the beam.

All options: `python tracker.py --help`.

## Balancing

Upload the actuator firmware once (the board resets itself; no reset button needed, unlike avrdude on this CH340):

```
python ..\firmware\upload.py COM6 --build balancer
```

Then, once per setup change, match the stepper to the camera (direction, zero, scale, backlash; the beam moves slowly through +-12 deg):

```
python beam_calibrate.py --port COM6
```

And balance:

```
python balance.py --port COM6
```

Keys: **A / D** move the setpoint 10 mm, **C** centre, **S** sine-wave setpoint, **P** pause, **Q** quit. `--setpoint`, `--sine AMP PERIOD`, `--log run.csv`, and every controller parameter (`--kp`, `--kd`, `--ki`, `--G`, ...) can be given on the command line; `--live params.json` re-reads a JSON file of parameters (and `setpoint`) whenever it changes, for tuning while it runs. `python simulate.py` tries settings on a model of the setup first.

How it works: per frame the tracker measures the ball; a Kalman filter estimates position, speed and the level error; the estimate is predicted forward over the camera delay (37 ms) and the motor's reaction time using the angle already commanded; the beam angle is level + Kp * error + Kd * speed + integral, limited to +-6 deg around level and 60 deg/s. The stepper's own position (not the camera) is used as the beam angle, so glare on a marker doesn't matter; if one end-cap marker is lost, its position is computed from the other one, the beam length and the stepper angle. A ball lying against an end cap is rolled out with a slowly growing tilt. The firmware stops the beam if commands stop for 300 ms.

Measured (evening light, camera at 20 fps): ball held in the middle within 1.5-3 mm rms. Away from the middle it settles 10+ mm off, because the track is not even: the beam angle that keeps the ball still is about -2.6 deg in the middle but about +1 deg 60 mm right of it, and around 70-100 mm right the ball barely rolls even at -4 deg.

## Files

| File | Content |
|---|---|
| `calibrate.py` | checkerboard calibration from the live camera |
| `tracker.py` | marker detection, beam angle, ball position |
| `common.py` | opening the camera, reading and writing the calibration |
| `camera_calib_<W>x<H>.json` | calibration for one resolution (not in git, it belongs to one camera) |
| `camera_modes.json` | measured camera modes (not in git) |
| `tracker_settings.json` | zero offset and ball colour (not in git) |
