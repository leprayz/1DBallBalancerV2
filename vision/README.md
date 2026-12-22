# Software

[Overview](../README.md) · [1. Parts](../docs/BOM.md) · [2. Printing](../docs/printing.md) · [3. Assembly](../docs/assembly.md) · **4. Software** · [Design notes](../docs/design-notes.md)

Tracker, controller and dashboard in Python. They run on the laptop, [the firmware](../firmware/balancer/balancer.ino) runs on the board.

## Setup

You need Windows, Python 3.10 or newer, and Arduino IDE 2 with the "Arduino AVR Boards" package. In this folder:

```
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
python ..\firmware\upload.py COM6 --build balancer
```

Replace `COM6` with the port of your board.

## Calibrate once

Print the [checkerboard and the markers](../docs/printing.md#paper) first.

**1. Camera**

```
python calibrate.py
```

Hold the checkerboard at different angles and distances. **Space** keeps a picture, 15 to 25 are enough, **C** calibrates. An error below about 0.5 px is good.

**2. Ball colour**

```
python tracker.py
```

All four markers and the ball should be found. The default is a green ball, `--ball orange` and `--ball white` also exist. For any other colour press **T**, move the sliders until only the ball is white, then **S** to save.

**3. Beam**

```
python beam_calibrate.py --port COM6
```

The beam moves slowly and the script matches the motor to the camera.

## Balancing

```
python balance.py --port COM6
```

<img src="../docs/images/dashboard.jpg" alt="Dashboard while the setpoint moves in steps" width="900">

The blue triangle is the setpoint, the green circle is the ball.

| Control | What it does |
|---|---|
| click on the beam, slider, **A** / **D** | move the setpoint |
| **P** | pause, beam level |
| **C** | setpoint to the middle |
| Sine, Steps | move the setpoint automatically |
| Auto-tune | find P, I and D |
| P, I, D, smoothing, max tilt | change live, saved when you quit |
| **F** | full screen on / off |
| **Q**, Esc | quit |

**Auto-tune** takes about 5 minutes. It tries 16 sets of gains on the real ball, then compares the best one with the old gains and only keeps it if it is at least 5% better. Any control stops it and brings the old gains back.

**No hardware?** `python simulate.py` runs the same controller on a simulated ball, `--auto-tune` tunes it.

## How it works

- **Tracker.** ArUco finds each marker, then image alignment follows it with sub-pixel accuracy. That cut the noise of the beam angle from 0.5° to 0.001° at rest.
- **Beam angle without delay.** The laptop mirrors the motion planner of the firmware, so it knows the beam angle at any moment without waiting for the camera.
- **Estimator.** A Kalman filter moves a model of the ball along these angles. Late or missing pictures are just longer steps.
- **Uneven ball.** No ball is perfectly round, so its balance point changes as it turns. The filter learns this pattern while balancing.
- **Controller.** A PID acts on where the ball will be 0.12 s ahead and follows a smoothed setpoint with feed-forward and friction compensation.
- **Pushes.** If the ball is suddenly somewhere else, the filter starts again from there. If it gets lost near an end, the beam tilts it back into view.
- **Auto-tune.** A Gaussian process fits a surface through all trials and picks the next gains where the error is likely lowest.

## Problems?

| Problem | Fix |
|---|---|
| wrong camera | `python tracker.py --list-cameras`, then `--camera N` with every script |
| low frame rate | more light, or a fixed exposure with `--exposure -6` |
| markers get lost | more even light, no glare, move the camera closer |
| "No calibration for ..." | run `calibrate.py` at that resolution |

Every script lists its options with `--help`.

## Files

| File | Content |
|---|---|
| `balance.py` | main program |
| `control.py` | ball model, estimator, controller |
| `autotune.py` | search for the PID gains |
| `tracker.py` | markers, beam angle, ball position |
| `ui.py` | dashboard |
| `simulate.py` | simulated balancer |
| `calibrate.py`, `beam_calibrate.py` | calibration |
| `beam_link.py`, `common.py` | serial link, camera |
