<div align="center">

# 1D Ball Balancer V2

**A webcam, a stepper motor and a laptop keep a table tennis ball where you want it.**

![Python](https://img.shields.io/badge/Python-3.10+-3776AB?logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-ArUco-5C3EE8?logo=opencv&logoColor=white)
![Arduino](https://img.shields.io/badge/Arduino-Mega_2560-00878F?logo=arduino&logoColor=white)
![Inventor](https://img.shields.io/badge/CAD-Inventor_2027-F9B52B)

<img src="docs/images/station.jpg" alt="The balancer holding a green ball on its two-rod beam" width="900">

[Quick start](#quick-start) · [How it works](#how-it-works) · [Build it](#build-it) · [Dashboard and auto-tune](vision/README.md#balancing)

</div>

## In action

<img src="docs/images/dashboard.gif" alt="Dashboard recording: the ball follows setpoint steps" width="900">

The ball follows setpoint steps, recorded on the real balancer after an auto-tune. Measured with the same gains:

| | |
|---|---|
| Holding still for 30 s, in the middle and 60 mm off | 1.1 and 1.2 mm rms error, 3.3 mm at most |
| Steps of 30 to 90 mm | overshoot 3.7 mm at most, usually below 2 mm |
| Beam movement while holding | below 0.5 degrees within 2 s |

## Highlights

- **Sees everything with one webcam.** ArUco markers on the beam and the base give the angle, the ball is found by its colour. No sensor on the beam, no wires to it.
- **Looks ahead.** Camera and motor are about 0.1 s late. A model of the ball and the motor predicts where the ball will be, and a PID acts on that.
- **Tunes itself.** Auto-tune finds P, I and D in about 5 minutes and only keeps them if they beat the old ones. On the real balancer it cut the error after a step from about 3.7 to 1.4 mm.
- **Full-screen dashboard.** Camera picture, live plots, sliders. Click on the beam to send the ball there.
- **No backlash.** The stepper drives the beam directly through a 3:1 GT2 belt.
- **Mostly recycled.** Motor, board, belt and power supply come from an old Artillery Sidewinder X1 3D printer. Everything else is printed without support or from the hardware store.

## How it works

```mermaid
flowchart LR
    cam[Webcam] -->|picture| trk[Tracker<br/>beam angle, ball position]
    trk --> est[Estimator<br/>Kalman filter + ball model]
    est -->|predicted ball| pid[PID]
    pid -->|target angle, USB| fw[MKS Gen L<br/>20 kHz step timer]
    fw --> mot[NEMA 17<br/>3:1 belt] --> beam[Beam + ball]
    beam -.-> cam
    fw -.->|real position| est
```

The laptop does the thinking, the board only moves the beam smoothly to the latest target. If the laptop stops talking, the beam stops and holds. More in [vision/README.md](vision/README.md#how-it-works).

## Quick start

With the hardware assembled and the board on COM6 (Windows, Python 3.10 or newer):

```
cd vision
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
python ..\firmware\upload.py COM6 --build balancer
python calibrate.py
python beam_calibrate.py --port COM6
python balance.py --port COM6
```

After the first time, only the `activate` line and `balance.py` are needed. Put the ball on the beam and press **Auto-tune** in the dashboard. Details are in [vision/README.md](vision/README.md).

## Build it

<img src="docs/images/drive.jpg" alt="Hub, belt drive and control board" width="900">

| | |
|---|---|
| Track | two 4 mm aluminium rods, 400 mm long, about 330 mm usable |
| Tilt | +-15 degrees mechanically, +-4.5 degrees while balancing |
| Beam angle per microstep | 0.0375 degrees (1/16 microstepping, 3:1) |
| Base plate | 226 x 130 mm |
| Printed parts | 9 (5 different): base plate in PETG, the rest in PLA |

1. [Bill of materials](docs/BOM.md)
2. [Printing](docs/printing.md)
3. [Assembly](docs/assembly.md), including how to cut the aluminium rods
4. [Camera, calibration and balancing](vision/README.md)

[Design notes](docs/design-notes.md) explain why things are the way they are.

<details>
<summary><b>CAD pictures</b></summary>
<br>

| | |
|---|---|
| ![Beam tilting while the ball rolls](docs/images/tilt.gif) | ![Turntable](docs/images/orbit.gif) |
| ![Assembly](docs/images/assembly_iso.png) | ![Belt drive](docs/images/hub_detail.png) |
| ![Front view](docs/images/front_view.png) | ![Top view](docs/images/top_view.png) |

Renders from the Inventor model. Orange = PLA, dark grey = PETG.

</details>

## Files

| Path | Content |
|---|---|
| `Ballbalancer_V2.iam` | main assembly (Autodesk Inventor 2027). The beam can be dragged within +-15 degrees and springs back to level |
| `Wippe.iam` | beam sub-assembly, the ball can be dragged along the rods |
| `*.ipt` | printed parts, each rebuilt from its parameters by the iLogic rule `Aufbau` |
| `Kaufteile/` | simplified models of the bought and reused parts |
| `docs/` | documentation and pictures |
| `firmware/` | beam actuator firmware, uploader and a stepper test sketch (Arduino Mega 2560) |
| `vision/` | camera calibration, tracker, controller, dashboard and simulator (Python, OpenCV) |

## Changes from V1

V1 is here: [1D Ball Balancer](https://github.com/leprayz/1DBallBalancer).

| | V1 | V2 |
|---|---|---|
| Actuator | MG996R servo + push rod | NEMA 17 + GT2 belt 3:1 |
| Track | curved printed channel | 2 aluminium rods |
| Board | ESP32-S3 | MKS Gen L (reused) |
| Sensor | VL53L0X time-of-flight + IMU | webcam + ArUco markers |
| Pivot | servo horn | M8 axle in two 608 bearings |

## Before you build your own

- The board's hole pattern (102 x 76 mm) comes from a third-party manual. It fits my MKS Gen L, measure yours.
- Every printer is a little different. Print one end cap and one spacer first and check the fits, see [printing.md](docs/printing.md#fits-to-check-first).
