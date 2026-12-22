<div align="center">

# 1D Ball Balancer V2

**A webcam, a stepper motor and a laptop keep a table tennis ball where you want it.**

![Python](https://img.shields.io/badge/Python-3.10+-3776AB?logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-ArUco-5C3EE8?logo=opencv&logoColor=white)
![Arduino](https://img.shields.io/badge/Arduino-Mega_2560-00878F?logo=arduino&logoColor=white)
![Inventor](https://img.shields.io/badge/CAD-Inventor_2027-F9B52B)
[![License: MIT](https://img.shields.io/badge/License-MIT-green)](LICENSE)

<img src="docs/images/station.jpg" alt="The balancer holding a green ball on its two-rod beam" width="900">

[In action](#in-action) · [How it works](#how-it-works) · [Build it](#build-it) · [Quick start](#quick-start) · [Dashboard and auto-tune](vision/README.md#balancing)

</div>

One webcam sees the beam and the ball, a laptop decides, and a stepper from an old 3D printer tilts the beam. No sensor on the beam, no wires to it, and it tunes its own controller.

## At a glance

| | |
|---|---|
| Accuracy | 1.1 to 1.2 mm rms while holding the ball still |
| Overshoot | 3.7 mm at most in setpoint steps of 30 to 90 mm |
| Track | two 4 mm aluminium rods, about 330 mm usable |
| Drive | NEMA 17, 3:1 GT2 belt, 0.0375 degrees per microstep, no gear backlash |
| Tilt | +-4.5 degrees while balancing, +-15 degrees mechanically |
| Sensing | webcam with ArUco markers, 640 x 480 at about 25 fps |
| Printed parts | 9 (5 different), no support |
| Size of the base | 226 x 130 mm |

Measured on the real balancer after an auto-tune.

## In action

<img src="docs/images/dashboard.gif" alt="Dashboard recording: the ball follows setpoint steps" width="900">

Click anywhere on the beam and the ball goes there. The dashboard shows the camera picture, live plots and every setting.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/steps_dark.png">
  <img src="docs/images/steps_light.png" alt="Ball position over time for setpoint steps, before and after auto-tune" width="900">
</picture>

**Auto-tune** finds P, I and D in about 5 minutes and only keeps them if they beat the old ones. Here it cut the error left at the end of each step from about 3.7 to 1.4 mm.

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

Camera and motor are about 0.1 s late, so a model of the ball and the motor predicts where the ball will be, and the PID acts on that. The laptop does the thinking, the board only moves the beam smoothly to the latest target. If the laptop stops talking, the beam stops and holds. More in [vision/README.md](vision/README.md#how-it-works).

## Build it

<img src="docs/images/exploded.jpg" alt="Exploded view of the balancer with all parts named" width="900">

Motor, board, belt and power supply come from an old Artillery Sidewinder X1. Everything else is printed or from the hardware store. The belt and the M3 screws are left out of the picture.

| Step | What you do | Guide |
|---|---|---|
| 1 | Get the parts and tools | [Bill of materials](docs/BOM.md) |
| 2 | Print the 9 parts, base plate in PETG, the rest in PLA | [Printing](docs/printing.md), [STL files](STL) |
| 3 | Cut the rods, put the beam, axle and belt together | [Assembly](docs/assembly.md) |
| 4 | Connect motor, power and USB | [Wiring](docs/assembly.md#6-wiring) |
| 5 | Calibrate the camera and the beam, then balance | [Quick start](#quick-start) |

Curious why it is built this way? The [design notes](docs/design-notes.md) explain it.

<img src="docs/images/drive.jpg" alt="Hub, belt drive and control board" width="900">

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

## Files

| Path | Content |
|---|---|
| `Ballbalancer_V2.iam` | main assembly (Autodesk Inventor 2027). The beam can be dragged within +-15 degrees and springs back to level |
| `Wippe.iam` | beam sub-assembly, the ball can be dragged along the rods |
| `*.ipt` | printed parts, each rebuilt from its parameters by the iLogic rule `Aufbau` |
| `STL/` | print files, already in print orientation |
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

## License

[MIT](LICENSE), for the code, the CAD files and the documentation.
