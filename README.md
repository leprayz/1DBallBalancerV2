# 1D Ball Balancer V2

A ball-on-beam balancer: a stepper motor tilts a two-rod track to keep a table tennis ball at a set position. This is the second version of my [1D Ball Balancer](https://github.com/leprayz/1DBallBalancer). Most of the hardware comes from an old Artillery Sidewinder X1 3D printer.

![Beam tilting while the ball rolls](docs/images/tilt.gif)

**Status:** built and balancing. A webcam watches the beam, a laptop runs the controller, the board drives the motor.

## Overview

- NEMA 17 stepper drives the beam through an open GT2 belt at 3:1, so there is no servo backlash and the angle is linear
- Track made of two 4 mm anodised aluminium rods, 400 mm long, tilting +-15 degrees
- MKS Gen L control board (ATmega2560) from the Sidewinder
- Ball position and beam angle from a webcam (OpenCV, ArUco markers on the end caps and the base)
- PID on a predicted ball position, which makes up for the camera delay, with a full-screen dashboard and automatic tuning, see [vision/](vision/README.md)
- Base plate printed in PETG, all other parts in PLA, everything prints without support
- Only a few standard parts to buy (aluminium rod, M8 bolt, screws), the rest is reused

| | |
|---|---|
| Usable track length | about 330 mm |
| Tilt range | +-15 degrees |
| Beam angle per microstep | 0.0375 degrees (1/16 microstepping, 3:1) |
| Footprint (base plate) | 226 x 130 mm |
| Printed parts | 9 (5 different) |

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

## Pictures

| | |
|---|---|
| ![Assembly](docs/images/assembly_iso.png) | ![Belt drive](docs/images/hub_detail.png) |
| ![Front view](docs/images/front_view.png) | ![Top view](docs/images/top_view.png) |

![Turntable](docs/images/orbit.gif)

All pictures are renders from the Inventor model. Orange = PLA, dark grey = PETG.

## Documentation

- [Running the balancer](vision/README.md): camera, calibration, dashboard, auto-tune
- [Bill of materials](docs/BOM.md)
- [Printing](docs/printing.md)
- [Assembly](docs/assembly.md), including how to cut the aluminium rods
- [Design notes](docs/design-notes.md), why things are the way they are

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

| | V1 | V2 |
|---|---|---|
| Actuator | MG996R servo + push rod | NEMA 17 + GT2 belt 3:1 |
| Track | curved printed channel | 2 aluminium rods |
| Board | ESP32-S3 | MKS Gen L (reused) |
| Sensor | VL53L0X time-of-flight + IMU | webcam + ArUco markers |
| Pivot | servo horn | M8 axle in two 608 bearings |

## Open points

- The board hole pattern (102 x 76 mm) comes from a third-party manual, not from measuring my board.
- Fits are untested. Print one end cap and one spacer first, see [printing.md](docs/printing.md).
