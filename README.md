<div align="center">

# 1D Ball Balancer V2

**A webcam, a stepper motor and a laptop keep a table tennis ball where you want it.**

Built by **Robert Kruckenhauser** · [LinkedIn](https://www.linkedin.com/in/robert-kruckenhauser-477a55371/) · [Email](mailto:rob.kruckenhauser@gmail.com)

![Python](https://img.shields.io/badge/Python-3.10+-3776AB?logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-ArUco-5C3EE8?logo=opencv&logoColor=white)
![Arduino](https://img.shields.io/badge/Arduino-Mega_2560-00878F?logo=arduino&logoColor=white)
![Inventor](https://img.shields.io/badge/CAD-Inventor_2027-F9B52B)
[![License: MIT](https://img.shields.io/badge/License-MIT-green)](LICENSE)

<img src="docs/images/station.jpg" alt="The balancer holding a green ball on its two-rod beam" width="900">

[In action](#in-action) · [What's inside](#whats-inside) · [How it works](#how-it-works) · [Build it](#build-it)

</div>

One webcam sees the beam and the ball, a laptop decides, and a stepper from an old 3D printer tilts the beam. There is no sensor on the beam, and the controller tunes itself.

| | |
|---|---|
| **1.2 mm** | rms error while holding the ball still, in the middle or 60 mm off |
| **3.7 mm** | largest overshoot in setpoint steps of 30 to 90 mm |
| **5 min** | for the auto-tune to find P, I and D on the real hardware |

## In action

<img src="docs/images/dashboard.gif" alt="Dashboard recording: the ball follows setpoint steps" width="900">

Click on the beam and the ball goes there.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/steps_dark.png">
  <img src="docs/images/steps_light.png" alt="Ball position over time for setpoint steps, before and after auto-tune" width="900">
</picture>

Auto-tune cut the error left at the end of each step from about 3.7 to 1.4 mm.

## What's inside

| | |
|---|---|
| **Mechanics** | Parametric Inventor model, 9 printed parts without supports, 3:1 belt drive without gear backlash |
| **Firmware** | C++ on an ATmega2560: 20 kHz step timer, acceleration-limited motion, watchdog |
| **Vision** | ArUco markers followed with sub-pixel image alignment, angle in 3D, ball found by colour |
| **Control** | Extended Kalman filter, delay prediction, PID with feed-forward |
| **Auto-tune** | Gaussian process search that only keeps gains that beat the old ones |
| **Tools** | Full-screen live dashboard and a simulator fitted to recorded runs |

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

Camera and motor are about 0.1 s late. A model of the ball and the motor predicts where the ball will be, and the PID acts on that. More in [vision/README.md](vision/README.md#how-it-works).

## Build it

<img src="docs/images/exploded.jpg" alt="Exploded view of the balancer with all parts named" width="900">

Motor, board, belt and power supply come from an old Artillery Sidewinder X1. The rest is printed or from the hardware store.

1. **Get the parts:** [bill of materials](docs/BOM.md)
2. **Print:** [STL files](STL) and [settings](docs/printing.md), [ArUco markers](docs/print/aruco_markers.pdf) and [checkerboard](docs/print/checkerboard.pdf) on paper
3. **Assemble and wire:** [assembly guide](docs/assembly.md)
4. **Calibrate and balance:** [software guide](vision/README.md)

<img src="docs/images/drive.jpg" alt="Hub, belt drive and control board" width="900">

<details>
<summary><b>CAD pictures</b></summary>
<br>

| | |
|---|---|
| ![Beam tilting while the ball rolls](docs/images/tilt.gif) | ![Turntable](docs/images/orbit.gif) |
| ![Assembly](docs/images/assembly_iso.png) | ![Belt drive](docs/images/hub_detail.png) |
| ![Front view](docs/images/front_view.png) | ![Top view](docs/images/top_view.png) |

</details>

## What changed from V1

[V1](https://github.com/leprayz/1DBallBalancer) had backlash in the servo and a push rod that made the angle non-linear. V2 fixes both. The reasons behind each choice are in the [design notes](docs/design-notes.md).

| | V1 | V2 |
|---|---|---|
| Actuator | MG996R servo, push rod | NEMA 17, 3:1 GT2 belt |
| Track | curved printed channel | two aluminium rods |
| Sensor | VL53L0X time-of-flight, IMU | webcam, ArUco markers |
| Controller | ESP32-S3 | laptop, MKS Gen L (reused) |
| Pivot | servo horn | M8 axle in two 608 bearings |

## License

[MIT](LICENSE)
