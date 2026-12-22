<div align="center">

# 1D Ball Balancer V2

**A webcam, a stepper motor and a laptop keep a table tennis ball where you want it.**

Built by **Robert Kruckenhauser** · [LinkedIn](https://www.linkedin.com/in/robert-kruckenhauser-477a55371/) · [Email](mailto:rob.kruckenhauser@gmail.com)

![Python](https://img.shields.io/badge/Python-3.10+-3776AB?logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-ArUco-5C3EE8?logo=opencv&logoColor=white)
![Arduino](https://img.shields.io/badge/Arduino-Mega_2560-00878F?logo=arduino&logoColor=white)
![Inventor](https://img.shields.io/badge/CAD-Inventor_2027-F9B52B)
[![License: MIT](https://img.shields.io/badge/License-MIT-green)](LICENSE)

<img src="docs/images/push.webp" alt="A hand pushes the ball to both ends of the beam, and the balancer brings it back" width="900">

<sub>Pushed all the way to both ends, back near the middle in 1.4 and 3 seconds. Real speed.</sub>

[In action](#in-action) · [How it works](#how-it-works) · [What's inside](#whats-inside) · [Mechanics](#mechanics) · [Build it](#build-it)

</div>

One webcam sees the beam and the ball, a laptop decides, and a stepper from an old 3D printer tilts the beam. There is no sensor on the beam, and the controller tunes itself.

| 1.2 mm | 3.7 mm | 5 min |
|:---:|:---:|:---:|
| rms error while holding the ball still | largest overshoot in steps of 30 to 90 mm | auto-tune on the real hardware |

## In action

<img src="docs/images/dashboard.webp" alt="Dashboard recording: the ball follows setpoint steps" width="900">

Live dashboard on the real balancer. Click on the beam and the ball goes there.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/steps_dark.png">
  <img src="docs/images/steps_light.png" alt="Ball position over time for setpoint steps, before and after auto-tune" width="900">
</picture>

Auto-tune cut the error left at the end of each step from about 3.7 to 1.4 mm.

## How it works

<img src="docs/images/setup.jpg" alt="The whole setup: webcam in front, balancer at the back, laptop with the live dashboard" width="900">

That is everything: a webcam, a laptop and the balancer.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/loop_dark.svg">
  <img src="docs/images/loop_light.svg" alt="Control loop: webcam, tracker, estimator, PID, board and motor, beam and ball" width="900">
</picture>

Together, camera and motor are almost 0.2 s late. A model of the ball and the motor predicts where the ball will be, and the PID acts on that. More in the [software guide](vision/README.md#how-it-works).

## What's inside

| Area | In this project |
|---|---|
| **Mechanics** | Parametric Inventor model, 9 printed parts without supports, 3:1 belt drive without gear backlash |
| **Firmware** | C++ on an ATmega2560: 20 kHz step timer, acceleration-limited motion, watchdog |
| **Vision** | ArUco markers followed with sub-pixel image alignment, angle in 3D, ball found by colour |
| **Control** | Extended Kalman filter, delay prediction, PID with feed-forward |
| **Auto-tune** | Gaussian process search that only keeps gains that beat the old ones |
| **Tools** | Full-screen live dashboard and a simulator fitted to recorded runs |

## Mechanics

<img src="docs/images/drive.jpg" alt="The balancer: ball on two aluminium rods, blue hub, belt drive and control board" width="900">

Designed in Inventor ([CAD files](cad)). A 3:1 belt turns the beam on two ball bearings, and all parts print without supports. The motor, board, belt and power supply come from an old Artillery Sidewinder X1.

<img src="docs/images/turntable.webp" alt="Turning 3D model of the balancer with the ball rolling on the beam" width="900">

<img src="docs/images/exploded.jpg" alt="Exploded view of the balancer with all parts named" width="900">

### What changed from V1

[V1](https://github.com/leprayz/1DBallBalancer) had backlash in the servo and a push rod that made the angle non-linear. V2 fixes both. The reasons behind each choice are in the [design notes](docs/design-notes.md).

| | V1 | V2 |
|---|---|---|
| Actuator | MG996R servo, push rod | NEMA 17, 3:1 GT2 belt |
| Track | curved printed channel | two aluminium rods |
| Sensor | VL53L0X time-of-flight, IMU | webcam, ArUco markers |
| Controller | ESP32-S3 | laptop, MKS Gen L (reused) |
| Pivot | servo horn | M8 axle in two 608 bearings |

## Build it

1. **Get the parts:** [bill of materials](docs/BOM.md)
2. **Print:** [STL files](STL) and [settings](docs/printing.md), [ArUco markers](docs/print/aruco_markers.pdf) and [checkerboard](docs/print/checkerboard.pdf) on paper
3. **Assemble and wire:** [assembly guide](docs/assembly.md)
4. **Calibrate and balance:** [software guide](vision/README.md)

## License

[MIT](LICENSE)
