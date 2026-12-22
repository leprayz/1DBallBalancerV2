# Bill of materials

[Overview](../README.md) · **1. Parts** · [2. Printing](printing.md) · [3. Assembly](assembly.md) · [4. Software](../vision/README.md) · [Design notes](design-notes.md)

## Printed parts

| Part | File | Qty | Material |
|---|---|---|---|
| Base plate with towers and motor plate | [`Grundplatte`](../STL/Grundplatte_1x.stl) | 1 | PETG |
| Hub / belt spool | [`Nabe`](../STL/Nabe_1x.stl) | 1 | PLA |
| Rod holder | [`Stabhalter`](../STL/Stabhalter_1x.stl) | 1 | PLA |
| End cap | [`Endkappe`](../STL/Endkappe_2x.stl) | 2 | PLA |
| Spacer | [`Distanzring`](../STL/Distanzring_4x.stl) | 4 | PLA |

The base plate is 226 x 130 mm and PETG because the motor gets warm. Settings are in [printing.md](printing.md).

## Hardware

| Part | Qty | Used for |
|---|---|---|
| Aluminium rod 4 mm, 1 m | 1 | track, cut into 2 x 400 mm |
| Hex bolt M8 x 80 and nyloc nut | 1 | axle |
| Bearing 608ZZ | 2 | axle |
| Socket head screw M3 x 8 | 12 | motor, end caps, control board (4 each) |
| Countersunk screw M3 x 12 | 2 | rod holder |
| Cable tie, 2.5 mm wide | 2 | belt ends |
| Table tennis ball 40 mm, green | 1 | |

The M3 screws cut their own thread into the plastic, no nuts or inserts needed.

## From the old printer (Sidewinder X1)

| Part | Notes |
|---|---|
| NEMA 17 stepper | |
| MKS Gen L board with stepper drivers | hole pattern 102 x 76 mm, check yours before printing |
| GT2 pulley, 20 teeth, 5 mm bore | |
| GT2 belt, 6 mm | about 300 mm |
| 24 V power supply | |

## Electronics and paper

| Part | Notes |
|---|---|
| USB webcam | 640 x 480 at 25 to 30 fps is enough |
| Laptop | Windows, Python 3.10 or newer |
| USB cable | laptop to board |
| [ArUco markers](print/aruco_markers.pdf) | A4, one set is four markers |
| [Checkerboard](print/checkerboard.pdf) | A4, for the camera calibration |

## Tools

Hacksaw or small pipe cutter, flat file, 2 and 2.5 mm hex keys, two 13 mm spanners, side cutter.
