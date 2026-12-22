# Printing

[Overview](../README.md) · [1. Parts](BOM.md) · **2. Printing** · [3. Assembly](assembly.md) · [4. Software](../vision/README.md) · [Design notes](design-notes.md)

![All printed parts in their print orientation](images/printed_parts.jpg)

The [STL files](../STL) are already in print orientation and need no supports. The number in the file name is how many you need.

| | PLA | PETG (base plate) |
|---|---|---|
| Layer height | 0.2 mm | 0.2 mm |
| Walls | 4 | 4 |
| Top / bottom layers | 5 / 4 | 5 / 4 |
| Infill | 25% gyroid | 25% gyroid |
| Brim | auto | yes |

Printed on a Creality K2 with a 0.4 mm nozzle. Keep the four walls, the screws cut their threads into them.

## Check the fits first

Print one spacer and one end cap, then test:

| Fit | Parameter in Inventor |
|---|---|
| 4 mm rod in the end cap | `RodFit` |
| M3 screw in its 2.7 mm hole | `ScrewPilotD` |
| 608 bearing in the tower | `BrgFit` in `Grundplatte` |

The iLogic rule `Aufbau` rebuilds a part from its parameters.

## Paper

Print the [ArUco markers](print/aruco_markers.pdf) and the [checkerboard](print/checkerboard.pdf) on A4 at 100% ("actual size"). The scale on each sheet must measure 100 mm.
