# Printing

![All printed parts in their print orientation](images/printed_parts.jpg)

All parts print without support. I checked this twice: once with a face-by-face overhang check in Inventor, and once with a small layer-slicing script that looks for regions that start in mid-air. The largest remaining unsupported span is the ceiling of the two belt-anchor slots in the hub (5.8 mm, supported on both sides).

The print files are in [STL/](../STL), the number in each file name says how many you need. They are already in print orientation:

| Part | Orientation on the bed | Material |
|---|---|---|
| Grundplatte | flat, towers pointing up | PETG |
| Nabe | on its side (axle hole vertical) | PLA |
| Stabhalter | flat, rod clips pointing up | PLA |
| Endkappe | on the bottom face (the side with the screw holes) | PLA |
| Distanzring | flat | PLA |

The holes that end up horizontal in print (bearing seats, rod holes, motor hole) are teardrop shaped on purpose.

## Settings I use (Creality K2, 0.4 mm nozzle)

| | PLA | PETG (base plate) |
|---|---|---|
| Layer height | 0.2 mm | 0.2 mm |
| Walls | 4 | 4 |
| Top / bottom layers | 5 / 4 | 5 / 4 |
| Infill | 25 % gyroid | 25 % gyroid |
| Nozzle / bed | 220 / 50 °C | slicer default for your PETG |
| Brim | auto | yes, the plate is 226 mm long |
| Elephant foot compensation | 0.15 mm | 0.15 mm |
| Support | off | off |

Four walls matter more than infill here: the screws cut their threads into the walls around the pilot holes.

## Fits to check first

Print one `Distanzring` and one `Endkappe` before the big parts and test:

- 4 mm rod in the end cap hole (parameter `RodFit`, default 0.15 mm)
- M3 screw in a 2.7 mm pilot hole (parameter `ScrewPilotD`, 2.5 = tighter, 2.8 = easier)
- 608 bearing in the tower seat (parameter `BrgFit` in `Grundplatte`, default +0.15 mm)

Every part rebuilds from its user parameters (iLogic rule `Aufbau`), so a fit change is one parameter edit.
