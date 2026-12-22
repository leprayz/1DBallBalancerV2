# Assembly

[Overview](../README.md) · [1. Parts](BOM.md) · [2. Printing](printing.md) · **3. Assembly** · [4. Software](../vision/README.md) · [Design notes](design-notes.md)

![Exploded view](images/exploded.jpg)

The belt and the M3 screws are left out of the picture. Only the paper markers are glued, everything else comes apart again.

## 1. Rods

Cut two 400 mm pieces with a fine hacksaw or a small pipe cutter. File the ends flat and break the edges, so they slide into the end caps.

## 2. Base plate

- Press a 608 bearing into each tower from the outside.
- Mount the motor with 4 x M3 x 8. Leave the screws loose, the slots set the belt tension later.
- Put the pulley on the shaft, in line with the groove of the hub.
- Screw the control board onto the four standoffs (4 x M3 x 8).

## 3. Beam

- Screw the rod holder onto the hub (2 x M3 x 12, countersunk).
- Press both rods into the clips from above.
- Push an end cap onto each end and clamp each rod with an M3 x 8 from below.

## 4. Axle

Hold the beam between the towers and push the bolt through in this order:

bolt head, spacer, bearing, spacer, **hub**, spacer, bearing, spacer, nut

Tighten until nothing slides sideways. The beam must still turn freely.

## 5. Belt

The belt is open, each end wraps around a post inside the hub.

1. Hold the beam level. Push one end into its slot, around the post and back out, then fix it with a cable tie.
2. Run the belt around the pulley, teeth inwards, and fix the other end the same way.
3. Push the motor away until the belt is tight, then tighten its screws.

<img src="images/belt_drive.jpg" alt="Belt from the hub to the motor pulley" width="640">

## 6. Markers

Cut out one set of the [ArUco markers](print/aruco_markers.pdf) and glue them on upright, on the side that faces the camera:

| ID | Place, as the camera sees it |
|---|---|
| 0 | left end cap |
| 1 | right end cap |
| 2 | left tab on the base |
| 3 | right tab on the base |

<img src="images/station.jpg" alt="All four markers in place, seen from the camera side" width="640">

## 7. Wiring

![Wiring](images/wiring.svg)

- The motor goes into the **X** socket, with the driver set to 1/16 microsteps.
- Always switch the power off before you plug or unplug the motor, or the driver can die.
- If the beam turns the wrong way, leave the cable alone. `beam_calibrate.py` corrects it.

## 8. Check

Tilt the beam by hand to both ends (±15°). Nothing may rub, and the ball must roll over the rod holder without touching it.

Next: [calibrate and balance](../vision/README.md)
