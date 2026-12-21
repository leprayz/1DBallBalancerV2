# Design notes

Short notes on the decisions behind V2, mostly for myself.

## Why not the V1 mechanics again

V1 used an MG996R servo with a push rod. Two things kept causing trouble there: the backlash in the servo gearbox and the non-linear push rod geometry, which needed a calibration table to get a usable angle. V2 drives the beam directly with a stepper through a belt, so the angle is linear and there is no gear backlash.

## Belt drive

- Ratio 3:1 (20-tooth pulley on the motor, 38.2 mm pitch diameter on the hub). At 1/16 microstepping that is about 0.04 degrees beam angle per microstep.
- The beam only moves +-15 degrees, so the belt doesn't have to run all the way round. It is an open belt, wrapped around a printed post at each end. Both ends are reachable with the beam installed, without tools.
- The belt leaves the hub at +-99 degrees from the direction pointing away from the motor, the anchors sit at +-25 degrees. That leaves about 59 degrees of wrap in reserve at full tilt.
- Tension comes from the slotted motor holes.

## Track

Two 4 mm aluminium rods, 25 mm apart. With this spacing the 40 mm ball sits lower between the rods than on a flat track. Its rolling radius gets smaller, so it accelerates about 20 % slower for the same tilt. That gives the camera (30 fps) a bit more time.

The rods are held in C-shaped clips on the rod holder. The clip openings point toward the ball, so the ball can roll over the middle of the beam with about 0.6 mm clearance.

## Why the hub is two parts

The hub has to be printed on its side because of the belt groove. In that orientation, the upper rod clip would always hang over its own hole. So the rod clamp became a separate part (`Stabhalter`) that is printed flat and screwed onto the hub.

## Printability

All parts were checked so they print without support:

- horizontal holes are teardrop shaped (full 45 degree point, no flat top)
- every overhang is 45 degrees or less, or a short bridge supported on both sides
- no nuts, no inserts: M3 screws cut their thread into 2.7 mm pilot holes

## Sensing and control

Webcam beside the track, looking at the beam from the front. ArUco markers on the end caps give the beam position and angle in every frame, two more on the base give the horizontal reference. The camera doesn't need a fixed mount because of that. The laptop runs the image processing and the controller and sends the target angle to the board over USB. How the controller works is described in [vision/README.md](../vision/README.md#how-it-works).

## Parameters

Each part has an iLogic rule `Aufbau` that rebuilds the whole part from its user parameters (Manage > Parameters). The most important ones:

| Part | Parameter | Meaning |
|---|---|---|
| Grundplatte | `AxleH`, `HubW`, `BrgFit` | axle height, gap between towers, bearing fit |
| Grundplatte | `MotorX`, `MotorH`, `MotorPlateT`, `MotorSlot` | motor position, plate thickness, tension travel |
| Grundplatte | `BoardW`, `BoardL`, `BoardHoleDX`, `BoardHoleDY` | control board size and hole pattern |
| Nabe | `Ratio`, `AnchorAng`, `AnchorPostD` | belt ratio, anchor position, post diameter |
| Stabhalter / Endkappe | `RodD`, `RodFit`, `RodSpacing` | rod diameter, fit and spacing |
| all | `ScrewPilotD` | pilot hole for M3 |

Some values exist in several parts (`HubW`, `RodSpacing`, `HolderScrewX/Y`) and have to be changed in each of them.
