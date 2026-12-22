# Design notes

[Overview](../README.md) · [1. Parts](BOM.md) · [2. Printing](printing.md) · [3. Assembly](assembly.md) · [4. Software](../vision/README.md) · **Design notes**

Why things are the way they are.

**Belt instead of servo.** V1 used a servo with a push rod. Its gearbox had backlash and the push rod made the angle non-linear. A stepper with a 3:1 belt has neither, and moves the beam 0.0375° per microstep.

**Open belt.** The beam only turns ±15°, so the belt doesn't need to be a loop. Both ends wrap around printed posts in the hub and can be reached with the beam installed.

**Two rods as a track.** The ball sits between two 4 mm rods, 25 mm apart. That guides it without walls and makes it roll about 15% slower than on a flat surface, which gives the camera more time.

**Hub in two parts.** The belt groove needs the hub printed on its side, but then a rod clip would hang in the air. So the rod holder is its own part, printed flat.

**No supports, no inserts.** Horizontal holes are teardrop shaped, overhangs stay at 45° or are short bridges, and the screws cut their own threads.

**Camera instead of sensors.** The markers on the end caps give the beam angle, the two on the base give the reference. The camera can stand anywhere in front of the beam, and nothing on the beam needs a wire.

**Laptop thinks, board moves.** The laptop sends target angles over USB. The board only makes smooth, limited moves, and stops if the laptop goes quiet.

## Main CAD parameters

Every part rebuilds from its user parameters with the iLogic rule `Aufbau`.

| Part | Parameter | Meaning |
|---|---|---|
| Base plate | `AxleH`, `HubW`, `BrgFit` | axle height, gap between the towers, bearing fit |
| Base plate | `MotorX`, `MotorH`, `MotorPlateT`, `MotorSlot` | motor position, plate thickness, tension travel |
| Base plate | `BoardW`, `BoardL`, `BoardHoleDX`, `BoardHoleDY` | control board size and holes |
| Hub | `Ratio`, `AnchorAng`, `AnchorPostD` | belt ratio, belt posts |
| Rod holder, end cap | `RodD`, `RodFit`, `RodSpacing` | rod size, fit and spacing |
| All | `ScrewPilotD` | hole for M3 screws |

`HubW`, `RodSpacing` and `HolderScrewX/Y` exist in several parts and must be changed in each.
