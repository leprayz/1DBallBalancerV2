# Assembly

Rough order. Nothing here is glued, everything can be taken apart again.

![Exploded view](images/exploded.jpg)

The belt and the M3 screws are left out of the picture.

## 1. Cut the rods

The track is two 400 mm pieces cut from one 1 m aluminium rod (4 mm, anodised). Aluminium this thin is soft and easy to cut.

- Put masking tape around the rod at 400 mm and mark the cut on the tape. The tape also protects the anodised surface.
- Clamp the rod in a vice between two pieces of wood or folded cardboard so the jaws don't dent it.
- Cut with a junior hacksaw (fine blade, 32 TPI) using light strokes. A small pipe cutter (the kind for 3-22 mm copper pipe) also works on solid 4 mm aluminium and gives a cleaner, square end: tighten a little every turn.
- File the ends flat and take the sharp edge off with a few strokes at an angle. A clean end slides into the end caps much more easily.
- Hold both rods next to each other and check they are the same length (within about 0.5 mm).

The remaining 200 mm is a spare.

## 2. Base plate

- Press a 608 bearing into each tower from the outside. The seat has a shoulder on the inside, so the bearing can only go in one way.
- Mount the NEMA 17 to the motor plate with 4 x M3 x 8. The holes are slots - leave the screws loose for now, they set the belt tension later.
- Push the GT2 pulley onto the motor shaft, set screw on the flat of the shaft. Line it up by eye with the groove of the hub (the middle of the towers).
- Screw the control board onto the four standoffs (4 x M3 x 8).

## 3. Beam

- Screw the rod holder (`Stabhalter`) onto the flat seat of the hub (`Nabe`) with the two countersunk M3 x 12.
- Snap both rods into the clips of the rod holder from above. The clip opening faces the ball path, so the rods press in with a small click.
- Slide an end cap onto each end of the rods (16 mm deep) and tighten one M3 x 8 from below per rod. The screw tip presses the rod against the top of the hole.

![Hub detail](images/hub_detail.png)

## 4. Axle

Put the beam between the towers and push the M8 bolt through, in this order:

bolt head - spacer - bearing - spacer - hub - spacer - bearing - spacer - nyloc nut

Tighten the nut until the stack is clamped. The beam has to turn freely in the bearings, and the hub must not slide sideways.

## 5. Belt

The belt is open, not a loop. Each end is wrapped around a printed post inside the hub.

1. Hold the beam level.
2. Push one belt end into an anchor slot, around the post and back out next to itself. Pull it tight and put a cable tie around both layers.
3. Run the belt around the motor pulley (teeth facing in) and back to the second slot. Pull it tight by hand and fix it the same way.
4. Slide the motor away from the axle in its slots until the belt is tight and gives a low note when you pluck it, then tighten the 4 motor screws. Don't overdo it, PETG and PLA creep under constant load.
5. Cut the belt tails, leaving about 10 mm.

![Drive side](images/drive_front_left.png)

## 6. Wiring

![Wiring](images/wiring.svg)

- Switch the power supply off before you plug or unplug the motor. Pulling the plug under power can destroy the stepper driver.
- The motor goes into the **X** socket. The driver is set to 1/16 microstepping, the firmware counts on that.
- Check + and - at the board's power input before you switch on.
- There is no endstop. The beam angle comes from the camera when the balancer starts.
- If the beam turns the wrong way, leave the cable alone: `beam_calibrate.py` measures the direction and saves it.

## 7. Check

- Tilt the beam by hand to both ends (+-15 degrees). Nothing should rub, the belt stays in the groove.
- Roll the ball from end to end. It passes over the rod holder without touching it.
- The pulley turns three times as far as the beam (3:1).

![Front view](images/front_view.png)
