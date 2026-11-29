# CAD files: ball-on-plate platform

The platform as designed for 3D printing (version 2: square 180 × 180 mm plate, no touch-panel pocket, for camera tracking). The `.step` files open in any CAD tool, such as Fusion 360, SolidWorks or Onshape. `BallPlate_assembly.step` shows every part in place (the servos and rods are reference only). `preview.png` shows four views of the assembly.

We ended up building the platform by hand instead of printing it (see the main README), so these files are the design reference, not the as-built dimensions.

## Print list

PLA, 0.2 mm layers, 3 to 4 walls, 20 to 30% infill, no supports.

| File | Qty | Size | Orientation |
| --- | --- | --- | --- |
| `1_plate_print_face_down.stl` | 1 | 180 × 180 × 36.5 mm | flat top side on the bed |
| `2_frame.stl` | 1 | 180 × 180 × 8 mm | ball fence |
| `3_base.stl` | 1 | 160 × 150 × 6 mm | counterbores face the bed |
| `4_post.stl` | 1 | 40 × 40 × 73.5 mm | upright |
| `5_servo_bracket_print_2.stl` | 2 | 64 × 42 × 30 mm | same part for X and Y |

The largest part needs a 180 × 180 mm bed. The servo pocket is sized for a 20.16 mm body width; check the body length and ear-hole spacing against your servos before printing the brackets.

## Hardware

* 1 × universal joint, 6 mm bore both ends, about 23 mm long
* 2 × 6 mm pin, about 22 mm long (dowel pin or cut 6 mm rod): one in the post, one in the plate boss
* 4 × M3 ball link (RC car style)
* 2 × M3 threaded rod, about 40 mm (ball center to ball center = 60 mm)
* M3 socket head screws and nuts: 12 × M3x12 (base to post and brackets), 8 × M3x12 (servo ears), 4 × M3x20 (frame to plate), 4 × M3x14 (ball links to tabs and horns), 2 × M3x6 (set screws on the pins)

## Assembly

1. Bolt the post and both brackets to the base. The bracket slots give ±5 mm of adjustment.
2. Push each servo through its bracket from the front, shaft toward the outside, and bolt the ears.
3. Fit the pins into the post and the plate boss, put the U-joint between them and tighten the set screws.
4. Command both servos to center (1500 µs) before fitting the horns. Fit each horn horizontal, pointing away from the post, using the hole 16 mm from the shaft.
5. Connect the push rods from the horn to the plate tab and adjust their length until the plate is level.
6. Screw the frame on.

## Geometry

* Push-rod attach radius 65 mm, horn radius 16 mm: about ±14° maximum tilt.
* Limit the servos in software to about ±10° of plate tilt.
* Pivot height 85 mm; plate surface 114.5 mm above the base.
