BALL-ON-PLATE PLATFORM: 3D PRINT FILES
======================================
VERSION 2: square 180 x 180 mm plate with no touch panel pocket (camera tracking).
SERVO BRACKET IS NOT FINAL: only the body width (20.16 mm) is updated. Do not print it
until the body length and ear hole spacing are confirmed. If they differ, edit the numbers at the
top of ballplate.py and run:  pip install cadquery ; python3 ballplate.py

PRINT LIST (PLA, 0.2 mm layers, 3 to 4 walls, 20 to 30 percent infill, no supports)
  1_plate_print_face_down.stl   x1  180 x 180 x 36.5 mm  flat top side on the bed
  2_frame.stl                   x1  180 x 180 x 8 mm     ball fence
  3_base.stl                    x1  160 x 150 x 6 mm     counterbores face the bed
  4_post.stl                    x1  40 x 40 x 73.5 mm    stands upright
  5_servo_bracket_print_2.stl   x2  64 x 42 x 30 mm      same part for X and Y
Largest part needs a 180 x 180 mm bed. .step files are the same parts for Fusion 360 / Onshape.
BallPlate_assembly.step shows everything in place (servos and rods are reference only).

HARDWARE TO BUY
  1x  universal joint, 6 mm bore both ends, about 23 mm long
  2x  6 mm pin, about 22 mm long (dowel pin or cut 6 mm rod), one in the post, one in the plate boss
  4x  M3 ball link (RC car style)
  2x  M3 threaded rod, about 40 mm (ball center to ball center = 60 mm)
  M3 socket head screws + nuts: 12x M3x12 (base to post and brackets, heads sit in the
  counterbores under the base), 8x M3x12 (servo ears), 4x M3x20 (frame to plate),
  4x M3x14 (ball links to tabs and horns), 2x M3x6 (set screws on the pins)

ASSEMBLY
  1. Bolt the post and both brackets to the base. Bracket slots give +/- 5 mm of adjustment.
  2. Push each servo through its bracket from the front, shaft end toward the outside, and bolt the ears.
  3. Pins into post and plate boss, U-joint between them, tighten set screws.
  4. Command both servos to center (1500 us) BEFORE fitting the horns. Fit each horn horizontal,
     pointing away from the post. Use the horn hole 16 mm from the shaft.
  5. Push rods: horn hole up to the plate tab. Adjust rod length until the plate is level.
  6. Screw the frame on.

GEOMETRY
  Push-rod attach radius 65 mm, horn radius 16 mm: about +/- 14 degrees max tilt.
  Limit the servos in software to about +/- 10 degrees of plate tilt.
  Pivot height 85 mm, plate surface 114.5 mm above the base.
