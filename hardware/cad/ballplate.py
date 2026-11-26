"""
Ball-on-plate balancing platform, parametric CAD (CadQuery).
Run:  python3 ballplate.py     -> writes STL + STEP files into ./out
All dimensions in mm. Change the numbers in PARAMETERS and re-run.

Assembly coordinates: origin on the base top surface, directly under the pivot.
X = long side of the plate, Y = short side, Z = up.
"""
import os
import cadquery as cq

# ----------------------------- PARAMETERS -----------------------------
# Touch panel (Adafruit 1676, 7 in. 4-wire): MEASURE YOURS and update
PANEL_L, PANEL_W = 165.0, 105.0   # outer size
PANEL_CLEAR = 0.5                 # gap per side between panel and frame
# Plate
PLATE_L, PLATE_W, PLATE_T = 180.0, 180.0, 4.0   # free size, no touch panel (camera tracking)
FENCE_T = 8.0                     # width of the ball fence ring
RIB_H, RIB_T = 6.0, 3.0
FRAME_H = 8.0                     # ball fence height above plate surface
TUNNEL_W, TUNNEL_H = 30.0, 2.0    # slot under the frame for the panel tail
# Pivot (6 mm bore universal joint, about 23 mm long, with 6 mm pins)
PIN_D = 6.2                       # socket for a 6 mm pin
PIN_DEPTH = 12.0
UJOINT_LEN = 23.0
BOSS_D, BOSS_H = 18.0, 14.0
# Linkage
L_ARM = 65.0                      # pivot to push-rod attach point (both axes)
HORN_R = 16.0                     # servo horn hole radius used
ROD_CC = 60.0                     # push-rod length, ball center to ball center
TAB_W, TAB_T = 14.0, 8.0
# MG996R servo: MEASURE YOURS and update
SERVO_L, SERVO_W = 40.7, 20.16     # body length and width
SERVO_CLEAR = 0.7                 # total clearance added to the cutout
EAR_HOLE_DX, EAR_HOLE_DZ = 49.5, 10.0
SHAFT_OFFSET = 10.15              # shaft center from body center, along length
EAR_BOTTOM = 27.5                 # body bottom to underside of mounting ears
# Bracket
BR_W, BR_H, BR_T = 64.0, 42.0, 5.0
FOOT_D = 25.0
SHAFT_Z = 25.0                    # servo shaft height above base top
FACE_Y = -33.0                    # front face of the X bracket
# Base
BASE_T = 6.0
BASE_X0, BASE_X1, BASE_Y0, BASE_Y1 = -75.0, 85.0, -75.0, 75.0
# Fasteners
M3 = 3.2                          # M3 clearance hole
M3_TAP = 2.8                      # M3 self-tapping hole in plastic
CBORE_D, CBORE_H = 6.5, 3.0       # M3 socket head counterbore

# ----------------------------- DERIVED -----------------------------
Z_PIVOT = SHAFT_Z + ROD_CC                      # U-joint center height
Z_POST_TOP = Z_PIVOT - UJOINT_LEN / 2
Z_UNDER = Z_PIVOT + UJOINT_LEN / 2 + BOSS_H     # plate underside
Z_TOP = Z_UNDER + PLATE_T                       # plate top surface
SERVO_CX = L_ARM - HORN_R - SHAFT_OFFSET        # servo body center (X bracket)
POCKET_L, POCKET_W = PLATE_L - 2 * FENCE_T, PLATE_W - 2 * FENCE_T   # opening inside the fence
CORNER_X = (POCKET_L / 2 + PLATE_L / 2) / 2
CORNER_Y = (POCKET_W / 2 + PLATE_W / 2) / 2


def box(x0, x1, y0, y1, z0, z1):
    return (cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0)
            .translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)))


def zcyl(d, z0, z1, x=0, y=0):
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(d / 2).extrude(z1 - z0)


def xcyl(d, x0, x1, y, z):
    return cq.Workplane("YZ").workplane(offset=x0).center(y, z).circle(d / 2).extrude(x1 - x0)


def ycyl(d, y0, y1, x, z):
    # XZ workplane normal is -Y, so extrude both ways around the middle
    return (cq.Workplane("XZ").workplane(offset=-(y0 + y1) / 2).center(x, z)
            .circle(d / 2).extrude((y1 - y0) / 2, both=True))


# ----------------------------- PLATE -----------------------------
def make_plate():
    p = box(-PLATE_L / 2, PLATE_L / 2, -PLATE_W / 2, PLATE_W / 2, Z_UNDER, Z_TOP)
    zr0, zr1 = Z_UNDER - RIB_H, Z_UNDER
    # perimeter rib, sits under the panel edge
    rl, rw = PLATE_L - 20, PLATE_W - 20
    ring = box(-rl / 2, rl / 2, -rw / 2, rw / 2, zr0, zr1).cut(
        box(-rl / 2 + RIB_T, rl / 2 - RIB_T, -rw / 2 + RIB_T, rw / 2 - RIB_T, zr0 - 1, zr1 + 1))
    p = p.union(ring)
    for y in (0, -40, 40):
        p = p.union(box(-rl / 2, rl / 2, y - RIB_T / 2, y + RIB_T / 2, zr0, zr1))
    for x in (0, -40, 40):
        p = p.union(box(x - RIB_T / 2, x + RIB_T / 2, -rw / 2, rw / 2, zr0, zr1))
    # center boss for the upper joint pin
    p = p.union(zcyl(BOSS_D, Z_UNDER - BOSS_H, Z_UNDER))
    # push-rod tabs: hole center is level with the pivot
    zt0 = Z_PIVOT - 7
    p = p.union(box(L_ARM - TAB_W / 2, L_ARM + TAB_W / 2, -TAB_T / 2, TAB_T / 2, zt0, Z_UNDER))
    p = p.union(box(-TAB_T / 2, TAB_T / 2, L_ARM - TAB_W / 2, L_ARM + TAB_W / 2, zt0, Z_UNDER))
    p = p.cut(ycyl(M3, -TAB_T, TAB_T, L_ARM, Z_PIVOT))
    p = p.cut(xcyl(M3, -TAB_T, TAB_T, L_ARM, Z_PIVOT))
    # pin socket and set-screw hole
    p = p.cut(zcyl(PIN_D, Z_UNDER - BOSS_H - 0.01, Z_UNDER - BOSS_H + PIN_DEPTH))
    p = p.cut(ycyl(M3_TAP, -BOSS_D / 2 - 1, 0, 0, Z_UNDER - BOSS_H + PIN_DEPTH / 2))
    # frame screw holes
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = p.cut(zcyl(M3, Z_UNDER - 1, Z_TOP + 1, sx * CORNER_X, sy * CORNER_Y))
    return p


# ----------------------------- FRAME (ball fence) -----------------------------
def make_frame():
    z0, z1 = Z_TOP, Z_TOP + FRAME_H
    f = box(-PLATE_L / 2, PLATE_L / 2, -PLATE_W / 2, PLATE_W / 2, z0, z1).cut(
        box(-POCKET_L / 2, POCKET_L / 2, -POCKET_W / 2, POCKET_W / 2, z0 - 1, z1 + 1))
    for sx in (-1, 1):
        for sy in (-1, 1):
            f = f.cut(zcyl(M3, z0 - 1, z1 + 1, sx * CORNER_X, sy * CORNER_Y))
    return f


# ----------------------------- POST -----------------------------
def make_post():
    p = box(-20, 20, -20, 20, 0, 5)
    p = p.union(zcyl(20, 0, Z_POST_TOP))
    cone = (cq.Workplane("XY").workplane(offset=5).circle(16)
            .workplane(offset=15).circle(10).loft())
    p = p.union(cone)
    p = p.cut(zcyl(PIN_D, Z_POST_TOP - PIN_DEPTH, Z_POST_TOP + 0.01))
    p = p.cut(ycyl(M3_TAP, -11, 0, 0, Z_POST_TOP - PIN_DEPTH / 2))
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = p.cut(zcyl(M3, -1, 6, sx * 14, sy * 14))
    return p


# ----------------------------- SERVO BRACKET (X position) -----------------------------
def make_bracket():
    cx, x0, x1 = SERVO_CX, SERVO_CX - BR_W / 2, SERVO_CX + BR_W / 2
    yb = FACE_Y - BR_T
    b = box(x0, x1, yb, FACE_Y, 0, BR_H)                       # face plate
    b = b.union(box(x0, x1, yb - FOOT_D, yb, 0, BR_T))         # foot
    for gx in (x0, x1 - 3):                                    # gussets
        g = (cq.Workplane("YZ").workplane(offset=gx)
             .polyline([(yb, BR_T), (yb - 20, BR_T), (yb, BR_T + 20)]).close().extrude(3))
        b = b.union(g)
    cl, cw = SERVO_L + SERVO_CLEAR, SERVO_W + SERVO_CLEAR
    b = b.cut(box(cx - cl / 2, cx + cl / 2, yb - 1, FACE_Y + 1, SHAFT_Z - cw / 2, SHAFT_Z + cw / 2))
    for sx in (-1, 1):
        for sz in (-1, 1):
            b = b.cut(ycyl(M3, yb - 1, FACE_Y + 1, cx + sx * EAR_HOLE_DX / 2, SHAFT_Z + sz * EAR_HOLE_DZ / 2))
        # adjustment slot in the foot
        ys = yb - FOOT_D / 2
        slot = box(cx + sx * 20 - 1.7, cx + sx * 20 + 1.7, ys - 5, ys + 5, -1, BR_T + 1)
        slot = slot.union(zcyl(3.4, -1, BR_T + 1, cx + sx * 20, ys - 5)).union(
            zcyl(3.4, -1, BR_T + 1, cx + sx * 20, ys + 5))
        b = b.cut(slot)
    return b


def swap_xy(wp):
    """Mirror across the plane x = y (turns the X bracket into the Y bracket)."""
    return wp.mirror(mirrorPlane=cq.Vector(1, -1, 0).normalized(), basePointVector=(0, 0, 0))


def mirror_note():
    return "The bracket is symmetric, so the X and Y brackets are the same printed part."


# ----------------------------- BASE -----------------------------
def base_holes():
    ys = FACE_Y - BR_T - FOOT_D / 2
    pts = [(sx * 14, sy * 14) for sx in (-1, 1) for sy in (-1, 1)]          # post
    pts += [(SERVO_CX + s * 20, ys) for s in (-1, 1)]                         # X bracket
    pts += [(ys, SERVO_CX + s * 20) for s in (-1, 1)]                         # Y bracket
    return pts


def make_base():
    b = box(BASE_X0, BASE_X1, BASE_Y0, BASE_Y1, -BASE_T, 0)
    b = b.edges("|Z").fillet(6)
    for (x, y) in base_holes():
        b = b.cut(zcyl(M3, -BASE_T - 1, 1, x, y))
        b = b.cut(zcyl(CBORE_D, -BASE_T - 0.01, -BASE_T + CBORE_H, x, y))
    for x in (BASE_X0 + 8, BASE_X1 - 8):                                      # feet / tie-down
        for y in (BASE_Y0 + 8, BASE_Y1 - 8):
            b = b.cut(zcyl(M3, -BASE_T - 1, 1, x, y))
    return b


# ----------------------------- REFERENCE SERVO (not printed) -----------------------------
def make_servo():
    cx = SERVO_CX
    y0 = FACE_Y - EAR_BOTTOM
    s = box(cx - SERVO_L / 2, cx + SERVO_L / 2, y0, y0 + 37, SHAFT_Z - SERVO_W / 2, SHAFT_Z + SERVO_W / 2)
    s = s.union(box(cx - 27, cx + 27, FACE_Y, FACE_Y + 2.5, SHAFT_Z - SERVO_W / 2, SHAFT_Z + SERVO_W / 2))
    sx = cx + SHAFT_OFFSET
    s = s.union(ycyl(6, y0 + 37, y0 + 42.9, sx, SHAFT_Z))
    horn = box(sx - 4, sx + HORN_R + 4, y0 + 42.9, y0 + 45.4, SHAFT_Z - 4, SHAFT_Z + 4)
    rod = zcyl(3, SHAFT_Z, Z_PIVOT, sx + HORN_R, y0 + 45.4 + 5)
    return s.union(horn), rod


# ----------------------------- BUILD + EXPORT -----------------------------
if __name__ == "__main__":
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
    os.makedirs(out, exist_ok=True)
    plate, frame, post, bracket, base = make_plate(), make_frame(), make_post(), make_bracket(), make_base()
    bracket_y = swap_xy(bracket)
    servo, rod = make_servo()
    servo_y, rod_y = swap_xy(servo), swap_xy(rod)

    # interference check between printed parts and reference servos
    parts = {"plate": plate, "frame": frame, "post": post, "bracket_x": bracket, "bracket_y": bracket_y,
             "base": base, "servo_x": servo, "servo_y": servo_y}
    names = list(parts)
    worst = 0.0
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            v = parts[names[i]].intersect(parts[names[j]]).val().Volume()
            if v > 0.5:
                print("OVERLAP", names[i], names[j], round(v, 1), "mm^3")
                worst = max(worst, v)
    print("interference check:", "FAILED" if worst else "clean")

    # print-orientation exports
    def drop(wp):
        bb = wp.val().BoundingBox()
        return wp.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))

    prints = {
        "1_plate_print_face_down": drop(plate.rotate((0, 0, 0), (1, 0, 0), 180)),
        "2_frame": drop(frame),
        "3_base": drop(base),
        "4_post": drop(post),
        "5_servo_bracket_print_2": drop(bracket.rotate((0, 0, 0), (1, 0, 0), -90)),
    }
    for name, wp in prints.items():
        cq.exporters.export(wp, os.path.join(out, name + ".stl"), tolerance=0.02, angularTolerance=0.1)
        cq.exporters.export(wp, os.path.join(out, name + ".step"))
        bb = wp.val().BoundingBox()
        print(f"{name}: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, {wp.val().Volume() / 1000:.1f} cm^3")

    asm = cq.Assembly(name="BallPlate")
    asm.add(base, name="base", color=cq.Color(0.35, 0.35, 0.38))
    asm.add(post, name="post", color=cq.Color(0.2, 0.45, 0.8))
    asm.add(bracket, name="bracket_x", color=cq.Color(0.9, 0.55, 0.1))
    asm.add(bracket_y, name="bracket_y", color=cq.Color(0.9, 0.55, 0.1))
    asm.add(plate, name="plate", color=cq.Color(0.85, 0.85, 0.85))
    asm.add(frame, name="frame", color=cq.Color(0.2, 0.45, 0.8))
    asm.add(servo, name="servo_x_reference", color=cq.Color(0.1, 0.1, 0.1))
    asm.add(servo_y, name="servo_y_reference", color=cq.Color(0.1, 0.1, 0.1))
    asm.add(rod, name="rod_x_reference", color=cq.Color(0.7, 0.7, 0.2))
    asm.add(rod_y, name="rod_y_reference", color=cq.Color(0.7, 0.7, 0.2))
    asm.save(os.path.join(out, "BallPlate_assembly.step"))

    print(f"pivot height {Z_PIVOT:.1f}, post height {Z_POST_TOP:.1f}, plate top {Z_TOP:.1f}")
    print(f"max tilt at horn radius {HORN_R}: +/- {__import__('math').degrees(__import__('math').asin(HORN_R / L_ARM)):.1f} deg")
