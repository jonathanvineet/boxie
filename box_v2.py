"""Two-layer, four-compartment servo box (v2): 240 x 100 x 350 mm.

    Z 300..350  TOP DECK     lid plates + one shuttle servo
    Z 200..300  upper layer: top-left | top-right   (centre partition)
    Z 150..200  MIDDLE DECK  floor plates + one shuttle servo
    Z   0..150  lower layer: bottom-left | bottom-right

Per deck:
  * Two plates on 623ZZ wheels. L is 1 mm lower than R so L can slide right UNDER R,
    and R slides left OVER L. One compartment opens at a time.
  * ONE MG995 (360 deg continuous) lies flat on a carriage under the plates (shaft along Y).
    Its pinion rolls on a FIXED rack along the front wall, so the servo drives itself
    left/right. A roller on the pinion axis rides a strip at pitch-line height, so the
    mesh depth can't change, and the front ledges stop the carriage lifting off the rack.
  * The carriage has a paddle with two fingers. Drive RIGHT: finger A pushes the L lug, so
    L opens. Drive LEFT: finger B pushes the R lug, so R opens. Magnets in the finger faces
    pull the plate back when the carriage returns. Past home the plate is stopped by its
    end wall and the magnet lets go, so the carriage is free to go the other way.

Run:  .venv/bin/python box.py   -> box_out/*.stl, *.step, viewer meshes, collision report
"""
import math
import os
import cadquery as cq

OUT = "box_v2_out"

# ---------------- overall box ----------------
W, D, H = 240.0, 100.0, 350.0
WALL, FLOOR = 4.0, 4.0
XI = W / 2 - WALL            # 116
YF, YB = WALL, D - WALL      # 4 / 96
SPLIT_Z = 200.0
DECKS = {"mid": 150.0, "top": 300.0}   # deck band bottoms, band = 50
PART_T = 4.0                 # centre partition thickness

# ---------------- gearing ----------------
MOD, PA, BACKLASH = 1.0, math.radians(20), 0.15
PIN_T = 20
PIN_R = MOD * PIN_T / 2      # 10
FACE = 6.0
ADD, DED = MOD, 1.25 * MOD
PITCH = math.pi * MOD
RACK_BASE = 3.0

# ---------------- MG995 (approx. datasheet) ----------------
SV_L, SV_W, SV_H = 40.7, 19.7, 36.5
SV_TAB_L, SV_TAB_T, SV_TAB_TOP = 54.5, 2.5, 27.5
SV_SHAFT_OFF = 10.2
SV_HORN_TOP = 47.0           # horn outer face, from the servo base
HORN_R, HORN_T = 10.5, 4.0

# ---------------- carriage (deck-local coords, band z 0..50) ----------------
SHAFT_Z = 15.0               # servo lies flat, shaft along -Y (toward the front wall)
PITCH_Z = SHAFT_Z - PIN_R    # 5: fixed rack pitch line
ROLL_Y = (4.5, 8.5)          # pitch roller (on the pinion axis)
PIN_Y = (8.5, 8.5 + FACE)    # pinion face
SV_BASE_Y = PIN_Y[1] + SV_HORN_TOP   # 61.5: servo base (back) face
CR_W = 2.0                   # cradle wall
CAR_HW = SV_TAB_L / 2 + CR_W # carriage half width (tabs kept) = 29.25
TRAVEL = XI - CAR_HW - 0.5   # carriage (and plate) travel each way = 86.25
CAR_TOP = 27.0               # nothing on the carriage above this except the fingers
FING_TOP = 38.0
FING_A_Y = (63.5, 69.5)      # pushes L
FING_B_Y = (81.0, 87.5)      # pushes R
FING_HW = 3.0                # fingers span x -3..3 around the carriage centre
CAR_WHEEL_Y = 89.5           # carriage back wheels (lane start)
CAR_LEDGE_Z = (-4.0, 0.0)  # dips 4 mm under the band so the carriage spine clears it
CAR_WHEEL_ZC = CAR_LEDGE_Z[1] + 5

# ---------------- plates ----------------
WHEEL_D, WHEEL_W, CHEEK_T = 10.0, 4.0, 1.5
GAP = 0.5
R_Z = (47.0, 50.0)
L_Z = (43.0, 46.0)
L_X = (-XI + GAP, 8.0)       # L reaches under R so its lug sits right of finger A
R_X = (-8.0, XI - GAP)
L_Y = (13.0, 80.5)           # stops short of R's lug lane
R_Y = (YF + 0.5, YB - 0.5)
L_WHEEL_ZC = L_Z[0] - 1 - WHEEL_D / 2      # 37 -> ledge top 32
R_WHEEL_ZC = R_Z[0] - 1 - WHEEL_D / 2      # 41 -> ledge top 36
L_WHEEL_Y = (15.0, 72.5)
R_WHEEL_Y = (6.5, 89.5)
WHEEL_XS = (12.0, 95.0)      # from the plate's outer end
LUG_W = 4.0
LUG_BOT = 30.0
MAG_R = 2.6                  # 5 x 3 mm neodymium disc, glued in; steel washer on the lug


# ======================= geometry helpers =======================
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def inv(a):
    return math.tan(a) - a


def gear2d(teeth=PIN_T, face=FACE):
    """Involute spur gear, axis +Z, z 0..face, a tooth centred on +Y."""
    z, m = teeth, MOD
    r = m * z / 2
    rb, ra, rf = r * math.cos(PA), r + ADD, r - DED
    half = math.pi / (2 * z) - (BACKLASH / 2) / (2 * r)

    def fl(rr):
        rr = max(rr, rb)
        return half + inv(PA) - inv(math.acos(rb / rr))

    def p(rr, a):
        return cq.Vector(rr * math.cos(a), rr * math.sin(a), 0)

    r0 = max(rb, rf)
    rs = [r0 + (ra - r0) * i / 12 for i in range(13)]
    step = 2 * math.pi / z
    edges = []
    for i in range(z):
        c = i * step
        right = [p(rr, c - fl(rr)) for rr in rs]
        left = [p(rr, c + fl(rr)) for rr in reversed(rs)]
        if rf < rb:
            edges.append(cq.Edge.makeLine(p(rf, c - fl(r0)), right[0]))
        edges.append(cq.Edge.makeSpline(right))
        edges.append(cq.Edge.makeThreePointArc(right[-1], p(ra, c), left[0]))
        edges.append(cq.Edge.makeSpline(left))
        if rf < rb:
            edges.append(cq.Edge.makeLine(left[-1], p(rf, c + fl(r0))))
        edges.append(cq.Edge.makeThreePointArc(p(rf, c + fl(r0)), p(rf, c + step / 2),
                                               p(rf, c + step - fl(r0))))
    f = cq.Face.makeFromWires(cq.Wire.assembleEdges(edges))
    g = cq.Workplane("XY").add(cq.Solid.extrudeLinear(f, cq.Vector(0, 0, face)))
    return g  # tooth 0 at +X; with 20 teeth there is also one at +90


def rack_x(x0, x1, gap_x, face, base):
    """Rack along X, teeth pointing +Y, pitch line y=0, z 0..face, tooth gap centred on gap_x."""
    half = (PITCH - BACKLASH) / 4
    t = math.tan(PA)
    root, tip, back = -DED, ADD, -DED - base
    n0 = math.floor((x0 - gap_x) / PITCH) - 2
    n1 = math.ceil((x1 - gap_x) / PITCH) + 2
    pts = [(gap_x + n0 * PITCH, back)]
    for k in range(n0, n1):
        cx = gap_x + (k + 0.5) * PITCH
        pts += [(cx - half - DED * t, root), (cx - half + ADD * t, tip),
                (cx + half - ADD * t, tip), (cx + half + DED * t, root)]
    pts.append((gap_x + n1 * PITCH, back))
    r = cq.Workplane("XY").polyline(pts).close().extrude(face)
    return r.intersect(box(x0, x1, back - 1, tip + 1, 0, face))


# ======================= carriage =======================
def pin_x0():
    """Pinion x at home. Shaft is SV_SHAFT_OFF from the servo end; body centred on carriage."""
    return -(SV_L / 2 - SV_SHAFT_OFF)


def pinion_roller():
    """Pinion + pitch roller, axis along +Y, centred at (0, *, 0). y from ROLL_Y[0] to PIN_Y[1]."""
    g = gear2d()  # axis Z, z 0..FACE, tooth at +X and +90deg
    # rotate so the axis is +Y: about X by -90 -> (x, y, z) -> (x, z, -y); tooth at local +Y -> -Z (bottom)
    g = g.rotate((0, 0, 0), (1, 0, 0), -90).translate((0, PIN_Y[0], 0))
    roller = cq.Workplane("XZ").circle(PIN_R).extrude(-(ROLL_Y[1] - ROLL_Y[0])).translate((0, ROLL_Y[0], 0))
    p = g.union(roller)
    # horn screw holes (M2 self-tappers through the horn arms) + centre screw
    for i in range(4):
        a = math.pi / 4 + i * math.pi / 2
        p = p.cut(cq.Workplane("XZ").circle(0.8).extrude(-20).translate((7 * math.cos(a), 0, 7 * math.sin(a))))
    p = p.cut(cq.Workplane("XZ").circle(1.6).extrude(-20).translate((0, 0, 0)))
    return p


def servo_dummy():
    """MG995 lying flat, shaft along -Y. Carriage-local (carriage centre x=0)."""
    x0 = -SV_L / 2
    z0 = SHAFT_Z - SV_W / 2
    yb = SV_BASE_Y
    b = box(x0, x0 + SV_L, yb - SV_H, yb, z0, z0 + SV_W)
    b = b.union(box(-SV_TAB_L / 2, SV_TAB_L / 2, yb - SV_TAB_TOP, yb - SV_TAB_TOP + SV_TAB_T, z0, z0 + SV_W))
    px = pin_x0()
    boss = cq.Workplane("XZ").circle(6.5).extrude(-(yb - SV_H - (PIN_Y[1] + HORN_T))) \
             .translate((px, PIN_Y[1] + HORN_T, SHAFT_Z))
    horn = cq.Workplane("XZ").circle(HORN_R).extrude(-HORN_T).translate((px, PIN_Y[1], SHAFT_Z))
    return b.union(boss).union(horn)


def carriage():
    """Printed carriage, carriage-local (centre x=0). Servo screws to the tab plate."""
    z0 = SHAFT_Z - SV_W / 2                     # servo underside (5.15)
    yb = SV_BASE_Y
    floor_y0 = PIN_Y[1] + HORN_T + 1            # behind the horn
    # floor
    c = box(-CAR_HW, CAR_HW, floor_y0, yb + CR_W, z0 - 3, z0)
    # tab plate (servo ears screw to its front face), with body pass-through
    tp_y0 = yb - SV_TAB_TOP + SV_TAB_T
    c = c.union(box(-CAR_HW, CAR_HW, tp_y0, tp_y0 + 3, z0 - 3, CAR_TOP))
    c = c.union(box(-CAR_HW, CAR_HW, yb, yb + CR_W, z0 - 3, CAR_TOP))          # back wall
    c = c.cut(box(-SV_L / 2 - 0.3, SV_L / 2 + 0.3, yb - SV_H, yb + 0.01, z0, z0 + SV_W + 0.3))
    for sx in (-1, 1):                                                          # ear screw holes
        c = c.cut(cq.Workplane("XZ").circle(1.4).extrude(-10).translate((sx * 24.0, tp_y0 - 1, SHAFT_Z + 5)))
        c = c.cut(cq.Workplane("XZ").circle(1.4).extrude(-10).translate((sx * 24.0, tp_y0 - 1, SHAFT_Z - 5)))
    # spine to the back wheels + paddle web
    spine_y1 = CAR_WHEEL_Y + WHEEL_W + 0.5 + CHEEK_T
    c = c.union(box(-12, 12, yb, spine_y1, z0 - 3, z0 + 1))
    c = c.union(box(-FING_HW, FING_HW, yb, FING_B_Y[1], z0 - 3, CAR_TOP))
    # fingers (5x3 mm magnet pockets in the contact faces)
    fa = box(-FING_HW, FING_HW, FING_A_Y[0], FING_A_Y[1], z0 - 3, FING_TOP)
    fb = box(-FING_HW, FING_HW, FING_B_Y[0], FING_B_Y[1], z0 - 3, FING_TOP)
    c = c.union(fa).union(fb)
    mz = (LUG_BOT + FING_TOP) / 2
    c = c.cut(cq.Workplane("YZ").circle(MAG_R).extrude(3.2).translate((FING_HW - 3.2, sum(FING_A_Y) / 2, mz)))
    c = c.cut(cq.Workplane("YZ").circle(MAG_R).extrude(3.2).translate((-FING_HW, sum(FING_B_Y) / 2, mz)))
    # back wheel cheeks (two 623ZZ, axle along Y)
    for xc in (-8.0, 8.0):
        c = c.union(cheeks(xc, CAR_WHEEL_Y, z0 - 3, CAR_WHEEL_ZC, down=True))
    return c


def cheeks(xc, y_lane, z_ref, zc, down=False):
    """Two cheeks with an M3 axle hole. down=False: hang from z_ref to below the axle.
    down=True: rise from the carriage spine (z_ref) to above the axle."""
    if down:
        z0, z1 = z_ref, zc + 3.5
    else:
        z0, z1 = zc - 3.5, z_ref
    c1 = box(xc - 5, xc + 5, y_lane - 0.5 - CHEEK_T, y_lane - 0.5, z0, z1)
    c2 = box(xc - 5, xc + 5, y_lane + WHEEL_W + 0.5, y_lane + WHEEL_W + 0.5 + CHEEK_T, z0, z1)
    axle = cq.Workplane("XZ").circle(1.6).extrude(-(WHEEL_W + 2 + 2 * CHEEK_T)) \
             .translate((xc, y_lane - 1 - CHEEK_T, zc))
    return c1.union(c2).cut(axle)


def wheel(xc, y_lane, zc):
    return cq.Workplane("XZ").circle(WHEEL_D / 2).circle(1.5).extrude(-WHEEL_W).translate((xc, y_lane, zc))


def carriage_wheels():
    w = wheel(-8.0, CAR_WHEEL_Y, CAR_WHEEL_ZC)
    return w.union(wheel(8.0, CAR_WHEEL_Y, CAR_WHEEL_ZC))


# ======================= plates =======================
def l_plate():
    x0, x1 = L_X
    p = box(x0, x1, L_Y[0], L_Y[1], L_Z[0], L_Z[1])
    for dx in WHEEL_XS:
        for yl in L_WHEEL_Y:
            p = p.union(cheeks(x0 + dx, yl, L_Z[0] + 0.5, L_WHEEL_ZC))
    # lug just right of finger A (steel washer / magnet glued to its left face)
    p = p.union(box(FING_HW, FING_HW + LUG_W, FING_A_Y[0], FING_A_Y[1], LUG_BOT, L_Z[0] + 0.5))
    return p


def r_plate():
    x0, x1 = R_X
    p = box(x0, x1, R_Y[0], R_Y[1], R_Z[0], R_Z[1])
    for dx in WHEEL_XS:
        for yl in R_WHEEL_Y:
            p = p.union(cheeks(x1 - dx, yl, R_Z[0] + 0.5, R_WHEEL_ZC))
    # lug just left of finger B, hanging in the lane behind the L plate
    p = p.union(box(-FING_HW - LUG_W, -FING_HW, FING_B_Y[0], FING_B_Y[1], LUG_BOT, R_Z[0] + 0.5))
    return p


def plate_wheels(side):
    out = None
    for dx in WHEEL_XS:
        for yl in (L_WHEEL_Y if side == "L" else R_WHEEL_Y):
            if side == "L":
                w = wheel(L_X[0] + dx, yl, L_WHEEL_ZC)
            else:
                w = wheel(R_X[1] - dx, yl, R_WHEEL_ZC)
            out = w if out is None else out.union(w)
    return out


# ======================= fixed deck parts =======================
def front_rail():
    """Stepped ledge: low step for L wheels, high step for R wheels. Its underside (z 28)
    also keeps the carriage pinion from lifting off the rack."""
    lo_top = L_WHEEL_ZC - WHEEL_D / 2
    hi_top = R_WHEEL_ZC - WHEEL_D / 2
    lo = box(-XI, XI, YF, L_WHEEL_Y[0] + WHEEL_W + 2, lo_top - 4, lo_top)
    hi = box(-XI, XI, YF, R_WHEEL_Y[0] + WHEEL_W + 2, lo_top, hi_top)
    return lo.union(hi)


def fixed_rack():
    """Rack along the front wall (teeth up) + flat strip at pitch-line height for the roller."""
    r = rack_x(-XI, XI, pin_x0(), PIN_Y[1] - PIN_Y[0] - 0.2, RACK_BASE)
    r = r.rotate((0, 0, 0), (1, 0, 0), 90)            # teeth +Y -> +Z, face z -> -Y
    r = r.translate((0, PIN_Y[1] - 0.2, PITCH_Z))
    strip = box(-XI, XI, YF, ROLL_Y[1] - 0.2, PITCH_Z - DED - RACK_BASE, PITCH_Z)
    return r.union(strip)


def back_rail():
    """R ledge on the back wall."""
    hi_top = R_WHEEL_ZC - WHEEL_D / 2
    return box(-XI, XI, R_WHEEL_Y[1] - 1.5, YB, hi_top - 4, hi_top)


def carriage_ledge():
    """Carriage back-wheel ledge, low on the back wall."""
    return box(-XI, XI, CAR_WHEEL_Y - 2, YB, CAR_LEDGE_Z[0], CAR_LEDGE_Z[1])


def l_beam():
    """L plate's back track, spanning end wall to end wall (R's lug lane is behind it)."""
    top = L_WHEEL_ZC - WHEEL_D / 2
    return box(-XI, XI, L_WHEEL_Y[1] - 2, L_WHEEL_Y[1] + WHEEL_W + 2, top - 4, top)


# ======================= shells =======================
def shell_lower():
    s = box(-W / 2, W / 2, 0, D, 0, SPLIT_Z).cut(box(-XI, XI, YF, YB, FLOOR, SPLIT_Z + 1))
    s = s.union(box(-PART_T / 2, PART_T / 2, YF, YB, FLOOR, DECKS["mid"] + CAR_LEDGE_Z[0]))      # partition
    for x in (-W / 2 + WALL / 2, W / 2 - WALL / 2):
        for y in (25, 75):
            s = s.cut(cq.Workplane("XY").circle(1.6).extrude(8).translate((x, y, SPLIT_Z - 8)))
    return s


def shell_upper():
    s = box(-W / 2, W / 2, 0, D, SPLIT_Z, H).cut(box(-XI, XI, YF, YB, SPLIT_Z - 1, H + 1))
    s = s.union(box(-PART_T / 2, PART_T / 2, YF, YB, SPLIT_Z + 0.5, DECKS["top"] + CAR_LEDGE_Z[0]))     # partition
    for x in (-W / 2 + WALL / 2, W / 2 - WALL / 2):
        for y in (25, 75):
            s = s.cut(cq.Workplane("XY").circle(1.6).extrude(8).translate((x, y, SPLIT_Z)))
    return s


# ======================= assembly & checks =======================
def deck_parts(z0):
    """name -> (shape at home/closed, kind). kind: fixed | L | R | C (carriage) | P (pinion)."""
    t = lambda s: s.translate((0, 0, z0))
    px = pin_x0()
    return {
        "front_rail": (t(front_rail()), "fixed"),
        "fixed_rack": (t(fixed_rack()), "fixed"),
        "back_rail": (t(back_rail()), "fixed"),
        "carriage_ledge": (t(carriage_ledge()), "fixed"),
        "l_beam": (t(l_beam()), "fixed"),
        "plate_L": (t(l_plate()), "L"),
        "wheels_L": (t(plate_wheels("L")), "L"),
        "plate_R": (t(r_plate()), "R"),
        "wheels_R": (t(plate_wheels("R")), "R"),
        "carriage": (t(carriage()), "C"),
        "carriage_wheels": (t(carriage_wheels()), "C"),
        "servo": (t(servo_dummy()), "C"),
        "pinion": (t(pinion_roller().translate((px, 0, SHAFT_Z))), "P"),
    }


def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0


def pose(parts, z0, dl, dr):
    """Carriage follows whichever plate is open: +dl (right) or -dr (left)."""
    dc = dl - dr
    px = pin_x0()
    out = {}
    for n, (s, k) in parts.items():
        if k == "L":
            s = s.translate((dl, 0, 0))
        elif k == "R":
            s = s.translate((-dr, 0, 0))
        elif k == "C":
            s = s.translate((dc, 0, 0))
        elif k == "P":   # rolls on the rack: +d along X -> +d/r about +Y
            s = s.rotate((px, 0, z0 + SHAFT_Z), (px, 1, z0 + SHAFT_Z), math.degrees(dc / PIN_R)) \
                 .translate((dc, 0, 0))
        out[n] = (s, k)
    return out


SKIP = {frozenset(("pinion", "fixed_rack")),      # meshing, checked separately
        frozenset(("pinion", "servo")),           # screwed to the horn
        frozenset(("servo", "carriage")),         # sits in it
        frozenset(("carriage_wheels", "carriage"))}


def check(parts, z0, label):
    bad = []
    states = [("closed", 0, 0), ("L half", TRAVEL / 2, 0), ("L open", TRAVEL, 0),
              ("R half", 0, TRAVEL / 2), ("R open", 0, TRAVEL)]
    names = list(parts)
    for sname, dl, dr in states:
        m = pose(parts, z0, dl, dr)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                ka, kb = m[a][1], m[b][1]
                if ka == kb or (ka == "fixed" and kb == "fixed"):
                    continue
                if {ka, kb} <= {"C", "P"} and frozenset((a, b)) in SKIP:
                    continue
                if frozenset((a, b)) in SKIP:
                    continue
                v = vol(m[a][0], m[b][0])
                if v > 0.01:
                    bad.append(f"  [{label} {sname}] {a} x {b}: {v:.2f} mm3")
        # mesh: pinion vs fixed rack must stay ~0
        mv = vol(m["pinion"][0], m["fixed_rack"][0])
        if mv > 0.01:
            bad.append(f"  [{label} {sname}] pinion x fixed_rack (mesh): {mv:.3f} mm3")
    return bad


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    print(f"travel {TRAVEL:.2f} mm = {TRAVEL / (2 * math.pi * PIN_R):.2f} pinion turns each way; "
          f"compartment {XI - PART_T / 2:.0f} wide, opens {TRAVEL:.0f} mm")

    single = {
        "shell_lower": shell_lower(), "shell_upper": shell_upper(),
        "front_rail": front_rail(), "fixed_rack": fixed_rack(), "back_rail": back_rail(),
        "carriage_ledge": carriage_ledge(), "l_beam": l_beam(), "plate_L": l_plate(), "plate_R": r_plate(),
        "carriage": carriage(), "pinion_roller": pinion_roller(),
    }
    for n, s in single.items():
        v = s.val()
        bb = v.BoundingBox()
        print(f"{n:14s} valid={v.isValid()}  {bb.xlen:6.1f} x {bb.ylen:5.1f} x {bb.zlen:5.1f}")
        cq.exporters.export(s, f"{OUT}/{n}.stl", tolerance=0.02, angularTolerance=0.1)
        cq.exporters.export(s, f"{OUT}/{n}.step")

    colors = {"fixed": (0.75, 0.75, 0.78), "L": (0.95, 0.85, 0.1), "R": (0.25, 0.25, 0.25),
              "C": (0.2, 0.45, 0.85), "P": (0.15, 0.15, 0.15)}
    asm = cq.Assembly()
    report = []
    for n in ("shell_lower", "shell_upper"):
        asm.add(single[n], name=n, color=cq.Color(0.85, 0.85, 0.85, 0.35))
        cq.exporters.export(single[n], f"{OUT}/view_{n}.stl", tolerance=0.1, angularTolerance=0.3)
    shells = {"shell_lower": (single["shell_lower"], "fixed"), "shell_upper": (single["shell_upper"], "fixed")}
    for deck, z0 in DECKS.items():
        parts = deck_parts(z0)
        for n, (s, k) in parts.items():
            asm.add(s, name=f"{deck}_{n}", color=cq.Color(*colors[k]))
            cq.exporters.export(s, f"{OUT}/view_{deck}_{n}.stl", tolerance=0.05, angularTolerance=0.2)
        report += check({**parts, **shells}, z0, deck)
    asm.save(f"{OUT}/assembly.step")
    print("\ncollision / mesh report:")
    print("\n".join(report) if report else "  none")
