"""Two-layer, four-compartment servo box (v3): 240 x 100 x 350 mm.

    Z 300..350  TOP DECK     lid plates + one shuttle servo
    Z 200..300  upper layer: top-left | top-right   (centre partition)
    Z 150..200  MIDDLE DECK  floor plates + one shuttle servo
    Z   0..150  lower layer: bottom-left | bottom-right

Per deck:
  * Two plates on 623ZZ wheels. Every wheel runs between two GUARD RAILS on its ledge.
    L is 1 mm lower than R: L slides right UNDER R, R slides left OVER L.
  * ONE MG995 (360 deg) lies flat on a carriage. Its pinion rolls on a FIXED rack along the
    front wall (a pitch roller on a strip sets the mesh depth); the back of the carriage is
    bolted to an MGN9H block on an MGN9 rail on the back wall. The rail takes the yaw and
    lift loads that physics.py shows would jam plastic wheels.
  * The carriage pushes the L lug (driving right) or the R lug (driving left) with a finger.
    4x3 mm magnets pull the plate back shut and let go at the end-wall stop.

Run:  .venv/bin/python box.py   -> design/ (STEP + print-ready STL + assembly STEP), collision report
"""
import math
import os
import cadquery as cq

OUT = "design_v3"

# ---------------- overall box ----------------
W, D, H = 240.0, 100.0, 350.0
WALL, FLOOR = 4.0, 4.0
XI = W / 2 - WALL            # 116
YF, YB = WALL, D - WALL      # 4 / 96
SPLIT_Z = 200.0
DECKS = {"mid": 150.0, "top": 300.0}
PART_T = 4.0

# ---------------- gearing ----------------
MOD, PA, BACKLASH = 1.0, math.radians(20), 0.15
PIN_T = 20
PIN_R = MOD * PIN_T / 2
FACE = 6.0
ADD, DED = MOD, 1.25 * MOD
PITCH = math.pi * MOD
RACK_BASE = 3.0

# ---------------- MG995 ----------------
SV_L, SV_W, SV_H = 40.7, 19.7, 36.5
SV_TAB_L, SV_TAB_T, SV_TAB_TOP = 54.5, 2.5, 27.5
SV_SHAFT_OFF = 10.2
SV_HORN_TOP = 47.0
HORN_R, HORN_T = 10.5, 4.0

# ---------------- MGN9 rail + MGN9H block (HIWIN catalogue) ----------------
MGN_RAIL_W, MGN_RAIL_H = 9.0, 6.5
MGN_BLK_W, MGN_BLK_H, MGN_BLK_L = 20.0, 10.0, 39.9
MGN_H1 = 2.0
MGN_HOLES_BLK = (16.0, 15.0)           # M3 pattern on the block: along rail, across
MGN_RAIL_PITCH = 20.0
MGN_RAIL_LEN = 230.0
MGN_ZC = 10.0
MGN_FACE_Y = YB - MGN_BLK_H            # 86

# ---------------- carriage ----------------
SHAFT_Z = 15.0
PITCH_Z = SHAFT_Z - PIN_R
ROLL_Y = (4.5, 8.5)
PIN_Y = (8.5, 8.5 + FACE)
SV_BASE_Y = PIN_Y[1] + SV_HORN_TOP     # 61.5
CR_W = 2.0
CAR_HW = SV_TAB_L / 2 + CR_W           # 29.25
TRAVEL = XI - CAR_HW - 0.5             # 86.25
CAR_TOP = 27.0
CAR_BACK_TOP = 23.0
CAR_Z0 = SHAFT_Z - SV_W / 2 - 3        # 2.15
FING_A_Y = (63.6, 68.5)
FING_B_Y = (89.5, 94.3)              # ends 1.7 mm off the wall: hall sensors sit there
FING_HW = 3.0
FING_TOP = 31.0
HAT_Z = (MGN_ZC + MGN_BLK_W / 2, MGN_ZC + MGN_BLK_W / 2 + 4)   # 20..24
MAG_R = 2.1
HALL_MAG_R = 1.6                     # 3 x 2 mm magnet in the hat, triggers the hall sensors
HALL_Z = (HAT_Z[0] + HAT_Z[1]) / 2 + 0.25
SPACER_OD = 5.0

# ---------------- plates ----------------
WHEEL_D, WHEEL_W, CHEEK_T = 10.0, 4.0, 1.5
GUARD_T, GUARD_H, GUARD_CLR = 1.2, 2.0, 0.4      # 2 mm tall so the 5 mm axle spacers clear
CHEEK_OFF = GUARD_CLR + GUARD_T + 0.4            # 2.0
AXLE_PIN_D = 2.9                                 # 3 x 12 mm steel dowel pin (11 mm span), press fit
GAP = 0.5
R_Z = (47.0, 50.0)
L_Z = (43.0, 46.0)
L_X = (-XI + GAP, 19.0)
R_X = (-19.0, XI - GAP)
L_WHEEL_ZC = L_Z[0] - 1 - WHEEL_D / 2            # 37
R_WHEEL_ZC = R_Z[0] - 1 - WHEEL_D / 2            # 41
R_WHEEL_Y = (11.0, 83.5)
L_WHEEL_Y = (28.0, 70.5)
L_Y = (21.5, 78.0)
R_Y = (YF + 0.5, YB - 0.5)
WHEEL_XS = (12.0, 95.0)
LUG_T = 10.0
L_LUG_Z0, R_LUG_Z0 = 24.0, 25.0
TAB_X = 7.0
MAG_Z = (max(L_LUG_Z0, R_LUG_Z0) + FING_TOP) / 2

INSERT_D, INSERT_L = 4.0, 5.7
SCREW_D = 3.4


# ======================= geometry helpers =======================
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl_y(x, y0, length, z, r):
    return cq.Workplane("XZ").circle(r).extrude(-length).translate((x, y0, z))


def cyl_x(x0, length, y, z, r):
    return cq.Workplane("YZ").circle(r).extrude(length).translate((x0, y, z))


def inv(a):
    return math.tan(a) - a


def gear2d(teeth=PIN_T, face=FACE):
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
    return cq.Workplane("XY").add(cq.Solid.extrudeLinear(f, cq.Vector(0, 0, face)))


def rack_x(x0, x1, gap_x, face, base):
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


def guarded_ledge(x0, x1, y0, lane, z0, top):
    """Ledge from y0 to the outer guard, with a guard rail each side of the wheel lane."""
    y1 = lane + WHEEL_W + GUARD_CLR + GUARD_T
    l = box(x0, x1, y0, y1, z0, top)
    g1 = box(x0, x1, lane - GUARD_CLR - GUARD_T, lane - GUARD_CLR, top, top + GUARD_H)
    g2 = box(x0, x1, lane + WHEEL_W + GUARD_CLR, y1, top, top + GUARD_H)
    return l.union(g1).union(g2)


# ======================= carriage =======================
def pin_x0():
    return -(SV_L / 2 - SV_SHAFT_OFF)


def pinion_roller():
    g = gear2d().rotate((0, 0, 0), (1, 0, 0), -90).translate((0, PIN_Y[0], 0))
    p = g.union(cyl_y(0, ROLL_Y[0], ROLL_Y[1] - ROLL_Y[0], 0, PIN_R))
    for i in range(4):
        a = math.pi / 4 + i * math.pi / 2
        p = p.cut(cyl_y(7 * math.cos(a), 0, 20, 7 * math.sin(a), 0.8))
    return p.cut(cyl_y(0, 0, 20, 0, 1.6))


def servo_dummy():
    x0, z0, yb = -SV_L / 2, SHAFT_Z - SV_W / 2, SV_BASE_Y
    b = box(x0, x0 + SV_L, yb - SV_H, yb, z0, z0 + SV_W)
    b = b.union(box(-SV_TAB_L / 2, SV_TAB_L / 2, yb - SV_TAB_TOP, yb - SV_TAB_TOP + SV_TAB_T, z0, z0 + SV_W))
    px = pin_x0()
    b = b.union(cyl_y(px, PIN_Y[1] + HORN_T, yb - SV_H - PIN_Y[1] - HORN_T, SHAFT_Z, 6.5))
    return b.union(cyl_y(px, PIN_Y[1], HORN_T, SHAFT_Z, HORN_R))


def mgn_block():
    b = box(-MGN_BLK_L / 2, MGN_BLK_L / 2, MGN_FACE_Y, YB - MGN_H1,
            MGN_ZC - MGN_BLK_W / 2, MGN_ZC + MGN_BLK_W / 2)
    return b.cut(box(-MGN_BLK_L, MGN_BLK_L, YB - MGN_RAIL_H - 0.3, YB,
                     MGN_ZC - MGN_RAIL_W / 2 - 0.3, MGN_ZC + MGN_RAIL_W / 2 + 0.3))


def rail_hole_xs():
    n = int(MGN_RAIL_LEN // MGN_RAIL_PITCH)
    x0 = -(n - 1) * MGN_RAIL_PITCH / 2
    return [x0 + i * MGN_RAIL_PITCH for i in range(n)]


def mgn_rail():
    r = box(-MGN_RAIL_LEN / 2, MGN_RAIL_LEN / 2, YB - MGN_RAIL_H, YB, MGN_ZC - MGN_RAIL_W / 2, MGN_ZC + MGN_RAIL_W / 2)
    for x in rail_hole_xs():
        r = r.cut(cyl_y(x, YB - MGN_RAIL_H - 1, MGN_RAIL_H + 2, MGN_ZC, 1.75))
    return r


def carriage():
    z0 = SHAFT_Z - SV_W / 2
    zb = CAR_Z0
    yb = SV_BASE_Y
    c = box(-CAR_HW, CAR_HW, PIN_Y[1] + HORN_T + 1, yb + CR_W, zb, z0)              # floor
    tp = yb - SV_TAB_TOP + SV_TAB_T
    c = c.union(box(-CAR_HW, CAR_HW, tp, tp + 3, zb, CAR_TOP))                       # tab plate
    c = c.union(box(-CAR_HW, CAR_HW, yb, yb + CR_W, zb, CAR_BACK_TOP))               # back wall
    c = c.cut(box(-SV_L / 2 - 0.3, SV_L / 2 + 0.3, yb - SV_H, yb + 0.01, z0, z0 + SV_W + 0.3))
    for sx in (-1, 1):
        for dz in (-5, 5):
            c = c.cut(cyl_y(sx * 24.0, tp - 1, 10, SHAFT_Z + dz, 1.4))
    c = c.union(box(-22, 22, yb, MGN_FACE_Y, zb, zb + 4))                             # spine
    mp = box(-MGN_BLK_L / 2, MGN_BLK_L / 2, MGN_FACE_Y - 4, MGN_FACE_Y, zb, HAT_Z[1])  # MGN plate
    for sx in (-1, 1):
        for sz in (-1, 1):
            mp = mp.cut(cyl_y(sx * MGN_HOLES_BLK[0] / 2, MGN_FACE_Y - 5, 6, MGN_ZC + sz * MGN_HOLES_BLK[1] / 2, 1.7))
    c = c.union(mp)
    c = c.union(box(-8, 8, MGN_FACE_Y - 4, FING_B_Y[1], HAT_Z[0] + 0.5, HAT_Z[1]))   # hat over block
    c = c.union(box(-FING_HW, FING_HW, FING_B_Y[0], FING_B_Y[1], HAT_Z[0] + 0.5, FING_TOP))  # finger B
    c = c.union(box(-FING_HW, FING_HW, FING_A_Y[0] - 2.1, FING_A_Y[1], zb, FING_TOP))         # finger A
    c = c.cut(cyl_x(FING_HW - 3.2, 3.2, sum(FING_A_Y) / 2, MAG_Z, MAG_R))
    c = c.cut(cyl_x(-FING_HW, 3.2, sum(FING_B_Y) / 2, MAG_Z, MAG_R))
    c = c.cut(cyl_y(0, FING_B_Y[1] - 2.1, 2.2, HALL_Z, HALL_MAG_R))      # hall trigger magnet, faces the wall
    return c


# ======================= plates =======================
def truck(xc, lane, z_plate_bottom, zc):
    c1 = box(xc - 5, xc + 5, lane - CHEEK_OFF - CHEEK_T, lane - CHEEK_OFF, zc - 3.5, z_plate_bottom)
    c2 = box(xc - 5, xc + 5, lane + WHEEL_W + CHEEK_OFF, lane + WHEEL_W + CHEEK_OFF + CHEEK_T, zc - 3.5, z_plate_bottom)
    t = c1.union(c2)
    return t.cut(cyl_y(xc, lane - CHEEK_OFF - CHEEK_T - 1, WHEEL_W + 2 * (CHEEK_OFF + CHEEK_T) + 2, zc, AXLE_PIN_D / 2))


def wheel(xc, lane, zc):
    return cq.Workplane("XZ").circle(WHEEL_D / 2).circle(1.5).extrude(-WHEEL_W).translate((xc, lane, zc))


def spacers(xc, lane, zc):
    """2 mm spacers (3.2 ID x 5 OD) either side of the wheel."""
    a = cyl_y(xc, lane - CHEEK_OFF, CHEEK_OFF, zc, SPACER_OD / 2)
    return a.union(cyl_y(xc, lane + WHEEL_W, CHEEK_OFF, zc, SPACER_OD / 2))


def axle_pin(xc, lane, zc):
    """3 x 12 mm dowel across both cheeks: nothing sticks out past them."""
    y0 = lane - CHEEK_OFF - CHEEK_T
    return cyl_y(xc, y0, WHEEL_W + 2 * (CHEEK_OFF + CHEEK_T), zc, 1.5)


def lug(x0, x1, y0, y1, zb, zt, gusset_dir):
    """Push lug with a gusset on the side away from the finger."""
    l = box(x0, x1, y0, y1, zb, zt)
    ym = (y0 + y1) / 2
    gx0, gx1 = (x1, x1 + 6) if gusset_dir > 0 else (x0 - 6, x0)
    return l.union(box(gx0, gx1, ym - 1, ym + 1, zt - 8, zt))


def l_plate():
    x0, x1 = L_X
    p = box(x0, x1, L_Y[0], L_Y[1], L_Z[0], L_Z[1])
    for dx in WHEEL_XS:
        for lane in L_WHEEL_Y:
            p = p.union(truck(x0 + dx, lane, L_Z[0] + 0.5, L_WHEEL_ZC))
    p = p.union(lug(FING_HW, FING_HW + LUG_T, FING_A_Y[0], FING_A_Y[1], L_LUG_Z0, L_Z[0] + 0.5, +1))
    return p.cut(cyl_x(FING_HW, 5, sum(FING_A_Y) / 2, MAG_Z, 1.25))   # M3x4 steel set screw = magnet strike


def r_plate():
    x0, x1 = R_X
    p = box(x0, x1, R_Y[0], R_Y[1], R_Z[0], R_Z[1])
    for dx in WHEEL_XS:
        for lane in R_WHEEL_Y:
            p = p.union(truck(x1 - dx, lane, R_Z[0] + 0.5, R_WHEEL_ZC))
    p = p.union(lug(-FING_HW - LUG_T, -FING_HW, FING_B_Y[0], FING_B_Y[1], R_LUG_Z0, R_Z[0] + 0.5, -1))
    return p.cut(cyl_x(-FING_HW - 5, 5, sum(FING_B_Y) / 2, MAG_Z, 1.25))


def plate_hw(side):
    out = None
    for dx in WHEEL_XS:
        for lane in (L_WHEEL_Y if side == "L" else R_WHEEL_Y):
            xc, zc = (L_X[0] + dx, L_WHEEL_ZC) if side == "L" else (R_X[1] - dx, R_WHEEL_ZC)
            w = wheel(xc, lane, zc).union(axle_pin(xc, lane, zc)).union(spacers(xc, lane, zc))
            out = w if out is None else out.union(w)
    return out


# ======================= fixed deck parts =======================
def front_rail():
    lo_top = L_WHEEL_ZC - WHEEL_D / 2          # 32
    hi_top = R_WHEEL_ZC - WHEEL_D / 2          # 36
    lo = guarded_ledge(-XI, XI, YF, L_WHEEL_Y[0], lo_top - 4, lo_top)
    hi = guarded_ledge(-XI, XI, YF, R_WHEEL_Y[0], lo_top, hi_top)
    r = lo.union(hi)
    for x in (-100, -50, 0, 50, 100):
        r = r.cut(cyl_y(x, YF, INSERT_L, lo_top, INSERT_D / 2))
    return r


def fixed_rack():
    r = rack_x(-XI, XI, pin_x0(), PIN_Y[1] - PIN_Y[0] - 0.2, RACK_BASE)
    r = r.rotate((0, 0, 0), (1, 0, 0), 90).translate((0, PIN_Y[1] - 0.2, PITCH_Z))
    r = r.union(box(-XI, XI, YF, PIN_Y[0], -6.0, PITCH_Z))                                   # roller strip
    r = r.union(box(-XI, XI, PIN_Y[0] - 0.01, PIN_Y[1] - 0.2, -6.0, PITCH_Z - DED - RACK_BASE + 0.01))
    for x in (-100, -50, 0, 50, 100):
        r = r.cut(cyl_y(x, YF, 4.0, -2.0, INSERT_D / 2))
    return r


def beam(lane, top):
    """Guarded track spanning end wall to end wall, with screw tabs at both ends."""
    y0, y1 = lane - GUARD_CLR - GUARD_T, lane + WHEEL_W + GUARD_CLR + GUARD_T
    b = guarded_ledge(-XI, XI, y0, lane, top - 4, top)
    for sx in (-1, 1):
        x0 = XI - TAB_X if sx > 0 else -XI
        b = b.union(box(x0, x0 + TAB_X, y0, y1, top - 4, top + 10))
        b = b.cut(cyl_x(XI - INSERT_L if sx > 0 else -XI, INSERT_L, (y0 + y1) / 2, top + 5, INSERT_D / 2))
    return b


def l_beam():
    return beam(L_WHEEL_Y[1], L_WHEEL_ZC - WHEEL_D / 2)


def r_beam():
    return beam(R_WHEEL_Y[1], R_WHEEL_ZC - WHEEL_D / 2)


def spacer():
    """Axle spacer, 2 mm: one each side of every wheel (or buy 3x5x2 nylon spacers)."""
    return cq.Workplane("XY").circle(SPACER_OD / 2).circle(1.65).extrude(CHEEK_OFF)


def partition(z0, z1):
    return box(-PART_T / 2, PART_T / 2, YF + 0.2, YB - 0.2, z0, z1)


# ======================= shells =======================
def wall_holes(s, z0):
    for x in (-100, -50, 0, 50, 100):
        s = s.cut(cyl_y(x, -1, WALL + 2, z0 + L_WHEEL_ZC - WHEEL_D / 2, SCREW_D / 2))   # front rail
        s = s.cut(cyl_y(x, -1, WALL + 2, z0 - 2.0, SCREW_D / 2))                       # rack
    for x in rail_hole_xs():
        s = s.cut(cyl_y(x, YB - 1, WALL + 2, z0 + MGN_ZC, SCREW_D / 2))                # MGN rail
    for lane, top in ((L_WHEEL_Y[1], L_WHEEL_ZC - WHEEL_D / 2), (R_WHEEL_Y[1], R_WHEEL_ZC - WHEEL_D / 2)):
        ym = lane + WHEEL_W / 2
        for sx in (-1, 1):
            x0 = XI - 1 if sx > 0 else -W / 2 - 1
            s = s.cut(cyl_x(x0, WALL + 2, ym, z0 + top + 5, SCREW_D / 2))               # beam tabs
    return s


HALL_XS = (-TRAVEL, 0.0, TRAVEL)      # R open, home, L open


def hall_and_cable(s, z0):
    """3 hall-sensor pockets (A3144, TO-92 laid flat) + wire holes, and the servo cable exit."""
    for x in HALL_XS:
        s = s.cut(box(x - 2.3, x + 2.3, YB - 1.6, YB + 0.01, z0 + HALL_Z - 1.6, z0 + HALL_Z + 1.6))
        s = s.cut(cyl_y(x, YB - 1, WALL + 2, z0 + HALL_Z, 1.2))
    return s.cut(cyl_y(0, YB - 1, WALL + 2, z0 - 3.0, 4.0))


def ribs(z0, z1):
    out = None
    for y0, y1 in ((YF, YF + 1.5), (YB - 1.5, YB)):
        for x0 in (-PART_T / 2 - 1.6, PART_T / 2 + 0.2):
            r = box(x0, x0 + 1.4, y0, y1, z0, z1)
            out = r if out is None else out.union(r)
    return out


def dowel_holes(s, z0, down):
    for x in (-W / 2 + WALL / 2, W / 2 - WALL / 2):
        for y in (25, 75):
            s = s.cut(cq.Workplane("XY").circle(1.6).extrude(8).translate((x, y, z0 - 8 if down else z0)))
    return s


def shell_lower():
    s = box(-W / 2, W / 2, 0, D, 0, SPLIT_Z).cut(box(-XI, XI, YF, YB, FLOOR, SPLIT_Z + 1))
    s = s.union(ribs(FLOOR, DECKS["mid"] - 7))
    return hall_and_cable(wall_holes(dowel_holes(s, SPLIT_Z, True), DECKS["mid"]), DECKS["mid"])


def shell_upper():
    s = box(-W / 2, W / 2, 0, D, SPLIT_Z, H).cut(box(-XI, XI, YF, YB, SPLIT_Z - 1, H + 1))
    s = s.union(ribs(SPLIT_Z, DECKS["top"] - 7))
    return hall_and_cable(wall_holes(dowel_holes(s, SPLIT_Z, False), DECKS["top"]), DECKS["top"])


def partition_lower():
    return partition(FLOOR, DECKS["mid"] - 7)


def partition_upper():
    return partition(SPLIT_Z + 0.5, DECKS["top"] - 7)


# ======================= assembly & checks =======================
def deck_parts(z0):
    """name -> (shape, kind). kind: fixed | L | R | C (carriage) | P (pinion)."""
    t = lambda s: s.translate((0, 0, z0))
    return {
        "front_rail": (t(front_rail()), "fixed"),
        "fixed_rack": (t(fixed_rack()), "fixed"),
        "l_beam": (t(l_beam()), "fixed"),
        "r_beam": (t(r_beam()), "fixed"),
        "mgn_rail": (t(mgn_rail()), "fixed"),
        "plate_L": (t(l_plate()), "L"),
        "wheels_L": (t(plate_hw("L")), "L"),
        "plate_R": (t(r_plate()), "R"),
        "wheels_R": (t(plate_hw("R")), "R"),
        "carriage": (t(carriage()), "C"),
        "mgn_block": (t(mgn_block()), "C"),
        "servo": (t(servo_dummy()), "C"),
        "pinion": (t(pinion_roller().translate((pin_x0(), 0, SHAFT_Z))), "P"),
    }


def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0


def pose(parts, z0, dl, dr):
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
        elif k == "P":
            s = s.rotate((px, 0, z0 + SHAFT_Z), (px, 1, z0 + SHAFT_Z), math.degrees(dc / PIN_R)).translate((dc, 0, 0))
        out[n] = (s, k)
    return out


SKIP = {frozenset(p) for p in (("pinion", "fixed_rack"), ("pinion", "servo"))}


def check(parts, z0, label):
    bad = []
    states = [("closed", 0, 0), ("L half", TRAVEL / 2, 0), ("L open", TRAVEL, 0),
              ("R half", 0, TRAVEL / 2), ("R open", 0, TRAVEL)]
    names = list(parts)
    for sname, dl, dr in states:
        m = pose(parts, z0, dl, dr)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                if m[a][1] == m[b][1] or frozenset((a, b)) in SKIP:
                    continue
                v = vol(m[a][0], m[b][0])
                if v > 0.01:
                    bad.append(f"  [{label} {sname}] {a} x {b}: {v:.2f} mm3")
        mv = vol(m["pinion"][0], m["fixed_rack"][0])
        if mv > 0.01:
            bad.append(f"  [{label} {sname}] pinion x fixed_rack (mesh): {mv:.3f} mm3")
    return bad


# ======================= print orientation =======================
def flat(s, how):
    """Rotate a part into its print orientation and put it on z=0, centred."""
    if how == "flip":            # upside down
        s = s.rotate((0, 0, 0), (1, 0, 0), 180)
    elif how == "back":          # min-Y face on the bed
        s = s.rotate((0, 0, 0), (1, 0, 0), 90)
    elif how == "side":          # thin-in-X part laid flat
        s = s.rotate((0, 0, 0), (0, 1, 0), 90)
    bb = s.val().BoundingBox()
    return s.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


# name: (function, qty, orientation, how to print)
PRINT = {
    "shell_lower": (shell_lower, 1, "asis", "Floor on the bed. 4 walls, 15% infill, no supports."),
    "shell_upper": (shell_upper, 1, "asis", "Either rim on the bed. 4 walls, 15% infill, no supports."),
    "partition_lower": (partition_lower, 1, "side", "Flat. No supports."),
    "partition_upper": (partition_upper, 1, "side", "Flat. No supports."),
    "front_rail": (front_rail, 2, "asis", "Flat bottom down, guard rails up. No supports."),
    "fixed_rack": (fixed_rack, 2, "back", "Wall face down so the teeth print as vertical walls. 100% infill."),
    "l_beam": (l_beam, 2, "asis", "Flat bottom down. No supports."),
    "r_beam": (r_beam, 2, "asis", "Flat bottom down. No supports."),
    "plate_L": (l_plate, 2, "flip", "Top face down, cheeks and lug up. 4 walls, 40% infill, no supports."),
    "plate_R": (r_plate, 2, "flip", "Top face down, cheeks and lug up. 4 walls, 40% infill, no supports."),
    "carriage": (carriage, 2, "asis", "Floor down. Supports only under the hat over the MGN block. 40% infill."),
    "pinion_roller": (pinion_roller, 2, "back", "Roller face down. 100% infill, 0.12 mm layers."),
    "spacer": (spacer, 32, "asis", "Print a batch of 32 (or buy 3x5x2 mm nylon spacers)."),
}


if __name__ == "__main__":
    for d in ("step", "stl_print", "assembly"):
        os.makedirs(f"{OUT}/{d}", exist_ok=True)
    print(f"travel {TRAVEL:.2f} mm each way = {TRAVEL / (2 * math.pi * PIN_R):.2f} pinion turns")

    for n, (fn, qty, how, note) in PRINT.items():
        s = fn()
        assert s.val().isValid(), n
        nsol = len(s.solids().vals())
        cq.exporters.export(s, f"{OUT}/step/{n}.step")
        p = flat(s, how)
        cq.exporters.export(p, f"{OUT}/stl_print/{n}.stl", tolerance=0.02, angularTolerance=0.1)
        bb = p.val().BoundingBox()
        print(f"{n:16s} x{qty}  solids={nsol}  print {bb.xlen:6.1f} x {bb.ylen:5.1f} x {bb.zlen:5.1f}  ({how})")

    colors = {"fixed": (0.75, 0.75, 0.78), "L": (0.95, 0.85, 0.1), "R": (0.25, 0.25, 0.25),
              "C": (0.92, 0.92, 0.9), "P": (0.15, 0.15, 0.15)}
    asm = cq.Assembly(name="servo_box")
    report = []
    shells = {"shell_lower": (shell_lower(), "fixed"), "shell_upper": (shell_upper(), "fixed"),
              "partition_lower": (partition_lower(), "fixed"), "partition_upper": (partition_upper(), "fixed")}
    for n, (s, k) in shells.items():
        asm.add(s, name=n, color=cq.Color(0.85, 0.85, 0.85, 0.4))
        cq.exporters.export(s, f"{OUT}/assembly/view_{n}.stl", tolerance=0.1, angularTolerance=0.3)
    for deck, z0 in DECKS.items():
        parts = deck_parts(z0)
        for n, (s, k) in parts.items():
            asm.add(s, name=f"{deck}_{n}", color=cq.Color(*colors[k]))
            cq.exporters.export(s, f"{OUT}/assembly/view_{deck}_{n}.stl", tolerance=0.05, angularTolerance=0.2)
        report += check({**parts, **shells}, z0, deck)
    asm.export(f"{OUT}/assembly/servo_box_assembly.step")
    print("\ncollision / mesh report:")
    print("\n".join(report) if report else "  none")
