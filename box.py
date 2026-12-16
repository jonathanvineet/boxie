"""Two-layer, four-compartment servo box (v4): 240 x 100 x 350 mm.

    Z 300..350  TOP DECK     lid plates + one shuttle servo
    Z 200..300  upper layer: top-left | top-right   (centre partition)
    Z 150..200  MIDDLE DECK  floor plates + one shuttle servo
    Z   0..150  lower layer: bottom-left | bottom-right

Per deck:
  * Two plates, each half the box wide (4 mm overlap over the partition). L is 1 mm lower than R:
    L slides right UNDER R, R slides left OVER L. Each opens 110 of its 114 mm.
  * The plates roll on 623ZZ bearings pinned into the front and back walls. L's back edge runs on
    MR63 wheels along a 6 mm steel rod; cheeks either side of the rod are its guard rails.
    Nothing fixed crosses the opening except the rack strip (front) and that rod (back).
  * ONE MG995 (360 deg) lies flat on a carriage. Its pinion rolls on a FIXED rack along the
    front wall; the back of the carriage rides an MGN9H block on an MGN9 rail.
  * DIFFERENTIAL: a free 16T idler on the carriage meshes a rack on L (one side) and a rack on
    R (other side), so xL + xR = 2 x carriage. Driving right pushes L open and presses R
    shut against its end wall; driving left does the opposite. Magnets in the end walls hold
    the idle plate shut while the other one closes.

Run:  .venv/bin/python box.py   -> design/ (STEP + print-ready STL + assembly STEP), collision report
"""
import math
import os
import cadquery as cq

OUT = "design"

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
CAR_TOP = 27.0
CAR_BACK_TOP = 23.0
CAR_Z0 = SHAFT_Z - SV_W / 2 - 3        # 2.15
HAT_Z = (MGN_ZC + MGN_BLK_W / 2, MGN_ZC + MGN_BLK_W / 2 + 4)   # 20..24
HAT_Y1 = YB - 1.7
HALL_MAG_R = 1.6                     # 3 x 2 mm magnet in the hat, triggers the hall sensors
HALL_Z = (HAT_Z[0] + HAT_Z[1]) / 2 + 0.25

# ---------------- plates + supports (v4) ----------------
# Plates roll on 623ZZ bearings pinned into the front and back walls, so nothing fixed crosses
# the opening except the rack strip (front) and one 6 mm steel rod (back).
GAP = 0.5
R_Z = (47.0, 50.0)
L_Z = (43.0, 46.0)
L_X = (-XI + GAP, 2.0)                   # plates are half the box; 4 mm overlap over the partition
R_X = (-2.0, XI - GAP)
PLATE_TRAVEL = 110.0                     # each plate opens 110 of the 114 mm compartment
TRAVEL = PLATE_TRAVEL / 2                # carriage travel: the idler doubles it
BRG_D, BRG_W = 10.0, 4.0                 # 623ZZ
R_BRG_ZC = R_Z[0] - BRG_D / 2            # 42
L_BRG_ZC = L_Z[0] - BRG_D / 2            # 38
R_BRG_X = (-100.0, -60.0, -20.0, 20.0, 60.0, 100.0)
L_BRG_X = (-110.0, -80.0, -40.0, 0.0, 40.0, 80.0, 110.0)
RF_BRG_Y = (YF + 0.6, YF + 0.6 + BRG_W)  # 4.6..8.6, on a 0.6 mm boss
RB_BRG_Y = (YB - 0.6 - BRG_W, YB - 0.6)  # 91.4..95.4
L_Y = (RF_BRG_Y[1] + 0.4, 85.4)
R_Y = (YF + GAP, YB - GAP)
LF_BRG_Y = (L_Y[0] + 0.4, L_Y[0] + 0.4 + BRG_W)   # 9.4..13.4, on a wall boss
BRG_PIN_D = 2.9                          # 3 mm dowel, press fit through the wall

# idler differential at the back: xL + xR = 2 * carriage
IDL_T, IDL_FACE = 16, 4.8
IDL_R = MOD * IDL_T / 2                  # 8
IDL_Y = YB - 17.0                        # 79
IDL_Z = (24.6, 24.6 + IDL_FACE)          # 24.6..29.4, above the MGN hat
R_RACK_Y = IDL_Y + IDL_R                 # 87, R rack pitch line, teeth face -Y
L_RACK_Y = IDL_Y - IDL_R                 # 71, L rack pitch line, teeth face +Y
RACK2_BASE = 2.5
RACK_M = 5.5                             # rack runs this far past the contact range
ROD_D, ROD_Y, ROD_ZC = 6.0, IDL_Y, 33.0  # L's back track; it also keeps the idler from lifting
LW_D, LW_W = 6.0, 2.5                    # MR63ZZ wheels on L
LW_ZC = ROD_ZC + ROD_D / 2 + LW_D / 2    # 39
LW_X = (-105.0, -56.0, -7.0)
CHEEK_T, CHEEK_CLR = 1.5, 0.4
CHEEK_IN = ROD_D / 2 + CHEEK_CLR         # 3.4
LW_SPACER = CHEEK_IN - LW_W / 2          # 2.15
SPACER_OD = 5.0
MAG_R = 2.1                              # 4 x 3 mm magnets hold the idle plate shut
L_TAB_Y, R_TAB_Y = (40.0, 46.0), (86.2, 91.0)
L_MAG = (43.0, 40.0)                     # (y, z) of the magnet in the tab and the strike screw
R_MAG = (88.6, 41.5)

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


def rack_y(x0, x1, gap_x, pitch_y, facing, z0, face=IDL_FACE, base=RACK2_BASE):
    """Rack along X with its teeth facing +Y (facing=+1) or -Y (-1), pitch line at pitch_y, z0..z0+face."""
    r = rack_x(x0, x1, gap_x, face, base)               # 2D teeth point +Y, extruded +Z
    if facing < 0:
        r = r.mirror("XZ")
    return r.translate((0, pitch_y, z0))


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
    c = c.union(box(-8, 8, MGN_FACE_Y - 4, HAT_Y1, HAT_Z[0] + 0.5, HAT_Z[1]))        # hat over the block
    c = c.cut(cyl_y(0, HAT_Y1 - 2.1, 2.2, HALL_Z, HALL_MAG_R))                         # hall trigger magnet
    post = cq.Workplane("XY").circle(5.0).extrude(IDL_Z[0] - 0.2 - zb).translate((0, IDL_Y, zb))
    c = c.union(post)                                                                  # idler post
    return c.cut(cq.Workplane("XY").circle(BRG_PIN_D / 2).extrude(7).translate((0, IDL_Y, IDL_Z[0] - 0.2 - 6.5)))


def idler():
    """16T free gear, vertical axis, on a 623ZZ: meshes L's rack on one side and R's on the other."""
    g = gear2d(IDL_T, IDL_FACE)
    g = g.cut(cq.Workplane("XY").circle(BRG_D / 2).extrude(IDL_FACE).translate((0, 0, 0)))
    g = g.union(cq.Workplane("XY").circle(BRG_D / 2).circle(BRG_D / 2 - 0.8).extrude(0.6))   # bearing seat lip
    return g.translate((0, IDL_Y, IDL_Z[0]))


def idler_hw():
    b = cq.Workplane("XY").circle(BRG_D / 2).circle(1.5).extrude(BRG_W).translate((0, IDL_Y, IDL_Z[0] + 0.6))
    pin = cq.Workplane("XY").circle(1.5).extrude(10).translate((0, IDL_Y, IDL_Z[0] - 0.2 - 6.5))
    return b.union(pin)


# ======================= plates =======================
TAB_T = 7.0


def mag_tab(ys, z0, z1, mag, end_x, into):
    """Tab at a plate's outer end; an M3 x 6 steel set screw in its face is the strike for the wall magnet."""
    x0, x1 = (end_x, end_x + TAB_T) if into > 0 else (end_x - TAB_T, end_x)
    t = box(x0, x1, ys[0], ys[1], z0, z1)
    return t.cut(cyl_x(end_x if into > 0 else end_x - 6.0, 6.0, mag[0], mag[1], 1.25))


def l_plate():
    x0, x1 = L_X
    p = box(x0, x1, L_Y[0], L_Y[1], L_Z[0], L_Z[1])
    # rack: teeth face +Y toward the idler, hung from the plate by a web
    p = p.union(rack_y(-TRAVEL - RACK_M, RACK_M, 0.0, L_RACK_Y, +1, IDL_Z[0]))
    back = L_RACK_Y - DED - RACK2_BASE
    p = p.union(box(-TRAVEL - RACK_M, x1, back, L_RACK_Y - DED, IDL_Z[1] - 0.01, L_Z[0] + 0.5))
    # back trucks: two cheeks straddle the rod (the guard rails), MR63ZZ wheel between them
    for dx in LW_X:
        for y0, y1 in ((ROD_Y - CHEEK_IN - CHEEK_T, ROD_Y - CHEEK_IN), (ROD_Y + CHEEK_IN, ROD_Y + CHEEK_IN + CHEEK_T)):
            p = p.union(box(dx - 4, dx + 4, y0, y1, ROD_ZC - 1.5, L_Z[0] + 0.5))
        p = p.cut(cyl_y(dx, ROD_Y - CHEEK_IN - CHEEK_T - 1, 2 * (CHEEK_IN + CHEEK_T) + 2, LW_ZC, BRG_PIN_D / 2))
    p = p.union(mag_tab(L_TAB_Y, 37.0, L_Z[0] + 0.5, L_MAG, x0, +1))
    return p


def r_plate():
    x0, x1 = R_X
    p = box(x0, x1, R_Y[0], R_Y[1], R_Z[0], R_Z[1])
    p = p.union(rack_y(-RACK_M, TRAVEL + RACK_M, 0.0, R_RACK_Y, -1, IDL_Z[0]))
    back = R_RACK_Y + DED + RACK2_BASE
    p = p.union(box(x0, TRAVEL + RACK_M, R_RACK_Y + DED, back, IDL_Z[1] - 0.01, R_Z[0] + 0.5))
    p = p.union(mag_tab(R_TAB_Y, 37.0, R_Z[0] + 0.5, R_MAG, x1, -1))
    return p


def l_wheels():
    out = None
    for dx in LW_X:
        w = cq.Workplane("XZ").circle(LW_D / 2).circle(1.5).extrude(-LW_W).translate((dx, ROD_Y - LW_W / 2, LW_ZC))
        w = w.union(cyl_y(dx, ROD_Y - CHEEK_IN, LW_SPACER, LW_ZC, SPACER_OD / 2))
        w = w.union(cyl_y(dx, ROD_Y + LW_W / 2, LW_SPACER, LW_ZC, SPACER_OD / 2))
        w = w.union(cyl_y(dx, ROD_Y - CHEEK_IN - CHEEK_T, 2 * (CHEEK_IN + CHEEK_T), LW_ZC, 1.5))
        out = w if out is None else out.union(w)
    return out


# ======================= fixed deck parts =======================
def fixed_rack():
    r = rack_x(-XI, XI, pin_x0(), PIN_Y[1] - PIN_Y[0] - 0.2, RACK_BASE)
    r = r.rotate((0, 0, 0), (1, 0, 0), 90).translate((0, PIN_Y[1] - 0.2, PITCH_Z))
    r = r.union(box(-XI, XI, YF, PIN_Y[0], -6.0, PITCH_Z))                                   # roller strip
    r = r.union(box(-XI, XI, PIN_Y[0] - 0.01, PIN_Y[1] - 0.2, -6.0, PITCH_Z - DED - RACK_BASE + 0.01))
    for x in (-100, -50, 0, 50, 100):
        r = r.cut(cyl_y(x, YF, 4.0, -2.0, INSERT_D / 2))
    return r


def bearing_y(x, y0, zc, pin_from):
    b = cq.Workplane("XZ").circle(BRG_D / 2).circle(1.5).extrude(-BRG_W).translate((x, y0, zc))
    p0, p1 = (pin_from, y0 + BRG_W - 0.3) if pin_from < y0 else (y0 + 0.3, pin_from)
    return b.union(cyl_y(x, p0, p1 - p0, zc, 1.5))


def wall_bearings():
    """Fixed 623ZZ rollers: R on front + back walls, L on front-wall bosses. 3 mm dowels from outside."""
    out = None
    for x in R_BRG_X:
        for y0, wall in ((RF_BRG_Y[0], 0.0), (RB_BRG_Y[0], D)):
            b = bearing_y(x, y0, R_BRG_ZC, wall)
            out = b if out is None else out.union(b)
    for x in L_BRG_X:
        out = out.union(bearing_y(x, LF_BRG_Y[0], L_BRG_ZC, 0.0))
    return out


def l_rod():
    """6 mm steel rod, 239 mm: through the left end wall, 3 mm into the right one."""
    return cyl_x(-W / 2, W - 1.0, ROD_Y, ROD_ZC, ROD_D / 2)


def spacer():
    """Axle spacer, 2.1 mm: one each side of every MR63 wheel on L."""
    return cq.Workplane("XY").circle(SPACER_OD / 2).circle(1.65).extrude(LW_SPACER - 0.05)


def partition(z0, z1):
    return box(-PART_T / 2, PART_T / 2, YF + 0.2, YB - 0.2, z0, z1)


# ======================= shells =======================
def wall_holes(s, z0):
    for x in (-100, -50, 0, 50, 100):
        s = s.cut(cyl_y(x, -1, WALL + 2, z0 - 2.0, SCREW_D / 2))                       # rack
    for x in rail_hole_xs():
        s = s.cut(cyl_y(x, YB - 1, WALL + 2, z0 + MGN_ZC, SCREW_D / 2))                # MGN rail
    for x in R_BRG_X:                                                                  # R rollers, 0.6 mm bosses
        s = s.union(cyl_y(x, YF, 0.6, z0 + R_BRG_ZC, 2.8)).union(cyl_y(x, YB - 0.6, 0.6, z0 + R_BRG_ZC, 2.8))
        s = s.cut(cyl_y(x, -1, YF + 0.6 + 1.01, z0 + R_BRG_ZC, BRG_PIN_D / 2))
        s = s.cut(cyl_y(x, YB - 0.6 - 0.01, WALL + 2, z0 + R_BRG_ZC, BRG_PIN_D / 2))
    for x in L_BRG_X:                                                                  # L rollers on bosses
        zc = z0 + L_BRG_ZC
        boss = box(x - 3.5, x + 3.5, YF - 0.01, LF_BRG_Y[0], zc - 3.5, zc + 3.5)
        drop = LF_BRG_Y[0] - YF
        wedge = (cq.Workplane("YZ").polyline([(YF - 0.01, zc - 3.5), (LF_BRG_Y[0], zc - 3.5), (YF - 0.01, zc - 3.5 - drop)])
                 .close().extrude(7).translate((x - 3.5, 0, 0)))                    # 45 deg, prints without support
        s = s.union(boss).union(wedge)
        s = s.cut(cyl_y(x, -1, LF_BRG_Y[0] + 1.01, zc, BRG_PIN_D / 2))
    s = s.cut(cyl_x(-W / 2 - 1, WALL + 2, ROD_Y, z0 + ROD_ZC, ROD_D / 2 + 0.1))      # rod: through the left wall
    s = s.cut(cyl_x(XI - 0.01, 3.0, ROD_Y, z0 + ROD_ZC, ROD_D / 2 + 0.1))             # ... 3 mm into the right
    s = s.cut(cyl_x(-XI - 3.2, 3.21, L_MAG[0], z0 + L_MAG[1], MAG_R))                # 4 x 3 magnet pockets
    s = s.cut(cyl_x(XI - 0.01, 3.21, R_MAG[0], z0 + R_MAG[1], MAG_R))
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
    """name -> (shape, kind). kind: fixed | L | R | C (carriage) | P (pinion) | I (idler)."""
    t = lambda s: s.translate((0, 0, z0))
    return {
        "fixed_rack": (t(fixed_rack()), "fixed"),
        "mgn_rail": (t(mgn_rail()), "fixed"),
        "bearings": (t(wall_bearings()), "fixed"),
        "rod": (t(l_rod()), "fixed"),
        "plate_L": (t(l_plate()), "L"),
        "wheels_L": (t(l_wheels()), "L"),
        "plate_R": (t(r_plate()), "R"),
        "carriage": (t(carriage()), "C"),
        "mgn_block": (t(mgn_block()), "C"),
        "servo": (t(servo_dummy()), "C"),
        "idler_hw": (t(idler_hw()), "C"),
        "pinion": (t(pinion_roller().translate((pin_x0(), 0, SHAFT_Z))), "P"),
        "idler": (t(idler()), "I"),
    }


def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0


def pose(parts, z0, dl, dr):
    """dl: how far L has opened (moves +X), dr: how far R has opened (moves -X). Carriage = (dl - dr) / 2."""
    c = (dl - dr) / 2
    th = math.degrees((dl + dr) / (2 * IDL_R))
    px = pin_x0()
    out = {}
    for n, (s, k) in parts.items():
        if k == "L":
            s = s.translate((dl, 0, 0))
        elif k == "R":
            s = s.translate((-dr, 0, 0))
        elif k == "C":
            s = s.translate((c, 0, 0))
        elif k == "P":
            s = s.rotate((px, 0, z0 + SHAFT_Z), (px, 1, z0 + SHAFT_Z), math.degrees(c / PIN_R)).translate((c, 0, 0))
        elif k == "I":
            s = s.rotate((0, IDL_Y, 0), (0, IDL_Y, 1), th).translate((c, 0, 0))
        out[n] = (s, k)
    return out


MESH = {frozenset(p) for p in (("pinion", "fixed_rack"), ("idler", "plate_L"), ("idler", "plate_R"))}
SKIP = MESH | {frozenset(p) for p in (("pinion", "servo"), ("idler", "idler_hw"))}
STATES = [("closed", 0, 0), ("L half", PLATE_TRAVEL / 2, 0), ("L open", PLATE_TRAVEL, 0),
          ("R half", 0, PLATE_TRAVEL / 2), ("R open", 0, PLATE_TRAVEL)]


def check(parts, z0, label):
    bad = []
    names = list(parts)
    for sname, dl, dr in STATES:
        m = pose(parts, z0, dl, dr)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                if m[a][1] == m[b][1] or frozenset((a, b)) in SKIP:
                    continue
                v = vol(m[a][0], m[b][0])
                if v > 0.01:
                    bad.append(f"  [{label} {sname}] {a} x {b}: {v:.2f} mm3")
        for pair in MESH:
            a, b = sorted(pair)
            mv = vol(m[a][0], m[b][0])
            if mv > 0.01:
                bad.append(f"  [{label} {sname}] {a} x {b} (mesh): {mv:.3f} mm3")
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
    "shell_lower": (shell_lower, 1, "asis", "Floor on the bed. 4 walls, 15% infill. Roller bosses have 45 deg wedges: no supports."),
    "shell_upper": (shell_upper, 1, "asis", "Either rim on the bed. 4 walls, 15% infill, no supports."),
    "partition_lower": (partition_lower, 1, "side", "Flat. No supports."),
    "partition_upper": (partition_upper, 1, "side", "Flat. No supports."),
    "fixed_rack": (fixed_rack, 2, "back", "Wall face down so the teeth print as vertical walls. 100% infill."),
    "plate_L": (l_plate, 2, "flip", "Top face down; rack, cheeks and tab up. 4 walls, 40% infill, no supports."),
    "plate_R": (r_plate, 2, "flip", "Top face down; rack and tab up. 4 walls, 40% infill, no supports."),
    "carriage": (carriage, 2, "asis", "Floor down. Supports only under the hat over the MGN block. 40% infill."),
    "pinion_roller": (pinion_roller, 2, "back", "Roller face down. 100% infill, 0.12 mm layers."),
    "idler": (lambda: idler().translate((0, -IDL_Y, -IDL_Z[0])), 2, "asis", "Lip down. 100% infill, 0.12 mm layers."),
    "spacer": (spacer, 12, "asis", "Print 12 (2 per MR63 wheel)."),
}


if __name__ == "__main__":
    for d in ("step", "stl_print", "assembly"):
        os.makedirs(f"{OUT}/{d}", exist_ok=True)
    print(f"carriage travel {TRAVEL:.2f} mm each way = {TRAVEL / (2 * math.pi * PIN_R):.2f} pinion turns; "
          f"plates move {PLATE_TRAVEL:.0f} mm")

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
              "C": (0.92, 0.92, 0.9), "P": (0.15, 0.15, 0.15), "I": (0.15, 0.15, 0.15)}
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
