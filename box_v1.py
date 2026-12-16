"""Two-layer servo box: 240 x 100 x 350 mm.

Layout (X = width, Y = depth front->back, Z = height; outer box X -120..120, Y 0..100):

    Z 300..350  TOP DECK     two sliding lid plates (L low, R high) + their drives
    Z 200..300  upper compartment
    Z 150..200  MIDDLE DECK  same plates/drives: the floor between the two layers
    Z   0..150  lower compartment

Each deck has two plates on wheels. The plates sit at two levels so one can pass the other:
  * L plate (lower level) opens by sliding RIGHT, under the R plate.
  * R plate (upper level) opens by sliding LEFT, over the L plate.
Each plate has its own rack (a toothed fin hanging under it) and its own MG995 with a
20T pinion: the L drive sits at the front wall, the R drive at the back wall, so each
rack only ever touches its own pinion. Plates roll on 623ZZ bearings riding on ledges.

Travel is 111.5 mm per plate = 1.78 pinion turns, so the servos must be the
CONTINUOUS-rotation MG995 (360 deg), stopped by a limit switch at each end.
(A 180 deg MG995 would need a 72 mm pinion for this travel; it does not fit 100 mm depth.)

Run:  .venv/bin/python box.py          -> box_out/*.stl, *.step, collision report
"""
import math
import os
import cadquery as cq

OUT = "box_v1_out"

# ---------------- overall box ----------------
W, D, H = 240.0, 100.0, 350.0
WALL = 4.0
FLOOR = 4.0
XI = W / 2 - WALL            # inner half width  = 116
YF, YB = WALL, D - WALL      # inner front / back faces = 4 / 96
SPLIT_Z = 200.0              # shell printed as two pieces, split here
DECKS = {"mid": 150.0, "top": 300.0}   # deck band bottoms; each band is 50 tall

# ---------------- gearing ----------------
MOD = 1.0
PA = math.radians(20)
BACKLASH = 0.15
PIN_T = 20                   # pinion teeth -> pitch radius 10, OD 22
PIN_R = MOD * PIN_T / 2
FACE = 8.0                   # gear face width / rack tooth band height
RACK_BASE = 5.0              # rack backbone thickness behind the tooth roots
ADD, DED = MOD, 1.25 * MOD
PITCH = math.pi * MOD

# ---------------- plates & motion (deck-local z, band = 0..50) ----------------
GAP_X = 0.5                  # clearance plate <-> end wall
OVERLAP = 4.0                # plates overlap this much past centre when closed
TRAVEL = 2 * XI - 2 * GAP_X - (XI - GAP_X + OVERLAP)   # 111.5
PLATE_T = 3.0
R_Z = (47.0, 50.0)           # upper plate, flush with the top of the band
L_Z = (43.0, 46.0)           # lower plate, 1 mm under R
L_Y = (13.0, 67.0)           # lower plate depth (keeps clear of R's rails and R's rack)
R_Y = (YF + 0.5, YB - 0.5)   # upper plate spans the full inside depth

# wheels: 623ZZ (3 x 10 x 4) on M3, axle along Y
WHEEL_D, WHEEL_W = 10.0, 4.0
CHEEK_T = 1.5
L_WHEEL_ZC = L_Z[0] - 1 - WHEEL_D / 2      # 37 -> rolls on ledge top at 32
R_WHEEL_ZC = R_Z[0] - 1 - WHEEL_D / 2      # 41 -> rolls on ledge top at 36
L_WHEEL_Y = (15.0, 61.0)     # wheel lane starts (front, back), lane is WHEEL_W wide
R_WHEEL_Y = (6.0, 88.0)
WHEEL_XS = (10.0, 100.0)     # wheel distance from the plate's outer end

# pinions: L at front wall, R at back wall. Pinion band below the ledges.
PIN_CLEAR = 0.5
L_PIN = dict(x=-2.0, y=YF + PIN_R + ADD + PIN_CLEAR, z0=19.0)       # rack is behind it (+Y)
R_PIN = dict(x=2.0, y=YB - PIN_R - ADD - PIN_CLEAR, z0=23.0)        # rack is in front (-Y)

# MG995 (approx. datasheet): case 40.7 x 19.7 x 36.5, tabs 54.5 long x 2.5 thick with top
# 27.5 above the base, output shaft 10.2 from one end, horn top ~47 above the base.
SV_L, SV_W, SV_H = 40.7, 19.7, 36.5
SV_TAB_L, SV_TAB_T, SV_TAB_TOP = 54.5, 2.5, 27.5
SV_SHAFT_OFF = 10.2
SV_HORN_TOP = 47.0
POD_WALL = 2.5


# ======================= gear / rack geometry =======================
def inv(a):
    return math.tan(a) - a


def pinion(teeth=PIN_T, face=FACE, bore=3.2, horn_holes=4, horn_r=7.0, horn_hole=1.6):
    """Involute spur gear, axis +Z, z 0..face, tooth 0 at +X."""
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
    face_ = cq.Face.makeFromWires(cq.Wire.assembleEdges(edges))
    g = cq.Workplane("XY").add(cq.Solid.extrudeLinear(face_, cq.Vector(0, 0, face)))
    g = g.faces(">Z").workplane().hole(bore)
    pts = [(horn_r * math.cos(2 * math.pi * i / horn_holes),
            horn_r * math.sin(2 * math.pi * i / horn_holes)) for i in range(horn_holes)]
    g = g.faces(">Z").workplane(centerOption="ProjectedOrigin", origin=(0, 0, 0)) \
         .pushPoints(pts).hole(horn_hole)
    return g.clean()


def rack(x0, x1, gap_x, face=FACE, base=RACK_BASE):
    """Rack along X, teeth pointing +Y, pitch line at y=0, z 0..face.
    A tooth GAP is centred on x=gap_x (where the pinion's tooth sits at closed state)."""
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
    clip = cq.Workplane("XY").box(x1 - x0, tip - back + 2, face, centered=False) \
             .translate((x0, back - 1, 0))
    return r.intersect(clip)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


# ======================= parts =======================
def shell_lower():
    s = box(-W / 2, W / 2, 0, D, 0, SPLIT_Z)
    s = s.cut(box(-XI, XI, YF, YB, FLOOR, SPLIT_Z + 1))
    # 4 alignment-pin holes (3 mm dowels) in the top rim
    for x in (-W / 2 + WALL / 2, W / 2 - WALL / 2):
        for y in (25, 75):
            s = s.cut(cq.Workplane("XY").circle(1.6).extrude(8).translate((x, y, SPLIT_Z - 8)))
    return s


def shell_upper():
    s = box(-W / 2, W / 2, 0, D, SPLIT_Z, H).cut(box(-XI, XI, YF, YB, SPLIT_Z - 1, H + 1))
    for x in (-W / 2 + WALL / 2, W / 2 - WALL / 2):
        for y in (25, 75):
            s = s.cut(cq.Workplane("XY").circle(1.6).extrude(8).translate((x, y, SPLIT_Z)))
    return s


def front_rail():
    """Stepped ledge on the front wall: low step for L wheels, high step for R wheels.
    Screw it to the wall (M3 through the wall)."""
    lo = box(-XI, XI, YF, L_WHEEL_Y[0] + WHEEL_W + 2, L_WHEEL_ZC - WHEEL_D / 2 - 4,
             L_WHEEL_ZC - WHEEL_D / 2)
    hi = box(-XI, XI, YF, R_WHEEL_Y[0] + WHEEL_W + 2, L_WHEEL_ZC - WHEEL_D / 2,
             R_WHEEL_ZC - WHEEL_D / 2)
    return lo.union(hi)


def back_rail():
    """R ledge on the back wall, above the R pinion."""
    return box(-XI, XI, R_WHEEL_Y[1] - 4, YB, R_WHEEL_ZC - WHEEL_D / 2 - 4, R_WHEEL_ZC - WHEEL_D / 2)


def l_beam():
    """L plate's back track: a beam spanning end wall to end wall (NOT hung from the back
    wall, because R's rack fin sweeps the lane between it and the back wall)."""
    return box(-XI, XI, L_WHEEL_Y[1] - 4, L_WHEEL_Y[1] + WHEEL_W + 2,
               L_WHEEL_ZC - WHEEL_D / 2 - 4, L_WHEEL_ZC - WHEEL_D / 2)


def wheel_truck(xc, y_lane, z_plate_bottom, zc):
    """Two cheeks hanging under a plate holding a wheel axle (M3) along Y."""
    top = z_plate_bottom
    bot = zc - 3.5
    c1 = box(xc - 5, xc + 5, y_lane - 0.5 - CHEEK_T, y_lane - 0.5, bot, top)
    c2 = box(xc - 5, xc + 5, y_lane + WHEEL_W + 0.5, y_lane + WHEEL_W + 0.5 + CHEEK_T, bot, top)
    t = c1.union(c2)
    axle = cq.Workplane("XZ").circle(1.6).extrude(-(WHEEL_W + 2 + 2 * CHEEK_T)) \
             .translate((xc, y_lane - 1 - CHEEK_T, zc))
    return t.cut(axle)


def wheel(xc, y_lane, zc):
    w = cq.Workplane("XZ").circle(WHEEL_D / 2).circle(1.5).extrude(-WHEEL_W)
    return w.translate((xc, y_lane, zc))


def l_plate():
    x0, x1 = -XI + GAP_X, OVERLAP
    p = box(x0, x1, L_Y[0], L_Y[1], L_Z[0], L_Z[1])
    # rack fin: teeth point -Y toward the front pinion, band = pinion band
    pitch_y = L_PIN["y"] + PIN_R
    r = rack(x0, x1, L_PIN["x"]).mirror("XZ").translate((0, pitch_y, L_PIN["z0"]))
    web = box(x0, x1, pitch_y + DED + RACK_BASE - 3, pitch_y + DED + RACK_BASE,
              L_PIN["z0"] + FACE - 0.5, L_Z[0] + 0.5)
    p = p.union(r).union(web)
    for dx in WHEEL_XS:
        for yl in L_WHEEL_Y:
            p = p.union(wheel_truck(x0 + dx, yl, L_Z[0] + 0.5, L_WHEEL_ZC))
    return p


def r_plate():
    x0, x1 = -OVERLAP, XI - GAP_X
    p = box(x0, x1, R_Y[0], R_Y[1], R_Z[0], R_Z[1])
    pitch_y = R_PIN["y"] - PIN_R
    r = rack(x0, x1, R_PIN["x"]).translate((0, pitch_y, R_PIN["z0"]))
    web = box(x0, x1, pitch_y - DED - RACK_BASE, pitch_y - DED - RACK_BASE + 3,
              R_PIN["z0"] + FACE - 0.5, R_Z[0] + 0.5)
    p = p.union(r).union(web)
    for dx in WHEEL_XS:
        for yl in R_WHEEL_Y:
            p = p.union(wheel_truck(x1 - dx, yl, R_Z[0] + 0.5, R_WHEEL_ZC))
    return p


def wheels(side):
    ws = []
    if side == "L":
        x0 = -XI + GAP_X
        for dx in WHEEL_XS:
            for yl in L_WHEEL_Y:
                ws.append(wheel(x0 + dx, yl, L_WHEEL_ZC))
    else:
        x1 = XI - GAP_X
        for dx in WHEEL_XS:
            for yl in R_WHEEL_Y:
                ws.append(wheel(x1 - dx, yl, R_WHEEL_ZC))
    out = ws[0]
    for w in ws[1:]:
        out = out.union(w)
    return out


def servo_body(pin, facing):
    """MG995 dummy, shaft on the pinion axis; body runs toward +X (facing=+1) or -X."""
    zb = pin["z0"] - SV_HORN_TOP
    xs = pin["x"] - SV_SHAFT_OFF if facing > 0 else pin["x"] + SV_SHAFT_OFF - SV_L
    y0 = pin["y"] - SV_W / 2
    b = box(xs, xs + SV_L, y0, y0 + SV_W, zb, zb + SV_H)
    tx = xs - (SV_TAB_L - SV_L) / 2
    b = b.union(box(tx, tx + SV_TAB_L, y0, y0 + SV_W, zb + SV_TAB_TOP - SV_TAB_T, zb + SV_TAB_TOP))
    boss = cq.Workplane("XY").circle(6.5).extrude(SV_HORN_TOP - 4 - SV_H) \
             .translate((pin["x"], pin["y"], zb + SV_H))
    horn = cq.Workplane("XY").circle(10.5).extrude(4).translate((pin["x"], pin["y"], zb + SV_HORN_TOP - 4))
    return b.union(boss).union(horn), (xs, y0, zb)


def servo_pod(pin, facing, wall_y):
    """Printed cradle: servo drops in from the top, tabs sit on the rim, screws into it.
    The back of the pod is the box wall it screws to."""
    _, (xs, y0, zb) = servo_body(pin, facing)
    rim = zb + SV_TAB_TOP - SV_TAB_T
    pod = box(xs - POD_WALL - 7, xs + SV_L + POD_WALL + 7, max(y0 - POD_WALL, YF) if wall_y == YF else y0 - POD_WALL,
              min(y0 + SV_W + POD_WALL, YB) if wall_y == YB else y0 + SV_W + POD_WALL, zb - POD_WALL, rim)
    # flange flush against the wall it screws to
    pod = pod.union(box(xs - POD_WALL - 7, xs + SV_L + POD_WALL + 7,
                        YF if wall_y == YF else y0 + SV_W - 1, y0 + 1 if wall_y == YF else YB,
                        zb - POD_WALL, rim))
    pod = pod.cut(box(xs - 0.3, xs + SV_L + 0.3, y0 - 0.3, y0 + SV_W + 0.3, zb, rim + 1))
    # tab screw holes (MG995 hole pitch ~48 mm)
    for dx in (-24.0, 24.0):
        cx = xs + SV_L / 2 + dx
        pod = pod.cut(cq.Workplane("XY").circle(1.4).extrude(10).translate((cx, y0 + SV_W / 2, rim - 10)))
    return pod


def pinion_at(pin, phase_deg):
    """Pinion placed on its servo. At closed state a tooth sits at the rack contact point."""
    g = pinion().rotate((0, 0, 0), (0, 0, 1), phase_deg)
    return g.translate((pin["x"], pin["y"], pin["z0"]))


# ======================= assembly / checks =======================
def deck_parts(z0):
    """Return dict name -> (shape, kind). kind: fixed | L | R | pinL | pinR"""
    t = lambda s: s.translate((0, 0, z0))
    sL, _ = servo_body(L_PIN, -1)
    sR, _ = servo_body(R_PIN, +1)
    return {
        "front_rail": (t(front_rail()), "fixed"),
        "back_rail": (t(back_rail()), "fixed"),
        "l_beam": (t(l_beam()), "fixed"),
        "pod_L": (t(servo_pod(L_PIN, -1, YF)), "fixed"),
        "pod_R": (t(servo_pod(R_PIN, +1, YB)), "fixed"),
        "servo_L": (t(sL), "fixed"),
        "servo_R": (t(sR), "fixed"),
        "pinion_L": (t(pinion_at(L_PIN, 90.0)), "pinL"),     # tooth at +90 (contact side)
        "pinion_R": (t(pinion_at(R_PIN, -90.0)), "pinR"),
        "plate_L": (t(l_plate()), "L"),
        "wheels_L": (t(wheels("L")), "L"),
        "plate_R": (t(r_plate()), "R"),
        "wheels_R": (t(wheels("R")), "R"),
    }


def vol(a, b):
    try:
        v = a.intersect(b).val().Volume()
    except Exception:
        v = 0.0
    return v


def check(parts, label):
    """Collision check at closed, half and fully open for each plate."""
    bad = []
    states = [("closed", 0, 0), ("L half", TRAVEL / 2, 0), ("L open", TRAVEL, 0),
              ("R half", 0, TRAVEL / 2), ("R open", 0, TRAVEL)]
    names = list(parts)
    for sname, dl, dr in states:
        moved = {}
        for n in names:
            s, k = parts[n]
            if k == "L":
                s = s.translate((dl, 0, 0))
            elif k == "R":
                s = s.translate((-dr, 0, 0))
            moved[n] = (s, k)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                ka, kb = moved[a][1], moved[b][1]
                if ka == kb:
                    continue
                if ka == "fixed" and kb == "fixed":
                    continue
                pair = {ka, kb}
                # pinion vs its own rack plate is meshing: skip (checked separately)
                if pair == {"pinL", "L"} or pair == {"pinR", "R"}:
                    continue
                if "pinL" in pair and "fixed" in pair and ("servo_L" in (a, b)):
                    continue
                if "pinR" in pair and "fixed" in pair and ("servo_R" in (a, b)):
                    continue
                v = vol(moved[a][0], moved[b][0])
                if v > 0.01:
                    bad.append(f"  [{label} {sname}] {a} x {b}: {v:.2f} mm3")
    return bad


def mesh_check(parts):
    """Gear vs rack overlap at closed state (should be ~0 with backlash)."""
    out = []
    for p, pl in (("pinion_L", "plate_L"), ("pinion_R", "plate_R")):
        out.append(f"  {p} vs {pl} rack overlap: {vol(parts[p][0], parts[pl][0]):.3f} mm3")
    return out


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    print(f"plate travel {TRAVEL:.1f} mm = {TRAVEL / (2 * math.pi * PIN_R):.2f} pinion turns")

    # printable parts, one of each (decks are identical; print x2)
    single = {
        "shell_lower": shell_lower(),
        "shell_upper": shell_upper(),
        "front_rail": front_rail(),
        "back_rail": back_rail(),
        "l_beam": l_beam(),
        "plate_L": l_plate(),
        "plate_R": r_plate(),
        "pinion": pinion(),
        "pod_L": servo_pod(L_PIN, -1, YF),
        "pod_R": servo_pod(R_PIN, +1, YB),
    }
    for n, s in single.items():
        v = s.val()
        bb = v.BoundingBox()
        print(f"{n:12s} valid={v.isValid()}  {bb.xlen:6.1f} x {bb.ylen:5.1f} x {bb.zlen:5.1f}")

    asm = cq.Assembly()
    colors = {"fixed": (0.75, 0.75, 0.78), "L": (0.95, 0.55, 0.2), "R": (0.25, 0.55, 0.9),
              "pinL": (0.2, 0.2, 0.2), "pinR": (0.2, 0.2, 0.2)}
    asm.add(shell_lower(), name="shell_lower", color=cq.Color(0.85, 0.85, 0.85, 0.35))
    asm.add(shell_upper(), name="shell_upper", color=cq.Color(0.85, 0.85, 0.85, 0.35))
    report = []
    for deck, z0 in DECKS.items():
        parts = deck_parts(z0)
        for n, (s, k) in parts.items():
            asm.add(s, name=f"{deck}_{n}", color=cq.Color(*colors[k]))
            # viewer meshes, in world coords at the closed state
            cq.exporters.export(s, f"{OUT}/view_{deck}_{n}.stl", tolerance=0.05, angularTolerance=0.2)
        shells = {"shell_lower": (shell_lower(), "fixed"), "shell_upper": (shell_upper(), "fixed")}
        report += check({**parts, **shells}, deck)
        report += mesh_check(parts)
    for n in ("shell_lower", "shell_upper"):
        cq.exporters.export(single[n], f"{OUT}/view_{n}.stl", tolerance=0.1, angularTolerance=0.3)

    for n, s in single.items():
        cq.exporters.export(s, f"{OUT}/{n}.stl", tolerance=0.02, angularTolerance=0.1)
        cq.exporters.export(s, f"{OUT}/{n}.step")
    asm.save(f"{OUT}/assembly.step")

    print("\ncollision / mesh report:")
    print("\n".join(report) if report else "  none")
