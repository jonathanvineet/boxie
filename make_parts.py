"""Rack and pinion pair: flat 500 x 300 x 3 mm sheet with a strip of rack teeth
running along its top face, plus a matching spur gear that sits on top of the
strip (gear axis across the slab) and pushes the slab as it turns.

Change the parameters below and re-run:  .venv/bin/python make_parts.py
"""
import math
import cadquery as cq

# ---- parameters (mm) ----
MODULE = 1.0            # tooth size; pitch = pi * module
PRESSURE_ANGLE = 20.0   # degrees, standard
BACKLASH = 0.10         # total play between teeth (helps 3D printing)

RACK_LENGTH = 500.0     # sheet length; teeth run along this direction
RACK_WIDTH = 300.0      # sheet width (across the teeth)
BASE_THICKNESS = 3.0    # sheet thickness, teeth stand on top of this
TEETH_WIDTH = 10.0      # width of the toothed strip on top, centred on the sheet
THICKNESS = 8.0         # gear face width (keep <= TEETH_WIDTH)

GEAR_TEETH = 20         # pitch dia = MODULE * GEAR_TEETH -> 1 turn moves pi*20 = 62.8 mm

# Servo mounting on the gear: screw the servo horn flat onto the gear face.
BORE = 3.2              # centre hole for the horn/spline screw (0 = none)
HORN_HOLES = 4          # holes for screws through the horn arms (0 = none)
HORN_HOLE_RADIUS = 7.0  # distance of those holes from the centre - match your horn
HORN_HOLE_DIA = 1.6     # pilot hole for M2 / horn self-tapping screws

# ---- derived ----
m = MODULE
alpha = math.radians(PRESSURE_ANGLE)
pitch = math.pi * m
addendum = m
dedendum = 1.25 * m


def make_rack():
    # Whole tooth strip is one zig-zag profile in the length/height plane,
    # extruded to TEETH_WIDTH, then stood up on the sheet.
    root_z = BASE_THICKNESS
    tip_z = root_z + dedendum + addendum
    half_p = (pitch - BACKLASH) / 4  # half tooth thickness at pitch line
    t = math.tan(alpha)
    floor = root_z - 0.5             # overlap into the sheet so the union is solid

    n = math.ceil(RACK_LENGTH / pitch) + 1
    pts = [(-2 * pitch, floor)]
    for k in range(-1, n + 1):
        cx = k * pitch
        pts += [
            (cx - half_p - dedendum * t, root_z),
            (cx - half_p + addendum * t, tip_z),
            (cx + half_p - addendum * t, tip_z),
            (cx + half_p + dedendum * t, root_z),
        ]
    pts.append(((n + 2) * pitch, floor))
    # centre the tooth pattern on the sheet so both ends are cut the same
    shift = RACK_LENGTH / 2 - round(RACK_LENGTH / 2 / pitch) * pitch
    pts = [(x + shift, y) for x, y in pts]

    teeth = cq.Workplane("XY").polyline(pts).close().extrude(TEETH_WIDTH)
    clip = cq.Workplane("XY").box(RACK_LENGTH, tip_z + 1, TEETH_WIDTH, centered=False)
    teeth = teeth.intersect(clip)
    # profile height (Y) -> Z, extrusion (Z) -> -Y; then centre the strip on the sheet
    teeth = (teeth.rotate((0, 0, 0), (1, 0, 0), 90)
                  .translate((0, (RACK_WIDTH + TEETH_WIDTH) / 2, 0)))

    sheet = cq.Workplane("XY").box(RACK_LENGTH, RACK_WIDTH, BASE_THICKNESS, centered=False)
    return sheet.union(teeth).clean()


def inv(a):
    return math.tan(a) - a


def make_gear():
    z = GEAR_TEETH
    r = m * z / 2
    rb = r * math.cos(alpha)
    ra = r + addendum
    rf = r - dedendum
    # half tooth angle at pitch circle, minus backlash share
    half_ang = math.pi / (2 * z) - (BACKLASH / 2) / (2 * r)

    def flank_angle(rr):
        rr = max(rr, rb)
        return half_ang + inv(alpha) - inv(math.acos(rb / rr))

    def pol(rr, a):
        return cq.Vector(rr * math.cos(a), rr * math.sin(a), 0)

    r_start = max(rb, rf)
    samples = [r_start + (ra - r_start) * i / 12 for i in range(13)]
    edges = []
    step = 2 * math.pi / z
    for i in range(z):
        c = i * step
        # right flank (negative side), root -> tip
        right = [pol(rr, c - flank_angle(rr)) for rr in samples]
        left = [pol(rr, c + flank_angle(rr)) for rr in reversed(samples)]
        root_r = pol(rf, c - flank_angle(r_start))
        root_l = pol(rf, c + flank_angle(r_start))
        if rf < rb:
            edges.append(cq.Edge.makeLine(root_r, right[0]))
        edges.append(cq.Edge.makeSpline(right))
        edges.append(cq.Edge.makeThreePointArc(right[-1], pol(ra, c), left[0]))
        edges.append(cq.Edge.makeSpline(left))
        if rf < rb:
            edges.append(cq.Edge.makeLine(left[-1], root_l))
        # root arc to next tooth
        nxt = pol(rf, c + step - flank_angle(r_start))
        edges.append(cq.Edge.makeThreePointArc(root_l, pol(rf, c + step / 2), nxt))

    wire = cq.Wire.assembleEdges(edges)
    face = cq.Face.makeFromWires(wire)
    gear = cq.Workplane("XY").add(cq.Solid.extrudeLinear(face, cq.Vector(0, 0, THICKNESS)))
    if BORE > 0:
        gear = gear.faces(">Z").workplane().hole(BORE)
    if HORN_HOLES > 0:
        pts = [(HORN_HOLE_RADIUS * math.cos(2 * math.pi * i / HORN_HOLES),
                HORN_HOLE_RADIUS * math.sin(2 * math.pi * i / HORN_HOLES))
               for i in range(HORN_HOLES)]
        gear = gear.faces(">Z").workplane(centerOption="ProjectedOrigin",
                                          origin=(0, 0, 0)).pushPoints(pts).hole(HORN_HOLE_DIA)
    return gear.clean()


if __name__ == "__main__":
    rack = make_rack()
    gear = make_gear()

    cq.exporters.export(rack, "rack.step")
    cq.exporters.export(gear, "gear.step")
    cq.exporters.export(rack, "rack.stl")
    cq.exporters.export(gear, "gear.stl")

    # Meshed assembly: gear stands on the toothed strip with its axis across the
    # slab (along Y), centre one pitch radius above the rack pitch line, rotated
    # half a tooth so a gap lines up with the centre rack tooth.
    r = m * GEAR_TEETH / 2
    pitch_z = BASE_THICKNESS + dedendum
    placed = (gear.rotate((0, 0, 0), (0, 0, 1), 180 / GEAR_TEETH)
                  .rotate((0, 0, 0), (1, 0, 0), 90)
                  .translate((RACK_LENGTH / 2, (RACK_WIDTH + THICKNESS) / 2, pitch_z + r)))
    asm = cq.Assembly()
    asm.add(rack, name="rack", color=cq.Color("gray"))
    asm.add(placed, name="gear", color=cq.Color("orange"))
    asm.save("assembly_meshed.step")

    for name, part in [("rack", rack), ("gear", gear)]:
        s = part.val()
        bb = s.BoundingBox()
        print(f"{name}: valid={s.isValid()} vol={s.Volume():.2f} mm3 "
              f"size={bb.xlen:.2f} x {bb.ylen:.2f} x {bb.zlen:.2f}")
    overlap = rack.intersect(placed).vals()
    ov = sum(v.Volume() for v in overlap) if overlap else 0.0
    print(f"interference volume when meshed: {ov:.4f} mm3")
    print(f"gear pitch diameter {2*r:.1f}, outside diameter {2*r+2*addendum:.1f}")
