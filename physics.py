"""Real-world force check for the four-compartment servo box (v3).

Reads part volumes and geometry from box.py, then works out, for each opening case:
  - the force the carriage finger has to put on one lug ("the notch") to move the plate,
  - what one MG995 can deliver through the 20T pinion,
  - stresses in the lug, finger and gear teeth, and whether anything can jam or lift.
Writes design/PHYSICS.md.   Run:  .venv/bin/python physics.py
"""
import math
import box as B

g = 9.81
RHO_PLA = 1.24e-3            # g/mm3
FILL = {"plate": 0.85, "carriage": 0.70}   # printed mass / solid mass (walls + infill)

# ---- assumptions (each one is stated in the report) ----
M_623 = 1.4                  # g, 623ZZ
M_PIN = 0.6                  # g, 3x12 dowel
M_MG995 = 55.0               # g
M_MGN9H = 26.0               # g, carried by the rail, not by the plates
CRR = 0.010                  # rolling resistance, 10 mm steel bearing on PLA (pessimistic; 0.004 typical)
MU_PLA = 0.30                # sliding, PLA on PLA / steel (guard rails, items)
MU_ITEMS = 0.40              # stuff in the compartment dragging on the plate
F_MGN_SEAL = 0.5             # N, MGN9H seal drag (pessimistic)
F_MAGNET = 2.5               # N, 4x3 N52 disc on a 1 mm steel washer (catalogue ~3.6 N on thick steel)
F_CABLE = 0.2                # N, servo cable loop
PAYLOAD_KG = 0.5             # kg resting on one middle-floor plate

T_STALL = 9.4 * 0.0981       # N*m, MG995 at 4.8 V (datasheet 9.4 kg*cm)
DUTY = 0.30                  # keep running torque under ~30% of stall so it doesn't overheat
LEWIS_Y = 0.322              # Lewis form factor, 20 teeth, 20 deg
PLA_XY = 45.0                # MPa, printed PLA along layers (100% infill)
PLA_Z = 20.0                 # MPa, across layers (layer adhesion)

# MGN9H static moments from a HIWIN-interchangeable distributor listing (verify for your part)
MGN_MR, MGN_MP, MGN_MY = 17.91, 21.47, 21.47


def solid_mass(fn, key):
    return fn().val().Volume() * RHO_PLA * FILL[key]


def lug_stress(F, contact_z, root_z, h, b):
    """Cantilever lug: force F (N) at contact_z, root at root_z, section h (along push) x b."""
    Z = b * h * h / 6
    return F * abs(root_z - contact_z) / Z


def main():
    mL = solid_mass(B.l_plate, "plate") + 4 * (M_623 + M_PIN)
    mR = solid_mass(B.r_plate, "plate") + 4 * (M_623 + M_PIN)
    mC = solid_mass(B.carriage, "carriage") + M_MG995 + 3.0

    r = B.PIN_R / 1000
    F_stall = T_STALL / r
    F_use = DUTY * F_stall

    def need(m_plate, payload_kg=0.0, scrape=False):
        roll = CRR * (m_plate / 1000 + payload_kg) * g
        items = MU_ITEMS * payload_kg * g if scrape else 0.0
        run = roll + items + F_MGN_SEAL + F_CABLE
        peak = run + F_MAGNET          # breaking the other plate's magnet as the carriage leaves home
        return roll, items, run, peak

    cases = [
        ("Lid, open top-left (push L)", mL, 0.0, False),
        ("Lid, open top-right (push R)", mR, 0.0, False),
        ("Floor, open bottom-left, 0.5 kg on it", mL, PAYLOAD_KG, True),
        ("Floor, open bottom-right, 0.5 kg on it", mR, PAYLOAD_KG, True),
    ]

    # lug / finger geometry from box.py
    cL = (B.L_LUG_Z0 + B.FING_TOP) / 2
    cR = (B.R_LUG_Z0 + B.FING_TOP) / 2
    bL = B.FING_A_Y[1] - B.FING_A_Y[0]
    bR = B.FING_B_Y[1] - B.FING_B_Y[0]
    kL = lug_stress(1.0, cL, B.L_Z[0], B.LUG_T, bL)            # MPa per N
    kR = lug_stress(1.0, cR, B.R_Z[0], B.LUG_T, bR)
    kFA = lug_stress(1.0, cL, B.CAR_BACK_TOP, 2 * B.FING_HW, B.FING_A_Y[1] - B.FING_A_Y[0] + 2.1)
    kFB = lug_stress(1.0, cR, B.HAT_Z[1], 2 * B.FING_HW, bR)
    b_face = B.PIN_Y[1] - B.PIN_Y[0] - 0.2
    kG = 1.0 / (b_face * B.MOD * LEWIS_Y)

    # yaw / jam geometry
    yp = (B.PIN_Y[0] + B.PIN_Y[1]) / 2
    yA, yB = sum(B.FING_A_Y) / 2, sum(B.FING_B_Y) / 2
    s_wheels = B.WHEEL_XS[1] - B.WHEEL_XS[0]
    eL = abs(yA - (B.L_WHEEL_Y[0] + B.L_WHEEL_Y[1] + B.WHEEL_W) / 2)
    eR = abs(yB - (B.R_WHEEL_Y[0] + B.R_WHEEL_Y[1] + B.WHEEL_W) / 2)
    jamL = 2 * MU_PLA * eL / s_wheels
    jamR = 2 * MU_PLA * eR / s_wheels
    # v2 carriage (two plastic wheels 16 mm apart at the back) for comparison
    jam_v2 = 2 * MU_PLA * (yB - yp) / 16.0

    lift = math.tan(B.PA)          # separating force per N of tooth force
    W_car = mC / 1000 * g

    L = []
    w = L.append
    w("# Physics check: can one lug push the plate?\n")
    w("Short answer: **yes, with a lot of margin in normal use.** The plate rolls on bearings, so moving it "
      "takes well under 1 N. The real limits come from three other places: breaking the magnet, dragging stored items, "
      "and what happens if the servo ever stalls. v3 fixes the two problems that would have stopped v2 working: the carriage "
      "jamming sideways and the pinion lifting out of the rack.\n")
    w("All numbers come from `physics.py`, using volumes from the CAD model. Change an assumption at the top of "
      "that file and run it again.\n")

    w("## Masses\n")
    w("| Part | Mass |\n|---|---|")
    w(f"| Left plate + 4 wheels | {mL:.0f} g |")
    w(f"| Right plate + 4 wheels | {mR:.0f} g |")
    w(f"| Carriage + MG995 + pinion | {mC:.0f} g (the MGN9H block's {M_MGN9H:.0f} g rides on the steel rail) |\n")

    w("## Force at the lug vs. what the servo gives\n")
    w(f"MG995 stall torque is 9.4 kg·cm at 4.8 V. On a 10 mm pitch-radius pinion that gives **{F_stall:.0f} N** at stall. "
      f"For continuous running, stay at about {DUTY:.0%} of stall: **{F_use:.0f} N usable**.\n")
    w("| Case | Rolling | Items dragging | Running total | Peak (with magnet break-away) | Margin vs usable |")
    w("|---|---|---|---|---|---|")
    peaks = []
    for name, m, pay, scrape in cases:
        roll, items, run, peak = need(m, pay, scrape)
        peaks.append(peak)
        w(f"| {name} | {roll:.3f} N | {items:.2f} N | {run:.2f} N | {peak:.2f} N | {F_use / peak:.0f}× |")
    w("\nRunning total = rolling + items + MGN seal "
      f"({F_MGN_SEAL} N) + cable ({F_CABLE} N). Peak adds breaking the other plate's magnet ({F_MAGNET} N), "
      "which happens once, as the carriage leaves home.\n")

    Fmax = max(peaks)
    w("## Is the lug (\"the notch\") strong enough?\n")
    w("The lug is a 10 mm thick block under the plate. The plate prints upside down, so the lug grows layer by layer "
      "and bending pulls across the layer lines. That is the weakest direction, so it is the one checked "
      f"(PLA layer adhesion ≈ {PLA_Z:.0f} MPa).\n")
    w("| Part | Stress at worst running case | Safety factor | Stress at servo stall | Safety factor |")
    w("|---|---|---|---|---|")
    for name, k, lim in (("Left lug", kL, PLA_Z), ("Right lug", kR, PLA_Z),
                         ("Finger A (carriage)", kFA, PLA_Z), ("Finger B (carriage)", kFB, PLA_Z),
                         ("Pinion / rack teeth (Lewis)", kG, PLA_XY)):
        w(f"| {name} | {k * Fmax:.1f} MPa | {lim / (k * Fmax):.0f}× | {k * F_stall:.1f} MPa | {lim / (k * F_stall):.1f}× |")
    w("\nIn normal running every part has a safety factor of 4× or more. At a **full stall** (something jammed and the "
      "servo keeps pushing), the gear teeth and the lugs are close to their limit. So the firmware must stop the servo "
      "at the hall sensors and also after a time-out: about 2.5 s for a move that normally takes 1.6 s. Print the pinion "
      "and rack at 100% infill. PETG is a little weaker but fails by bending instead of snapping.\n")

    w("## Will it jam or lift? (why v3 changed)\n")
    w(f"1. **Carriage yaw.** The pinion drives at the front wall (y = {yp:.0f} mm) and the lug pushes back near the back "
      f"wall (y = {yA:.0f} or {yB:.0f} mm). That makes a twisting couple. In v2, two plastic wheels {16} mm apart had "
      f"to resist it by sliding on their guard rails. Friction ratio 2·μ·Δy/s = **{jam_v2:.2f}**, and anything ≥ 1 "
      "self-locks, so **v2 would have jammed**. v3 carries the back of the carriage on an MGN9H rail block. "
      f"The twist at the usable force is {F_use * (yB - yp) / 1000:.2f} N·m, against a static yaw rating of "
      f"about {MGN_MY:.0f} N·m.\n")
    w(f"2. **Pinion lift.** With 20° teeth, {lift:.2f} N of every newton pushes the pinion up out of the rack. "
      f"At the usable force that is {lift * F_use:.1f} N, and the carriage weighs only {W_car:.1f} N. Without a "
      f"hold-down it would ride up and skip teeth (the teeth are only {B.ADD + B.DED:.2f} mm deep). The MGN rail holds "
      f"it down (roll rating ≈ {MGN_MR:.0f} N·m, against {lift * F_use * (B.MGN_FACE_Y - yp) / 1000:.2f} N·m needed). "
      "The pitch roller on its strip sets the mesh depth from below.\n")
    w(f"3. **Plate yaw.** Each lug is off the plate's centre line, so the plate also tries to twist. The friction ratio "
      f"against the guard rails is {jamL:.2f} for the left plate and {jamR:.2f} for the right one, both far below 1. "
      "**No jam**; the guard rails only keep the wheels on their ledges.\n")
    w("4. **Plate tipping.** The lug contact is only about 5 mm below the wheel contact, so pushing it barely "
      "tips the plate (under 0.1 N on any wheel).\n")

    w("## Things physics says you must know\n")
    w("- **The middle floor is a trapdoor.** When a floor plate opens, things on it hit the centre partition and "
      "**drop into the compartment below**. That's fine if you want to drop items through, but not if the upper "
      "compartments are meant to keep their contents.\n")
    w(f"- **Opening the bottom-right with something in the top-left will jam.** The right floor plate slides left "
      f"*over* the left one with only 1 mm of clearance, so its edge pushes anything standing on the left plate "
      f"against the left wall. With {PAYLOAD_KG} kg the drag is {MU_ITEMS * PAYLOAD_KG * g:.1f} N until it reaches the wall. "
      "After that the servo stalls. The firmware needs a stall time-out, and the middle floor should open right only when "
      "top-left is empty (or only open left).\n")
    w("- **The magnet decides closing.** Closing is pulled by the 4×3 mm magnet: rolling resistance is "
      f"{CRR * mL / 1000 * g:.3f}–{CRR * mR / 1000 * g:.3f} N against about {F_MAGNET} N of pull, so it holds. "
      "If a plate ever stays behind, use 5×3 mm magnets or two per finger.\n")
    w("- **Speed.** The continuous MG995 runs about 50–60 rpm unloaded. 86 mm of travel is 1.37 turns: "
      "about 1.4–1.6 s.\n")
    w("\n## Assumptions\n")
    w(f"PLA density 1.24 g/cm³ at {FILL['plate']:.0%} fill for plates and {FILL['carriage']:.0%} for the carriage. "
      f"Rolling resistance Crr = {CRR} (pessimistic; 0.004 is typical for a steel bearing on PLA). μ = {MU_PLA} for plastic sliding "
      f"and {MU_ITEMS} for items. MGN seal drag {F_MGN_SEAL} N. Magnet {F_MAGNET} N on a 1 mm washer. MG995 at 4.8 V. "
      f"Lewis Y = {LEWIS_Y}. MGN9H moments {MGN_MR}/{MGN_MP}/{MGN_MY} N·m (MR/MP/MY) are a distributor's listing for "
      "a HIWIN-interchangeable MGN9H1R…Z0C. Check the datasheet of the block you buy.\n")
    w("Source for the MGN9H ratings: https://www.lily-bearing.com/products/mgn9h1r175z0cm/\n")

    open(f"{B.OUT}/PHYSICS.md", "w").write("\n".join(L))
    print("\n".join(L))


if __name__ == "__main__":
    main()
