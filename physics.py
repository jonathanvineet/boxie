"""Real-world force check for the four-compartment servo box (v4, idler differential).

Reads part volumes and geometry from box.py, then works out, for each opening case:
  - the force on the plate rack and what the carriage has to push (twice that: the idler splits it),
  - what one MG995 can deliver through the 20T pinion,
  - tooth stresses, the magnets that choose which plate moves, jamming, lift and the back rod.
Writes design/PHYSICS.md.   Run:  .venv/bin/python physics.py
"""
import math
import box as B

g = 9.81
RHO_PLA = 1.24e-3            # g/mm3
FILL = {"plate": 0.85, "carriage": 0.70}   # printed mass / solid mass (walls + infill)

# ---- assumptions (each one is stated in the report) ----
M_MR63 = 0.3                 # g, MR63ZZ + pin + spacers on L
M_MG995 = 55.0               # g
M_MGN9H = 26.0               # g, carried by the rail, not by the plates
CRR = 0.010                  # rolling resistance, steel bearing on PLA (pessimistic; 0.004 typical)
MU_PLA = 0.30                # sliding, PLA on PLA / steel (walls, cheeks, items)
MU_ITEMS = 0.40              # stuff in the compartment dragging on the plate
F_MGN_SEAL = 0.5             # N, MGN9H seal drag (pessimistic)
F_MAGNET = 2.5               # N, 4x3 N52 disc on an M3 steel set screw (catalogue ~3.6 N on thick steel)
F_CABLE = 0.2                # N, servo cable loop
PAYLOAD_KG = 0.5             # kg resting on one middle-floor plate

T_STALL = 9.4 * 0.0981       # N*m, MG995 at 4.8 V (datasheet 9.4 kg*cm)
DUTY = 0.30                  # keep running torque under ~30% of stall so it doesn't overheat
LEWIS_Y = {20: 0.322, 16: 0.296}   # Lewis form factor, 20 deg
PLA_XY = 45.0                # MPa, printed PLA along layers (100% infill)
PLA_Z = 20.0                 # MPa, across layers (layer adhesion)
E_STEEL = 200e3              # MPa

# MGN9H static moments from a HIWIN-interchangeable distributor listing (verify for your part)
MGN_MR, MGN_MP, MGN_MY = 17.91, 21.47, 21.47


def solid_mass(fn, key):
    return fn().val().Volume() * RHO_PLA * FILL[key]


def lug_stress(F, contact_z, root_z, h, b):
    """Cantilever: force F (N) at contact_z, root at root_z, section h (along the force) x b. MPa."""
    return F * abs(root_z - contact_z) / (b * h * h / 6)


def masses():
    mL = solid_mass(B.l_plate, "plate") + len(B.LW_X) * M_MR63
    mR = solid_mass(B.r_plate, "plate")
    mC = solid_mass(B.carriage, "carriage") + M_MG995 + 3.0
    return mL, mR, mC


def need(m_plate, payload_kg=0.0, scrape=False):
    """Force on the plate's rack: (rolling, items, running, peak with its own magnet let go)."""
    roll = CRR * (m_plate / 1000 + payload_kg) * g
    items = MU_ITEMS * payload_kg * g if scrape else 0.0
    run = roll + items
    return roll, items, run, run + F_MAGNET


def carriage_force(plate_force):
    """The idler is free, so its two racks carry equal force: the carriage pushes twice the plate force."""
    return 2 * plate_force + F_MGN_SEAL + F_CABLE


def main():
    mL, mR, mC = masses()
    F_stall = T_STALL / (B.PIN_R / 1000)
    F_use = DUTY * F_stall
    cases = [
        ("Lid, open top-left (L)", mL, 0.0, False),
        ("Lid, open top-right (R)", mR, 0.0, False),
        ("Floor, open bottom-left, 0.5 kg on it", mL, PAYLOAD_KG, True),
        ("Floor, open bottom-right, 0.5 kg on it", mR, PAYLOAD_KG, True),
    ]

    face = B.IDL_FACE
    kG_drive = 1.0 / ((B.PIN_Y[1] - B.PIN_Y[0] - 0.2) * B.MOD * LEWIS_Y[20])   # MPa per N at the drive pinion
    kG_idler = 1.0 / (face * B.MOD * LEWIS_Y[16])                              # per N on one rack
    lift = math.tan(B.PA)

    # rod under L's back edge: worst = half of L + payload, at mid-span
    span = 2 * B.XI
    I_rod = math.pi * B.ROD_D ** 4 / 64
    F_rod = (mL / 1000 + PAYLOAD_KG) * g / 2
    sag = F_rod * span ** 3 / (48 * E_STEEL * I_rod)

    # rack webs: the separating force bends the web sideways (across layers when the plate prints flipped)
    web_len = B.TRAVEL + 2 * B.RACK_M
    kWeb = lug_stress(lift, B.IDL_Z[0] + face / 2, B.L_Z[0], B.RACK2_BASE, web_len)

    # jam: the rack pushes each plate off its centre line
    eL = abs(B.L_RACK_Y - sum(B.L_Y) / 2)
    eR = abs(B.R_RACK_Y - sum(B.R_Y) / 2)
    sL = B.LW_X[-1] - B.LW_X[0]                # L is guided by its cheeks on the rod
    sR = B.R_X[1] - B.R_X[0]                   # R is guided by the walls along its whole length
    jamL, jamR = 2 * MU_PLA * eL / sL, 2 * MU_PLA * eR / sR

    yaw_arm = B.IDL_Y - (B.PIN_Y[0] + B.PIN_Y[1]) / 2

    L = []
    w = L.append
    w("# Physics check (v4): can one servo open each plate fully?\n")
    w("Short answer: **yes.** The idler differential halves the force the servo can put on a plate, "
      "but a rolling plate needs well under 1 N, so there is still a big margin. Three things need care: the "
      "magnets that keep the idle plate shut, items on the middle floor, and what happens at a stall.\n")
    w("All numbers come from `physics.py`, using volumes from the CAD model. Change an assumption at the top of "
      "that file and run it again.\n")

    w("## How the drive works\n")
    w(f"The carriage travels ±{B.TRAVEL:.0f} mm. A free 16-tooth idler on it meshes a rack on each plate, one on "
      "each side, so **xL + xR = 2 × carriage**. Driving right, the idler pushes both racks right: L opens, and R is "
      "pressed against its end wall, which stops it. Driving left does the opposite. Each plate moves "
      f"{B.PLATE_TRAVEL:.0f} mm, so it opens {B.PLATE_TRAVEL:.0f} of the 114 mm compartment.\n")
    w("Because the idler turns freely, both racks always get the **same** force, and the carriage pushes twice "
      "that. On the way back, the plate that is closing and the plate that is shut are both pulled toward the "
      "middle. The shut one stays shut only because its end-wall magnet holds harder than the closing plate resists. "
      "That check is below.\n")

    w("## Masses\n")
    w("| Part | Mass |\n|---|---|")
    w(f"| Left plate (with rack, cheeks, 3 MR63 wheels) | {mL:.0f} g |")
    w(f"| Right plate (with rack) | {mR:.0f} g |")
    w(f"| Carriage + MG995 + pinion + idler | {mC:.0f} g (the MGN9H block's {M_MGN9H:.0f} g rides on the steel rail) |\n")

    w("## Force needed vs. what the servo gives\n")
    w(f"MG995 stall torque is 9.4 kg·cm at 4.8 V. On a 10 mm pitch-radius pinion that gives **{F_stall:.0f} N** at stall. "
      f"For continuous running, stay at about {DUTY:.0%} of stall: **{F_use:.0f} N usable** at the carriage.\n")
    w("| Case | On the plate: running | On the plate: peak (magnet let go) | Carriage needs (peak) | Margin vs usable |")
    w("|---|---|---|---|---|")
    peaks = []
    for name, m, pay, scrape in cases:
        roll, items, run, peak = need(m, pay, scrape)
        Fc = carriage_force(peak)
        peaks.append(Fc)
        w(f"| {name} | {run:.3f} N | {peak:.2f} N | {Fc:.2f} N | {F_use / Fc:.0f}× |")
    w(f"\nCarriage force = 2 × plate force + MGN seal ({F_MGN_SEAL} N) + cable ({F_CABLE} N). The peak happens "
      f"once, when the opening plate pulls off its own end-wall magnet ({F_MAGNET} N).\n")

    Fc_max = max(peaks)
    Fp_max = (Fc_max - F_MGN_SEAL - F_CABLE) / 2
    w("## Teeth and rack webs\n")
    w("| Part | Stress at worst running case | Safety factor | Stress at servo stall | Safety factor |")
    w("|---|---|---|---|---|")
    for name, k, Frun, Fst, lim in (("Drive pinion / fixed rack", kG_drive, Fc_max, F_stall, PLA_XY),
                                    ("Idler / plate racks", kG_idler, Fp_max, F_stall / 2, PLA_XY),
                                    ("Rack web, bent sideways", kWeb, Fp_max, F_stall / 2, PLA_Z)):
        w(f"| {name} | {k * Frun:.2f} MPa | {lim / (k * Frun):.0f}× | {k * Fst:.1f} MPa | {lim / (k * Fst):.1f}× |")
    w("\nThe idler prints flat, so its teeth are strong along the layers. At a **full stall** the drive pinion "
      "is near its limit, so the firmware must stop the servo at the hall sensors and after a time-out. Print the "
      "pinion, idler and plates (for the racks) at 100% infill.\n")

    w("## Which plate moves: the magnets\n")
    close_L = need(mL)[2]
    close_R = need(mR)[2]
    close_L_load = need(mL, PAYLOAD_KG)[2]
    w(f"While L closes, R feels the same pull as L, toward opening. R stays shut if its magnet ({F_MAGNET} N) "
      f"holds more than L's resistance to closing: {close_L:.3f} N empty, {close_L_load:.2f} N with "
      f"{PAYLOAD_KG} kg still on it (rolling only). Margin **{F_MAGNET / close_L_load:.0f}×** or better. "
      f"For R closing, L's magnet sees {close_R:.3f} N. "
      "If something blocks the closing plate (for example a box wedged against it), the *other* plate starts to "
      "open instead. The firmware sees that as the home hall sensor never tripping, and the time-out stops it.\n")

    w("## Will it jam, lift or sag?\n")
    w(f"1. **Carriage yaw.** The pinion drives at the front and the idler pushes the racks near the back, "
      f"{yaw_arm:.0f} mm apart. At the usable force that is {F_use * yaw_arm / 1000:.2f} N·m on the MGN9H, rated "
      f"about {MGN_MY:.0f} N·m.\n")
    w(f"2. **Drive pinion lift.** {lift:.2f} N per newton pushes the pinion out of the fixed rack; the MGN rail holds "
      f"the carriage down (roll rating ≈ {MGN_MR:.0f} N·m).\n")
    w(f"3. **Idler.** Its axis is vertical, so its separating force pushes the racks sideways ({lift:.2f} N per N), "
      "not up. R is held by the back wall and L by its cheeks on the rod, so neither plate lifts. "
      "The rod sits 0.6 mm above the idler, so the idler can't climb off its pin either.\n")
    w(f"4. **Plate yaw.** The racks push each plate off its centre line. Friction ratio 2·μ·e/s is {jamL:.2f} for L "
      f"(guided by its back cheeks over {sL:.0f} mm) and {jamR:.2f} for R (guided by the walls), far below the "
      "self-locking value of 1. **No jam.**\n")
    w(f"5. **Back rod.** A {B.ROD_D:.0f} mm steel rod across {span:.0f} mm, carrying half of L plus "
      f"{PAYLOAD_KG} kg ({F_rod:.1f} N) at mid-span, sags **{sag:.2f} mm**.\n")

    w("## Things physics says you must know\n")
    w("- **The middle floor is a trapdoor.** When a floor plate opens, things on it hit the centre partition and "
      "drop into the compartment below.\n")
    w(f"- **Opening the bottom-right with something in the top-left will jam.** The right floor plate slides left "
      f"*over* the left one with only 1 mm of clearance, so its edge pushes anything on the left plate against the "
      f"left wall. With {PAYLOAD_KG} kg the drag is {MU_ITEMS * PAYLOAD_KG * g:.1f} N on the plate "
      f"({2 * MU_ITEMS * PAYLOAD_KG * g:.1f} N at the carriage) until it reaches the wall. Then the servo stalls.\n")
    turns = B.TRAVEL / (2 * math.pi * B.PIN_R)
    w(f"- **Speed.** The carriage moves {B.TRAVEL:.0f} mm ({turns:.2f} pinion turns) and the plate twice that. At "
      f"50–60 rpm unloaded a full opening takes about {turns:.1f}–{turns * 60 / 50:.1f} s.\n")
    w("\n## Assumptions\n")
    w(f"PLA density 1.24 g/cm³ at {FILL['plate']:.0%} fill for plates and {FILL['carriage']:.0%} for the carriage. "
      f"Rolling resistance Crr = {CRR}. μ = {MU_PLA} for plastic sliding and {MU_ITEMS} for items. MGN seal drag "
      f"{F_MGN_SEAL} N. Magnet {F_MAGNET} N on an M3 set screw. MG995 at 4.8 V. Lewis Y = 0.322 (20T), 0.296 (16T). "
      f"MGN9H moments {MGN_MR}/{MGN_MP}/{MGN_MY} N·m (MR/MP/MY) are a distributor's listing for a "
      "HIWIN-interchangeable MGN9H1R…Z0C. Check the datasheet of the block you buy.\n")
    w("Source for the MGN9H ratings: https://www.lily-bearing.com/products/mgn9h1r175z0cm/\n")

    open(f"{B.OUT}/PHYSICS.md", "w").write("\n".join(L))
    print("\n".join(L))


if __name__ == "__main__":
    main()
