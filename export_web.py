"""Export CAD meshes + design/physics parameters for the Next.js simulator (web/).
Run after box.py:  .venv/bin/python export_web.py"""
import json, shutil, subprocess, sys
import box as B
import physics as P

subprocess.run([sys.executable, "build_viewer.py"], check=True)
shutil.copy("viewer/parts.json", "web/public/parts.json")

g = P.g
mL = P.solid_mass(B.l_plate, "plate") + 4 * (P.M_623 + P.M_PIN)
mR = P.solid_mass(B.r_plate, "plate") + 4 * (P.M_623 + P.M_PIN)
params = {
    "box": {"W": B.W, "D": B.D, "H": B.H, "XI": B.XI, "YF": B.YF, "YB": B.YB, "partT": B.PART_T},
    "decks": B.DECKS,
    "travel": B.TRAVEL, "pinR": B.PIN_R, "pinX": B.pin_x0(), "shaftZ": B.SHAFT_Z,
    "halls": list(B.HALL_XS), "hallWindow": 0.3,
    "plateL": {"x": B.L_X, "y": B.L_Y, "z": B.L_Z, "mass_g": round(mL, 1)},
    "plateR": {"x": B.R_X, "y": B.R_Y, "z": B.R_Z, "mass_g": round(mR, 1)},
    "physics": {
        "g": g, "crr": P.CRR, "muItems": P.MU_ITEMS, "fSeal": P.F_MGN_SEAL, "fMagnet": P.F_MAGNET,
        "fCable": P.F_CABLE, "tStall": P.T_STALL, "duty": P.DUTY, "rpmNoLoad": 55.0,
        "timeoutS": 2.5, "lugKL": P.lug_stress(1, (B.L_LUG_Z0 + B.FING_TOP) / 2, B.L_Z[0], B.LUG_T, B.FING_A_Y[1] - B.FING_A_Y[0]),
        "lugKR": P.lug_stress(1, (B.R_LUG_Z0 + B.FING_TOP) / 2, B.R_Z[0], B.LUG_T, B.FING_B_Y[1] - B.FING_B_Y[0]),
        "gearK": 1 / ((B.PIN_Y[1] - B.PIN_Y[0] - 0.2) * B.MOD * P.LEWIS_Y),
        "plaZ": P.PLA_Z, "plaXY": P.PLA_XY,
    },
}
json.dump(params, open("web/lib/params.json", "w"), indent=1)
print("wrote web/public/parts.json and web/lib/params.json")
