"""Export CAD meshes + design/physics parameters for the Next.js simulator (web/).
Run after box.py:  .venv/bin/python export_web.py"""
import json, shutil, subprocess, sys
import box as B
import physics as P

subprocess.run([sys.executable, "build_viewer.py"], check=True)
shutil.copy("viewer/parts.json", "web/public/parts.json")

mL, mR, _ = P.masses()
web_len = B.TRAVEL + 2 * B.RACK_M
params = {
    "box": {"W": B.W, "D": B.D, "H": B.H, "XI": B.XI, "YF": B.YF, "YB": B.YB, "partT": B.PART_T},
    "decks": B.DECKS,
    "travel": B.TRAVEL,                 # carriage, each way
    "plateTravel": B.PLATE_TRAVEL,      # plate, each way (idler doubles it)
    "pinR": B.PIN_R, "pinX": B.pin_x0(), "shaftZ": B.SHAFT_Z,
    "idlR": B.IDL_R, "idlY": B.IDL_Y,
    "halls": list(B.HALL_XS), "hallWindow": 0.3,
    "plateL": {"x": B.L_X, "y": B.L_Y, "z": B.L_Z, "mass_g": round(mL, 1)},
    "plateR": {"x": B.R_X, "y": B.R_Y, "z": B.R_Z, "mass_g": round(mR, 1)},
    "physics": {
        "g": P.g, "crr": P.CRR, "muItems": P.MU_ITEMS, "fSeal": P.F_MGN_SEAL, "fMagnet": P.F_MAGNET,
        "fCable": P.F_CABLE, "tStall": P.T_STALL, "duty": P.DUTY, "rpmNoLoad": 55.0,
        # MPa per N: drive pinion (carriage force), idler/rack teeth and rack web (plate force)
        "gearK": 1 / ((B.PIN_Y[1] - B.PIN_Y[0] - 0.2) * B.MOD * P.LEWIS_Y[20]),
        "idlerK": 1 / (B.IDL_FACE * B.MOD * P.LEWIS_Y[16]),
        "webK": P.lug_stress(P.math.tan(B.PA), B.IDL_Z[0] + B.IDL_FACE / 2, B.L_Z[0], B.RACK2_BASE, web_len),
        "plaZ": P.PLA_Z, "plaXY": P.PLA_XY,
    },
}
json.dump(params, open("web/lib/params.json", "w"), indent=1)
print("wrote web/public/parts.json and web/lib/params.json")
