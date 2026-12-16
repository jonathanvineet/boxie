"""Pack design/assembly/view_*.stl (written by box.py) into viewer/parts.json for viewer/index.html.
Each part: base64 Float32 xyz triangle soup in CAD coordinates (mm), closed state."""
import base64, glob, json, os, re, struct

out = {}
for f in sorted(glob.glob("design/assembly/view_*.stl")):
    name = os.path.basename(f)[5:-4]
    data = open(f, "rb").read()
    pts = []
    if data[:5] == b"solid" and b"facet" in data[:400]:
        for m in re.finditer(rb"vertex\s+(\S+)\s+(\S+)\s+(\S+)", data):
            pts += [float(m.group(1)), float(m.group(2)), float(m.group(3))]
    else:
        n = struct.unpack_from("<I", data, 80)[0]
        for i in range(n):
            pts += struct.unpack_from("<9f", data, 84 + i * 50 + 12)
    out[name] = base64.b64encode(struct.pack(f"<{len(pts)}f", *pts)).decode()
json.dump(out, open("viewer/parts.json", "w"))
print(len(out), "parts,", os.path.getsize("viewer/parts.json") // 1024, "KB")
