# boxie

A two-layer, four-compartment box, 240 × 100 × 350 mm (W × D × H). Each layer opens left or right with sliding plates, driven by one MG995 servo on a rack and pinion.

```
 Z 300–350  TOP DECK      lid plates + one shuttle servo
 Z 200–300  upper layer:  top-left    | top-right      (centre partition)
 Z 150–200  MIDDLE DECK   floor plates + one shuttle servo
 Z   0–150  lower layer:  bottom-left | bottom-right
```

## How it works (v4, current)

- **Two plates per deck.**
  - Each plate is half the box wide, and they overlap 4 mm over the centre partition.
  - The left plate (L) sits 1 mm lower than the right plate (R). L opens by sliding right *under* R, and R opens by sliding left *over* L.
  - Each plate opens **110 of its 114 mm** compartment.
- **One servo per deck, on a moving carriage.**
  - An MG995 (360°) lies flat on a carriage.
  - Its pinion rolls on a fixed rack along the front wall.
  - The back of the carriage rides an MGN9H block on an MGN9 rail.
- **Idler differential.**
  - A free 16-tooth idler (vertical axis) on the carriage meshes a rack on L on one side and a rack on R on the other.
  - That gives **xL + xR = 2 × carriage**: the carriage travels ±55 mm, and a plate moves 110 mm.
  - Driving right opens L and presses R against its end wall; driving left does the opposite.
  - 4 × 3 mm magnets in the end walls hold the idle plate shut while the other one closes.
- **Supports that stay out of the opening.**
  - R rolls on 623ZZ bearings pinned into the front and back walls.
  - L's front edge rolls on a second row of 623ZZ bearings on front-wall bosses.
  - L's back edge rolls on MR63 wheels along a 6 mm steel rod. The cheeks either side of the rod are its guard rails.
- **Sensing.** Three A3144 hall sensors per deck sit in the back wall, at *right open*, *home* and *left open*. The firmware also has a time-out.

### Clear opening, v3 → v4

| | v3 | v4 |
|---|---|---|
| Front to back (92 mm inside) | ~35 mm | **~62 mm** (only the rack strip in front and the rod at the back stay in the opening) |
| Side to side (114 mm compartment) | 86 mm | **110 mm** |

## Files

| Path | What it is |
|---|---|
| `box.py` | **The design (v4).** CadQuery script. Writes `design/`, then runs a collision check (including gear mesh) at 5 positions per deck. |
| `physics.py` | Load, stress and jam calculations from the CAD masses. Writes `design/PHYSICS.md`. |
| `design/` | Generated output: `step/` (each part in its assembled position), `stl_print/` (print-ready orientation), `assembly/` (the whole box as one STEP), plus `README.md` (print list, parts list, 14 assembly steps) and `PHYSICS.md`. |
| `build_viewer.py` | Packs the assembly meshes into `viewer/parts.json`. |
| `viewer/index.html` | Standalone three.js viewer: the published Claude artifact (still shows v3). |
| `export_web.py` | Runs `build_viewer.py`, then writes `web/public/parts.json` and `web/lib/params.json` (every dimension and physics constant), so the web sim always matches the CAD. |
| `web/` | **Simulator**: a Next.js 16 + React Three Fiber app, ready for Vercel. |
| `box_v1.py`, `box_v2.py`, `box_v3.py` | Earlier versions, kept for reference. `box_v3.py` (finger-and-lug push, rails across the opening) writes to `design_v3/`. |
| `make_parts.py`, `gear.*`, `rack.*`, `assembly_meshed.step` | The original rack and gear test parts. |

## Running it

```bash
# CAD: needs Python 3.11 with cadquery (the .venv has it)
python3 -m venv .venv && .venv/bin/pip install cadquery
.venv/bin/python box.py          # STEP + STL into design/, then the collision report
.venv/bin/python physics.py      # design/PHYSICS.md
.venv/bin/python export_web.py   # refresh the simulator's meshes and numbers

# Simulator
cd web
npm install
npm run dev                      # http://localhost:3000
npm run build                    # what Vercel runs
```

To deploy on Vercel, import the repo and set the **Root Directory** to `web`.

## The simulator (`web/`)

- `lib/sim.ts` is the physics engine.
  - **Drive:** servo speed drops with load, down to 92 N at stall. The free idler splits the carriage's push equally between the two racks, so the carriage pushes twice what the moving plate needs. The engine keeps dl − dr = 2 × carriage at all times.
  - **Magnets:** if the closing plate needs more than the 2.5 N magnet, the other plate opens instead, as it would in reality.
  - **Sensors:** hall sensors trip at the three stops, and the firmware stops there or after a time-out of 1.6 × the expected travel time.
  - **Items:** boxes in the upper compartments slide, catch on edges and fall through.
- `components/BoxModel.tsx` draws the CAD meshes and moves them from the sim state: carriage, pinion, idler and both plates.
- `components/Simulator.tsx` holds the controls, the live readouts and the stress bars.

## Physics summary (see `design/PHYSICS.md`)

- **Force.** Opening the lid peaks at 5.7 N at the carriage, mostly from pulling the plate off its magnet. A floor plate with 0.5 kg dragging on it needs 9.7 N, against 28 N usable, a 3–5× margin.
- **Teeth.** Running stresses are 3–5 MPa, a 9–14× margin. At a full stall the drive pinion is at its limit, so the firmware time-out is required.
- **Magnet selection.** While one plate closes, the other is held by its 2.5 N magnet. That holds with a 48× margin for rolling loads. It fails only if the closing plate drags heavy items (above about 0.6 kg).
- **Jamming and sag.**
  - The plates' jam ratios are well below 1 (anything below 1 slides).
  - The MGN9H carries 1.9 N·m of twist against its 21 N·m rating.
  - The back rod sags 0.05 mm.
- **Middle floor.** The middle floor is a trapdoor. If top-left holds items while bottom-right opens, the right plate pushes them into the wall and stalls.

## Open items

- **Plate-closed sensing.** The hall sensors watch the carriage, not the plates. If a plate is blocked while closing, the other plate can open while the carriage still reaches "home". Two small switches (or hall sensors) at the closed positions would catch that.

- Decide whether the middle floor should be a trapdoor, or keep its contents when the lower layer opens.
- ESP32 firmware (not written yet).
- Nothing has been printed yet. All 12 STEP files and the assembly re-import as valid solids, in mm (AP214).
- The claude.ai viewer artifact (`viewer/`) still shows v3.
