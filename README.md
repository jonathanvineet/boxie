# boxie

A two-layer, four-compartment box, 240 × 100 × 350 mm (W × D × H). Each layer opens left or right with sliding plates, driven by one MG995 servo on a rack and pinion.

```
 Z 300–350  TOP DECK      lid plates + one shuttle servo
 Z 200–300  upper layer:  top-left    | top-right      (centre partition)
 Z 150–200  MIDDLE DECK   floor plates + one shuttle servo
 Z   0–150  lower layer:  bottom-left | bottom-right
```

## How it works (v3, current)

- **Two plates per deck.** The left plate (L) sits 1 mm lower than the right plate (R). L opens by sliding right *under* R, and R opens by sliding left *over* L.
- **One servo per deck, on a moving carriage.**
  - An MG995 (360° version) lies flat on a carriage.
  - Its pinion (module 1, 20 teeth) rolls on a fixed rack along the front wall. A roller on a strip sets the mesh depth.
  - The back of the carriage is bolted to an MGN9H block on an MGN9 rail, which takes the twisting and lifting loads.
- **Selective push.**
  - Driving right, finger A pushes L's lug, so L opens.
  - Driving left, finger B pushes R's lug, so R opens.
  - 4 × 3 mm magnets pull each plate back shut, and let go when the plate reaches its end stop.
- **Wheels.** The plates run on 623ZZ bearings, each between 2 mm guard rails.
- **Sensing.** Three A3144 hall sensors per deck sit in the back wall, at *right open*, *home* and *left open*. The firmware also has a time-out.
- **Travel.** Each way is 86.25 mm, or 1.37 pinion turns.

## Files

| Path | What it is |
|---|---|
| `box.py` | **The design (v3).** CadQuery script. Writes `design/`, then runs a collision check at 5 positions per deck. |
| `physics.py` | Load, stress and jam calculations from the CAD masses. Writes `design/PHYSICS.md`. |
| `design/` | Generated output: `step/` (each part in its assembled position), `stl_print/` (print-ready orientation), `assembly/` (the whole box as one STEP), plus `README.md` (print list, parts list, 14 assembly steps) and `PHYSICS.md`. |
| `build_viewer.py` | Packs the assembly meshes into `viewer/parts.json`. |
| `viewer/index.html` | Standalone three.js viewer: the published Claude artifact. |
| `export_web.py` | Runs `build_viewer.py`, then writes `web/public/parts.json` and `web/lib/params.json` (every dimension and physics constant), so the web sim always matches the CAD. |
| `web/` | **Simulator**: a Next.js 16 + React Three Fiber app, ready for Vercel. |
| `box_v1.py`, `box_v2.py`, `box_v3.py` | Earlier versions, kept for reference. `box_v3.py` is a snapshot of the current design that writes to `design_v3/`. |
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

- `lib/sim.ts` is the physics engine:
  - Servo speed drops with load, down to 92 N at stall.
  - Plates are pushed by the finger and pulled back by the magnet. The magnet also has to be broken free when the carriage leaves home.
  - Hall sensors trip at the three stops, and the firmware stops there or after a time-out of 1.6 × the expected travel time.
  - Boxes placed in the upper compartments slide, catch on edges, and fall through.
- `components/BoxModel.tsx` draws the CAD meshes and moves them from the sim state.
- `components/Simulator.tsx` holds the controls, the live readouts (position, speed, pinion angle, load, hall sensors) and the stress bars.

## Physics summary (see `design/PHYSICS.md`)

- **Push force.** Opening the lid takes about 0.7 N. Opening a floor plate with 0.5 kg on it takes about 2.7 N, with a 3.2–5.2 N peak against 28 N usable, a 5–9× margin.
- **Stall.** At stall the lugs and gear teeth are close to failing, so the firmware time-out is required, not optional.
- **Carriage.** The MGN9H carries 2.2 N·m of twist against its 21 N·m rating. Plate jam ratios are 0.11 and 0.31 (anything below 1 slides).
- **Middle floor.** The middle floor is a trapdoor: items in top-left fall through when bottom-left opens. If top-left holds items while bottom-right opens, the right plate pushes them into the wall and stalls.

## Known problems, next revision (v4)

### 1. The opening is too narrow front-to-back

Rails for the plate wheels run along the deck and stay in the opening:
- a stepped front rail, about 30 mm deep;
- two back beams, about 20 mm deep.

That leaves only **about 35 mm of the 92 mm** inside depth clear, too small for parcels.

Planned fix:
- **Bearings on the walls.** The 623ZZ bearings move off the plates and are screwed to the front and back walls, so the plates roll over them.
- **Guard rails on the plates.** A rebate under R's edges, and cheeks on L, replace the separate guard rails.
- **A thin rod for L's back edge.** L's back edge runs on a 6 mm steel rod that spans end wall to end wall. It sits in front of R's lug lane, which nothing fixed may cross.
- **Back-relative positions.** Everything at the back gets measured from the back wall, so making the box deeper enlarges the opening by the same amount.
- **Result:** about **61 mm** clear. Only the rack, the MGN rail and that rod remain in the opening.

### 2. The opening is too narrow side-to-side

Each compartment is 114 mm wide, but a plate only moves **86 mm**. Two things limit it:
- the carriage is 58.5 mm wide (the servo's mounting tabs), so it hits the end wall;
- the plates overlap by 38 mm.

Planned fix: a **2 : 1 rack**.
- The pinion meshes with the fixed rack below and with a rack on the plate above, so the plate moves twice as far as the carriage.
- Each plate's rack runs out of mesh at home, which keeps the left/right selection.
- Each plate becomes half the box wide, overlapping only 4 mm over the partition, so it can clear the **full 114 mm**.
- Carriage travel drops to 57 mm.
- Force at the plate halves, to about 46 N at stall, which is still about 9× what a loaded floor needs.

This replaces the finger-and-magnet push, so the fingers, lugs and magnets go away.

### Other open items

- Decide whether the middle floor should be a trapdoor, or keep its contents when the lower layer opens.
- ESP32 firmware (not written yet).
- Nothing has been printed yet. STEP files re-import as valid solids in mm (AP214); `spacer.step` was added later and was not re-checked.
