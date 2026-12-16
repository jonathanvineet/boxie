# Physics check (v4): can one servo open each plate fully?

Short answer: **yes.** The idler differential halves the force the servo can put on a plate, but a rolling plate needs well under 1 N, so there is still a big margin. Three things need care: the magnets that keep the idle plate shut, items on the middle floor, and what happens at a stall.

All numbers come from `physics.py`, using volumes from the CAD model. Change an assumption at the top of that file and run it again.

## How the drive works

The carriage travels ±55 mm. A free 16-tooth idler on it meshes a rack on each plate, one on each side, so **xL + xR = 2 × carriage**. Driving right, the idler pushes both racks right: L opens, and R is pressed against its end wall, which stops it. Driving left does the opposite. Each plate moves 110 mm, so it opens 110 of the 114 mm compartment.

Because the idler turns freely, both racks always get the **same** force, and the carriage pushes twice that. On the way back, the plate that is closing and the plate that is shut are both pulled toward the middle. The shut one stays shut only because its end-wall magnet holds harder than the closing plate resists. That check is below.

## Masses

| Part | Mass |
|---|---|
| Left plate (with rack, cheeks, 3 MR63 wheels) | 34 g |
| Right plate (with rack) | 38 g |
| Carriage + MG995 + pinion + idler | 75 g (the MGN9H block's 26 g rides on the steel rail) |

## Force needed vs. what the servo gives

MG995 stall torque is 9.4 kg·cm at 4.8 V. On a 10 mm pitch-radius pinion that gives **92 N** at stall. For continuous running, stay at about 30% of stall: **28 N usable** at the carriage.

| Case | On the plate: running | On the plate: peak (magnet let go) | Carriage needs (peak) | Margin vs usable |
|---|---|---|---|---|
| Lid, open top-left (L) | 0.00 N | 2.50 N | 5.71 N | 5× |
| Lid, open top-right (R) | 0.00 N | 2.50 N | 5.71 N | 5× |
| Floor, open bottom-left, 0.5 kg on it | 2.01 N | 4.51 N | 9.73 N | 3× |
| Floor, open bottom-right, 0.5 kg on it | 2.01 N | 4.51 N | 9.73 N | 3× |

Carriage force = 2 × plate force + MGN seal (0.5 N) + cable (0.2 N). The peak happens once, when the opening plate pulls off its own end-wall magnet (2.5 N).

## Teeth and rack webs

| Part | Stress at worst running case | Safety factor | Stress at servo stall | Safety factor |
|---|---|---|---|---|
| Drive pinion / fixed rack | 5.21 MPa | 9× | 49.4 MPa | 0.9× |
| Idler / plate racks | 3.18 MPa | 14× | 32.5 MPa | 1.4× |
| Rack web, bent sideways | 0.38 MPa | 52× | 3.9 MPa | 5.1× |

The idler prints flat, so its teeth are strong along the layers. At a **full stall** the drive pinion is near its limit, so the firmware must stop the servo at the hall sensors and after a time-out. Print the pinion, idler and plates (for the racks) at 100% infill.

## Which plate moves: the magnets

While L closes, R feels the same pull as L, toward opening. R stays shut if its magnet (2.5 N) holds more than L's resistance to closing: 0.00 N empty, 0.05 N with 0.5 kg still on it (rolling only). Margin **48×** or better. For R closing, L's magnet sees 0.00 N. If something blocks the closing plate (for example a box wedged against it), the *other* plate starts to open instead. The firmware sees that as the home hall sensor never tripping, and the time-out stops it.

## Will it jam, lift or sag?

1. **Carriage yaw.** The pinion drives at the front and the idler pushes the racks near the back, 68 mm apart. At the usable force that is 1.87 N·m on the MGN9H, rated about 21 N·m.

2. **Drive pinion lift.** 0.36 N per newton pushes the pinion out of the fixed rack; the MGN rail holds the carriage down (roll rating ≈ 18 N·m).

3. **Idler.** Its axis is vertical, so its separating force pushes the racks sideways (0.36 N per N), not up. R is held by the back wall and L by its cheeks on the rod, so neither plate lifts. The rod sits 0.6 mm above the idler, so the idler can't climb off its pin either.

4. **Plate yaw.** The racks push each plate off its centre line. Friction ratio 2·μ·e/s is 0.15 for L (guided by its back cheeks over 98 mm) and 0.19 for R (guided by the walls), far below the self-locking value of 1. **No jam.**

5. **Back rod.** A 6 mm steel rod across 232 mm, carrying half of L plus 0.5 kg (2.6 N) at mid-span, sags **0.05 mm**.

## Things physics says you must know

- **The middle floor is a trapdoor.** When a floor plate opens, things on it hit the centre partition and drop into the compartment below.

- **Opening the bottom-right with something in the top-left will jam.** The right floor plate slides left *over* the left one with only 1 mm of clearance, so its edge pushes anything on the left plate against the left wall. With 0.5 kg the drag is 2.0 N on the plate (3.9 N at the carriage) until it reaches the wall. Then the servo stalls.

- **Speed.** The carriage moves 55 mm (0.88 pinion turns) and the plate twice that. At 50–60 rpm unloaded a full opening takes about 0.9–1.1 s.


## Assumptions

PLA density 1.24 g/cm³ at 85% fill for plates and 70% for the carriage. Rolling resistance Crr = 0.01. μ = 0.3 for plastic sliding and 0.4 for items. MGN seal drag 0.5 N. Magnet 2.5 N on an M3 set screw. MG995 at 4.8 V. Lewis Y = 0.322 (20T), 0.296 (16T). MGN9H moments 17.91/21.47/21.47 N·m (MR/MP/MY) are a distributor's listing for a HIWIN-interchangeable MGN9H1R…Z0C. Check the datasheet of the block you buy.

Source for the MGN9H ratings: https://www.lily-bearing.com/products/mgn9h1r175z0cm/
