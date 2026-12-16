# Physics check: can one lug push the plate?

Short answer: **yes, with a lot of margin in normal use.** The plate rolls on bearings, so moving it takes well under 1 N. The real limits come from three other places: breaking the magnet, dragging stored items, and what happens if the servo ever stalls. v3 fixes the two problems that would have stopped v2 working: the carriage jamming sideways and the pinion lifting out of the rack.

All numbers come from `physics.py`, using volumes from the CAD model. Change an assumption at the top of that file and run it again.

## Masses

| Part | Mass |
|---|---|
| Left plate + 4 wheels | 34 g |
| Right plate + 4 wheels | 49 g |
| Carriage + MG995 + pinion | 75 g (the MGN9H block's 26 g rides on the steel rail) |

## Force at the lug vs. what the servo gives

MG995 stall torque is 9.4 kg·cm at 4.8 V. On a 10 mm pitch-radius pinion that gives **92 N** at stall. For continuous running, stay at about 30% of stall: **28 N usable**.

| Case | Rolling | Items dragging | Running total | Peak (with magnet break-away) | Margin vs usable |
|---|---|---|---|---|---|
| Lid, open top-left (push L) | 0.003 N | 0.00 N | 0.70 N | 3.20 N | 9× |
| Lid, open top-right (push R) | 0.005 N | 0.00 N | 0.70 N | 3.20 N | 9× |
| Floor, open bottom-left, 0.5 kg on it | 0.052 N | 1.96 N | 2.71 N | 5.21 N | 5× |
| Floor, open bottom-right, 0.5 kg on it | 0.054 N | 1.96 N | 2.72 N | 5.22 N | 5× |

Running total = rolling + items + MGN seal (0.5 N) + cable (0.2 N). Peak adds breaking the other plate's magnet (2.5 N), which happens once, as the carriage leaves home.

## Is the lug ("the notch") strong enough?

The lug is a 10 mm thick block under the plate. The plate prints upside down, so the lug grows layer by layer and bending pulls across the layer lines. That is the weakest direction, so it is the one checked (PLA layer adhesion ≈ 20 MPa).

| Part | Stress at worst running case | Safety factor | Stress at servo stall | Safety factor |
|---|---|---|---|---|
| Left lug | 1.0 MPa | 20× | 17.5 MPa | 1.1× |
| Right lug | 1.2 MPa | 16× | 21.9 MPa | 0.9× |
| Finger A (carriage) | 0.6 MPa | 36× | 9.9 MPa | 2.0× |
| Finger B (carriage) | 0.7 MPa | 28× | 12.8 MPa | 1.6× |
| Pinion / rack teeth (Lewis) | 2.8 MPa | 16× | 49.4 MPa | 0.9× |

In normal running every part has a safety factor of 4× or more. At a **full stall** (something jammed and the servo keeps pushing), the gear teeth and the lugs are close to their limit. So the firmware must stop the servo at the hall sensors and also after a time-out: about 2.5 s for a move that normally takes 1.6 s. Print the pinion and rack at 100% infill. PETG is a little weaker but fails by bending instead of snapping.

## Will it jam or lift? (why v3 changed)

1. **Carriage yaw.** The pinion drives at the front wall (y = 12 mm) and the lug pushes back near the back wall (y = 66 or 92 mm). That makes a twisting couple. In v2, two plastic wheels 16 mm apart had to resist it by sliding on their guard rails. Friction ratio 2·μ·Δy/s = **3.02**, and anything ≥ 1 self-locks, so **v2 would have jammed**. v3 carries the back of the carriage on an MGN9H rail block. The twist at the usable force is 2.22 N·m, against a static yaw rating of about 21 N·m.

2. **Pinion lift.** With 20° teeth, 0.36 N of every newton pushes the pinion up out of the rack. At the usable force that is 10.1 N, and the carriage weighs only 0.7 N. Without a hold-down it would ride up and skip teeth (the teeth are only 2.25 mm deep). The MGN rail holds it down (roll rating ≈ 18 N·m, against 0.75 N·m needed). The pitch roller on its strip sets the mesh depth from below.

3. **Plate yaw.** Each lug is off the plate's centre line, so the plate also tries to twist. The friction ratio against the guard rails is 0.11 for the left plate and 0.31 for the right one, both far below 1. **No jam**; the guard rails only keep the wheels on their ledges.

4. **Plate tipping.** The lug contact is only about 5 mm below the wheel contact, so pushing it barely tips the plate (under 0.1 N on any wheel).

## Things physics says you must know

- **The middle floor is a trapdoor.** When a floor plate opens, things on it hit the centre partition and **drop into the compartment below**. That's fine if you want to drop items through, but not if the upper compartments are meant to keep their contents.

- **Opening the bottom-right with something in the top-left will jam.** The right floor plate slides left *over* the left one with only 1 mm of clearance, so its edge pushes anything standing on the left plate against the left wall. With 0.5 kg the drag is 2.0 N until it reaches the wall. After that the servo stalls. The firmware needs a stall time-out, and the middle floor should open right only when top-left is empty (or only open left).

- **The magnet decides closing.** Closing is pulled by the 4×3 mm magnet: rolling resistance is 0.003–0.005 N against about 2.5 N of pull, so it holds. If a plate ever stays behind, use 5×3 mm magnets or two per finger.

- **Speed.** The continuous MG995 runs about 50–60 rpm unloaded. 86 mm of travel is 1.37 turns: about 1.4–1.6 s.


## Assumptions

PLA density 1.24 g/cm³ at 85% fill for plates and 70% for the carriage. Rolling resistance Crr = 0.01 (pessimistic; 0.004 is typical for a steel bearing on PLA). μ = 0.3 for plastic sliding and 0.4 for items. MGN seal drag 0.5 N. Magnet 2.5 N on a 1 mm washer. MG995 at 4.8 V. Lewis Y = 0.322. MGN9H moments 17.91/21.47/21.47 N·m (MR/MP/MY) are a distributor's listing for a HIWIN-interchangeable MGN9H1R…Z0C. Check the datasheet of the block you buy.

Source for the MGN9H ratings: https://www.lily-bearing.com/products/mgn9h1r175z0cm/
