// Physics simulation of the four-compartment servo box (v4: idler differential).
// The carriage moves c; a free idler on it meshes a rack on each plate, so xL + xR = 2c
// (dl - dr = 2c here, with dl, dr the openings). The plate that should stay shut is held
// against its end wall by the push itself, or by its magnet while the other plate closes.
// All dimensions in mm, forces in N, masses in g. Numbers come from params.json,
// which export_web.py writes from box.py / physics.py, so the sim matches the CAD.
import P from "./params.json";

export type Side = "L" | "R";
export type DeckId = "mid" | "top";
export type Goal = Side | "home";

const T = P.travel;                                         // carriage travel each way
const PH = P.physics;
const F_STALL = PH.tStall / (P.pinR / 1000);              // N at the pinion
const F_USABLE = PH.duty * F_STALL;
const V0 = (2 * Math.PI * P.pinR * PH.rpmNoLoad) / 60;     // mm/s with no load
const ITEM = 40;                                           // item cube size
const FLOOR_Z = 4;
const g = PH.g;

export const limits = { fStall: F_STALL, fUsable: F_USABLE, v0: V0 };

export interface Item {
  id: number;
  start: "TL" | "TR";
  x: number;          // centre x
  z: number;          // bottom z
  vz: number;
  mass: number;       // g
  state: "resting" | "blocked" | "falling" | "landed";
}

export interface DeckState {
  id: DeckId;
  c: number;          // carriage position (0 = home)
  v: number;          // mm/s, signed
  dl: number;         // left plate opening
  dr: number;         // right plate opening
  goal: Goal;
  motor: -1 | 0 | 1;
  load: number;       // N the carriage pushes right now
  plateLoad: number;  // N on the moving plate's rack (half the carriage's push, less losses)
  tMove: number;      // s since this move started
  tLimit: number;     // firmware time-out for this move
  fault: string | null;
  note: string | null;
  halls: [boolean, boolean, boolean];   // R open, home, L open
  peakLoad: number;
  peakPlate: number;
}

export interface World {
  t: number;
  decks: Record<DeckId, DeckState>;
  items: Item[];
  nextId: number;
}

const deck = (id: DeckId): DeckState => ({
  id, c: 0, v: 0, dl: 0, dr: 0, goal: "home", motor: 0, load: 0, plateLoad: 0, tMove: 0, tLimit: 0,
  fault: null, note: null, halls: [false, true, false], peakLoad: 0, peakPlate: 0,
});

export function makeWorld(): World {
  return { t: 0, decks: { mid: deck("mid"), top: deck("top") }, items: [], nextId: 1 };
}

const goalX = (gl: Goal) => (gl === "L" ? T : gl === "R" ? -T : 0);

/** Firmware command: open a side, or close (go home). */
export function command(w: World, id: DeckId, goal: Goal) {
  const d = w.decks[id];
  d.goal = goal;
  d.fault = null;
  d.note = null;
  d.tMove = 0;
  // time-out = 1.6x the unloaded travel time + 0.6 s (the firmware knows the distance)
  d.tLimit = (Math.abs(goalX(goal) - d.c) / V0) * 1.6 + 0.6;
  d.peakLoad = 0;
  d.peakPlate = 0;
}

/** Put a 40 mm box of stuff on the middle floor, in the top-left or top-right compartment. */
export function addItem(w: World, where: "TL" | "TR", mass: number) {
  const z = P.decks.mid + (where === "TL" ? P.plateL.z[1] : P.plateR.z[1]);
  w.items.push({ id: w.nextId++, start: where, x: where === "TL" ? -60 : 60, z, vz: 0, mass, state: "resting" });
}

export function clearItems(w: World) {
  w.items = [];
}

const plateL = (d: DeckState) => [P.plateL.x[0] + d.dl, P.plateL.x[1] + d.dl];
const plateR = (d: DeckState) => [P.plateR.x[0] - d.dr, P.plateR.x[1] - d.dr];
const kg = (xs: Item[]) => xs.reduce((s, i) => s + i.mass, 0) / 1000;
const drag = (xs: Item[]) => xs.filter(i => i.state === "blocked").reduce((s, i) => s + PH.muItems * i.mass / 1000 * g, 0);

export function step(w: World, dtIn: number) {
  const dt = Math.min(dtIn, 0.05);
  w.t += dt;
  for (const d of Object.values(w.decks)) stepDeck(w, d, dt);
  stepItems(w, dt);
}

function stepDeck(w: World, d: DeckState, dt: number) {
  const target = goalX(d.goal);
  const [hR, hH, hL] = P.halls;
  const win = P.hallWindow;
  d.halls = [Math.abs(d.c - hR) < win, Math.abs(d.c - hH) < win, Math.abs(d.c - hL) < win];
  const hallHit = d.goal === "L" ? d.halls[2] : d.goal === "R" ? d.halls[0] : d.halls[1];

  // ---- firmware: drive toward the goal until its hall sensor trips, with a time-out ----
  if (d.fault || hallHit) d.motor = 0;
  else d.motor = target > d.c ? 1 : -1;
  if (d.motor !== 0) {
    d.tMove += dt;
    if (d.tMove > d.tLimit) {
      d.fault = `Stopped: no hall signal after ${d.tLimit.toFixed(1)} s. Something is jammed.`;
      d.motor = 0;
    }
  }

  // ---- force on the moving plate's rack ----
  const onPlate = (sd: "TL" | "TR") =>
    d.id === "mid" ? w.items.filter(i => i.start === sd && (i.state === "resting" || i.state === "blocked")) : [];
  const onL = onPlate("TL"), onR = onPlate("TR");
  const roll = (mg: number, xs: Item[]) => PH.crr * (mg / 1000 + kg(xs)) * g;
  // which plate the idler moves this step, and whether the idle one's magnet holds
  let mover: Side | null = null;
  let fp = 0;
  if (d.motor > 0) {
    if (d.dr > 0.01) {                       // closing R; L's magnet must hold
      fp = roll(P.plateR.mass_g, onR) + drag(onR);
      mover = fp < PH.fMagnet ? "R" : "L";
    } else {                                 // opening L (R pressed against its wall)
      fp = roll(P.plateL.mass_g, onL) + drag(onL) + (d.dl < 0.5 ? PH.fMagnet : 0);
      mover = "L";
    }
  } else if (d.motor < 0) {
    if (d.dl > 0.01) {                       // closing L; R's magnet must hold
      fp = roll(P.plateL.mass_g, onL) + drag(onL);
      mover = fp < PH.fMagnet ? "L" : "R";
    } else {                                 // opening R
      fp = roll(P.plateR.mass_g, onR) + drag(onR) + (d.dr < 0.5 ? PH.fMagnet : 0);
      for (const it of onL) {                // R's leading edge bulldozing what stands on L
        if (it.x + ITEM / 2 < plateR(d)[0] - 0.01) continue;
        if (it.x - ITEM / 2 <= -P.box.XI + 0.01) fp = Math.max(fp, F_STALL / 2);   // pinned on the wall: the servo stalls
        else fp += PH.muItems * it.mass / 1000 * g;
      }
      mover = "R";
    }
  }
  if (mover && fp >= PH.fMagnet && (d.motor > 0 ? d.dr > 0.01 : d.dl > 0.01))
    d.note = `The closing plate needs ${fp.toFixed(1)} N, more than the ${PH.fMagnet} N magnet: the other plate opened instead.`;
  const F = d.motor === 0 ? 0 : 2 * fp + PH.fSeal + PH.fCable;   // the free idler splits the push equally
  d.load = F;
  d.plateLoad = fp;
  d.peakLoad = Math.max(d.peakLoad, F);
  d.peakPlate = Math.max(d.peakPlate, fp);

  // ---- servo: speed falls linearly with load, zero at stall ----
  const speed = d.motor === 0 ? 0 : V0 * Math.max(0, 1 - F / F_STALL);
  let dc = d.motor * speed * dt;
  if (d.motor > 0) dc = Math.min(dc, Math.max(0, target - d.c));
  if (d.motor < 0) dc = Math.max(dc, Math.min(0, target - d.c));

  // ---- plates: the idler moves one of them twice as far as the carriage ----
  const PT = P.plateTravel;
  if (mover === "L") d.dl = Math.min(PT, Math.max(0, d.dl + 2 * dc));
  if (mover === "R") d.dr = Math.min(PT, Math.max(0, d.dr - 2 * dc));
  d.c = (d.dl - d.dr) / 2;                 // the differential: always true
  d.v = dt > 0 ? dc / dt : 0;

  if (speed === 0 && d.motor !== 0 && !d.fault) d.note = "Servo stalled: full torque, not moving.";
}

function stepItems(w: World, dt: number) {
  const d = w.decks.mid;
  const [lx0] = plateL(d);
  const [rx0, rx1] = plateR(d);
  const half = ITEM / 2;
  for (const it of w.items) {
    if (it.state === "landed") continue;
    if (it.state === "falling") {
      it.vz -= g * 1000 * dt;
      it.z += it.vz * dt;
      if (it.z <= FLOOR_Z) { it.z = FLOOR_Z; it.vz = 0; it.state = "landed"; }
      continue;
    }
    if (it.start === "TL") {
      // rides on L; stopped by R's leading edge or the partition (then L slides under it);
      // when R opens over L, R's edge bulldozes it toward the left wall
      const natural = -60 + d.dl;
      let x = Math.min(natural, Math.min(rx0, -P.box.partT / 2) - half);
      x = Math.max(x, -P.box.XI + half);
      it.x = x;
      it.state = x < natural - 0.01 ? "blocked" : "resting";
      if (x < lx0) it.state = "falling";               // L's edge has passed under its centre
    } else {
      const natural = 60 - d.dr;
      const x = Math.max(natural, P.box.partT / 2 + half);
      it.x = x;
      it.state = x > natural + 0.01 ? "blocked" : "resting";
      if (x > rx1) it.state = "falling";
    }
  }
}

/** Stresses for a given load, in MPa, with their limits. */
export function stresses(fCarriage: number, fPlate: number) {
  return {
    drive: PH.gearK * fCarriage, idler: PH.idlerK * fPlate, web: PH.webK * fPlate,
    plaZ: PH.plaZ, plaXY: PH.plaXY,
  };
}

export { P as params };
