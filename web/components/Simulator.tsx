"use client";
import { useCallback, useEffect, useRef, useState } from "react";
import { Canvas } from "@react-three/fiber";
import { OrbitControls } from "@react-three/drei";
import BoxModel from "./BoxModel";
import {
  makeWorld, command, addItem, clearItems, stresses, limits, params as P,
  type World, type DeckId, type Goal, type DeckState, type Item,
} from "@/lib/sim";

const DECKS: { id: DeckId; name: string; left: string; right: string }[] = [
  { id: "top", name: "Top layer (lid)", left: "top-left", right: "top-right" },
  { id: "mid", name: "Bottom layer (middle floor)", left: "bottom-left", right: "bottom-right" },
];

interface Snap { decks: Record<DeckId, DeckState>; items: Item[]; t: number }

const snap = (w: World): Snap => ({
  t: w.t,
  decks: { mid: { ...w.decks.mid }, top: { ...w.decks.top } },
  items: w.items.map(i => ({ ...i })),
});

export default function Simulator() {
  const world = useRef<World>(makeWorld());
  const [s, setS] = useState<Snap>(() => snap(world.current));
  const [speed, setSpeed] = useState(1);
  const [walls, setWalls] = useState(true);
  const [mass, setMass] = useState(250);
  const [loading, setLoading] = useState<number | null>(0);

  useEffect(() => {
    const id = setInterval(() => setS(snap(world.current)), 100);
    return () => clearInterval(id);
  }, []);

  const onProgress = useCallback((mb: number) => setLoading(mb), []);
  const onReady = useCallback(() => setLoading(null), []);
  const go = (id: DeckId, goal: Goal) => command(world.current, id, goal);
  const reset = () => { world.current = makeWorld(); setS(snap(world.current)); };

  return (
    <main className="app">
      <section className="stage">
        <Canvas camera={{ position: [380, 420, 520], fov: 35, near: 1, far: 5000 }} dpr={[1, 2]}>
          <hemisphereLight args={[0xffffff, 0x8a8a85, 0.9]} />
          <directionalLight position={[300, 600, 400]} intensity={1.2} />
          <BoxModel world={world} speed={speed} walls={walls} onProgress={onProgress} onReady={onReady} />
          <OrbitControls target={[0, 190, -50]} enableDamping makeDefault />
        </Canvas>
        {loading !== null && <div className="loading">Loading CAD model… {loading.toFixed(1)} MB</div>}
        <div className="clock">t = {s.t.toFixed(1)} s{speed !== 1 ? ` · ${speed}× speed` : ""}</div>
      </section>

      <aside className="panel">
        <header>
          <h1>Boxie simulator</h1>
          <p>
            240 × 100 × 350 mm, four compartments. One MG995 per layer drives its carriage along a fixed rack.
            A free idler on the carriage meshes a rack on each plate, so a plate moves twice as far as the carriage:
            the left plate slides under the right one, or the right one over the left, opening {P.plateTravel} of 114 mm.
            Forces, speeds and stresses come from the CAD model and <code>physics.py</code>.
          </p>
        </header>

        {DECKS.map(dk => <DeckCard key={dk.id} d={s.decks[dk.id]} meta={dk} go={go} />)}

        <section className="card">
          <h2>Stuff in the upper compartments</h2>
          <p className="muted">These boxes rest on the middle floor. Open the bottom layer and see what happens to them.</p>
          <label className="field">
            <span>Box mass</span>
            <input type="range" min={50} max={1500} step={50} value={mass} onChange={e => setMass(+e.target.value)} />
            <b>{mass} g</b>
          </label>
          <div className="row3">
            <button onClick={() => addItem(world.current, "TL", mass)}>Add to top-left</button>
            <button onClick={() => addItem(world.current, "TR", mass)}>Add to top-right</button>
            <button onClick={() => clearItems(world.current)}>Clear</button>
          </div>
          {s.items.length > 0 && (
            <ul className="items">
              {s.items.map(i => (
                <li key={i.id}>{i.start === "TL" ? "Top-left" : "Top-right"} box, {i.mass} g: <b>{itemText(i)}</b></li>
              ))}
            </ul>
          )}
        </section>

        <section className="card">
          <h2>View</h2>
          <div className="row3">
            {[0.25, 1, 2].map(v => (
              <button key={v} aria-pressed={speed === v} onClick={() => setSpeed(v)}>{v}× speed</button>
            ))}
          </div>
          <label className="check"><input type="checkbox" checked={walls} onChange={e => setWalls(e.target.checked)} /> Show walls</label>
          <button className="wide" onClick={reset}>Reset everything</button>
        </section>

        <p className="foot">
          Servo: {limits.fStall.toFixed(0)} N at stall, {limits.fUsable.toFixed(0)} N usable, {limits.v0.toFixed(0)} mm/s unloaded.
          Carriage travel {P.travel} mm, plate travel {P.plateTravel} mm. The firmware stops at the hall sensors, or after 1.6× the expected travel time.
        </p>
      </aside>
    </main>
  );
}

function itemText(i: Item) {
  if (i.state === "landed") return "fell into the compartment below";
  if (i.state === "falling") return "falling";
  if (i.state === "blocked") return "held by an edge, plate sliding under it";
  return "resting on the floor plate";
}

function DeckCard({ d, meta, go }: {
  d: DeckState;
  meta: { id: DeckId; name: string; left: string; right: string };
  go: (id: DeckId, g: Goal) => void;
}) {
  const st = stresses(d.peakLoad, d.peakPlate);
  const moving = d.motor !== 0;
  const status = d.fault ?? d.note ??
    (moving ? `Moving ${d.motor > 0 ? "right" : "left"} toward ${d.goal === "home" ? "home" : d.goal === "L" ? `${meta.left} open` : `${meta.right} open`}`
      : d.dl > 1 ? `${cap(meta.left)} is open` : d.dr > 1 ? `${cap(meta.right)} is open` : "Closed, carriage at home");
  return (
    <section className={`card${d.fault ? " fault" : ""}`}>
      <h2>{meta.name}</h2>
      <div className="row3">
        <button aria-pressed={d.goal === "L"} onClick={() => go(meta.id, "L")}>Open {meta.left}</button>
        <button aria-pressed={d.goal === "R"} onClick={() => go(meta.id, "R")}>Open {meta.right}</button>
        <button aria-pressed={d.goal === "home"} onClick={() => go(meta.id, "home")}>Close</button>
      </div>
      <p className="status">{status}</p>
      <div className="halls" aria-label="Hall sensors">
        {["Right open", "Home", "Left open"].map((n, i) => (
          <span key={n} className={d.halls[i] ? "on" : ""}>{n}</span>
        ))}
      </div>
      <dl>
        <dt>Carriage</dt><dd>{d.c.toFixed(1)} mm</dd>
        <dt>Speed</dt><dd>{Math.abs(d.v).toFixed(0)} mm/s</dd>
        <dt>Pinion</dt><dd>{((d.c / P.pinR) * 180 / Math.PI).toFixed(0)}°</dd>
        <dt>Plate open</dt><dd>{Math.max(d.dl, d.dr).toFixed(0)} mm</dd>
      </dl>
      <Bar label="Peak push by the carriage" value={d.peakLoad} max={limits.fStall} unit="N" mark={limits.fUsable} />
      <Bar label="Drive pinion tooth stress" value={st.drive} max={st.plaXY} unit="MPa" />
      <Bar label="Idler / plate rack tooth stress" value={st.idler} max={st.plaXY} unit="MPa" />
    </section>
  );
}

function Bar({ label, value, max, unit, mark }: { label: string; value: number; max: number; unit: string; mark?: number }) {
  const pct = Math.min(100, (value / max) * 100);
  return (
    <div className="bar">
      <div className="bar-head"><span>{label}</span><b>{value.toFixed(1)} {unit} <small>/ {max.toFixed(0)}</small></b></div>
      <div className="track">
        <div className={`fill${pct > 80 ? " hot" : ""}`} style={{ width: `${pct}%` }} />
        {mark !== undefined && <div className="mark" style={{ left: `${(mark / max) * 100}%` }} title="usable limit" />}
      </div>
    </div>
  );
}

const cap = (t: string) => t[0].toUpperCase() + t.slice(1);
