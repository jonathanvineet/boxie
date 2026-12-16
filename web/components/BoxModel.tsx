"use client";
// Renders the CAD meshes (public/parts.json, CAD coordinates: X width, Y depth, Z up)
// and moves them from the simulation state every frame.
import { useEffect, useMemo, useRef, useState } from "react";
import { useFrame } from "@react-three/fiber";
import * as THREE from "three";
import { params as P, step, type World, type DeckId } from "@/lib/sim";

type Parts = Record<string, string>;

function decode(b64: string) {
  const bin = atob(b64);
  const u = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) u[i] = bin.charCodeAt(i);
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(u.buffer), 3));
  g.computeVertexNormals();
  return g;
}

const MAT = {
  fixed: new THREE.MeshStandardMaterial({ color: 0xbdbdb8, roughness: 0.8 }),
  L: new THREE.MeshStandardMaterial({ color: 0xffe600, roughness: 0.6 }),
  R: new THREE.MeshStandardMaterial({ color: 0x3a3a38, roughness: 0.6 }),
  car: new THREE.MeshStandardMaterial({ color: 0xf2f2ee, roughness: 0.7 }),
  dark: new THREE.MeshStandardMaterial({ color: 0x161616, roughness: 0.5 }),
  steel: new THREE.MeshStandardMaterial({ color: 0x8d8d88, metalness: 0.6, roughness: 0.35 }),
  shell: new THREE.MeshStandardMaterial({ color: 0xd8d8d4, transparent: true, opacity: 0.14, depthWrite: false, side: THREE.DoubleSide }),
  item: new THREE.MeshStandardMaterial({ color: 0xd6127e, roughness: 0.6 }),
};

interface DeckGroups { L: THREE.Group; R: THREE.Group; car: THREE.Group; pin: THREE.Group; idl: THREE.Group }

export default function BoxModel({ world, speed, walls, onProgress, onReady }: {
  world: React.RefObject<World>;
  speed: number;
  walls: boolean;
  onProgress: (mb: number) => void;
  onReady: () => void;
}) {
  const [parts, setParts] = useState<Parts | null>(null);
  const shells = useRef<THREE.Object3D[]>([]);
  const decks = useRef<Partial<Record<DeckId, DeckGroups>>>({});
  const itemGroup = useRef<THREE.Group>(null);

  useEffect(() => {
    let alive = true;
    (async () => {
      const r = await fetch(`/parts.json?v=${P.meshVersion}`);
      const reader = r.body!.getReader();
      const chunks: Uint8Array[] = [];
      let got = 0;
      for (;;) {
        const { done, value } = await reader.read();
        if (done) break;
        chunks.push(value);
        got += value.length;
        if (alive) onProgress(got / 1048576);
      }
      const all = new Uint8Array(got);
      let o = 0;
      for (const c of chunks) { all.set(c, o); o += c.length; }
      if (alive) { setParts(JSON.parse(new TextDecoder().decode(all))); onReady(); }
    })();
    return () => { alive = false; };
  }, [onProgress, onReady]);

  const root = useMemo(() => {
    if (!parts) return null;
    const g = new THREE.Group();
    g.rotation.x = -Math.PI / 2;                    // CAD Z-up -> three Y-up
    shells.current = [];
    for (const [name, b64] of Object.entries(parts)) {
      const geo = decode(b64);
      const m = /^(mid|top)_(.+)$/.exec(name);
      if (!m) {
        if (name.startsWith("partition")) { g.add(new THREE.Mesh(geo, MAT.fixed)); continue; }
        const mesh = new THREE.Mesh(geo, MAT.shell);
        const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geo, 30),
          new THREE.LineBasicMaterial({ color: 0x777773, transparent: true, opacity: 0.5 }));
        g.add(mesh, edges);
        shells.current.push(mesh, edges);
        continue;
      }
      const id = m[1] as DeckId, part = m[2];
      const dg = (decks.current[id] ??= (() => {
        const o = { L: new THREE.Group(), R: new THREE.Group(), car: new THREE.Group(), pin: new THREE.Group(), idl: new THREE.Group() };
        g.add(o.L, o.R, o.car);
        o.car.add(o.pin, o.idl);
        o.idl.position.set(0, P.idlY, 0);
        o.pin.position.set(P.pinX, 0, P.decks[id] + P.shaftZ);
        return o;
      })());
      if (part === "pinion") {
        geo.translate(-P.pinX, 0, -(P.decks[id] + P.shaftZ));
        dg.pin.add(new THREE.Mesh(geo, MAT.dark));
      } else if (part === "carriage") dg.car.add(new THREE.Mesh(geo, MAT.car));
      else if (part === "servo" || part === "mgn_block") dg.car.add(new THREE.Mesh(geo, MAT.dark));
      else if (part === "plate_L") dg.L.add(new THREE.Mesh(geo, MAT.L));
      else if (part === "plate_R") dg.R.add(new THREE.Mesh(geo, MAT.R));
      else if (part === "wheels_L") dg.L.add(new THREE.Mesh(geo, MAT.steel));
      else if (part === "idler") {
        geo.translate(0, -P.idlY, 0);
        dg.idl.add(new THREE.Mesh(geo, MAT.dark));
      } else if (part === "idler_hw") dg.car.add(new THREE.Mesh(geo, MAT.steel));
      else if (part === "mgn_rail" || part === "bearings" || part === "rod") g.add(new THREE.Mesh(geo, MAT.steel));
      else g.add(new THREE.Mesh(geo, MAT.fixed));
    }
    return g;
  }, [parts]);

  useEffect(() => { shells.current.forEach(s => (s.visible = walls)); }, [walls, root]);

  const itemGeo = useMemo(() => new THREE.BoxGeometry(40, 40, 40), []);

  useFrame((_, dt) => {
    const w = world.current;
    if (!w || !root) return;
    // fixed sub-steps keep the physics stable whatever the frame rate
    const total = dt * speed;
    const n = Math.max(1, Math.ceil(total / 0.004));
    for (let i = 0; i < n; i++) step(w, total / n);
    for (const id of ["mid", "top"] as DeckId[]) {
      const d = w.decks[id], g = decks.current[id];
      if (!g) continue;
      g.car.position.x = d.c;
      g.L.position.x = d.dl;
      g.R.position.x = -d.dr;
      g.pin.rotation.y = d.c / P.pinR;          // rolls on the fixed rack
      g.idl.rotation.z = (d.dl + d.dr) / (2 * P.idlR);   // free idler between the two plate racks
    }
    const ig = itemGroup.current;
    if (ig) {
      while (ig.children.length < w.items.length) ig.add(new THREE.Mesh(itemGeo, MAT.item));
      ig.children.forEach((m, i) => {
        const it = w.items[i];
        m.visible = !!it;
        if (it) m.position.set(it.x, 50, it.z + 20);
      });
    }
  });

  if (!root) return null;
  return (
    <group>
      <primitive object={root} />
      <group rotation-x={-Math.PI / 2}><group ref={itemGroup} /></group>
    </group>
  );
}
