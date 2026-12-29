import * as THREE from "three";
import { makeSampledTubeGeometry, WIRE_RADIAL_SEGMENTS } from "./sampledTube";
import { colorFromRgba } from "./wireColor";

const DARK = 0x2e2e2eff;
const TELECOM = [DARK, 0x5d5d5dff, DARK, 0xd8dcd8ff, 0x6ec9d8ff];
const COVERS: Readonly<Record<string, readonly number[]>> = {
  hv: [DARK], lv: [DARK, 0x1e1e1eff, 0x5d5d5dff], comm: TELECOM, optical: TELECOM
};
const JOINED_WITHIN_M = 0.03;
// A fuse or an insulator may stand between a connection and the wire going on.
const HANDED_ON_WITHIN_M = 0.45;
// Past this the two cables rise side by side from one clamp instead of running on.
const RUNS_ON_WITHIN_RAD = Math.PI / 3;
const MOST_TURN_RAD = 0.22;
const MOST_STEPS = 8;

function coverOf(categories: ReadonlySet<string>, name: string): number {
  const covers = categories.size > 0 && [...categories].every((category) => COVERS[category] === TELECOM)
    ? TELECOM : COVERS[[...categories][0]] ?? [DARK];
  let hash = 0x811c9dc5;
  for (const letter of name) hash = Math.imul(hash ^ letter.codePointAt(0)!, 0x01000193) >>> 0;
  return covers[(hash >>> 8) % covers.length];
}

/** Wires are drawn with few points; a stiff cable goes through them without a kink. */
export function bendSmoothly(samples: Float64Array): Float64Array {
  const points: THREE.Vector3[] = [];
  for (let i = 0; i < samples.length; i += 3) {
    const point = new THREE.Vector3(samples[i], samples[i + 1], samples[i + 2]);
    if (points.length === 0 || points[points.length - 1].distanceToSquared(point) > 1e-10) points.push(point);
  }
  if (points.length < 3) return samples;
  const turnAt = (i: number) => i <= 0 || i >= points.length - 1 ? 0
    : points[i].clone().sub(points[i - 1]).angleTo(points[i + 1].clone().sub(points[i]));
  const loop = points[0].distanceTo(points[points.length - 1]) < 1e-5;
  const curve = new THREE.CatmullRomCurve3(loop ? points.slice(0, -1) : points, loop, "centripetal");
  const spans = points.length - 1;
  const out = [...points[0]];
  for (let span = 0; span < spans; span += 1) {
    const steps = Math.min(MOST_STEPS, Math.max(1, Math.ceil(Math.max(turnAt(span), turnAt(span + 1)) / MOST_TURN_RAD)));
    for (let step = 1; step <= steps; step += 1) out.push(...curve.getPoint((span + step / steps) / spans));
  }
  return new Float64Array(out);
}

interface Connection { node: THREE.Object3D; category: string; at: THREE.Vector3 }

function connections(root: THREE.Object3D): Connection[] {
  const out: Connection[] = [];
  root.traverse((node) => {
    const name: unknown = node.userData.wire_socket ?? node.name;
    const category = typeof name === "string" ? /^connect_([a-z]+)_/.exec(name)?.[1] : undefined;
    if (category !== undefined && !(node as THREE.Mesh).isMesh) {
      out.push({ node, category, at: node.getWorldPosition(new THREE.Vector3()) });
    }
  });
  return out;
}

function turnTowards(node: THREE.Object3D, out: THREE.Vector3): void {
  const now = new THREE.Vector3(1, 0, 0).transformDirection(node.matrixWorld);
  if (now.angleTo(out) > RUNS_ON_WITHIN_RAD) return;
  const world = node.getWorldQuaternion(new THREE.Quaternion())
    .premultiply(new THREE.Quaternion().setFromUnitVectors(now, out));
  const parent = node.parent?.getWorldQuaternion(new THREE.Quaternion()) ?? new THREE.Quaternion();
  node.quaternion.copy(parent.invert().multiply(world));
  node.updateMatrixWorld(true);
}

function wireRuns(geometry: THREE.BufferGeometry): Float64Array[] {
  const points = geometry.getAttribute("position");
  const indices = geometry.getIndex();
  const count = indices?.count ?? points.count;
  if (count % 2 !== 0) throw new Error("Fixed wiring requires pairs of vertex indices");
  const adjacent: { next: number; edge: number }[][] = Array.from({ length: points.count }, () => []);
  for (let i = 0; i < count; i += 2) {
    const a = indices?.getX(i) ?? i;
    const b = indices?.getX(i + 1) ?? i + 1;
    if (!adjacent[a] || !adjacent[b]) throw new Error("Invalid fixed wiring vertex index");
    adjacent[a].push({ next: b, edge: i / 2 });
    adjacent[b].push({ next: a, edge: i / 2 });
  }
  const visited = new Uint8Array(count / 2);
  const runs: Float64Array[] = [];
  function walk(start: number) {
    for (const first of adjacent[start]) {
      if (visited[first.edge]) continue;
      const samples = [points.getX(start), points.getY(start), points.getZ(start)];
      let step: typeof first | undefined = first;
      while (step) {
        visited[step.edge] = 1;
        const vertex: number = step.next;
        samples.push(points.getX(vertex), points.getY(vertex), points.getZ(vertex));
        const neighbors: typeof adjacent[number] = adjacent[vertex];
        step = neighbors.length === 2 ? neighbors.find(({ edge }) => !visited[edge]) : undefined;
      }
      runs.push(new Float64Array(samples));
    }
  }
  adjacent.forEach((neighbors, i) => { if (neighbors.length !== 2) walk(i); });
  adjacent.forEach((neighbors, i) => { if (neighbors.length === 2) walk(i); });
  return runs;
}

export function materializeFixedWiring(root: THREE.Object3D): void {
  const lines: THREE.LineSegments[] = [];
  root.traverse((node) => {
    if (node instanceof THREE.LineSegments && node.userData.wire_radius_m !== undefined) lines.push(node);
  });
  if (lines.length === 0) return;
  root.updateMatrixWorld(true);
  const joined = connections(root);
  const everyCategory = new Set(joined.map(({ category }) => category));
  const nearest = new Map<Connection, number>();
  const materials = new Map<number, THREE.MeshStandardMaterial>();
  const covered = (rgba: number) => {
    let material = materials.get(rgba);
    if (material === undefined) {
      material = new THREE.MeshStandardMaterial({
        color: colorFromRgba(rgba).color, metalness: 0.12, roughness: 0.58, side: THREE.DoubleSide
      });
      materials.set(rgba, material);
    }
    return material;
  };
  for (const line of lines) {
    const radius = line.userData.wire_radius_m;
    if (typeof radius !== "number" || !Number.isFinite(radius) || radius <= 0) {
      throw new Error(`Invalid fixed wiring radius on ${line.name}`);
    }
    const sides = line.userData.wire_sides ?? WIRE_RADIAL_SEGMENTS;
    if (!Number.isInteger(sides) || sides < 3) throw new Error(`Invalid fixed wiring sides on ${line.name}`);
    const wire = new THREE.Group();
    wire.copy(line, false);
    const runs = wireRuns(line.geometry);
    const bent = runs.map(bendSmoothly);
    const pointOf = (run: Float64Array, i: number) => new THREE.Vector3().fromArray(run, i).applyMatrix4(line.matrixWorld);
    const tips = bent.flatMap((run) => [[0, 3], [run.length - 3, run.length - 6]]
      .map(([tip, next]) => ({ at: pointOf(run, tip), next: pointOf(run, next) })));
    const ends = tips.map(({ at }) => at);
    const own = joined.filter(({ at }) => ends.some((end) => end.distanceTo(at) < JOINED_WITHIN_M));
    for (const { node, at } of own) {
      const tip = tips.reduce((best, one) => one.at.distanceTo(at) < best.at.distanceTo(at) ? one : best);
      turnTowards(node, tip.at.clone().sub(tip.next).normalize());
    }
    const rgba = coverOf(own.length > 0 ? new Set(own.map(({ category }) => category)) : everyCategory, line.name);
    for (const connection of joined) {
      const away = Math.min(...ends.map((end) => end.distanceTo(connection.at)));
      if (away > HANDED_ON_WITHIN_M || away >= (nearest.get(connection) ?? Infinity)) continue;
      nearest.set(connection, away);
      connection.node.userData.cable_radius_m = radius;
      connection.node.userData.cable_rgba = rgba;
    }
    for (const samples of bent) {
      wire.add(new THREE.Mesh(makeSampledTubeGeometry(samples, radius, sides), covered(rgba)));
    }
    for (const child of [...line.children]) wire.add(child);
    line.parent?.add(wire);
    line.removeFromParent();
  }
}
