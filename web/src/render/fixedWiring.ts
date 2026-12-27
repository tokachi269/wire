import * as THREE from "three";
import { makeSampledTubeGeometry, WIRE_RADIAL_SEGMENTS } from "./sampledTube";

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
  const material = new THREE.MeshStandardMaterial({
    color: new THREE.Color(0.047, 0.055, 0.063), metalness: 0.12, roughness: 0.58, side: THREE.DoubleSide
  });
  for (const line of lines) {
    const radius = line.userData.wire_radius_m;
    if (typeof radius !== "number" || !Number.isFinite(radius) || radius <= 0) {
      throw new Error(`Invalid fixed wiring radius on ${line.name}`);
    }
    const sides = line.userData.wire_sides ?? WIRE_RADIAL_SEGMENTS;
    if (!Number.isInteger(sides) || sides < 3) throw new Error(`Invalid fixed wiring sides on ${line.name}`);
    const wire = new THREE.Group();
    wire.copy(line, false);
    for (const samples of wireRuns(line.geometry)) {
      wire.add(new THREE.Mesh(makeSampledTubeGeometry(samples, radius, sides), material));
    }
    for (const child of [...line.children]) wire.add(child);
    line.parent?.add(wire);
    line.removeFromParent();
  }
}
