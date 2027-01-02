import * as THREE from "three";
import { depthIn, type HouseLot, type LotRing } from "../houses";

const GAP_M = 0.7;
const LEAST_M = 3;
const EAVES_M = 5.6;
const RIDGE_M = 1.9;
const SPLIT = EAVES_M / (EAVES_M + RIDGE_M);

const UP = new THREE.Vector3(0, 0, 1);

type Corner = readonly [number, number, number];

// Deeper lots keep a garden, in front where there is room for both.
const WIDEST_M = 10;
const DEEPEST_M = 9;

const ROOFS = [
  0x3f4650, 0x4a4f57, 0x565a60, 0x3a4354, 0x43474d, 0x5e5753, 0x504b49, 0x5a463d, 0x55433b, 0x74473c, 0x4a5c68, 0x5f716e, 0x8f9499
];

/** A house one metre each way: its front looks along -y, its ridge runs along x. */
function plainHouse(part: "walls" | "roof"): THREE.BufferGeometry {
  const positions: number[] = [];
  const colors: number[] = [];
  const face = (color: number, ...corners: Corner[]) => {
    const { r, g, b } = new THREE.Color(color);
    for (let index = 2; index < corners.length; index += 1) {
      for (const corner of [corners[0], corners[index - 1], corners[index]]) {
        positions.push(...corner);
        colors.push(r, g, b);
      }
    }
  };
  const [wall, plain, glass, trim] = [0xd8d3c8, 0xffffff, 0x39434b, 0x8b8a86];
  const h = 0.5;
  if (part === "roof") {
    const [out, low] = [0.55, SPLIT - 0.025];
    face(plain, [-out, -out, low], [out, -out, low], [out, 0, 1], [-out, 0, 1]);
    face(plain, [out, out, low], [-out, out, low], [-out, 0, 1], [out, 0, 1]);
    face(plain, [-out, out, low], [out, out, low], [out, -out, low], [-out, -out, low]);
  } else {
    face(wall, [-h, -h, 0], [h, -h, 0], [h, -h, SPLIT], [-h, -h, SPLIT]);
    face(wall, [h, h, 0], [-h, h, 0], [-h, h, SPLIT], [h, h, SPLIT]);
    face(wall, [h, -h, 0], [h, h, 0], [h, h, SPLIT], [h, 0, 0.97], [h, -h, SPLIT]);
    face(wall, [-h, h, 0], [-h, -h, 0], [-h, -h, SPLIT], [-h, 0, 0.97], [-h, h, SPLIT]);
    const pane = (color: number, side: 1 | -1, left: number, right: number, bottom: number, top: number) => {
      const y = side * (h + 0.004);
      const [a, b] = side < 0 ? [left, right] : [right, left];
      face(color, [a, y, bottom], [b, y, bottom], [b, y, top], [a, y, top]);
    };
    for (const side of [-1, 1] as const) {
      pane(glass, side, -0.36, -0.12, 0.46, 0.66);
      pane(glass, side, 0.12, 0.34, 0.46, 0.66);
      pane(glass, side, -0.38, -0.08, 0.06, 0.31);
      pane(side < 0 ? trim : glass, side, 0.16, 0.3, side < 0 ? 0.03 : 0.12, 0.31);
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
  geometry.setAttribute("color", new THREE.Float32BufferAttribute(colors, 3));
  geometry.computeVertexNormals();
  return geometry;
}

export interface PlainPlace {
  middle: [number, number];
  /** Along the road and away from it. */
  widthM: number;
  depthM: number;
  turn: number;
}

/** The largest box square to the front edge that leaves a gap all round; null where none fits. */
export function plainPlace(ring: LotRing): PlainPlace | null {
  const [[ax, ay], [bx, by]] = ring;
  const long = Math.hypot(bx - ax, by - ay);
  if (long < 1e-6) return null;
  const [ux, uy] = [(bx - ax) / long, (by - ay) / long];
  const across = ring.map(([x, y]) => (x - ax) * ux + (y - ay) * uy);
  const away = ring.map(([x, y]) => (y - ay) * ux - (x - ax) * uy);
  const [left, right, far] = [Math.min(...across), Math.max(...across), Math.max(...away)];
  const at = (u: number, v: number): [number, number] => [ax + ux * u - uy * v, ay + uy * u + ux * v];
  let best: PlainPlace | null = null;
  let most = 0;
  const parts = 8;
  const line = (from: number, to: number) => Array.from({ length: parts + 1 }, (_, index) => from + ((to - from) * index) / parts);
  const [us, vs] = [line(left, right), line(0, far)];
  const free = us.map((u) => vs.map((v) => depthIn(ring, ...at(
    Math.min(Math.max(u, left + GAP_M), right - GAP_M), Math.min(Math.max(v, GAP_M), far - GAP_M)
  )) >= GAP_M - 1e-6));
  for (let l = 0; l < parts; l += 1) {
    for (let r = l + 1; r <= parts; r += 1) {
      const u0 = Math.max(us[l], left + GAP_M);
      const u1 = Math.min(us[r], right - GAP_M);
      const widthM = u1 - u0;
      if (widthM < LEAST_M) continue;
      for (let n = 0; n < parts; n += 1) {
        const v0 = Math.max(vs[n], GAP_M);
        if (!free[l][n] || !free[r][n]) continue;
        for (let f = n + 1; f <= parts; f += 1) {
          const depthM = Math.min(vs[f], far - GAP_M) - v0;
          if (depthM < LEAST_M || widthM * depthM <= most) continue;
          let fits = true;
          for (let u = l; u <= r && fits; u += 1) fits = free[u][n] && free[u][f];
          for (let v = n; v <= f && fits; v += 1) fits = free[l][v] && free[r][v];
          if (!fits) continue;
          most = widthM * depthM;
          const [wide, deep] = [Math.min(widthM, WIDEST_M), Math.min(depthM, DEEPEST_M)];
          best = {
            middle: at((u0 + u1) / 2, v0 + (depthM - deep) * 0.7 + deep / 2),
            widthM: wide, depthM: deep, turn: Math.atan2(uy, ux)
          };
        }
      }
    }
  }
  return best;
}

/** The same share from 0 to 1 for the same name. */
function chance(name: string): number {
  let hash = 2166136261;
  for (let index = 0; index < name.length; index += 1) hash = Math.imul(hash ^ name.charCodeAt(index), 16777619);
  return ((hash ^ (hash >>> 13)) >>> 0) / 4294967296;
}

/** Stands in for houses that are being built, or that a road is about to take. */
export class PlainHouses {
  readonly group = new THREE.Group();
  readonly solid = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.9, side: THREE.DoubleSide });
  readonly faint = new THREE.MeshStandardMaterial({
    vertexColors: true, roughness: 0.9, transparent: true, opacity: 0.4, depthWrite: false
  });
  private readonly ground = new THREE.MeshStandardMaterial({ color: 0x8d8a83, roughness: 1 });
  private readonly walls = plainHouse("walls");
  private readonly roof = plainHouse("roof");
  private readonly places = new Map<string, { ring: LotRing; place: PlainPlace | null }>();

  /** One of each kind that show() makes, for its shaders. */
  samples(): THREE.Mesh[] {
    return [...[this.solid, this.faint].map((material) => {
      const mesh = new THREE.InstancedMesh(this.walls, material, 1);
      mesh.setColorAt(0, new THREE.Color());
      return mesh;
    }), new THREE.Mesh(this.walls, this.ground)];
  }

  show(lots: readonly HouseLot[], covered: readonly HouseLot[]): void {
    this.clear();
    const known = new Set([...lots, ...covered].map(({ key }) => key));
    for (const key of this.places.keys()) if (!known.has(key)) this.places.delete(key);
    this.add(lots, this.solid);
    this.add(covered, this.faint);
    if (lots.length > 0) this.group.add(this.yards(lots));
  }

  private add(lots: readonly HouseLot[], material: THREE.Material): void {
    const built = lots.flatMap((lot) => {
      let known = this.places.get(lot.key);
      if (known?.ring !== lot.ring) this.places.set(lot.key, known = { ring: lot.ring, place: plainPlace(lot.ring) });
      return known.place === null ? [] : [{ lot, place: known.place }];
    });
    if (built.length === 0) return;
    const walls = new THREE.InstancedMesh(this.walls, material, built.length);
    const roofs = new THREE.InstancedMesh(this.roof, material, built.length);
    const [at, turned, size] = [new THREE.Vector3(), new THREE.Quaternion(), new THREE.Vector3()];
    const matrix = new THREE.Matrix4();
    const tone = new THREE.Color();
    built.forEach(({ lot, place }, index) => {
      const share = chance(lot.key);
      const high = share < 0.12 ? 0.56 : 0.94 + share * 0.12;
      turned.setFromAxisAngle(UP, place.turn);
      matrix.compose(
        at.set(...place.middle, lot.groundM + 0.1), turned,
        size.set(place.widthM, place.depthM, (EAVES_M + RIDGE_M) * high)
      );
      const pale = 0.72 + chance(`${lot.key} tone`) * 0.3;
      walls.setMatrixAt(index, matrix);
      walls.setColorAt(index, tone.setRGB(pale, pale * (0.97 + share * 0.03), pale * (0.93 + share * 0.09)));
      roofs.setMatrixAt(index, matrix);
      roofs.setColorAt(index, tone.setHex(ROOFS[Math.floor(chance(`${lot.key} roof`) * ROOFS.length)]));
    });
    for (const mesh of [walls, roofs]) {
      mesh.castShadow = material === this.solid;
      mesh.receiveShadow = material === this.solid;
      mesh.computeBoundingSphere();
      this.group.add(mesh);
    }
  }

  private yards(lots: readonly HouseLot[]): THREE.Mesh {
    const positions: number[] = [];
    const indices: number[] = [];
    for (const { ring, groundM } of lots) {
      const first = positions.length / 3;
      for (const [x, y] of ring) positions.push(x, y, groundM + 0.12);
      const cut = THREE.ShapeUtils.triangulateShape(ring.map(([x, y]) => new THREE.Vector2(x, y)), []);
      for (const [a, b, c] of cut) indices.push(first + a, first + b, first + c);
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    geometry.setAttribute("normal", new THREE.Float32BufferAttribute(positions.map((_, index) => (index % 3 === 2 ? 1 : 0)), 3));
    geometry.setIndex(indices);
    const mesh = new THREE.Mesh(geometry, this.ground);
    mesh.receiveShadow = true;
    return mesh;
  }

  private clear(): void {
    for (const child of [...this.group.children] as THREE.Mesh[]) {
      child.removeFromParent();
      if (child instanceof THREE.InstancedMesh) child.dispose();
      else child.geometry.dispose();
    }
  }

  dispose(): void {
    this.clear();
    this.walls.dispose();
    this.roof.dispose();
    for (const material of [this.solid, this.faint, this.ground]) material.dispose();
  }
}
