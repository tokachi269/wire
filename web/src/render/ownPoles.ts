import * as THREE from "three";
import { blockOf } from "../houses";
import type { OwnPole } from "../service_lines";
import { aroundOf, joinFaces, readHouseFile, type HouseFaces } from "./houseMesh";
import { houseGeometry, type FetchHouse } from "./houses";

const ROUND_M = 0.06;
const TURNED_UP = new THREE.Vector3(0, 0, 1);

/** The small poles on the lots of houses, a mesh for each block. */
export class OwnPoles {
  readonly group = new THREE.Group();
  private readonly shapes = new Map<string, HouseFaces | "loading">();
  private readonly blocks = new Map<string, { poles: readonly OwnPole[]; mesh: THREE.Mesh | null }>();
  private disposed = false;
  private known: readonly OwnPole[] = [];
  private standing: ReadonlySet<string> | null = null;

  constructor(private readonly material: THREE.Material, private readonly load: FetchHouse) {}

  /** As ServiceLines.standWith: the line to one comes with its house. */
  standWith(houses: ReadonlySet<string>): void {
    this.standing = houses;
    this.sync(this.known);
  }

  sync(known: readonly OwnPole[]): void {
    this.known = known;
    const poles = known.filter(({ key }) => this.standing?.has(key) ?? true);
    const wanted = new Map<string, OwnPole[]>();
    for (const pole of poles) {
      const block = wanted.get(blockOf(pole.key));
      if (block === undefined) wanted.set(blockOf(pole.key), [pole]);
      else block.push(pole);
      this.want(pole.mesh);
    }
    for (const [key, { mesh }] of this.blocks) {
      if (wanted.has(key)) continue;
      this.drop(mesh);
      this.blocks.delete(key);
    }
    for (const [key, next] of wanted) {
      const block = this.blocks.get(key);
      if (block !== undefined && samePoles(block.poles, next)) continue;
      this.drop(block?.mesh ?? null);
      this.blocks.set(key, { poles: next, mesh: this.draw(next) });
    }
  }

  /** As Houses.drawAgain. */
  drawAgain(): void {
    for (const block of this.blocks.values()) {
      this.drop(block.mesh);
      block.mesh = this.draw(block.poles);
    }
  }

  dispose(): void {
    this.disposed = true;
    for (const { mesh } of this.blocks.values()) this.drop(mesh);
    this.blocks.clear();
  }

  private want(mesh: string): void {
    if (this.shapes.has(mesh)) return;
    this.shapes.set(mesh, "loading");
    this.load(mesh, "mesh").then((file) => {
      if (this.disposed) return;
      this.shapes.set(mesh, laidRound(joinFaces(Object.values(readHouseFile(file, 0).groups))));
      for (const block of this.blocks.values()) {
        if (!block.poles.some((pole) => pole.mesh === mesh)) continue;
        this.drop(block.mesh);
        block.mesh = this.draw(block.poles);
      }
    }).catch((error: unknown) => {
      this.shapes.delete(mesh);
      console.warn("[own poles]", error);
    });
  }

  private draw(poles: readonly OwnPole[]): THREE.Mesh | null {
    const parts = poles.flatMap((pole) => {
      const shape = this.shapes.get(pole.mesh);
      return shape === undefined || shape === "loading" ? [] : [placed(shape, pole)];
    });
    if (parts.length === 0) return null;
    const faces = joinFaces(parts);
    const mesh = new THREE.Mesh(houseGeometry({ faces, around: aroundOf(faces.positions) }), this.material);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    this.group.add(mesh);
    return mesh;
  }

  private drop(mesh: THREE.Mesh | null): void {
    mesh?.removeFromParent();
    mesh?.geometry.dispose();
  }
}

/** With the pattern laid round the pole. By the normal, as on a wall, it would run into streaks. */
function laidRound(shape: HouseFaces): HouseFaces {
  const laid = shape.laid.slice();
  for (let index = 0; index < shape.positions.length / 3; index += 1) {
    const [x, y, z] = shape.positions.subarray(index * 3, index * 3 + 3);
    // Both ways from the front, so that it meets itself at the back.
    laid.set([Math.round(1000 * ROUND_M * Math.abs(Math.atan2(y, x))), Math.round(1000 * z)], index * 4);
  }
  return { ...shape, laid };
}

function placed(shape: HouseFaces, { at, turn }: OwnPole): HouseFaces {
  const positions = new Float32Array(shape.positions.length);
  const normals = new Int8Array(shape.normals.length);
  const place = new THREE.Vector3();
  for (let index = 0; index < positions.length / 3; index += 1) {
    place.fromArray(shape.positions, index * 3).applyAxisAngle(TURNED_UP, turn);
    positions.set([place.x + at[0], place.y + at[1], place.z + at[2]], index * 3);
    place.fromArray(shape.normals, index * 4).applyAxisAngle(TURNED_UP, turn).round().toArray(normals, index * 4);
  }
  return { ...shape, positions, normals };
}

function samePoles(a: readonly OwnPole[], b: readonly OwnPole[]): boolean {
  return a.length === b.length && a.every(({ mesh, at, turn }, index) => {
    const other = b[index];
    return mesh === other.mesh && turn === other.turn && at.every((value, axis) => value === other.at[axis]);
  });
}
