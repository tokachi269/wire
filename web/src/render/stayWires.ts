import * as THREE from "three";
import { mergeGeometries } from "three/examples/jsm/utils/BufferGeometryUtils.js";
import type { StayWire } from "../stay_wires";
import { makeSampledTubeGeometry } from "./sampledTube";
import { ServiceParts } from "./serviceParts";
import { WireCells } from "./wireCells";

const STRAND = { radiusM: 0.0055, color: new THREE.Color(0x8d9291) };
const GRIP = { radiusM: 0.009, color: new THREE.Color(0x7f8483) };
// Munsell 2.5Y 8/12, after some years in the sun.
const COVER = { radiusM: 0.027, color: new THREE.Color(0xd9b414) };
const COVER_M = 2;
const BEAD_PART = 0.6;
const BEAD_LEAST_UP_M = 2.75;
const GRIP_M = 0.35;
const BURIED_M = 0.15;
const ROUND = 8;
/** From where the gap that a bead leaves in its wire is less than a pixel wide. */
const BEAD_SEEN_M = 250;

/** The bead of the ground wires, with the grips that hold the wire to it. */
export interface StayBead { shape: THREE.BufferGeometry; halfM: number }

export function readStayBead(source: THREE.Object3D): StayBead {
  source.updateMatrixWorld(true);
  const pieces: THREE.BufferGeometry[] = [];
  source.traverse((node) => {
    if (!(node instanceof THREE.Mesh)) return;
    const from = node.geometry as THREE.BufferGeometry;
    const { color } = node.material as THREE.MeshStandardMaterial;
    const count = from.getAttribute("position").count;
    const piece = new THREE.BufferGeometry();
    piece.setAttribute("position", from.getAttribute("position").clone());
    piece.setAttribute("normal", from.getAttribute("normal").clone());
    piece.setAttribute("color", new THREE.BufferAttribute(new Float32Array(Array.from({ length: count }, () => color.toArray()).flat()), 3));
    piece.setIndex(from.getIndex()?.clone() ?? [...Array(count).keys()]);
    pieces.push(piece.applyMatrix4(node.matrixWorld));
  });
  const shape = mergeGeometries(pieces);
  shape.computeBoundingBox();
  return { shape, halfM: Math.min(-shape.boundingBox!.min.x, shape.boundingBox!.max.x) - 0.01 };
}

/** docs/wire/stay_wires.md gives the sizes. */
export class StayWires {
  readonly group = new THREE.Group();
  private readonly cells = new WireCells();
  private readonly beads: ServiceParts;
  private drawn = new Map<string, string[]>();

  constructor(private readonly bead: StayBead | null) {
    this.beads = new ServiceParts(new Map(bead === null ? [] : [["bead", [bead.shape]]]), BEAD_SEEN_M);
    this.group.add(this.cells.group, this.beads.group);
  }

  sync(stays: readonly StayWire[]): void {
    const wanted = new Map(stays.map((stay) => [JSON.stringify(stay), stay]));
    for (const [name, pieces] of this.drawn) {
      if (wanted.has(name)) continue;
      for (const piece of pieces) this.cells.drop(piece);
      this.drawn.delete(name);
    }
    for (const [name, stay] of wanted) if (!this.drawn.has(name)) this.drawn.set(name, this.draw(name, stay));
    this.cells.update();
    this.beads.sync(stays.map((stay) => {
      const { from, way, beadM } = runOf(stay);
      const at = from.clone().addScaledVector(way, beadM);
      return { key: `${stay.poleId}`, kind: "bead", pose: new Float64Array([...at, ...way, 0, 0, 1]) };
    }));
  }

  update(camera: THREE.Vector3): void {
    this.cells.see(camera);
    this.beads.update(camera);
  }

  dispose(): void {
    this.cells.dispose();
    this.beads.dispose();
  }

  private draw(name: string, stay: StayWire): string[] {
    const { from, way, long, beadM } = runOf(stay);
    const halfM = this.bead?.halfM ?? 0;
    const pieces: Array<[number, number, typeof STRAND, number?]> = [
      [0, beadM - halfM, STRAND],
      [beadM + halfM, long, STRAND],
      [-BURIED_M, Math.min(COVER_M, beadM - halfM), COVER, ROUND],
      [long - GRIP_M, long, GRIP]
    ];
    return pieces.map(([fromM, toM, { radiusM, color }, sides], index) => {
      const piece = `${name} ${index}`;
      const points = new Float64Array([fromM, toM].flatMap((atM) => from.clone().addScaledVector(way, atM).toArray()));
      this.cells.put(piece, {
        at: [points[0], points[1]], geometry: makeSampledTubeGeometry(points, radiusM, sides), color, opacity: 1, radiusM
      });
      return piece;
    });
  }
}

function runOf({ top, foot }: StayWire): { from: THREE.Vector3; way: THREE.Vector3; long: number; beadM: number } {
  const from = new THREE.Vector3(...foot);
  const way = new THREE.Vector3(...top).sub(from);
  const upM = way.z;
  const long = way.length();
  way.divideScalar(long);
  return { from, way, long, beadM: long * Math.min(0.85, Math.max(BEAD_PART, BEAD_LEAST_UP_M / upM)) };
}
