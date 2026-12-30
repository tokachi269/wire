import * as THREE from "three";
import { namedLines, type ServiceLine, type ServiceLineKind } from "../service_lines";
import { makeSampledTubeGeometry } from "./sampledTube";
import { WireCells, type HeldWire } from "./wireCells";

const LOOKS: Record<ServiceLineKind, { radiusM: number; color: THREE.Color }> = {
  power: { radiusM: 0.0065, color: new THREE.Color(0x24282b) },
  lead: { radiusM: 0.0065, color: new THREE.Color(0x24282b) },
  wall: { radiusM: 0.0065, color: new THREE.Color(0x8b8d8a) },
  communication: { radiusM: 0.004, color: new THREE.Color(0x1b1d1f) }
};
const SPOOL_FROM_END_M = 0.09;

/** The porcelain spool that a power line is tied to at either end. */
function spoolShape(): THREE.BufferGeometry {
  const profile = [[0, -0.028], [0.021, -0.028], [0.026, -0.02], [0.015, -0.006], [0.015, 0.006], [0.026, 0.02], [0.021, 0.028], [0, 0.028]];
  return new THREE.LatheGeometry(profile.map(([x, y]) => new THREE.Vector2(x, y)), 12).rotateX(Math.PI / 2);
}

/** The lines from the poles to the houses, and what holds them. */
export class ServiceLines {
  readonly group = new THREE.Group();
  readonly porcelain = new THREE.MeshStandardMaterial({ color: 0xe6e4dc, roughness: 0.28 });
  private readonly cells = new WireCells();
  private readonly shape = spoolShape();
  private spools: THREE.InstancedMesh | null = null;
  private drawn = new Map<string, ServiceLine>();

  constructor() {
    this.group.add(this.cells.group);
  }

  get material(): THREE.Material {
    return this.cells.material;
  }

  sync(lines: readonly ServiceLine[]): void {
    const wanted = namedLines(lines);
    for (const [name, line] of this.drawn) if (wanted.get(name) !== line) this.cells.drop(name);
    for (const [name, line] of wanted) if (this.drawn.get(name) !== line) this.cells.put(name, wireOf(line));
    this.drawn = wanted;
    this.cells.update();
    this.holdPower(lines.filter(({ kind }) => kind === "power"));
  }

  dispose(): void {
    this.cells.dispose();
    this.spools?.dispose();
    this.shape.dispose();
    this.porcelain.dispose();
  }

  private holdPower(lines: readonly ServiceLine[]): void {
    this.spools?.removeFromParent();
    this.spools?.dispose();
    this.spools = null;
    if (lines.length === 0) return;
    const spools = new THREE.InstancedMesh(this.shape, this.porcelain, lines.length * 2);
    const place = new THREE.Matrix4();
    lines.forEach(({ points }, index) => {
      [0, points.length - 3].forEach((end, side) => {
        const next = side === 0 ? 3 : points.length - 6;
        const [dx, dy, dz] = [0, 1, 2].map((axis) => points[next + axis] - points[end + axis]);
        const far = SPOOL_FROM_END_M / Math.max(1e-6, Math.hypot(dx, dy, dz));
        spools.setMatrixAt(index * 2 + side, place.makeTranslation(
          points[end] + dx * far, points[end + 1] + dy * far, points[end + 2] + dz * far));
      });
    });
    spools.computeBoundingSphere();
    spools.receiveShadow = true;
    this.group.add(this.spools = spools);
  }
}

function wireOf({ kind, points }: ServiceLine): HeldWire {
  const { radiusM, color } = LOOKS[kind];
  return { geometry: makeSampledTubeGeometry(points, radiusM), color, opacity: 1, radiusM };
}
