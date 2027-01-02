import * as THREE from "three";
import { namedLines, type ServiceLine, type ServiceLineKind, type ServicesState } from "../service_lines";
import { PARTS_SEEN_M, ServiceParts, numberOf, type ServiceModels } from "./serviceParts";
import type { Outlook } from "./together";
import { WireCells, type HeldWire } from "./wireCells";

const BLACK = new THREE.Color(0x24282b);
const LOOKS: Record<ServiceLineKind, { radiusM: number; colors: THREE.Color[] }> = {
  power: { radiusM: 0.0075, colors: [BLACK] },
  // The cores are told apart by their colours, which fade to nearly the same.
  lead: { radiusM: 0.0045, colors: [BLACK, new THREE.Color(0x33363a), new THREE.Color(0x5d6462)] },
  communication: { radiusM: 0.004, colors: [new THREE.Color(0x1b1d1f)] },
  communication_lead: { radiusM: 0.003, colors: [new THREE.Color(0x1b1d1f)] },
  conduit: { radiusM: 0.013, colors: [0x8b8d8a, 0xb9b3a2, 0x77716a, 0xa3a6a5].map((color) => new THREE.Color(color)) }
};
const PIPE_SIDES = 8;

const seenNear = ({ kind }: ServiceLine): boolean => kind === "lead" || kind === "communication_lead";

/** The lines from the poles to the houses, and what holds them. */
export class ServiceLines {
  readonly group = new THREE.Group();
  private readonly cells = new WireCells();
  private readonly loops = new WireCells();
  private readonly parts: ServiceParts;
  private drawn = new Map<string, ServiceLine>();
  private eye: THREE.Vector3 | undefined;
  private known: Pick<ServicesState, "lines" | "parts"> = { lines: [], parts: [] };
  private standing: ReadonlySet<string> | null = null;

  readonly shapes: readonly THREE.BufferGeometry[];

  constructor(models: ServiceModels = new Map(), outlook: Outlook | null = null) {
    this.shapes = [...models.values()].flat();
    this.parts = new ServiceParts(models, PARTS_SEEN_M, undefined, outlook);
    this.group.add(this.cells.group, this.loops.group, this.parts.group);
  }

  /** Of a house that is not drawn yet they would hang in the air. */
  standWith(houses: ReadonlySet<string>): void {
    this.standing = houses;
    this.draw();
  }

  sync(services: Pick<ServicesState, "lines" | "parts">): void {
    this.known = services;
    this.draw();
  }

  private draw(): void {
    const held = <T extends { key: string }>(all: readonly T[]) => all.filter(({ key }) => this.standing?.has(key) ?? true);
    const [lines, parts] = [held(this.known.lines), held(this.known.parts)];
    const wanted = namedLines(lines);
    const cellsOf = (line: ServiceLine): WireCells => seenNear(line) ? this.loops : this.cells;
    for (const [name, line] of this.drawn) if (wanted.get(name) !== line) cellsOf(line).drop(name);
    for (const [name, line] of wanted) if (this.drawn.get(name) !== line) cellsOf(line).put(name, wireOf(line, name));
    this.drawn = wanted;
    this.cells.update(this.eye);
    this.loops.update(this.eye);
    this.parts.sync(parts);
  }

  /** Call when shapes for further away have been made. */
  regroup(): void {
    this.parts.regroup();
  }

  /** Draws what a change left for the next frames. */
  drawMore(camera: THREE.Vector3): void {
    this.cells.drawMore(camera);
    this.loops.drawMore(camera);
  }

  /** Shows what is small only where the camera is near. */
  update(camera: THREE.Vector3): void {
    this.eye = (this.eye ?? new THREE.Vector3()).copy(camera);
    this.cells.see(camera);
    this.loops.see(camera);
    this.loops.showWithin(camera, PARTS_SEEN_M);
    this.parts.update(camera);
  }

  dispose(): void {
    this.cells.dispose();
    this.loops.dispose();
    this.parts.dispose();
  }
}

function wireOf({ key, kind, points }: ServiceLine, name: string): HeldWire {
  const { radiusM, colors } = LOOKS[kind];
  // One house has one pipe, but its cores differ.
  const color = colors[numberOf(kind === "conduit" ? key : name) % colors.length];
  return {
    at: [points[0], points[1]],
    line: () => points,
    sides: kind === "conduit" ? PIPE_SIDES : undefined,
    color, opacity: 1, radiusM
  };
}
