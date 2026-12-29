import * as THREE from "three";
import type { VisualPartInfo } from "../model";
import wirePatternsUrl from "../assets/wire_patterns.glb?url";
import { loadGltfScene } from "./modelAssets";

export const wirePatternFamilies = ["cable", "helix"] as const;
export type WirePatternFamily = (typeof wirePatternFamilies)[number];

// One chain drawn along X in Blender. Y and Z are how far the wire strays from
// the curve the core gave it.
export interface WirePatternAsset {
  points: THREE.Vector3[];
  length: number;
}

export interface WirePatternPiece {
  start: number;
  pattern: number;
  // Mirroring keeps both ends in place and winds the other way.
  mirrored: boolean;
}

export type WirePatternCatalog = Pick<WirePatternAssetCache, "variants">;

export function extractLooseEdgeChain(line: THREE.LineSegments): WirePatternAsset {
  const positions = line.geometry.getAttribute("position");
  const indices = line.geometry.getIndex();
  const count = indices?.count ?? positions.count;
  const adjacency = Array.from({ length: positions.count }, () => [] as number[]);
  for (let index = 0; index + 1 < count; index += 2) {
    const a = indices?.getX(index) ?? index;
    const b = indices?.getX(index + 1) ?? index + 1;
    adjacency[a].push(b);
    adjacency[b].push(a);
  }
  const ends = adjacency.flatMap((near, index) => near.length === 1 ? [index] : []);
  if (ends.length !== 2) throw new Error("a wire pattern is one chain without branches");

  // glTF is Y-up, and the pattern is read with Z as up.
  const points: THREE.Vector3[] = [];
  for (let previous = -1, current = ends[0]; current >= 0;) {
    points.push(new THREE.Vector3(positions.getX(current), -positions.getZ(current), positions.getY(current)));
    const next = adjacency[current].find((candidate) => candidate !== previous) ?? -1;
    previous = current;
    current = next;
  }
  if (points.length !== positions.count) throw new Error("a wire pattern is one chain without branches");
  if (points[0].x > points[points.length - 1].x) points.reverse();
  if (points[0].x !== 0 || points.some((point, index) => index > 0 && point.x <= points[index - 1].x)) {
    throw new Error("a wire pattern starts at its origin and always moves along X");
  }
  return { points, length: points[points.length - 1].x };
}

export class WirePatternAssetCache {
  private readonly loaded = new Map<WirePatternFamily, WirePatternAsset[]>();

  constructor(
    private readonly url: string = wirePatternsUrl,
    private readonly loadScene: (url: string) => Promise<THREE.Object3D> = loadGltfScene
  ) {}

  async loadAll(): Promise<string[]> {
    this.loaded.clear();
    try {
      const root = await this.loadScene(this.url);
      const lines: THREE.LineSegments[] = [];
      root.traverse((node) => { if (node instanceof THREE.LineSegments) lines.push(node); });
      lines.sort((a, b) => a.name.localeCompare(b.name));
      for (const family of wirePatternFamilies) {
        const chains = lines.filter((line) => line.name.startsWith(`${family}_`)).map(extractLooseEdgeChain);
        if (chains.length === 0) throw new Error(`no ${family} pattern`);
        if (chains.some((chain) => Math.abs(chain.length - chains[0].length) > 1e-6)) {
          throw new Error(`${family} patterns differ in length`);
        }
        this.loaded.set(family, chains);
      }
      return [];
    } catch (error) {
      return [error instanceof Error ? error.message : String(error)];
    }
  }

  variants(family: WirePatternFamily): readonly WirePatternAsset[] {
    const variants = this.loaded.get(family);
    if (variants === undefined) throw new Error(`wire pattern is not loaded: ${family}`);
    return variants;
  }
}

function stableHash(value: string): number {
  let hash = 0x811c9dc5;
  for (let index = 0; index < value.length; index += 1) {
    hash ^= value.charCodeAt(index);
    hash = Math.imul(hash, 0x01000193);
  }
  // The last characters are the piece number, and FNV leaves them in the low bits.
  hash ^= hash >>> 15;
  return Math.imul(hash, 0x2c1b3c6d) >>> 0;
}

export function planWirePatternPieces(
  curveLength: number,
  patternLength: number,
  patternCount: number,
  partKey: string
): WirePatternPiece[] {
  const pieces: WirePatternPiece[] = [];
  for (let index = 0; index === 0 || index * patternLength < curveLength - 1e-9; index += 1) {
    const hash = stableHash(`${partKey}:${index}`) >>> 8;
    pieces.push({
      start: index * patternLength,
      pattern: (hash >>> 1) % patternCount,
      mirrored: (hash & 1) !== 0
    });
  }
  return pieces;
}

const EDGE_BODY = 0;
const HELIX = 2;
const HANGER = 6;

// Ready-made spiral rings, stretched along the messenger by hand.
const RING_EVERY_M = 0.46;
const RING_POINTS = 12;

/** Rings from under the cable to over the messenger, a turn at a time. */
function hangRings(partKey: string, core: THREE.Vector3[], distances: number[], total: number, radius: number): THREE.Vector3[] {
  const out: THREE.Vector3[] = [];
  const tangent = new THREE.Vector3();
  const lateral = new THREE.Vector3(1, 0, 0);
  const up = new THREE.Vector3();
  const way = (stableHash(partKey) & 1) === 0 ? 1 : -1;
  let segment = 1;
  let start = 0;
  for (let turn = 0; start < total - 1e-6; turn += 1) {
    const roll = stableHash(`${partKey}:ring:${turn}`);
    const usual = RING_EVERY_M * (0.86 + 0.28 * ((roll >>> 8) & 255) / 255);
    const last = total - start < 1.5 * usual;
    const every = last ? total - start : usual;
    const tall = 1.25 + 0.45 * ((roll >>> 16) & 255) / 255;
    for (let step = 0; step < RING_POINTS + (last ? 1 : 0); step += 1) {
      const part = step / RING_POINTS;
      const at = Math.min(total, start + part * every);
      while (segment + 1 < core.length && distances[segment] < at) segment += 1;
      tangent.subVectors(core[segment], core[segment - 1]);
      const length = tangent.length();
      const point = core[segment - 1].clone()
        .addScaledVector(tangent, length > 0 ? (at - distances[segment - 1]) / length : 0);
      tangent.normalize();
      up.set(-tangent.y, tangent.x, 0);
      if (up.lengthSq() > 1e-12) lateral.copy(up).normalize();
      up.crossVectors(tangent, lateral).normalize();
      const angle = 2 * Math.PI * part;
      const high = -Math.cos(angle);
      out.push(point
        .addScaledVector(lateral, way * Math.sin(angle) * radius * 0.8)
        .addScaledVector(up, high * radius * (high > 0 ? tall : 1)));
    }
    start += every;
  }
  return out;
}

export function wirePatternFamily(part: VisualPartInfo): WirePatternFamily | null {
  if (part.supplementalKind === HELIX) return "helix";
  // A wire that carries its own weight is pulled smooth.
  return part.kind === EDGE_BODY && part.tiedToMessenger ? "cable" : null;
}

// Kept where fittings hold the wire, so it reaches them exactly.
const HELD_LENGTH_M = 0.6;

function simplify(points: THREE.Vector3[], tolerance: number): THREE.Vector3[] {
  const keep = new Uint8Array(points.length);
  keep[0] = keep[points.length - 1] = 1;
  const spans: Array<[number, number]> = [[0, points.length - 1]];
  const line = new THREE.Line3();
  const nearest = new THREE.Vector3();
  for (let span = spans.pop(); span !== undefined; span = spans.pop()) {
    const [first, last] = span;
    line.set(points[first], points[last]);
    let far = -1;
    let reach = tolerance;
    for (let index = first + 1; index < last; index += 1) {
      const distance = line.closestPointToPoint(points[index], true, nearest).distanceTo(points[index]);
      if (distance > reach) {
        far = index;
        reach = distance;
      }
    }
    if (far < 0) continue;
    keep[far] = 1;
    spans.push([first, far], [far, last]);
  }
  return points.filter((_, index) => keep[index] === 1);
}

/**
 * Lays the hand-drawn irregularity over the core's curve, bending only where
 * the drawing does. A farther view passes a larger `toleranceM` and gets fewer
 * points of the same wire.
 */
export function materializeWirePattern(
  part: VisualPartInfo,
  coreSamples: Float64Array,
  catalog: WirePatternCatalog = wirePatternAssetCache,
  toleranceM = 0
): Float64Array {
  const family = wirePatternFamily(part);
  const inRings = part.supplementalKind === HANGER;
  if (family === null && !inRings) return coreSamples;
  const core: THREE.Vector3[] = [];
  const distances: number[] = [];
  let total = 0;
  for (let index = 0; index + 2 < coreSamples.length; index += 3) {
    const point = new THREE.Vector3().fromArray(coreSamples, index);
    if (core.length > 0) total += point.distanceTo(core[core.length - 1]);
    core.push(point);
    distances.push(total);
  }
  if (core.length < 2 || !(total > 0)) throw new Error("wire curve requires two distinct Core samples");
  if (family === null) {
    const rings = hangRings(part.partKey, core, distances, total, part.resolvedHelixRadius);
    return new Float64Array((toleranceM > 0 ? simplify(rings, toleranceM) : rings).flatMap((point) => point.toArray()));
  }

  const patterns = catalog.variants(family);
  const pieces = planWirePatternPieces(total, patterns[0].length, patterns.length, part.partKey);
  const stations = [0, total];
  for (const piece of pieces) {
    for (const point of patterns[piece.pattern].points) {
      if (piece.start + point.x < total) stations.push(piece.start + point.x);
    }
  }
  stations.sort((a, b) => a - b);

  const out: THREE.Vector3[] = [];
  const tangent = new THREE.Vector3();
  const lateral = new THREE.Vector3(1, 0, 0);
  const up = new THREE.Vector3();
  let segment = 1;
  let pieceIndex = 0;
  let link = 1;
  let previous = -1;
  for (const station of stations) {
    if (station - previous < 1e-9) continue;
    previous = station;
    while (segment + 1 < core.length && distances[segment] < station) segment += 1;
    while (pieceIndex + 1 < pieces.length && pieces[pieceIndex + 1].start <= station) {
      pieceIndex += 1;
      link = 1;
    }
    const piece = pieces[pieceIndex];
    const { points } = patterns[piece.pattern];
    const along = station - piece.start;
    while (link + 1 < points.length && points[link].x < along) link += 1;
    const from = points[link - 1];
    const to = points[link];
    const u = THREE.MathUtils.clamp((along - from.x) / (to.x - from.x), 0, 1);
    const held = THREE.MathUtils.smoothstep(Math.min(station, total - station), 0, HELD_LENGTH_M);

    tangent.subVectors(core[segment], core[segment - 1]);
    const length = tangent.length();
    const point = core[segment - 1].clone()
      .addScaledVector(tangent, length > 0 ? (station - distances[segment - 1]) / length : 0);
    tangent.normalize();
    // A wire that runs straight up keeps the side it had.
    up.set(-tangent.y, tangent.x, 0);
    if (up.lengthSq() > 1e-12) lateral.copy(up).normalize();
    up.crossVectors(tangent, lateral).normalize();
    out.push(point
      .addScaledVector(lateral, THREE.MathUtils.lerp(from.y, to.y, u) * held * (piece.mirrored ? -1 : 1))
      .addScaledVector(up, THREE.MathUtils.lerp(from.z, to.z, u) * held));
  }
  const drawn = toleranceM > 0 ? simplify(out, toleranceM) : out;
  return new Float64Array(drawn.flatMap((point) => point.toArray()));
}

export const wirePatternAssetCache = new WirePatternAssetCache();
