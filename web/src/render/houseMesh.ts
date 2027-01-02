import type { LotRing } from "../houses";
import { mapFooting, type FootingMap } from "./footing";
import { houseKind, OWN_TONES } from "./houseSurface";

/** A plant: its kind and the number of its shape, place, size, turn, and how far it leans before that. */
export type HouseProp = [name: string, x: number, y: number, z: number, size: number, turn: number, lean: number];

export interface HouseFaces {
  positions: Float32Array;
  normals: Int8Array;
  /** Colour as on a screen, and how dirty the thing is. */
  paint: Uint8Array;
  /** Kind of surface, centimetres that water ran down to here, height in 2 cm, and size of the whole thing. */
  made: Uint8Array;
  /** Place on the pattern in millimetres, or UNLAID, then the centimetres above the lower edge of
   * a sheet, where it rusts; 255 for what does not. */
  laid: Int16Array;
  indices: Uint32Array;
}

export interface HouseFile {
  origin: [number, number];
  groups: Record<string, HouseFaces>;
  props: HouseProp[];
  /** The file of every plant by its name. */
  plants: Record<string, string>;
}

interface Head {
  origin: [number, number];
  scale: number;
  kinds: string[];
  props?: HouseProp[];
  plants?: Record<string, string>;
  groups: Record<string, [vertices: number, indices: number]>;
}

/** Reads a file of tools/houses/mesh.py, set down at the height of its ground. */
export function readHouseFile(data: ArrayBuffer, groundM: number): HouseFile {
  const headLength = new DataView(data).getUint32(0, true);
  const head = JSON.parse(new TextDecoder().decode(new Uint8Array(data, 4, headLength))) as Head;
  const kinds = head.kinds.map(houseKind);
  let at = 4 + headLength;
  const take = (bytes: number) => (at += bytes) - bytes;
  const groups: Record<string, HouseFaces> = {};
  for (const [name, [count, indexCount]] of Object.entries(head.groups)) {
    const points = new Int16Array(data, take(count * 8), count * 4);
    const normals = new Int8Array(data, take(count * 4), count * 4);
    const paint = new Uint8Array(data, take(count * 4), count * 4);
    const surfaces = new Uint8Array(data, take(count * 4), count * 4);
    const places = new Int16Array(data, take(count * 4), count * 2);
    const indices = new Uint32Array(data, take(indexCount * 4), indexCount);
    const positions = new Float32Array(count * 3);
    const made = new Uint8Array(count * 4);
    const laid = new Int16Array(count * 4);
    for (let index = 0; index < count; index += 1) {
      const z = points[index * 4 + 2] * head.scale;
      positions[index * 3] = head.origin[0] + points[index * 4] * head.scale;
      positions[index * 3 + 1] = head.origin[1] + points[index * 4 + 1] * head.scale;
      positions[index * 3 + 2] = groundM + z;
      const kind = kinds[surfaces[index * 4]];
      // For the time before the surfaces are drawn, which know it themselves.
      if (OWN_TONES[kind]) paint.set(OWN_TONES[kind], index * 4);
      made[index * 4] = kind;
      made[index * 4 + 1] = surfaces[index * 4 + 1];
      made[index * 4 + 2] = Math.min(255, Math.max(0, z * 50));
      made[index * 4 + 3] = surfaces[index * 4 + 3];
      laid[index * 4] = places[index * 2];
      laid[index * 4 + 1] = places[index * 2 + 1];
      laid[index * 4 + 2] = surfaces[index * 4 + 2];
    }
    groups[name] = { positions, normals, paint, made, laid, indices };
  }
  const props = (head.props ?? []).map(([name, x, y, z, size, turn, lean]): HouseProp => [name, x, y, z + groundM, size, turn, lean]);
  return { origin: head.origin, groups, props, plants: head.plants ?? {} };
}

export function joinFaces(parts: HouseFaces[]): HouseFaces {
  const count = parts.reduce((sum, part) => sum + part.positions.length / 3, 0);
  const joined: HouseFaces = {
    positions: new Float32Array(count * 3),
    normals: new Int8Array(count * 4),
    paint: new Uint8Array(count * 4),
    made: new Uint8Array(count * 4),
    laid: new Int16Array(count * 4),
    indices: new Uint32Array(parts.reduce((sum, part) => sum + part.indices.length, 0))
  };
  let first = 0;
  let written = 0;
  for (const part of parts) {
    joined.positions.set(part.positions, first * 3);
    joined.normals.set(part.normals, first * 4);
    joined.paint.set(part.paint, first * 4);
    joined.made.set(part.made, first * 4);
    joined.laid.set(part.laid, first * 4);
    for (const index of part.indices) joined.indices[written++] = index + first;
    first += part.positions.length / 3;
  }
  return joined;
}

/** What of some lots is drawn in one go. */
export interface JoinedFaces {
  faces: HouseFaces;
  /** How many of the indices are those of each lot. */
  counts: number[];
  around: { center: [number, number, number]; radius: number };
}

export interface JoinedHouses {
  files: Array<Omit<HouseFile, "groups">>;
  groups: Record<string, JoinedFaces>;
  footing: FootingMap | null;
}

/** With a `ring` it also maps where one can walk on the lot, which then is the only one. */
export function joinHouses(houses: ReadonlyArray<{ data: ArrayBuffer; groundM: number }>, ring: LotRing | null): JoinedHouses {
  const files = houses.map(({ data, groundM }) => readHouseFile(data, groundM));
  const groups: JoinedHouses["groups"] = {};
  for (const name of ["big", "narrow", "clear"]) {
    const parts = files.map((file) => file.groups[name]);
    const faces = parts.length === 1 ? parts[0] : joinFaces(parts);
    // Cut out of the file, which has to be let go.
    const indices = faces.indices.buffer === houses[0]?.data ? faces.indices.slice() : faces.indices;
    groups[name] = { faces: { ...faces, indices }, counts: parts.map((part) => part.indices.length), around: aroundOf(faces.positions) };
  }
  return {
    files: files.map(({ origin, props, plants }) => ({ origin, props, plants })),
    groups,
    footing: ring === null ? null : mapFooting(ring, houses[0].groundM, Object.values(files[0].groups))
  };
}

export const buffersOf = ({ groups, footing }: JoinedHouses): Transferable[] => [...new Set([
  ...Object.values(groups).flatMap(({ faces }) => Object.values(faces as unknown as Record<string, Float32Array>).map(({ buffer }) => buffer as ArrayBuffer)),
  ...(footing === null ? [] : [footing.awayM.buffer as ArrayBuffer])
])];

/** Three.js takes many times as long. */
export function aroundOf(positions: Float32Array): JoinedFaces["around"] {
  const low = [Infinity, Infinity, Infinity];
  const high = [-Infinity, -Infinity, -Infinity];
  for (let at = 0; at < positions.length; at += 3) {
    for (let axis = 0; axis < 3; axis += 1) {
      const value = positions[at + axis];
      if (value < low[axis]) low[axis] = value;
      if (value > high[axis]) high[axis] = value;
    }
  }
  const middle = (axis: number) => (low[axis] + high[axis]) / 2;
  return {
    center: [middle(0), middle(1), middle(2)],
    radius: positions.length === 0 ? 0 : Math.hypot(high[0] - low[0], high[1] - low[1], high[2] - low[2]) / 2
  };
}
