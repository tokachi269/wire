import { houseKind } from "./houseSurface";

/** A plant or pot of the garden: its kind, place, size and turn. */
export type HouseProp = [kind: string, x: number, y: number, z: number, size: number, turn: number];

export interface HouseFaces {
  positions: Float32Array;
  normals: Int8Array;
  /** Colour as on a screen, and how dirty the thing is. */
  paint: Uint8Array;
  /** Kind of surface, centimetres that water ran down to here, and height in 2 cm. */
  made: Uint8Array;
  indices: Uint32Array;
}

export interface HouseFile {
  origin: [number, number];
  groups: Record<string, HouseFaces>;
  props: HouseProp[];
}

interface Head {
  origin: [number, number];
  scale: number;
  kinds: string[];
  props?: HouseProp[];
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
    const indices = new Uint32Array(data, take(indexCount * 4), indexCount);
    const positions = new Float32Array(count * 3);
    const made = new Uint8Array(count * 4);
    for (let index = 0; index < count; index += 1) {
      const z = points[index * 4 + 2] * head.scale;
      positions[index * 3] = head.origin[0] + points[index * 4] * head.scale;
      positions[index * 3 + 1] = head.origin[1] + points[index * 4 + 1] * head.scale;
      positions[index * 3 + 2] = groundM + z;
      made[index * 4] = kinds[surfaces[index * 4]];
      made[index * 4 + 1] = surfaces[index * 4 + 1];
      made[index * 4 + 2] = Math.min(255, Math.max(0, z * 50));
    }
    groups[name] = { positions, normals, paint, made, indices };
  }
  const props = (head.props ?? []).map(([kind, x, y, z, size, turn]): HouseProp => [kind, x, y, z + groundM, size, turn]);
  return { origin: head.origin, groups, props };
}

export function joinFaces(parts: HouseFaces[]): HouseFaces {
  const count = parts.reduce((sum, part) => sum + part.positions.length / 3, 0);
  const joined: HouseFaces = {
    positions: new Float32Array(count * 3),
    normals: new Int8Array(count * 4),
    paint: new Uint8Array(count * 4),
    made: new Uint8Array(count * 4),
    indices: new Uint32Array(parts.reduce((sum, part) => sum + part.indices.length, 0))
  };
  let first = 0;
  let written = 0;
  for (const part of parts) {
    joined.positions.set(part.positions, first * 3);
    joined.normals.set(part.normals, first * 4);
    joined.paint.set(part.paint, first * 4);
    joined.made.set(part.made, first * 4);
    for (const index of part.indices) joined.indices[written++] = index + first;
    first += part.positions.length / 3;
  }
  return joined;
}
