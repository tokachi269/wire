/** The files of tools/houses/mesh.py, laid out so that gzip leaves a quarter of what it would of them. */
import type { HousePart } from "../houses";

type Column = [at: number, count: number, step: number, bytes: 1 | 2 | 4];

/** Every number of a vertex by itself: from one vertex to the next it hardly changes. */
function columnsOf(data: Uint8Array): Column[] {
  const headLength = new DataView(data.buffer, data.byteOffset).getUint32(0, true);
  const { groups } = JSON.parse(new TextDecoder().decode(data.subarray(4, 4 + headLength))) as { groups: Record<string, [number, number]> };
  let at = 4 + headLength;
  const columns: Column[] = [];
  const take = (count: number, across: number, bytes: 1 | 2 | 4) => {
    for (let index = 0; index < across; index += 1) columns.push([at + index * bytes, count, across * bytes, bytes]);
    at += count * across * bytes;
  };
  for (const [vertices, indices] of Object.values(groups)) {
    take(vertices, 4, 2);
    for (let index = 0; index < 3; index += 1) take(vertices, 4, 1);
    take(vertices, 2, 2);
    take(indices, 1, 4);
  }
  if (at !== data.length) throw new Error("a house file of another make");
  return columns;
}

export function packHouse(data: Uint8Array): Uint8Array {
  const packed = data.slice();
  const columns = columnsOf(data);
  let to = columns.length === 0 ? data.length : columns[0][0];
  for (const [at, count, step, bytes] of columns) {
    const spare = 32 - 8 * bytes;
    let before = 0;
    for (let index = 0; index < count; index += 1) {
      let value = 0;
      for (let byte = 0; byte < bytes; byte += 1) value |= data[at + index * step + byte] << (8 * byte);
      const change = ((value - before) << spare) >> spare;
      before = value;
      const folded = (change << 1) ^ (change >> 31);
      for (let byte = 0; byte < bytes; byte += 1) packed[to + byte * count + index] = folded >>> (8 * byte);
    }
    to += count * bytes;
  }
  return packed;
}

export function unpackHouse(packed: Uint8Array): Uint8Array<ArrayBuffer> {
  const data = new Uint8Array(packed);
  const columns = columnsOf(packed);
  let from = columns.length === 0 ? data.length : columns[0][0];
  for (const [at, count, step, bytes] of columns) {
    let value = 0;
    for (let index = 0; index < count; index += 1) {
      let folded = 0;
      for (let byte = 0; byte < bytes; byte += 1) folded |= packed[from + byte * count + index] << (8 * byte);
      value = (value + ((folded >>> 1) ^ -(folded & 1))) | 0;
      for (let byte = 0; byte < bytes; byte += 1) data[at + index * step + byte] = value >>> (8 * byte);
    }
    from += count * bytes;
  }
  return data;
}

export const opened = (packed: Blob) => new Response(packed.stream().pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();

export async function openHouseFile(packed: Blob, part: HousePart): Promise<ArrayBuffer> {
  const data = await opened(packed);
  return part === "plant" ? data : unpackHouse(new Uint8Array(data)).buffer;
}

/** Files one after the other, with where each begins. */
export function bundled(files: ReadonlyMap<string, Uint8Array>): Uint8Array {
  let end = 0;
  const places = [...files].map(([name, { length }]) => [name, [end, (end += length)]]);
  const head = new TextEncoder().encode(JSON.stringify(Object.fromEntries(places)));
  const data = new Uint8Array(4 + head.length + end);
  new DataView(data.buffer).setUint32(0, head.length, true);
  data.set(head, 4);
  let at = 4 + head.length;
  for (const file of files.values()) {
    data.set(file, at);
    at += file.length;
  }
  return data;
}

export function openBundle(data: Uint8Array): (name: string) => Uint8Array {
  const start = 4 + new DataView(data.buffer, data.byteOffset).getUint32(0, true);
  const places = JSON.parse(new TextDecoder().decode(data.subarray(4, start))) as Record<string, [from: number, to: number]>;
  return (name) => {
    if (!(name in places)) throw new Error(`nothing of ${name} from afar`);
    const [from, to] = places[name];
    return data.subarray(start + from, start + to);
  };
}
