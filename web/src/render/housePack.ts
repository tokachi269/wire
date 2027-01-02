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

const opened = (packed: Blob) => new Response(packed.stream().pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();

export async function openHouseFile(packed: Blob, part: HousePart): Promise<ArrayBuffer> {
  const data = await opened(packed);
  return part === "plant" ? data : unpackHouse(new Uint8Array(data)).buffer;
}

// While a page opens, Firefox lets every message of a worker wait behind all else, so a town takes few of them.
// All of it in one would have to be drawn in one go.
export const AT_ONCE = 24;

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

/** A bundle on its way: each file can be had as soon as it has come, without waiting for those behind it. */
export class ArrivingBundle {
  /** Settles when no more comes. */
  readonly ended: Promise<void>;
  private data = new Uint8Array(4);
  private here = 0;
  private start = 4;
  private places: Record<string, [from: number, to: number]> | null = null;
  private failed: unknown = null;
  private readonly waiting = new Set<() => boolean>();

  constructor(unpacked: ReadableStream<Uint8Array>) {
    this.ended = this.take(unpacked.getReader()).catch((error) => { this.failed = error; }).then(() => {
      this.failed ??= new Error("the bundle ends too early");
      this.hand();
    });
  }

  file(name: string): Promise<Uint8Array> {
    return new Promise((resolve, reject) => {
      const ready = () => {
        const place = this.places?.[name];
        if (place !== undefined && this.start + place[1] <= this.here) resolve(this.data.subarray(this.start + place[0], this.start + place[1]));
        else if (this.places !== null && place === undefined) reject(new Error(`nothing of ${name} from afar`));
        else if (this.failed !== null) reject(this.failed);
        else return false;
        return true;
      };
      if (!ready()) this.waiting.add(ready);
    });
  }

  /** In the order they come. */
  async names(): Promise<string[]> {
    await new Promise<void>((resolve, reject) => {
      const ready = () => {
        if (this.places !== null) resolve();
        else if (this.failed !== null) reject(this.failed);
        else return false;
        return true;
      };
      if (!ready()) this.waiting.add(ready);
    });
    return Object.entries(this.places!).sort(([, [a]], [, [b]]) => a - b).map(([name]) => name);
  }

  private hand(): void {
    for (const ready of this.waiting) if (ready()) this.waiting.delete(ready);
  }

  private async take(reader: ReadableStreamDefaultReader<Uint8Array>): Promise<void> {
    for (;;) {
      const { done, value } = await reader.read();
      if (done) return;
      let left = value;
      // The first number tells how long the list is, and the list how long all of it.
      while (left.length > 0) {
        const taken = left.subarray(0, this.data.length - this.here);
        if (taken.length === 0) throw new Error("more in the bundle than it says");
        this.data.set(taken, this.here);
        this.here += taken.length;
        left = left.subarray(taken.length);
        if (this.here === this.data.length) this.open();
      }
      this.hand();
    }
  }

  private open(): void {
    if (this.places !== null) return;
    const from = this.data;
    if (from.length === 4) {
      this.start = 4 + new DataView(from.buffer).getUint32(0, true);
      this.data = new Uint8Array(this.start);
    } else {
      this.places = JSON.parse(new TextDecoder().decode(from.subarray(4))) as Record<string, [number, number]>;
      this.data = new Uint8Array(this.start + Math.max(0, ...Object.values(this.places).map(([, to]) => to)));
    }
    this.data.set(from);
  }
}
