import type { HousePart } from "../houses";
import type { BuiltPlant } from "./plantBuild";

type Work = { packed: Blob; part: HousePart } | { mixed: Uint8Array<ArrayBuffer> } | { plant: ArrayBuffer; outlined: boolean };
export type Opening = Work & { id: number };
export type Opened = { id: number; file: ArrayBuffer | BuiltPlant } | { id: number; failed: string };

// While a page opens, Firefox lets every message of a worker wait behind all else, so a town takes few of them.
// All of it in one would have to be drawn in one go.
const AT_ONCE = 24;

// Plants come by the hundred, and houses do not stand in line behind them.
const lines: { houses?: Line; plants?: Line } = {};

/** What openHouseFile does, out of the way of the frames: houses come in while the camera moves. */
export const openAside = (packed: Blob, part: HousePart) => aside("houses", { packed, part }) as Promise<ArrayBuffer>;

/** What unpackHouse does. */
export const unpackAside = (mixed: Uint8Array) => aside("houses", { mixed: new Uint8Array(mixed) }) as Promise<ArrayBuffer>;

export const buildPlantAside = (plant: ArrayBuffer, outlined: boolean) => aside("plants", { plant, outlined }) as Promise<BuiltPlant>;

const aside = (kind: keyof typeof lines, work: Work) => (lines[kind] ??= new Line()).ask(work);

class Line {
  private readonly worker = new Worker(new URL("./houseWorker.ts", import.meta.url), { type: "module" });
  private readonly waiting = new Map<number, { resolve: (file: ArrayBuffer | BuiltPlant) => void; reject: (error: Error) => void }>();
  private asked = 0;
  private unsent: Opening[] = [];

  constructor() {
    this.worker.onmessage = ({ data }: MessageEvent<Opened[]>) => {
      for (const opened of data) {
        const asker = this.waiting.get(opened.id);
        this.waiting.delete(opened.id);
        if ("file" in opened) asker?.resolve(opened.file);
        else asker?.reject(new Error(opened.failed));
      }
    };
    this.worker.onerror = ({ message }) => {
      for (const { reject } of this.waiting.values()) reject(new Error(message));
      this.waiting.clear();
    };
  }

  ask(work: Work): Promise<ArrayBuffer | BuiltPlant> {
    const opening: Opening = { id: this.asked++, ...work };
    if (this.unsent.push(opening) === 1) setTimeout(() => this.send());
    return new Promise((resolve, reject) => this.waiting.set(opening.id, { resolve, reject }));
  }

  private send(): void {
    const all = this.unsent;
    this.unsent = [];
    for (let at = 0; at < all.length; at += AT_ONCE) {
      const some = all.slice(at, at + AT_ONCE);
      this.worker.postMessage(some, some.flatMap((work) => "mixed" in work ? [work.mixed.buffer] : []));
    }
  }
}
