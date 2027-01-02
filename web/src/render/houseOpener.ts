import type { HousePart, LotRing } from "../houses";
import type { JoinedHouses } from "./houseMesh";
import { AT_ONCE } from "./housePack";
import type { BuiltPlant } from "./plantBuild";

type Work = { packed: Blob; part: HousePart } | { houses: ReadonlyArray<{ data: ArrayBuffer; groundM: number }>; ring: LotRing | null } | { plant: ArrayBuffer; outlined: boolean }
  | { town: string; part: HousePart };
type Answer = ArrayBuffer | BuiltPlant | JoinedHouses;
export type Opening = Work & { id: number };
export type Opened = { id: number; file: Answer } | { id: number; failed: string }
  /** Of a whole town, and after the last of them one without any. */
  | { id: number; some: ReadonlyArray<[name: string, file: ArrayBuffer]> };

// Plants come by the hundred, and houses do not stand in line behind them.
const lines: { houses?: Line; plants?: Line } = {};

/** What openHouseFile does, out of the way of the frames: houses come in while the camera moves. */
export const openAside = (packed: Blob, part: HousePart) => aside("houses", { packed, part }) as Promise<ArrayBuffer>;

export const buildPlantAside = (plant: ArrayBuffer, outlined: boolean) => aside("plants", { plant, outlined }) as Promise<BuiltPlant>;

/** What joinHouses does. */
export const joinAside = (houses: ReadonlyArray<{ data: ArrayBuffer; groundM: number }>, ring: LotRing | null) =>
  aside("houses", { houses, ring }) as Promise<JoinedHouses>;

const aside = (kind: keyof typeof lines, work: Work) => lineOf(kind).ask(work);
const lineOf = (kind: keyof typeof lines) => lines[kind] ??= new Line();

/** Every file of one part of the town, read and opened out of the way of what else a page does as it opens. */
export class TownFiles {
  private readonly here = new Map<string, ArrayBuffer>();
  private readonly asked = new Map<string, { resolve: (file: ArrayBuffer) => void; reject: (error: Error) => void }>();
  private readonly given = new Set<string>();
  private ended: Error | null = null;

  constructor(address: string, part: HousePart) {
    lineOf("houses").askMany({ town: new URL(address, location.href).href, part }, (some) => {
      for (const [name, file] of some) {
        const asker = this.asked.get(name);
        this.asked.delete(name);
        if (asker === undefined) this.here.set(name, file);
        else {
          this.given.add(name);
          asker.resolve(file);
        }
      }
    }).catch((error: Error) => error).then((error) => {
      this.ended = error ?? new Error("the town has no more");
      for (const { reject } of this.asked.values()) reject(this.ended);
      this.asked.clear();
    });
  }

  /** Each is given away once, or a town would stay here beside what is made of it. */
  async file(name: string): Promise<ArrayBuffer> {
    const file = this.here.get(name);
    this.here.delete(name);
    if (file !== undefined) {
      this.given.add(name);
      return file;
    }
    if (this.ended !== null) throw this.ended;
    return new Promise((resolve, reject) => this.asked.set(name, { resolve, reject }));
  }

  /** Whether it is still to be had from here. */
  has(name: string): boolean {
    return this.here.has(name) || (this.ended === null && !this.asked.has(name) && !this.given.has(name));
  }
}

class Line {
  private readonly worker = new Worker(new URL("./houseWorker.ts", import.meta.url), { type: "module" });
  private readonly waiting = new Map<number, { resolve: (file: Answer) => void; reject: (error: Error) => void }>();
  private readonly many = new Map<number, (some: ReadonlyArray<[string, ArrayBuffer]>) => void>();
  private asked = 0;
  private unsent: Opening[] = [];

  constructor() {
    this.worker.onmessage = ({ data }: MessageEvent<Opened[]>) => {
      for (const opened of data) {
        if ("some" in opened && opened.some.length > 0) {
          this.many.get(opened.id)?.(opened.some);
          continue;
        }
        this.many.delete(opened.id);
        const asker = this.waiting.get(opened.id);
        this.waiting.delete(opened.id);
        if ("file" in opened) asker?.resolve(opened.file);
        else if ("some" in opened) asker?.resolve(new ArrayBuffer(0));
        else asker?.reject(new Error(opened.failed));
      }
    };
    this.worker.onerror = ({ message }) => {
      for (const { reject } of this.waiting.values()) reject(new Error(message));
      this.waiting.clear();
    };
  }

  ask(work: Work): Promise<Answer> {
    const opening: Opening = { id: this.asked++, ...work };
    if (this.unsent.push(opening) === 1) setTimeout(() => this.send());
    return new Promise((resolve, reject) => this.waiting.set(opening.id, { resolve, reject }));
  }

  /** Resolves with nothing after the last of them. */
  askMany(work: Work, hear: (some: ReadonlyArray<[string, ArrayBuffer]>) => void): Promise<null> {
    this.many.set(this.asked, hear);
    return this.ask(work).then(() => null);
  }

  private send(): void {
    const all = this.unsent;
    this.unsent = [];
    for (let at = 0; at < all.length; at += AT_ONCE) {
      const some = all.slice(at, at + AT_ONCE);
      this.worker.postMessage(some, { transfer: some.flatMap((work) => "houses" in work ? work.houses.map(({ data }) => data) : []) });
    }
  }
}
