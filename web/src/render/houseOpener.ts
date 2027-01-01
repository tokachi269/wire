import type { HousePart } from "../houses";
import type { BuiltPlant } from "./plantBuild";

type Work = { packed: Blob; part: HousePart } | { plant: ArrayBuffer; outlined: boolean };
export type Opening = Work & { id: number };
export type Opened = { id: number; file: ArrayBuffer | BuiltPlant } | { id: number; failed: string };

let worker: Worker | null = null;
let asked = 0;
const waiting = new Map<number, { resolve: (file: ArrayBuffer | BuiltPlant) => void; reject: (error: Error) => void }>();

/** What openHouseFile does, out of the way of the frames: houses come in while the camera moves. */
export const openAside = (packed: Blob, part: HousePart) => aside({ packed, part }) as Promise<ArrayBuffer>;

export const buildPlantAside = (plant: ArrayBuffer, outlined: boolean) => aside({ plant, outlined }) as Promise<BuiltPlant>;

function aside(work: Work): Promise<ArrayBuffer | BuiltPlant> {
  if (worker === null) {
    worker = new Worker(new URL("./houseWorker.ts", import.meta.url), { type: "module" });
    worker.onmessage = ({ data }: MessageEvent<Opened>) => {
      const asker = waiting.get(data.id);
      waiting.delete(data.id);
      if ("file" in data) asker?.resolve(data.file);
      else asker?.reject(new Error(data.failed));
    };
    worker.onerror = ({ message }) => {
      for (const { reject } of waiting.values()) reject(new Error(message));
      waiting.clear();
    };
  }
  const opening: Opening = { id: asked++, ...work };
  const file = new Promise<ArrayBuffer | BuiltPlant>((resolve, reject) => waiting.set(opening.id, { resolve, reject }));
  worker.postMessage(opening);
  return file;
}
