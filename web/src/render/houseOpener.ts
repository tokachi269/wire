import type { HousePart } from "../houses";

export interface Opening {
  id: number;
  packed: Blob;
  part: HousePart;
}

export type Opened = { id: number; file: ArrayBuffer } | { id: number; failed: string };

let worker: Worker | null = null;
let asked = 0;
const waiting = new Map<number, { resolve: (file: ArrayBuffer) => void; reject: (error: Error) => void }>();

/** What openHouseFile does, out of the way of the frames: houses come in while the camera moves. */
export function openAside(packed: Blob, part: HousePart): Promise<ArrayBuffer> {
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
  const opening: Opening = { id: asked++, packed, part };
  const file = new Promise<ArrayBuffer>((resolve, reject) => waiting.set(opening.id, { resolve, reject }));
  worker.postMessage(opening);
  return file;
}
