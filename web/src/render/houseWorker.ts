import { buffersOf, joinHouses } from "./houseMesh";
import type { Opened, Opening } from "./houseOpener";
import { AT_ONCE, ArrivingBundle, openHouseFile, unpackHouse } from "./housePack";
import { buildPlant } from "./plantBuild";

type One = Exclude<Opening, { town: string }>;

async function done(work: One): Promise<[Opened, Transferable[]]> {
  const { id } = work;
  try {
    if ("plant" in work) {
      const file = buildPlant(work.plant, work.outlined);
      return [{ id, file }, Object.values(file.arrays).map(({ buffer }) => buffer)];
    }
    if ("houses" in work) {
      const file = joinHouses(work.houses, work.ring);
      return [{ id, file }, buffersOf(file)];
    }
    const file = await openHouseFile(work.packed, work.part);
    return [{ id, file }, [file]];
  } catch (error) {
    return [{ id, failed: String(error) }, []];
  }
}

async function readTown({ id, town, part }: Extract<Opening, { town: string }>): Promise<void> {
  let some: Array<[string, ArrayBuffer]> = [];
  const tell = (opened: Opened, moved: Transferable[] = []) => self.postMessage([opened], { transfer: moved });
  try {
    const response = await fetch(town);
    if (!response.ok || response.body === null) throw new Error(`the whole town: ${response.status}`);
    const bundle = new ArrivingBundle(response.body.pipeThrough(new DecompressionStream("gzip")));
    const names = await bundle.names();
    for (const [index, name] of names.entries()) {
      const packed = await bundle.file(name);
      some.push([name, part === "sparse" ? new Uint8Array(packed).buffer : unpackHouse(packed).buffer]);
      if (some.length < AT_ONCE && index < names.length - 1) continue;
      tell({ id, some }, some.map(([, file]) => file));
      some = [];
    }
    tell({ id, some });
  } catch (error) {
    tell({ id, failed: String(error) });
  }
}

self.onmessage = async ({ data }: MessageEvent<Opening[]>) => {
  const ones = data.filter((work): work is One => {
    if (!("town" in work)) return true;
    void readTown(work);
    return false;
  });
  if (ones.length === 0) return;
  const all = await Promise.all(ones.map(done));
  self.postMessage(all.map(([opened]) => opened), { transfer: all.flatMap(([, moved]) => moved) });
};
