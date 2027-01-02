import type { Opened, Opening } from "./houseOpener";
import { openHouseFile, unpackHouse } from "./housePack";
import { buildPlant } from "./plantBuild";

async function done(work: Opening): Promise<[Opened, Transferable[]]> {
  const { id } = work;
  try {
    if ("plant" in work) {
      const file = buildPlant(work.plant, work.outlined);
      return [{ id, file }, Object.values(file.arrays).map(({ buffer }) => buffer)];
    }
    const file = "mixed" in work ? unpackHouse(work.mixed).buffer : await openHouseFile(work.packed, work.part);
    return [{ id, file }, [file]];
  } catch (error) {
    return [{ id, failed: String(error) }, []];
  }
}

self.onmessage = async ({ data }: MessageEvent<Opening[]>) => {
  const all = await Promise.all(data.map(done));
  self.postMessage(all.map(([opened]) => opened), { transfer: all.flatMap(([, moved]) => moved) });
};
