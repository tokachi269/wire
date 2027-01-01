import type { Opened, Opening } from "./houseOpener";
import { openHouseFile } from "./housePack";
import { buildPlant } from "./plantBuild";

const answer = (opened: Opened, moved: Transferable[] = []) => self.postMessage(opened, { transfer: moved });

self.onmessage = async ({ data: work }: MessageEvent<Opening>) => {
  const { id } = work;
  try {
    if ("plant" in work) {
      const file = buildPlant(work.plant, work.outlined);
      answer({ id, file }, Object.values(file.arrays).map(({ buffer }) => buffer));
    } else {
      const file = await openHouseFile(work.packed, work.part);
      answer({ id, file }, [file]);
    }
  } catch (error) {
    answer({ id, failed: String(error) });
  }
};
