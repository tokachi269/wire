import type { Opened, Opening } from "./houseOpener";
import { openHouseFile } from "./housePack";

const answer = (opened: Opened, moved: Transferable[] = []) => self.postMessage(opened, { transfer: moved });

self.onmessage = ({ data: { id, packed, part } }: MessageEvent<Opening>) => {
  openHouseFile(packed, part).then((file) => answer({ id, file }, [file]), (error) => answer({ id, failed: String(error) }));
};
