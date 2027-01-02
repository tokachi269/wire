import { simplifiedEach, type Surface } from "./simplify";

export interface Simplifying { surfaces: Surface[]; offsM: readonly number[] }

self.onmessage = ({ data: { surfaces, offsM } }: MessageEvent<Simplifying>) => self.postMessage(simplifiedEach(surfaces, offsM));
