import fs from "node:fs";
import { gunzipSync } from "node:zlib";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import { WireBridge } from "../src/bridge/wire";

// Worlds saved by an earlier build that no longer opened, as reading one drew it
// again under the rules for new lines: a route merging into a line that passes
// the same pole, and routes drawn between poles that others already join.
const WORLDS = [
  { name: "joined-world", poles: 26 },
  { name: "crossing-world", poles: 6 }
];

describe("saved worlds", () => {
  it.each(WORLDS)("opens $name and keeps it as saved", async ({ name, poles }) => {
    const file = fileURLToPath(new URL(`./fixtures/${name}.core.bin.gz`, import.meta.url));
    const bytes = new Uint8Array(gunzipSync(fs.readFileSync(file)));
    const bridge = await WireBridge.create();
    const loaded = bridge.loadStateBytes(bytes);
    expect(loaded.ok, loaded.error).toBe(true);
    expect(bridge.scene().poles.length).toBe(poles);
    const saved = new Uint8Array(bridge.saveStateBytes());
    bridge.dispose();
    const reopened = await WireBridge.create();
    const again = reopened.loadStateBytes(saved);
    expect(again.ok, again.error).toBe(true);
    expect(new Uint8Array(reopened.saveStateBytes())).toEqual(saved);
    reopened.dispose();
  }, 120000);
});
