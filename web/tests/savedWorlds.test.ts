import fs from "node:fs";
import { gunzipSync } from "node:zlib";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import { WireBridge } from "../src/bridge/wire";

// A world drawn in the viewer, where a route merges into a line that passes
// through the same pole. Saved worlds like it could not be opened again.
const JOINED_WORLD = fileURLToPath(
  new URL("./fixtures/joined-world.core.bin.gz", import.meta.url)
);

describe("saved worlds", () => {
  it("opens a world where a route merges at a passing pole", async () => {
    const bytes = new Uint8Array(gunzipSync(fs.readFileSync(JOINED_WORLD)));
    const bridge = await WireBridge.create();
    const loaded = bridge.loadStateBytes(bytes);
    expect(loaded.ok, loaded.error).toBe(true);
    expect(bridge.scene().poles.length).toBe(26);
    const saved = new Uint8Array(bridge.saveStateBytes());
    bridge.dispose();
    const reopened = await WireBridge.create();
    const again = reopened.loadStateBytes(saved);
    expect(again.ok, again.error).toBe(true);
    expect(new Uint8Array(reopened.saveStateBytes())).toEqual(saved);
    reopened.dispose();
  }, 120000);
});
