import { spawn } from "node:child_process";
import { readFileSync, writeFileSync } from "node:fs";
import path from "node:path";
import { createInterface } from "node:readline";
import { fileURLToPath } from "node:url";
import { get } from "svelte/store";
import { expect, it, vi } from "vitest";
import { ViewerActions } from "../src/actions/viewer";
import { WireBridge } from "../src/bridge/wire";
import { markOf, type HouseAnswer, type SavedLots } from "../src/houses";
import { DRIVEWAY } from "../src/road_templates";
import { ViewerStore } from "../src/store/viewer";

const root = fileURLToPath(new URL("../..", import.meta.url));
const FILE = path.join(root, "web/src/assets/town_lots.json");

async function build(body: string): Promise<Omit<SavedLots, "roads">> {
  const maker = spawn(process.env.PYTHON ?? "python", [path.join(root, "tools/houses/serve.py"), "--out", path.join(root, "out/houses")]);
  maker.stdin.write(`${body}\n`);
  try {
    for await (const line of createInterface({ input: maker.stdout })) {
      const answer = JSON.parse(line) as HouseAnswer;
      if ("failed" in answer || "missing" in answer) throw new Error(line);
      if ("done" in answer) return { sites: answer.lots.map(({ lot, ring }) => ({ lot, ring })), openings: answer.openings };
    }
    throw new Error("the house generator stopped");
  } finally {
    maker.kill();
  }
}

// The dev server says 404 where no one builds houses, GitHub Pages 405.
it.each([404, 405, 501])("has the lots of the sample town as its streets are now (%i)", { timeout: 600_000 }, async (status) => {
  let asked = "";
  vi.stubGlobal("fetch", async (address: string, init: { body: string }) => {
    if (!address.endsWith("/seen")) asked = init.body;
    return new Response(null, { status });
  });
  const store = new ViewerStore();
  const bridge = await WireBridge.create();
  const actions = new ViewerActions(bridge, store);
  actions.initialize();
  const never = new Promise<void>(() => undefined);
  void actions.open("town", never);
  await vi.waitFor(() => expect(asked).not.toBe(""), 30_000);
  // Numbers written out again would not read the same.
  const roads = asked.slice('{"roads":'.length, asked.indexOf(',"seed":'));

  const lowered = (openings: SavedLots["openings"]): string => {
    expect(bridge.setHouseOpenings(openings, DRIVEWAY)).toMatchObject({ ok: true });
    return markOf(bridge.blockLines());
  };
  if (process.env.SAVE_LOTS !== undefined) {
    const built = await build(asked);
    writeFileSync(FILE, JSON.stringify({ roads: [markOf(roads), lowered(built.openings)], ...built }));
    return;
  }
  const saved = JSON.parse(readFileSync(FILE, "utf8")) as SavedLots;
  expect(saved.roads[0]).toBe(markOf(roads));
  await vi.waitFor(() => expect(get(store.value).houses.working).toBeNull(), 30_000);
  const { lots, error } = get(store.value).houses;
  expect(error).toBe("");
  expect(lots.length).toBeGreaterThan(200);
  expect(lots.every(({ mesh }) => mesh === null)).toBe(true);
  expect(saved.roads[1]).toBe(lowered(saved.openings));
});
