import { spawn } from "node:child_process";
import { existsSync, mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import path from "node:path";
import { createInterface } from "node:readline";
import { fileURLToPath } from "node:url";
import { gzipSync } from "node:zlib";
import { get } from "svelte/store";
import { expect, it, vi } from "vitest";
import { ViewerActions } from "../src/actions/viewer";
import { WireBridge } from "../src/bridge/wire";
import { PUBLISHED_HOUSES, blockOf, farFrom, markOf, type HouseAnswer, type SavedLots } from "../src/houses";
import { keepingKerbs } from "../src/kerb_slopes";
import { FIRST_VIEW } from "../src/render/cameraRig";
import { readHouseFile } from "../src/render/houseMesh";
import { bundled, packHouse } from "../src/render/housePack";
import { sparsePlant } from "../src/render/plantBuild";
import { DRIVEWAY } from "../src/road_templates";
import { ViewerStore } from "../src/store/viewer";

const root = fileURLToPath(new URL("../..", import.meta.url));
const FILE = path.join(root, "web/src/assets/town_lots.json");
const BUILT = path.join(root, "out/houses");
const PUBLISHED = path.join(root, "web/public", PUBLISHED_HOUSES);

/** Null where the generator is not there. */
async function build(body: string): Promise<Omit<SavedLots, "roads"> | null> {
  const maker = spawn(process.env.PYTHON ?? "python", [path.join(root, "tools/houses/serve.py"), "--out", BUILT]);
  maker.stdin.write(`${body}\n`);
  try {
    for await (const line of createInterface({ input: maker.stdout })) {
      const answer = JSON.parse(line) as HouseAnswer;
      if ("missing" in answer) return null;
      if ("failed" in answer) throw new Error(line);
      if ("done" in answer) return { sites: answer.lots, openings: answer.openings };
    }
    throw new Error("the house generator stopped");
  } finally {
    maker.kill();
  }
}

function publish(saved: SavedLots): void {
  const plants = new Set<string>();
  const whole = { far: new Map<string, Uint8Array>(), rough: new Map<string, Uint8Array>() };
  let bytes = 0;
  const put = (name: string, data: Uint8Array) => {
    const packed = gzipSync(data, { level: 9 });
    bytes += packed.length;
    writeFileSync(path.join(PUBLISHED, name), packed);
  };
  // A block is drawn once all of it is there.
  const { eye, at } = FIRST_VIEW;
  const long = Math.hypot(at[0] - eye[0], at[1] - eye[1]);
  const far = farFrom({ at: [eye[0], eye[1]], toward: [(at[0] - eye[0]) / long, (at[1] - eye[1]) / long], wide: 0.7 });
  const away = new Map<string, number>();
  for (const { lot, ring } of saved.sites) {
    away.set(blockOf(lot), Math.min(away.get(blockOf(lot)) ?? Infinity, ...ring.map(far)));
  }
  const nearest = [...saved.sites].sort(({ lot: a }, { lot: b }) =>
    away.get(blockOf(a))! - away.get(blockOf(b))! || blockOf(a).localeCompare(blockOf(b)));
  const houses = new Set(saved.sites.map(({ mesh }) => mesh));
  const shapes = new Set(nearest.flatMap(({ mesh, service }) => [mesh, service?.stands?.mesh]).filter((mesh) => mesh != null));
  for (const mesh of shapes) {
    for (const part of ["mesh", "near", "mid", "far", "rough"] as const) {
      const file = path.join(BUILT, `${mesh}.${part}`);
      // A small pole is the same from any distance.
      if (!existsSync(file) && !houses.has(mesh)) continue;
      const data = new Uint8Array(readFileSync(file));
      for (const plant of Object.values(readHouseFile(data.buffer, 0).plants)) plants.add(plant);
      if (part === "far" || part === "rough") whole[part].set(mesh, packHouse(data));
      else put(`${mesh}.${part}`, packHouse(data));
    }
  }
  for (const [part, files] of Object.entries(whole)) put(`town.${part}`, bundled(files));
  const sparse = new Map<string, Uint8Array>();
  for (const plant of plants) {
    const data = new Uint8Array(readFileSync(path.join(BUILT, `${plant}.plant`)));
    put(`${plant}.plant`, data);
    sparse.set(plant, new Uint8Array(sparsePlant(data.buffer)));
  }
  put("town.sparse", bundled(sparse));
  writeFileSync(path.join(PUBLISHED, "town.json"), JSON.stringify(saved));
  console.info(`published ${shapes.size} houses and ${plants.size} plants, ${(bytes / 1e6).toFixed(0)} MB`);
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
    expect(bridge.setHouseOpenings(keepingKerbs(openings), DRIVEWAY)).toMatchObject({ ok: true });
    return markOf(bridge.blockLines());
  };
  if (process.env.SAVE_LOTS !== undefined) {
    const built = await build(asked);
    if (built === null) throw new Error("no house generator");
    const sites = built.sites.map(({ lot, ring }) => ({ lot, ring }));
    writeFileSync(FILE, JSON.stringify({ roads: [markOf(roads), lowered(built.openings)], sites, openings: built.openings }));
    return;
  }
  if (process.env.PUBLISH_HOUSES !== undefined) {
    // Nothing of an earlier build may stay.
    rmSync(PUBLISHED, { recursive: true, force: true });
    const built = await build(asked);
    if (built === null) return console.warn("no house generator: the published page will show plain houses");
    mkdirSync(PUBLISHED, { recursive: true });
    publish({ roads: [markOf(roads), lowered(built.openings)], ...built });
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
