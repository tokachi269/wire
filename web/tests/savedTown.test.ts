import { mkdirSync, readFileSync, writeFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { gzipSync } from "node:zlib";
import { get } from "svelte/store";
import type { Group } from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { beforeAll, expect, it, vi } from "vitest";
import { ViewerActions } from "../src/actions/viewer";
import { WireBridge } from "../src/bridge/wire";
import type { ModelAssemblyBootstrapInput } from "../src/model";
import { buildDefaultModelBootstrap, loadModelAssets, ModelAssetCache } from "../src/render/modelAssets";
import { openSavedTown, SAVED_TOWN } from "../src/saved_town";
import type { WorkspaceDocument } from "../src/store/workspace";
import { ViewerStore } from "../src/store/viewer";

const web = fileURLToPath(new URL("..", import.meta.url));

let fittings: ModelAssemblyBootstrapInput;
let laid: Awaited<ReturnType<typeof openTown>>;

async function readModel(url: string): Promise<Group> {
  const bytes = readFileSync(path.join(web, url.replace(/\?.*$/, "")));
  return (await new GLTFLoader().parseAsync(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength), "")).scene;
}

async function openTown(saved: WorkspaceDocument | null) {
  const store = new ViewerStore();
  const bridge = await WireBridge.create();
  const actions = new ViewerActions(bridge, store);
  actions.initialize();
  actions.dressFor("town", Promise.resolve(saved));
  const lay = vi.spyOn(bridge, "layStreets");
  const stays = vi.spyOn(bridge, "stayWires");
  await actions.open("town", Promise.resolve().then(() =>
    expect(bridge.configureModelAssemblies(fittings)).toMatchObject({ ok: true })));
  // What is only drawn follows an edit a moment later.
  await new Promise((done) => setTimeout(done, 20));
  const { poles, parts, models, houses, roadside, road, error } = get(store.value);
  return {
    actions,
    laid: lay.mock.calls.length > 0,
    seen: {
      error: error + houses.error,
      lots: houses.lots.length,
      stayed: stays.mock.calls.length > 0,
      surfaces: road.scene.surfaceMeshes.length,
      things: new Map<string, ArrayLike<number>>([
        ...poles.map((pole) => [`pole ${pole.id}`, [pole.positionX, pole.positionY, pole.positionZ]] as const),
        ...parts.map(({ info, samples }) => [`line ${info.partKey}`, samples] as const),
        ...models.map((model) => [`${model.modelKey} ${model.stableKey}`, [model.positionX, model.positionY, model.positionZ]] as const),
        ...roadside.signs.map((sign) => [`sign ${sign.seed} ${sign.use}`, sign.at] as const)
      ])
    }
  };
}

const polesIn = ({ seen }: typeof laid) => [...seen.things.keys()].filter((key) => key.startsWith("pole ")).length;

const onlyIn = (some: Map<string, ArrayLike<number>>, others: Map<string, ArrayLike<number>>) => [...some].filter(([key]) => !others.has(key));
/** A line, a pole, a sign or a model of some family, whichever of them it is. */
const kindOf = (key: string) => key.replace(/^optical_splice /, "optical_closure_splice ").replace(/_[^_ ]* .*| .*/, "");

beforeAll(async () => {
  vi.stubGlobal("self", globalThis);
  vi.stubGlobal("createImageBitmap", async () => ({ width: 1, height: 1, close() {} }));
  vi.stubGlobal("fetch", async () => new Response(null, { status: 405 }));
  // How many lines each road carries is drawn by chance.
  let drawn = 7;
  vi.spyOn(globalThis.crypto, "getRandomValues").mockImplementation((words) => {
    (words as Uint32Array).forEach((_, index, all) => { all[index] = drawn = (drawn * 16807) % 2147483647; });
    return words;
  });
  fittings = buildDefaultModelBootstrap(await loadModelAssets(new ModelAssetCache(readModel)));
  laid = await openTown(null);
}, 60_000);

// SAVE_TOWN is set while the published page is built, so it never opens a town another build laid.
it("opens the sample town as it was laid", { timeout: 60_000 }, async () => {
  expect(laid.laid).toBe(true);
  expect(laid.seen).toMatchObject({ error: "" });
  expect(polesIn(laid)).toBeGreaterThan(100);
  expect(laid.seen.stayed).toBe(true);
  const packed = gzipSync(laid.actions.exportWorkspaceRecord());
  const opened = await openTown(await openSavedTown(new Blob([packed])));
  expect(opened.laid).toBe(false);
  const { things, ...rest } = laid.seen;
  expect(opened.seen).toMatchObject(rest);
  const lacking = onlyIn(opened.seen.things, things).map(([key]) => key);
  expect(opened.seen.things.size, `not in the town as laid: ${lacking.slice(0, 20).join()}`).toBe(things.size);
  // Branches redrawn all at once settle a little away from where edits one by one left them,
  // and a wire or a closure that could as well be another then is that one, close by.
  const instead = onlyIn(opened.seen.things, things);
  const gone = onlyIn(things, opened.seen.things);
  expect(gone.length).toBeLessThan(things.size / 2000);
  expect(gone.filter(([key, at]) => !instead.some(([other, there]) => kindOf(other) === kindOf(key) &&
    Math.hypot(at[0] - there[0], at[1] - there[1], at[2] - there[2]) < 2)).map(([key]) => key)).toEqual([]);
  const moved = [...things].filter(([key, at]) => /^(pole|sign) /.test(key) &&
    Array.from(at).some((value, index) => Math.abs(value - (opened.seen.things.get(key)?.[index] ?? Infinity)) > 1e-6));
  expect(moved.map(([key]) => key)).toEqual([]);
  if (process.env.SAVE_TOWN === undefined) return;
  mkdirSync(path.join(web, "public"), { recursive: true });
  writeFileSync(path.join(web, "public", SAVED_TOWN), packed);
});

it.each([[8, [0, 0]], [40, [80, -60]]] as const)("draws the town %i lines at a time from %j as it would at once", { timeout: 60_000 }, async (most, [x, y]) => {
  const packed = new Blob([gzipSync(laid.actions.exportWorkspaceRecord())]);
  const { coreState } = (await openSavedTown(packed))!;
  const drawn = async (later: boolean) => {
    const bridge = await WireBridge.create();
    bridge.configureModelAssemblies(fittings);
    expect(bridge.loadStateBytes(coreState, later)).toMatchObject({ ok: true });
    let steps = 0;
    let scene = bridge.scene();
    for (let left = later ? 1 : 0; left > 0; steps += 1) {
      left = bridge.drawNearest(x, y, most);
      scene = bridge.scene();
    }
    return { steps, things: new Map<string, ArrayLike<number>>([
      ...scene.parts.map(({ info, samples }) => [`line ${info.partKey}`, samples] as const),
      ...scene.models.map(({ modelKey, stableKey, positionX, positionY, positionZ }) => [`${modelKey} ${stableKey}`, [positionX, positionY, positionZ]] as const)
    ]) };
  };
  const [whole, bits] = [await drawn(false), await drawn(true)];
  expect(bits.steps).toBeGreaterThan(20);
  expect(bits.things.size).toBe(whole.things.size);
  expect([...whole.things].filter(([key, at]) => {
    const there = bits.things.get(key);
    return there?.length !== at.length || Array.from(at).some((value, index) => Math.abs(value - there[index]) > 1e-6);
  }).map(([key]) => key)).toEqual([]);
});

it("lays the town where the saved one cannot be read", { timeout: 60_000 }, async () => {
  const saved = (await openSavedTown(new Blob([gzipSync(laid.actions.exportWorkspaceRecord())])))!;
  const noRoads = await openTown({ ...saved, roadState: "{}" });
  expect(noRoads.laid).toBe(true);
  expect(polesIn(noRoads)).toBeGreaterThan(100);
  const noPoles = await openTown({ ...saved, coreState: new Uint8Array([1, 2, 3]) });
  expect(noPoles.laid).toBe(false);
  expect(noPoles.seen).toMatchObject({ error: "" });
  expect(polesIn(noPoles)).toBeGreaterThan(100);
});
