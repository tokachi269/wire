import { get } from "svelte/store";
import { beforeEach, describe, expect, it, vi } from "vitest";
import { ViewerActions } from "../src/actions/viewer";
import { WireBridge } from "../src/bridge/wire";
import { ViewerStore } from "../src/store/viewer";

describe("opening the page", { timeout: 40_000 }, () => {
  let actions: ViewerActions;
  let store: ViewerStore;
  let arrive: () => void;
  let parts: Promise<void>;
  const seen = () => {
    const { road, poles, opening } = get(store.value);
    return { roads: road.scene.segmentCount > 0, poles: poles.length > 0, opening };
  };

  beforeEach(async () => {
    vi.stubGlobal("fetch", () => Promise.reject(new Error("no server")));
    store = new ViewerStore();
    actions = new ViewerActions(await WireBridge.create(), store);
    actions.initialize();
    parts = new Promise((done) => (arrive = done));
  });

  it("lays the streets of a sample before the parts of the poles are there", async () => {
    const opened = actions.open("town", parts);
    await vi.waitFor(() => expect(seen().roads).toBe(true), 20_000);
    await new Promise((done) => setTimeout(done, 200));
    expect(seen()).toEqual({ roads: true, poles: false, opening: true });
    expect(actions.addViewportPoint([0, 0, 0])).toEqual({ kind: "ignored", reasonCode: "parts-loading" });
    arrive();
    await opened;
    expect(seen()).toEqual({ roads: true, poles: true, opening: false });
  });

  it("takes a sample back to the sample, and other work back to bare ground", async () => {
    arrive();
    await actions.open("town", parts);
    const count = get(store.value).road.scene.segmentCount;
    await actions.resetWorkspace();
    expect(seen()).toEqual({ roads: true, poles: true, opening: false });
    expect(get(store.value).road.scene.segmentCount).toBe(count);

    await actions.open(null, parts);
    await actions.resetWorkspace();
    expect(seen()).toEqual({ roads: false, poles: false, opening: false });
  });

  it("tells when the poles stand, and where there are none to wait for", async () => {
    arrive();
    const stood = vi.fn(() => expect(seen().poles).toBe(true));
    await actions.open("town", parts, undefined, undefined, stood);
    expect(stood).toHaveBeenCalled();
    const empty = vi.fn();
    await actions.open(null, parts, undefined, undefined, empty);
    expect(empty).toHaveBeenCalled();
  });

  it("says why it could not open", async () => {
    const stood = vi.fn();
    await expect(actions.open(null, Promise.reject(new Error("a part is missing")), undefined, undefined, stood)).rejects.toThrow("a part is missing");
    expect(stood).toHaveBeenCalled();
  });
});
