import { readFile } from "node:fs/promises";
import { resolve } from "node:path";
import { describe, expect, it } from "vitest";
import { ViewerActions } from "../src/actions/viewer";
import { WireBridge } from "../src/bridge/wire";
import { ViewerStore, type ViewerSnapshot } from "../src/store/viewer";
import { WorkspaceCache, type WorkspaceRecord } from "../src/store/workspace";

describe("workspace persistence", () => {
  it("restores authoritative core state and viewer settings in a new instance", async () => {
    const wasmBinary = await readFile(resolve("src/wasm-generated/wire_web_core.wasm"));
    const values = new Map<string, WorkspaceRecord>();
    const cache = new WorkspaceCache({
      get: async (key) => values.get(key) ?? null,
      set: async (key, value) => { values.set(key, value); },
      remove: async (key) => { values.delete(key); }
    });

    const firstBridge = await WireBridge.create({ wasmBinary });
    const firstStore = new ViewerStore();
    const firstActions = new ViewerActions(firstBridge, firstStore, cache);
    firstActions.initialize();
    await firstActions.restoreWorkspace();
    const factorySagFactor = firstBridge.geometrySettings().sagFactor;
    firstActions.commitGeometry("sagFactor", factorySagFactor + 0.015);
    firstActions.setDrawOption("cameraFov", 67);
    firstActions.setDrawOption("weather", "fair");
    firstActions.setDrawOption("panini", true);
    firstActions.setDrawOption("showLeftPanel", false);
    firstActions.setDrawOption("rightPanelMode", "road");
    firstActions.setDrawOption("workspaceLeftWidth", 260);
    firstActions.setDrawOption("workspaceWidth", 360);
    firstActions.setDrawOption("maxTiltDeg", 0);
    firstActions.addPathPoint([0, 0, 0]);
    firstActions.addPathPoint([20, 0, 0]);
    firstActions.generatePath();
    expect(firstBridge.allSpans().length).toBeGreaterThan(0);
    await firstActions.flushWorkspaceCache();
    firstActions.dispose();
    firstBridge.dispose();

    const restoredBridge = await WireBridge.create({ wasmBinary });
    const restoredStore = new ViewerStore();
    const restoredActions = new ViewerActions(restoredBridge, restoredStore, cache);
    restoredActions.initialize();
    await restoredActions.restoreWorkspace();

    expect(restoredBridge.geometrySettings().sagFactor)
      .toBeCloseTo(factorySagFactor + 0.015, 8);
    expect(restoredBridge.allSpans().length).toBeGreaterThan(0);
    const restoredSpan = restoredBridge.allSpans()[0];
    restoredActions.select("span", restoredSpan.id);
    expect(current(restoredStore).selectedRouteVariation).toMatchObject({
      found: true,
      routeSeed: expect.any(Number)
    });
    restoredActions.setRouteVariation("heightSpread", 0.5);
    expect(current(restoredStore).error).toBe("");
    expect(current(restoredStore).selectedRouteVariation?.routeSeed)
      .toBeGreaterThan(0);
    expect(current(restoredStore)).toEqual(expect.objectContaining({
      cameraFov: 67,
      weather: "fair",
      panini: true,
      showLeftPanel: false,
      rightPanelMode: "road",
      workspaceLeftWidth: 260,
      workspaceWidth: 360,
      pathPoints: []
    }));

    await restoredActions.resetWorkspace();
    expect(restoredBridge.geometrySettings().sagFactor)
      .toBeCloseTo(factorySagFactor, 8);
    expect(restoredBridge.allSpans()).toEqual([]);
    expect(current(restoredStore)).toEqual(expect.objectContaining({
      cameraFov: 48,
      showLeftPanel: false,
      rightPanelMode: "wire",
      workspaceLeftWidth: 260,
      workspaceWidth: 360,
      pathPoints: []
    }));
    restoredActions.dispose();
    restoredBridge.dispose();
  });
});

function current(store: ViewerStore): ViewerSnapshot {
  let snapshot: ViewerSnapshot | undefined;
  const unsubscribe = store.value.subscribe((value) => {
    snapshot = value;
  });
  unsubscribe();
  if (snapshot === undefined) throw new Error("store did not emit");
  return snapshot;
}
