import { mount } from "svelte";
import App from "./App.svelte";
import { sampleIn } from "./actions/sample_actions";
import { ViewerActions } from "./actions/viewer";
import { WireBridge } from "./bridge/wire";
import { startConsoleLogging } from "./consoleLog";
import { loadDefaultModelBootstrap } from "./render/modelAssets";
import { loadKerbSlopes } from "./render/kerbSlopeParts";
import { loadRoadShapes } from "./render/roadShapes";
import { loadServiceModels } from "./render/serviceParts";
import { loadRoadSigns } from "./render/roadSigns";
import { WireScene } from "./render/scene";
import { fetchSavedTown } from "./saved_town";
import { wirePatternAssetCache } from "./render/wirePatternAssets";
import { ViewerStore } from "./store/viewer";
import { buildIdentitiesMatch, buildInfo, loadRuntimeBuildInfo } from "./buildInfo";
import { IndexedDbWorkspaceStorage, WorkspaceCache } from "./store/workspace";
import "./style.css";

const target = document.getElementById("app");
if (target === null) {
  throw new Error("app mount point is missing");
}
const mountTarget = target;

async function main(): Promise<void> {
  const sample = sampleIn(window.location.search);
  const savedTown = sample === null ? Promise.resolve(null) : fetchSavedTown();
  const store = new ViewerStore();
  const stopConsoleLogging = startConsoleLogging(store);
  const core = WireBridge.create();
  // On a slow line they would hold up what the first view needs.
  const models = core.then(() => Promise.all([
    loadDefaultModelBootstrap(),
    wirePatternAssetCache.loadAll(),
    loadRoadSigns(),
    loadServiceModels(),
    loadKerbSlopes()
  ]));
  // Whoever waits for them later hears of the failure.
  models.catch(() => undefined);
  const [bridge, runtimeBuildInfo, roadShapes] = await Promise.all([
    core,
    loadRuntimeBuildInfo(),
    loadRoadShapes()
  ]);
  const wasmBuild = bridge.buildIdentity();
  // The baked build id is from when the dev server started, so it says nothing
  // about the code on the page.
  Object.assign(buildInfo, runtimeBuildInfo);
  if (!buildIdentitiesMatch(runtimeBuildInfo, wasmBuild)) {
    store.update((snapshot) => ({
      ...snapshot,
      buildMismatch: {
        webSourceHash: runtimeBuildInfo.wasmSourceHash,
        webVersion: runtimeBuildInfo.packageVersion,
        wasmSourceHash: wasmBuild.sourceHash,
        wasmVersion: wasmBuild.version
      }
    }));
    const actions = new ViewerActions(bridge, store);
    mountTarget.replaceChildren();
    mount(App, {
      target: mountTarget,
      props: { actions, store, mountScene: () => undefined }
    });
    window.addEventListener("beforeunload", () => {
      stopConsoleLogging();
      actions.dispose();
      bridge.dispose();
    });
    return;
  }
  const roadShapesResult = bridge.setRoadShapes(roadShapes);
  if (!roadShapesResult.ok) console.warn("[road] shapes refused:", roadShapesResult.error);
  const actions = new ViewerActions(
    bridge,
    store,
    // A sample neither reads nor overwrites what the person has made.
    sample === null ? new WorkspaceCache(new IndexedDbWorkspaceStorage()) : null
  );
  actions.initialize();
  actions.dressFor(sample, savedTown);
  const scene = new WireScene(
    store,
    (point, pick) => actions.addViewportPoint(point, pick),
    (point, pick) => actions.previewViewportPoint(point, pick),
    () => actions.clearViewportPreview(),
    () => actions.cancelDrawSession(),
    (deltaMs) => actions.recordFrame(deltaMs),
    (stats) => actions.recordSceneContentSync(stats),
    (handleIndex, point) => actions.previewRoadEditHandle(handleIndex, point),
    () => actions.commitRoadEditHandle(),
    {
      pick: (origin, toward, aboveM) => bridge.groundPick(origin, toward, aboveM),
      heightAt: (x, y) => bridge.groundHeightAt(x, y),
      continueStroke: (point) => actions.continueGroundStroke(point),
      endStroke: () => actions.endGroundStroke()
    }
  );

  actions.buildHousesFrom(() => scene.viewFromAbove());

  mountTarget.replaceChildren();
  mount(App, {
    target: mountTarget,
    props: {
      actions,
      store,
      mountScene: (host: HTMLElement) => scene.mount(host)
    }
  });
  window.addEventListener("beforeunload", () => {
    stopConsoleLogging();
    actions.dispose();
    scene.dispose();
    bridge.dispose();
  });

  let drawn = Promise.resolve();
  await actions.open(sample, models.then(([bootstrap, wirePatternFailures, roadSigns, serviceModels, slopeModels]) => {
    const configured = bridge.configureModelAssemblies(bootstrap);
    if (!configured.ok) throw new Error(`Model bootstrap failed: ${configured.error}`);
    drawn = scene.useModels(roadSigns, serviceModels, slopeModels).catch((error: unknown) =>
      store.setError(`Models could not be drawn: ${String(error)}`));
    if (wirePatternFailures.length > 0) {
      store.setError(`Wire pattern asset load failed: ${wirePatternFailures.join("; ")}`);
    }
  }), () => drawn, () => scene.loadTheRest());
}

main().catch((error: unknown) => {
  mountTarget.textContent = `開けませんでした: ${error instanceof Error ? error.message : String(error)}`;
  throw error;
});
