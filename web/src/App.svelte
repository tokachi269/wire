<script lang="ts">
  import { onMount } from "svelte";
  import {
    ArrowDownToLine,
    ArrowUpToLine,
    BrickWall,
    Bus,
    Cable,
    CarFront,
    Check,
    CheckCheck,
    CircleDashed,
    Cloud,
    CornerDownRight,
    Equal,
    Eraser,
    Fence,
    Grid2x2,
    Grid3x3,
    LandPlot,
    ListPlus,
    Magnet,
    Minus,
    Mountain,
    MoveHorizontal,
    Aperture,
    Footprints,
    OctagonX,
    Pencil,
    PenLine,
    Road,
    RotateCcw,
    Rows3,
    Signpost,
    Slash,
    Spline,
    Split,
    SquareDashed,
    Sun,
    Trash2,
    TriangleRight,
    UtilityPole,
    Undo2,
    Waves,
    X
  } from "@lucide/svelte";
  import type { ViewerActions } from "./actions/viewer";
  import Settings from "./panels/Settings.svelte";
  import Templates from "./panels/Templates.svelte";
  import Outliner from "./panels/Outliner.svelte";
  import HousesPanel from "./panels/HousesPanel.svelte";
  import RoadPanel from "./panels/RoadPanel.svelte";
  import SelectionInspector from "./panels/SelectionInspector.svelte";
  import ViewSettings from "./panels/ViewSettings.svelte";
  import WalkBar from "./panels/WalkBar.svelte";
  import WorkProgress from "./panels/WorkProgress.svelte";
  import { buildInfo } from "./buildInfo";
  import { categoryShort, drawIssueText } from "./labels";
  import type { WeatherName } from "./daylight";
  import type { AreaChoice } from "./road_areas";
  import type { JunctionChoice } from "./road";
  import { CommitFailureCategory, type CommitFailure, type GenerationTiming } from "./model";
  import {
    RIGHT_PANELS,
    createViewerSnapshot,
    type RightPanelMode,
    type ViewerSnapshot,
    type ViewerStore
  } from "./store/viewer";

  const RIGHT_PANEL_LABELS: Record<RightPanelMode, string> = { wire: "Wire", road: "Road", houses: "Houses", view: "View" };
  const WEATHER_CHOICES: { weather: WeatherName; label: string; icon: typeof Split }[] = [
    { weather: "fair", label: "晴れ", icon: Sun },
    { weather: "cloudy", label: "曇り", icon: Cloud }
  ];
  const JUNCTION_CHOICES: { label: string; choice: JunctionChoice; icon: typeof Split }[] = [
    { label: "Junction: decide who stops from the roads", choice: { of: "junction", priority: "auto" }, icon: RotateCcw },
    { label: "Junction: the road you click passes, without crosswalks", choice: { of: "junction", priority: "one_road_passes" }, icon: MoveHorizontal },
    { label: "Junction: every road stops", choice: { of: "junction", priority: "all_stop" }, icon: OctagonX },
    { label: "Corner: cut as the roads ask", choice: { of: "corner", cut: "auto" }, icon: CircleDashed },
    { label: "Corner: not cut", choice: { of: "corner", cut: "none" }, icon: CornerDownRight },
    { label: "Corner: cut", choice: { of: "corner", cut: "cut" }, icon: TriangleRight }
  ];
  const isJunctionChoice = (a: JunctionChoice, b: JunctionChoice) => JSON.stringify(a) === JSON.stringify(b);

  const AREA_CHOICES: { label: string; title: string; choice: AreaChoice; icon: typeof Split }[] = [
    { label: "Lay or shape an area", choice: "area", icon: LandPlot,
      title: "Click the end of a road, or both ends of one side and then how deep it goes. Click an area to drag its corners" },
    { label: "Island", title: "Island with a kerb, where you click in an area", choice: "island", icon: SquareDashed },
    { label: "Vehicles along the kerb", title: "Vehicles along the edge you click. Click again to turn them", choice: "parallel", icon: Rows3 },
    { label: "Vehicles at an angle", title: "Vehicles at an angle to the edge you click. Click again to turn them", choice: "angled", icon: Slash },
    { label: "Sawtooth bus stands", title: "Bus stands cut into the edge of an island. Click again to turn them", choice: "sawtooth", icon: Bus },
    { label: "No vehicles", title: "Clear the edge you click of vehicles", choice: "no-bays", icon: Eraser },
    { label: "Remove", title: "Remove the island or the area you click", choice: "remove", icon: Trash2 }
  ];

  interface Props {
    actions: ViewerActions;
    store: ViewerStore;
    mountScene: (host: HTMLElement) => void;
  }

  let { actions, store, mountScene }: Props = $props();
  let sceneHost: HTMLElement;
  let snapshot: ViewerSnapshot = $state(createViewerSnapshot());
  let onlyView = $state(false);
  let headerPx = $state(46);
  let toolsPx = $state(47);
  let controlsPx = $state(41);
  let footerPx = $state(24);
  let stopResize: (() => void) | null = null;
  let editStart:
    | {
        element: HTMLInputElement | HTMLSelectElement | HTMLTextAreaElement;
        value: string;
        checked: boolean | null;
      }
    | null = null;

  const generationTimingRows: Array<[string, keyof GenerationTiming]> = [
    ["state copy", "stateCopyMs"],
    ["prepare", "prepareMs"],
    ["check", "checkMs"],
    ["pairs", "pairsMs"],
    ["preflight", "preflightMs"],
    ["intent", "intentMs"],
    ["support groups", "supportGroupsMs"],
    ["emit", "emitMs"],
    ["save graph", "saveGraphMs"],
    ["rules", "rulesMs"],
    ["layout", "layoutMs"],
    ["geom", "geomMs"],
    ["draw", "drawMs"],
    ["cache store", "cacheMs"],
    ["finish", "finishMs"],
    ["total", "totalMs"]
  ];

  function formatMs(value: number | null | undefined): string {
    return value === null || value === undefined || !Number.isFinite(value)
      ? "—"
      : `${value.toFixed(2)} ms`;
  }

  function formatBuildTime(value: string): string {
    const date = new Date(value);
    return Number.isNaN(date.getTime()) ? value : date.toLocaleString();
  }

  function overheadMs(total: number | null, core: number | null): number | null {
    if (total === null || core === null) {
      return null;
    }
    return Math.max(0, total - core);
  }

  function commitFailureLabel(category: CommitFailureCategory): string {
    if (category === CommitFailureCategory.RequirementConstraint) return "Requirement constraint";
    if (category === CommitFailureCategory.InvalidInput) return "Invalid input";
    if (category === CommitFailureCategory.NotImplemented) return "Not implemented";
    if (category === CommitFailureCategory.StateConflict) return "State conflict";
    return "Internal error";
  }

  function commitFailureRecovery(failure: CommitFailure): string {
    if (failure.category === CommitFailureCategory.RequirementConstraint) {
      return "Adjust the endpoint or connection and try again.";
    }
    if (failure.category === CommitFailureCategory.InvalidInput) {
      return "Correct the selected points or numeric input and try again.";
    }
    if (failure.category === CommitFailureCategory.NotImplemented) {
      return "This shape is not supported yet. Use a simpler connection.";
    }
    if (failure.category === CommitFailureCategory.StateConflict) {
      return "Refresh the selection from the current scene, then try again.";
    }
    return "The operation detected an internal inconsistency. Keep this reason code for diagnosis.";
  }

  function hasSession(value: ViewerSnapshot): boolean {
    if (value.activeTool === "ground") return false;
    if (value.activeTool === "wire") return value.pathPoints.length > 0;
    return value.road.phase !== "start" || value.road.laneEditStage !== "select";
  }

  function canConfirm(value: ViewerSnapshot): boolean {
    if (value.activeTool === "ground") return false;
    if (value.activeTool === "wire") {
      return value.wirePreview.state === "guide" && value.wirePreview.request !== null;
    }
    if (value.road.operation === "add-lane") {
      return value.road.laneEditStage === "transition-complete" &&
        value.road.laneTransitionStartSegmentId !== 0 &&
        value.road.laneTransitionCompleteSegmentId !== 0 &&
        Math.abs(value.road.laneTransitionCompleteT -
          value.road.laneTransitionStartT) > 1e-9;
    }
    return value.road.operation === "draw" && value.road.previewRequest !== null;
  }

  function setGroundNumber(event: Event, key: "radiusM" | "stepM", least: number, most: number): void {
    const input = event.currentTarget as HTMLInputElement;
    if (Number.isFinite(input.valueAsNumber)) {
      actions.setGroundBrush({ [key]: Math.min(most, Math.max(least, input.valueAsNumber)) });
    }
    input.value = String(snapshot.ground[key]);
  }

  function beginResize(side: "left" | "right", event: PointerEvent): void {
    event.preventDefault();
    const startX = event.clientX;
    const startWidth =
      side === "left" ? snapshot.workspaceLeftWidth : snapshot.workspaceWidth;
    const move = (moveEvent: PointerEvent) => {
      const delta = moveEvent.clientX - startX;
      const width = Math.max(
        side === "left" ? 180 : 260,
        Math.min(side === "left" ? 420 : 560, startWidth + (side === "left" ? delta : -delta))
      );
      actions.setDrawOption(
        side === "left" ? "workspaceLeftWidth" : "workspaceWidth",
        width
      );
    };
    const stop = () => {
      window.removeEventListener("pointermove", move);
      window.removeEventListener("pointerup", stop);
      stopResize = null;
    };
    stopResize?.();
    stopResize = stop;
    window.addEventListener("pointermove", move);
    window.addEventListener("pointerup", stop);
  }

  onMount(() => {
    const unsubscribe = store.value.subscribe((value) => {
      snapshot = value;
    });
    mountScene(sceneHost);
    if (typeof window.matchMedia === "function" && window.matchMedia("(max-width: 700px)").matches) {
      actions.setDrawOption("showLeftPanel", false);
      actions.setDrawOption("showRightPanel", false);
    }
    const handleFocusIn = (event: FocusEvent) => {
      const target = event.target;
      if (
        target instanceof HTMLInputElement ||
        target instanceof HTMLSelectElement ||
        target instanceof HTMLTextAreaElement
      ) {
        editStart = {
          element: target,
          value: target.value,
          checked: target instanceof HTMLInputElement ? target.checked : null
        };
      }
    };
    const handleFocusOut = (event: FocusEvent) => {
      if (event.target === editStart?.element) {
        editStart = null;
      }
    };
    const handleKey = (event: KeyboardEvent) => {
      if (event.isComposing) return;
      if (event.key === "Escape") {
        event.preventDefault();
        if (snapshot.walking !== null) {
          actions.setWalking(null);
          return;
        }
        const active = event.target;
        const editing =
          active instanceof HTMLInputElement ||
          active instanceof HTMLSelectElement ||
          active instanceof HTMLTextAreaElement;
        if (
          snapshot.interaction &&
          active instanceof HTMLInputElement &&
          (typeof snapshot.interaction.startValue === "number" ||
            typeof snapshot.interaction.startValue === "boolean")
        ) {
          if (active.type === "checkbox") {
            active.checked = Boolean(snapshot.interaction.startValue);
          } else {
            active.value = String(snapshot.interaction.startValue);
          }
        } else if (active === editStart?.element) {
          active.value = editStart.value;
          if (active instanceof HTMLInputElement && editStart.checked !== null) {
            active.checked = editStart.checked;
          }
        } else if (!editing) {
          actions.cancelDrawSession();
        }
        actions.cancel(editing);
        if (editing) {
          active.blur();
        }
        return;
      }
      const target = event.target as HTMLElement | null;
      const editing =
        target instanceof HTMLInputElement ||
        target instanceof HTMLSelectElement ||
        target instanceof HTMLTextAreaElement ||
        target?.isContentEditable;
      const key = event.key.toLowerCase();
      if ((event.ctrlKey || event.metaKey) && !editing && snapshot.activeTool === "wire" &&
          (key === "y" || (event.shiftKey && key === "z"))) {
        event.preventDefault();
        actions.redoWireEdit();
        return;
      }
      if ((event.ctrlKey || event.metaKey) && key === "z" && !editing) {
        event.preventDefault();
        actions.undoActiveTool();
        return;
      }
      if ((event.key === "PageUp" || event.key === "PageDown") && !editing) {
        event.preventDefault();
        actions.setDrawOption(
          "drawPlaneZ",
          snapshot.drawPlaneZ + (event.key === "PageUp" ? 3 : -3)
        );
        return;
      }
      if (key === "h" && !editing && !event.ctrlKey && !event.metaKey && !event.altKey && !event.repeat) {
        event.preventDefault();
        onlyView = !onlyView;
        return;
      }
      if (event.key === "Enter" && !editing) {
        event.preventDefault();
        actions.finishDrawSession();
      }
    };
    window.addEventListener("focusin", handleFocusIn);
    window.addEventListener("focusout", handleFocusOut);
    window.addEventListener("keydown", handleKey);
    return () => {
      unsubscribe();
      stopResize?.();
      window.removeEventListener("focusin", handleFocusIn);
      window.removeEventListener("focusout", handleFocusOut);
      window.removeEventListener("keydown", handleKey);
    };
  });
</script>

<svelte:head>
  <meta
    name="description"
    content="Saved backbone derived-output viewer"
  />
</svelte:head>

<main class:bare={onlyView}>
  <header bind:offsetHeight={headerPx}>
    <div>
      <p class="eyebrow">WIRE</p>
      <h1>Viewer</h1>
    </div>
    <div class="header-actions">
      <button class="secondary mini-action" type="button" onclick={() => actions.undoActiveTool()}>
        Undo
      </button>
      <button class="secondary mini-action" type="button" onclick={() => actions.clearActiveTool()}>
        Clear
      </button>
      <label class="mini-toggle">
        <input
          type="checkbox"
          checked={snapshot.autoSaveWorkspace}
          onchange={(event) => actions.setAutoSaveWorkspace(event.currentTarget.checked)}
        />
        Auto save
      </label>
      <button class="secondary mini-action" type="button" onclick={() => void actions.exportWorkspaceFile()}>
        Export
      </button>
      <button class="secondary" type="button" onclick={() => actions.resetWorkspace()}>
        Reset
      </button>
      <div class="weather" role="group" aria-label="天気">
        {#each WEATHER_CHOICES as { weather, label, icon: Icon } (weather)}
          <button class="secondary" class:active={snapshot.weather === weather} type="button"
            aria-label={label} title={label} aria-pressed={snapshot.weather === weather}
            onclick={() => actions.setDrawOption("weather", weather)}
          ><Icon size={16} aria-hidden="true" /></button>
        {/each}
      </div>
      <div class="weather">
        <button class="secondary" class:active={snapshot.panini} type="button"
          aria-label="パニーニ投影" title="パニーニ投影: 広い画角で端の物が横に伸びるのを抑える" aria-pressed={snapshot.panini}
          onclick={() => actions.setDrawOption("panini", !snapshot.panini)}
        ><Aperture size={16} aria-hidden="true" /></button>
        <button class="secondary" class:active={snapshot.walking !== null} type="button"
          aria-label="歩く" title="画面の真ん中に近い道を歩く" aria-pressed={snapshot.walking !== null}
          onclick={() => actions.setWalking(snapshot.walking === null ? "steady" : null)}
        ><Footprints size={16} aria-hidden="true" /></button>
      </div>
      <a class="sample-link" href="?sample=town" target="_blank" rel="noopener">サンプルの街</a>
    </div>
  </header>

  <section
    class="workspace"
    style={`--left-width:${snapshot.workspaceLeftWidth}px;--right-width:${snapshot.workspaceWidth}px;--header-height:${headerPx}px;--tools-height:${toolsPx}px;--controls-height:${controlsPx}px;--footer-height:${footerPx}px`}
  >
    <button
      class="side-tab left-tab"
      class:active={snapshot.showLeftPanel}
      type="button"
      aria-label={snapshot.showLeftPanel ? "Hide Outliner" : "Show Outliner"}
      onclick={() => actions.setDrawOption("showLeftPanel", !snapshot.showLeftPanel)}
    >
      Outliner
    </button>
    <button
      class="side-tab right-tab"
      class:active={snapshot.showRightPanel}
      type="button"
      aria-label={snapshot.showRightPanel ? "Hide Inspector" : "Show Inspector"}
      onclick={() => actions.setDrawOption("showRightPanel", !snapshot.showRightPanel)}
    >
      Inspector
    </button>

    {#if snapshot.showLeftPanel}
      <div class="left-region">
        <Outliner {actions} {snapshot} />
      </div>
      <button
        class="resize-handle"
        aria-label="Resize left sidebar"
        type="button"
        onpointerdown={(event) => beginResize("left", event)}
      ></button>
    {/if}

    <div class="viewport" bind:this={sceneHost}></div>

    {#if snapshot.walking === null}
      <div class="viewport-tools" bind:offsetHeight={toolsPx} aria-label="Viewport draw tools">
        <div class="tool-group domain-tools">
          <button
            class:active={snapshot.activeTool === "wire"}
            type="button"
            aria-label="Wire tool"
            title="Wire tool"
            onclick={() => actions.setActiveTool("wire")}
          ><Cable size={20} aria-hidden="true" /></button>
          <button
            class:active={snapshot.activeTool === "road"}
            type="button"
            aria-label="Road tool"
            title="Road tool"
            onclick={() => actions.setActiveTool("road")}
          ><Road size={20} aria-hidden="true" /></button>
          <button
            class:active={snapshot.activeTool === "ground"}
            type="button"
            aria-label="Ground tool"
            title="Ground tool"
            onclick={() => actions.setActiveTool("ground")}
          ><Mountain size={20} aria-hidden="true" /></button>
        </div>
        {#if snapshot.activeTool === "wire"}
          <div class="tool-group wire-operation-tools">
            <button class:active={snapshot.wireOperation === "line"} type="button"
              aria-label="Draw line" title="Draw a line from pole to pole"
              onclick={() => actions.setWireOperation("line")}
            ><Pencil size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.wireOperation === "along-road"} type="button"
              aria-label="Poles along a road"
              title="Put poles along the side of the road you click. They join the lines they meet at junctions"
              onclick={() => actions.setWireOperation("along-road")}
            ><UtilityPole size={19} aria-hidden="true" /></button>
          </div>
        {/if}
        {#if snapshot.activeTool === "ground"}
          <div class="tool-group ground-operation-tools">
            <button class:active={snapshot.ground.operation === "raise"} type="button"
              aria-label="Raise ground" title="Raise ground" onclick={() => actions.setGroundOperation("raise")}
            ><ArrowUpToLine size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.ground.operation === "lower"} type="button"
              aria-label="Lower ground" title="Lower ground" onclick={() => actions.setGroundOperation("lower")}
            ><ArrowDownToLine size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.ground.operation === "level"} type="button"
              aria-label="Level ground" title="Level ground to where the stroke starts"
              onclick={() => actions.setGroundOperation("level")}
            ><Equal size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.ground.operation === "smooth"} type="button"
              aria-label="Smooth ground" title="Smooth ground" onclick={() => actions.setGroundOperation("smooth")}
            ><Waves size={19} aria-hidden="true" /></button>
            <button type="button" aria-label="Fit roads to ground"
              title="Fit roads to ground, except heights set by hand"
              onclick={() => actions.fitRoadsToGround()}
            ><Magnet size={19} aria-hidden="true" /></button>
          </div>
          <div class="tool-group ground-brush">
            <label>Radius m
              <input type="number" min="2" max="200" step="1" value={snapshot.ground.radiusM}
                onchange={(event) => setGroundNumber(event, "radiusM", 2, 200)} /></label>
            <label>Step m
              <input type="number" min="0.05" max="10" step="0.05" value={snapshot.ground.stepM}
                onchange={(event) => setGroundNumber(event, "stepM", 0.05, 10)} /></label>
          </div>
        {/if}
        {#if snapshot.activeTool === "road"}
          <div class="tool-group road-operation-tools">
            <button class:active={snapshot.road.operation === "draw"} type="button"
              aria-label="Draw road" title="Draw road" onclick={() => actions.setRoadOperation("draw")}
            ><Pencil size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.road.operation === "edit"} type="button"
              aria-label="Edit road alignment" title="Edit road alignment"
              onclick={() => actions.setRoadOperation("edit")}
            ><Spline size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.road.operation === "delete"} type="button"
              aria-label="Delete road" title="Delete road" onclick={() => actions.setRoadOperation("delete")}
            ><Trash2 size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.road.operation === "add-lane"} type="button"
              aria-label="Add lane" title="Add lane"
              onclick={() => actions.setRoadOperation("add-lane")}
            ><ListPlus size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.road.operation === "fence"} type="button"
              aria-label="Roadside fence" title="Fence along the edge of a road"
              onclick={() => actions.setRoadOperation("fence")}
            ><Fence size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.road.operation === "opening"} type="button"
              aria-label="Driveway" title="Lower the kerb for a driveway. Click it again to bring the kerb back"
              onclick={() => actions.setRoadOperation("opening")}
            ><CarFront size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.road.operation === "sign"} type="button"
              aria-label="Stop sign" title="Take down the stop sign you click. Click its place again to put it back"
              onclick={() => actions.setRoadOperation("sign")}
            ><Signpost size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.road.operation === "junction"} type="button"
              aria-label="Junction" title="Choose who stops at a junction, and how its corners are cut"
              onclick={() => actions.setRoadOperation("junction")}
            ><Split size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.road.operation === "streets"} type="button"
              aria-label="Fill with streets" title="Fill an area with streets. Click both ends of one side, then how deep it goes"
              onclick={() => actions.setRoadOperation("streets")}
            ><Grid3x3 size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.road.operation === "area"} type="button"
              aria-label="Open area" title="Open area, such as a bus square"
              onclick={() => actions.setRoadOperation("area")}
            ><LandPlot size={19} aria-hidden="true" /></button>
          </div>
        {/if}
        {#if snapshot.activeTool === "road" && snapshot.road.operation === "area"}
          <div class="tool-group road-area-tools">
            {#each AREA_CHOICES as { label, title, choice, icon: Icon } (choice)}
              <button class:active={snapshot.road.areaChoice === choice} type="button"
                aria-label={label} {title} onclick={() => actions.setAreaChoice(choice)}
              ><Icon size={19} aria-hidden="true" /></button>
            {/each}
          </div>
        {/if}
        {#if snapshot.activeTool === "road" && snapshot.road.operation === "junction"}
          <div class="tool-group road-junction-tools">
            {#each JUNCTION_CHOICES as { label, choice, icon: Icon } (label)}
              <button class:active={isJunctionChoice(snapshot.road.junctionChoice, choice)} type="button"
                aria-label={label} title={label} onclick={() => actions.setJunctionChoice(choice)}
              ><Icon size={19} aria-hidden="true" /></button>
            {/each}
          </div>
        {/if}
        {#if snapshot.activeTool === "road" && snapshot.road.operation === "fence"}
          <div class="tool-group roadside-fence-tools">
            <button class:active={snapshot.roadside.fence === "block"} type="button"
              aria-label="Block wall" title="Block wall" onclick={() => actions.setFenceChoice("block")}
            ><BrickWall size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.roadside.fence === "block_and_mesh"} type="button"
              aria-label="Block wall with mesh fence" title="Block wall with mesh fence"
              onclick={() => actions.setFenceChoice("block_and_mesh")}
            ><Grid2x2 size={19} aria-hidden="true" /></button>
            <button class:active={snapshot.roadside.fence === "none"} type="button"
              aria-label="Remove fence" title="Remove fence" onclick={() => actions.setFenceChoice("none")}
            ><Eraser size={19} aria-hidden="true" /></button>
          </div>
        {/if}
        {#if snapshot.activeTool === "road" && snapshot.road.operation === "draw"}
          <div class="tool-group road-shape-tools">
            <button
              class:active={snapshot.road.mode === "line"}
              type="button"
              aria-label="Straight road"
              title="Straight road"
              onclick={() => actions.setRoadMode("line")}
            ><Minus size={21} aria-hidden="true" /></button>
            <button
              class:active={snapshot.road.mode === "bezier"}
              type="button"
              aria-label="Curved road"
              title="Curved road"
              onclick={() => actions.setRoadMode("bezier")}
            ><Spline size={20} aria-hidden="true" /></button>
          </div>
        {/if}
      </div>

    {/if}

    <WorkProgress {snapshot} />

    {#if snapshot.walking !== null}
      <WalkBar {actions} walking={snapshot.walking} />
    {:else}
      <div class="session-controls" bind:offsetHeight={controlsPx} aria-label="Drawing session controls">
        <button type="button" aria-label="Confirm" title="Confirm and continue"
          disabled={!canConfirm(snapshot)} onclick={() => actions.confirmDrawStep()}>
          <Check size={17} aria-hidden="true" />Confirm
        </button>
        <button type="button" aria-label="Finish" title="Confirm and finish"
          disabled={!hasSession(snapshot)} onclick={() => actions.finishDrawSession()}>
          <CheckCheck size={17} aria-hidden="true" />Finish
        </button>
        <button class="secondary" type="button" aria-label="Cancel" title="Cancel"
          disabled={!hasSession(snapshot)} onclick={() => actions.cancelDrawSession()}>
          <X size={17} aria-hidden="true" />Cancel
        </button>
        <button class="secondary" type="button" aria-label="Undo" title="Undo"
          onclick={() => actions.undoActiveTool()}>
          <Undo2 size={17} aria-hidden="true" />Undo
        </button>
      </div>
    {/if}

    {#if snapshot.showRightPanel}
      <button
        class="resize-handle"
        aria-label="Resize right sidebar"
        type="button"
        onpointerdown={(event) => beginResize("right", event)}
      ></button>
      <div class="right-region">
        <div class="domain-tabs">
          {#each RIGHT_PANELS as panel (panel)}
            <button class:active={snapshot.rightPanelMode === panel} type="button"
              onclick={() => actions.setDrawOption("rightPanelMode", panel)}
            >{RIGHT_PANEL_LABELS[panel]}</button>
          {/each}
        </div>
        {#if snapshot.rightPanelMode === "wire"}
          <div class="draw-panel">
            <div class="draw-panel-head">
              <p class="panel-label">DRAW PATH</p>
              <strong class="point-count">
                {snapshot.pathPoints.length} points
                {#if snapshot.wireRouteSeed !== null}
                  · seed {snapshot.wireRouteSeed}
                {/if}
              </strong>
            </div>
            <label>
              Pole template
              <select
                value={snapshot.selectedPoleTemplateId ?? ""}
                onchange={(event) =>
                  actions.selectPoleTemplate(Number(event.currentTarget.value))}
              >
                {#each snapshot.poleTemplates as template}
                  <option value={template.id}>{template.name}</option>
                {/each}
              </select>
            </label>
            <fieldset class="bundle-picker">
              <legend>Bundle placement</legend>
              <div class="bundle-placement bundle-placement-head">
                <span>Bundle</span><span>Height</span><span>Offset</span><span>Spread</span><span>Count</span>
              </div>
              {#each snapshot.drawBundlePlacements as placement (placement.id)}
                {@const template = snapshot.bundleTemplates.find((item) => item.id === placement.bundleTemplateId)}
                {#if template !== undefined && template.category !== 4}
                  {@const siblings = snapshot.drawBundlePlacements.filter((item) => item.bundleTemplateId === template.id)}
                  {@const index = siblings.findIndex((item) => item.id === placement.id)}
                  <div class="bundle-placement"
                    data-bundle-template-id={placement.bundleTemplateId}
                    data-placement-key={placement.id}>
                    <span class="bundle-placement-name">
                      <strong>{categoryShort(template.category)}{siblings.length > 1 ? ` ${index + 1}` : ""}</strong>
                      <button class="bundle-placement-add" type="button"
                        aria-label={`Duplicate ${template.name}`} title="Duplicate bundle placement"
                        onclick={() => actions.duplicateDrawBundlePlacement(placement.id)}>+</button>
                    </span>
                    <input aria-label={`${template.name} ${index + 1} height`} type="number" step="0.05" value={placement.height}
                      oninput={(event) => actions.updateDrawBundlePlacement(placement.id, { height: Number(event.currentTarget.value) })} />
                    <input aria-label={`${template.name} ${index + 1} offset`} type="number" step="0.02" value={placement.offset}
                      oninput={(event) => actions.updateDrawBundlePlacement(placement.id, { offset: Number(event.currentTarget.value) })} />
                    <input aria-label={`${template.name} ${index + 1} spread`} type="number" min="0.001" step="0.02" value={placement.spacing}
                      oninput={(event) => actions.updateDrawBundlePlacement(placement.id, { spacing: Number(event.currentTarget.value) })} />
                    <span>{template.fixedCount ? template.fixedCountValue : placement.count}</span>
                  </div>
                {/if}
              {/each}
            </fieldset>
            <label class="check"><input type="checkbox" checked={snapshot.showPreview}
              onchange={(event) => actions.setDrawOption("showPreview", event.currentTarget.checked)} />
              Preview</label>
            <label class="check"><input type="checkbox" checked={snapshot.keepPathAfterGenerate}
              onchange={(event) => actions.setDrawOption("keepPathAfterGenerate", event.currentTarget.checked)} />
              Keep path</label>
            <label class="check"><input type="checkbox" checked={snapshot.clickedPointsOnly}
              onchange={(event) => actions.setDrawOption("clickedPointsOnly", event.currentTarget.checked)} />
              Clicked points only</label>
            <label>Interval
              <input type="number" step="0.5" value={snapshot.intervalM}
                disabled={snapshot.clickedPointsOnly}
                onchange={(event) => actions.setDrawOption("intervalM", Number(event.currentTarget.value))} />
            </label>
            <label>Direction
              <select value={snapshot.directionMode}
                onchange={(event) => actions.setDrawOption("directionMode", Number(event.currentTarget.value))}>
                <option value="0">Auto</option><option value="1">Forward</option><option value="2">Reverse</option>
              </select>
            </label>
            <button class="secondary" type="button"
              onclick={() => actions.setDrawOption("directionMode", snapshot.directionMode === 1 ? 2 : 1)}>
              Flip Direction
            </button>
            <label>Plane Z
              <input aria-label="Draw plane height" type="number" step="0.1" value={snapshot.drawPlaneZ}
                onchange={(event) => actions.setDrawOption("drawPlaneZ", Number(event.currentTarget.value))} />
            </label>
            <p class="hint">LMB: commit interval / Enter: commit and finish / Esc: cancel preview</p>
          </div>
        {:else if snapshot.rightPanelMode === "road"}
          <RoadPanel {actions} {snapshot} />
        {:else if snapshot.rightPanelMode === "houses"}
          <HousesPanel {actions} {snapshot} />
        {:else}
          <ViewSettings {actions} {snapshot} />
        {/if}
        {#if snapshot.rightPanelMode === "wire" || snapshot.rightPanelMode === "road"}
          <SelectionInspector {actions} {snapshot} />
        {/if}
        {#if snapshot.rightPanelMode === "wire"}
          <Settings {actions} {snapshot} />
          <details class="folded">
            <summary>Templates</summary>
            <Templates {actions} {snapshot} />
          </details>
        {/if}
      </div>
    {/if}
  </section>

  {#if onlyView}
    <p class="bare-hint" role="status">Hで操作の欄を戻す</p>
  {/if}

  <footer class="bottom-region" bind:offsetHeight={footerPx}>
    <aside>
      <span>parts <strong>{snapshot.parts.length}</strong></span>
      <span>poles <strong>{snapshot.poles.length}</strong></span>
      <button class="metric metric-button" type="button" aria-label="pipeline timing details">
        pipeline
        <strong>{formatMs(snapshot.generationMs)}</strong>
        <span class="metric-tooltip" role="tooltip">
          <strong>core pipeline</strong>
          {#if snapshot.generationTiming}
            <span class="metric-grid">
              {#each generationTimingRows as [label, key]}
                <span>{label}</span>
                <strong>{formatMs(snapshot.generationTiming[key])}</strong>
              {/each}
            </span>
            <span class="metric-line">
              <span>wasm call</span>
              <strong>{formatMs(snapshot.generationCallMs)}</strong>
            </span>
            <span class="metric-line">
              <span>js/wasm overhead</span>
              <strong>{formatMs(overheadMs(snapshot.generationCallMs, snapshot.generationMs))}</strong>
            </span>
          {:else}
            <em>no generation yet</em>
          {/if}
        </span>
      </button>
      <button class="metric metric-button" type="button" aria-label="scene update timing details">
        scene update
        <strong>{formatMs(snapshot.sceneUpdateMs)}</strong>
        <span class="metric-tooltip" role="tooltip">
          <strong>viewer / wasm</strong>
          <span class="metric-line">
            <span>scene read + store</span>
            <strong>{formatMs(snapshot.sceneUpdateMs)}</strong>
          </span>
          <span class="metric-line">
            <span>scene read</span>
            <strong>{formatMs(snapshot.sceneReadMs)}</strong>
          </span>
          <span class="metric-line">
            <span>generate action total</span>
            <strong>{formatMs(snapshot.viewerUpdateMs)}</strong>
          </span>
          <span class="metric-line">
            <span>mesh build</span>
            <strong>{formatMs(snapshot.sceneApplyMs)}</strong>
          </span>
          <span class="metric-line">
            <span>parts redrawn</span>
            <strong>
              {snapshot.sceneRedrawnParts === null
                ? "—"
                : `${snapshot.sceneRedrawnParts} / ${snapshot.scenePartCount ?? 0}`}
            </strong>
          </span>
          <span class="metric-line">
            <span>workspace save</span>
            <strong>{formatMs(snapshot.workspaceSaveMs)}</strong>
          </span>
          <span class="metric-line">
            <span>core pipeline</span>
            <strong>{formatMs(snapshot.generationMs)}</strong>
          </span>
        </span>
      </button>
      <span>
        interaction frames
        <strong>
          {snapshot.lastInteractionFrames === null
            ? "—"
            : `${snapshot.lastInteractionFrames.longFrameCount}/${snapshot.lastInteractionFrames.sampleCount} long · max ${snapshot.lastInteractionFrames.maxFrameMs.toFixed(1)} ms`}
        </strong>
      </span>
      <button class="metric metric-button build" type="button" aria-label="build identity details">
        build
        <strong>{buildInfo.commit}</strong>
        <span class="metric-tooltip" role="tooltip">
          <strong>deployed build</strong>
          <span class="metric-line">
            <span>commit</span>
            <strong>{buildInfo.commit}</strong>
          </span>
          <span class="metric-line">
            <span>built</span>
            <strong>{formatBuildTime(buildInfo.builtAt)}</strong>
          </span>
          <span class="metric-line">
            <span>web</span>
            <strong>v{buildInfo.packageVersion}</strong>
          </span>
        </span>
      </button>
    </aside>

    {#if snapshot.error && !snapshot.lastCommitFailure}
      <div class="error" role="alert">{snapshot.error}</div>
    {/if}

    {#if snapshot.lastCommitFailure}
      <div class="commit-failure" role="alert">
        <strong>{commitFailureLabel(snapshot.lastCommitFailure.category)} · {snapshot.lastCommitFailure.operation}</strong>
        <span>{snapshot.lastCommitFailure.message}</span>
        <span>{commitFailureRecovery(snapshot.lastCommitFailure)}</span>
        <details>
          <summary>Details</summary>
          <code>{snapshot.lastCommitFailure.reasonCode}</code>
        </details>
      </div>
    {/if}

    {#if snapshot.logs.length > 0}
      <div class="last-log">{snapshot.logs.at(-1)}</div>
    {/if}
  </footer>

  {#if snapshot.interaction}
    <div class="interaction">
      editing {snapshot.interaction.param} · Esc to cancel
    </div>
  {/if}

  {#if snapshot.buildMismatch}
    <div class="build-mismatch" role="alertdialog" aria-modal="true">
      <section>
        <strong>Web and WASM builds do not match</strong>
        <p>Editing is disabled until the dev server rebuilds WASM and reloads this page.</p>
        <dl>
          <dt>Source</dt><dd>{snapshot.buildMismatch.webSourceHash} · v{snapshot.buildMismatch.webVersion}</dd>
          <dt>WASM</dt><dd>{snapshot.buildMismatch.wasmSourceHash} · v{snapshot.buildMismatch.wasmVersion}</dd>
          <dt>Tool</dt><dd>{snapshot.activeTool}</dd>
          <dt>Session</dt><dd>{snapshot.activeTool === "road" ? snapshot.road.phase : snapshot.wirePreview.state}</dd>
          <dt>Failure</dt><dd>{snapshot.lastCommitFailure?.category ?? "none"} · {snapshot.lastCommitFailure?.reasonCode ?? "none"}</dd>
        </dl>
      </section>
    </div>
  {/if}
</main>
