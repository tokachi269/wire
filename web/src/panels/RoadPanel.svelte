<script lang="ts">
  import type { ViewerActions } from "../actions/viewer";
  import { DISTRICTS, type District } from "../houses";
  import { DISTRICT_LABELS, drawIssueText } from "../labels";
  import { roadSectionName } from "../road";
  import {
    ROAD_CLASSES,
    ROAD_SIDES,
    presetsNotIn,
    roadSectionParts,
    type RoadClass,
    type RoadSectionAdjustments,
    type RoadSideKey
  } from "../road_templates";
  import { ROAD_CARRIERS, type RoadCarrier } from "../road_structures";
  import type { ViewerSnapshot } from "../store/viewer";

  interface Props {
    actions: ViewerActions;
    snapshot: ViewerSnapshot;
  }

  let { actions, snapshot }: Props = $props();

  const lowPlaces = $derived(snapshot.road.scene.lowPlaces);
  const carrier = $derived(
    (snapshot.road.operation === "edit"
      ? snapshot.road.scene.editableSegments.find((segment) => segment.id === snapshot.road.selectedEditSegmentId)
      : undefined)?.carrier ?? snapshot.road.carrier
  );
  const sectionLabel = (id: number): string => roadSectionName(snapshot.road, id);

  const selectedTemplate = $derived(
    snapshot.road.scene.roadLayoutTemplates.find((template) => template.id === snapshot.road.selectedRoadLayoutTemplateId)
  );
  const selectedStrips = $derived(selectedTemplate?.strips ?? []);
  // A section Add Lane derived is not made of parts, so it offers no side choice.
  const selectedParts = $derived(
    selectedTemplate === undefined ? null : roadSectionParts(selectedTemplate)
  );
  const selectedLaneCorridor = $derived(
    snapshot.road.scene.corridors.find((corridor) =>
      corridor.segments.some((segment) => segment.segmentId === snapshot.road.selectedLaneSegmentId)
    )
  );
  const addLaneDirections = $derived.by(() => {
    if (snapshot.road.laneEditStage === "select") return [0, 1] as Array<0 | 1>;
    const fromPaths = snapshot.road.scene.lanePaths
      .filter((lane) => lane.segmentId === snapshot.road.selectedLaneSegmentId)
      .map((lane) => lane.direction);
    const fromTemplate = snapshot.road.scene.roadLayoutTemplates
      .find((template) => template.id === selectedLaneCorridor?.roadLayoutTemplateId)
      ?.lanes.map((lane) => lane.direction) ?? [];
    const available = Array.from(new Set(fromPaths.length > 0 ? fromPaths : fromTemplate));
    return available.length > 0 ? available : [snapshot.road.selectedLaneDirection];
  });
  const addLaneStep = $derived.by(() => {
    if (snapshot.road.laneEditStage === "select") return "2車線から3車線への変化開始位置";
    if (snapshot.road.laneEditStage === "transition-complete") return "3車線が完成する位置";
    return "";
  });

  function chooseSection(value: string): void {
    const id = Number(value);
    if (Number.isNaN(id)) actions.selectRoadPreset(value);
    else actions.selectRoadLayoutTemplate(id);
  }

  function updateTemplate(patch: Partial<RoadSectionAdjustments>): void {
    if (selectedTemplate === undefined) return;
    actions.updateSelectedRoadLayoutTemplate({
      roadClass: selectedTemplate.roadClass,
      sidewalkWidthM: selectedTemplate.sidewalkWidthM,
      laneWidthM: selectedTemplate.laneWidthM,
      medianWidthM: selectedTemplate.medianWidthM,
      hasCenterLine: selectedTemplate.hasCenterLine,
      hasOuterLines: selectedTemplate.hasOuterLines,
      ...patch
    });
  }
</script>

<section class="road-panel">
  <div class="draw-panel-head">
    <p class="panel-label">ROAD</p>
    <strong class="point-count">P0-P2</strong>
  </div>

  <label>
    <span>New road section</span>
    <select value={snapshot.road.selectedRoadLayoutTemplateId}
      onchange={(event) => chooseSection(event.currentTarget.value)}>
      {#each snapshot.road.scene.roadLayoutTemplates as template}
        <option value={template.id}>{sectionLabel(template.id)}</option>
      {/each}
      {#each presetsNotIn(snapshot.road.scene.roadLayoutTemplates) as preset}
        <option value={preset.key}>{preset.label}</option>
      {/each}
    </select>
  </label>

  <label><span>Carried by</span><select value={carrier}
    onchange={(event) => actions.selectRoadCarrier(event.currentTarget.value as RoadCarrier)}>
    {#each ROAD_CARRIERS as item}<option value={item.key}>{item.label}</option>{/each}
  </select></label>
  {#if lowPlaces.length > 0}
    <p class="hint">Too low over a road in {lowPlaces.length} place{lowPlaces.length === 1 ? "" : "s"}:
      {Math.max(0, Math.min(...lowPlaces.map((place) => place.clearM))).toFixed(1)} m of {lowPlaces[0].wantedM} m.</p>
  {/if}

  <label><span>Junction corner radius (m)</span><input type="number" min="0" step="0.1"
    value={snapshot.road.junctionCornerRadiusM}
    onchange={(event) => actions.setRoadSetting("junctionCornerRadiusM", Number(event.currentTarget.value))} /></label>

  {#if selectedTemplate}
    <div class="road-profile" aria-label="Road cross section"
      style:grid-template-columns={selectedStrips.map((strip) => `${strip.widthM}fr`).join(" ")}>
      {#each selectedStrips as strip}
        <span class={strip.function}>{strip.widthM.toFixed(1)}m</span>
      {/each}
    </div>
    {#if selectedParts}
      <div class="road-grid">
        <label><span>Left side</span><select value={selectedParts.left}
          onchange={(event) => actions.selectRoadSide("left", event.currentTarget.value as RoadSideKey)}>
          {#each ROAD_SIDES as side}<option value={side.key}>{side.label}</option>{/each}
        </select></label>
        <label><span>Right side</span><select value={selectedParts.right}
          onchange={(event) => actions.selectRoadSide("right", event.currentTarget.value as RoadSideKey)}>
          {#each ROAD_SIDES as side}<option value={side.key}>{side.label}</option>{/each}
        </select></label>
      </div>
    {/if}
    <label><span>Road class</span><select value={selectedTemplate.roadClass}
      onchange={(event) => updateTemplate({ roadClass: event.currentTarget.value as RoadClass })}>
      {#each ROAD_CLASSES as roadClass}<option value={roadClass.key}>{roadClass.label}</option>{/each}
    </select></label>
    <label><span>Sidewalk width</span><input type="number" min="0.5" step="0.1"
      value={selectedTemplate.sidewalkWidthM}
      onchange={(event) => updateTemplate({ sidewalkWidthM: Number(event.currentTarget.value) })} /></label>
    <label><span>Lane width</span><input type="number" min="1.5" step="0.1"
      value={selectedTemplate.laneWidthM}
      onchange={(event) => updateTemplate({ laneWidthM: Number(event.currentTarget.value) })} /></label>
    {#if selectedTemplate.medianWidthM > 0}
      <label><span>Median width</span><input type="number" min="0.5" step="0.1"
        value={selectedTemplate.medianWidthM}
        onchange={(event) => updateTemplate({ medianWidthM: Number(event.currentTarget.value) })} /></label>
    {/if}
    <label class="check"><input type="checkbox" checked={selectedTemplate.hasCenterLine}
      onchange={(event) => updateTemplate({ hasCenterLine: event.currentTarget.checked })} />Center / lane lines</label>
    <label class="check"><input type="checkbox" checked={selectedTemplate.hasOuterLines}
      onchange={(event) => updateTemplate({ hasOuterLines: event.currentTarget.checked })} />Outer lines</label>
  {/if}

  {#if snapshot.road.operation === "add-lane"}
    <div class="draw-panel-head"><p class="panel-label">LANE</p><strong class="point-count">{addLaneStep}</strong></div>
    <div class="road-grid">
      <label><span>Change</span><select value={snapshot.road.laneChange}
        onchange={(event) => actions.setRoadSetting("laneChange", event.currentTarget.value as "add" | "end")}>
        <option value="add">Add</option><option value="end">End</option>
      </select></label>
      <label><span>Direction</span><select value={snapshot.road.selectedLaneDirection}
        onchange={(event) => actions.setRoadSetting("selectedLaneDirection", Number(event.currentTarget.value) as 0 | 1)}>
        {#each addLaneDirections as direction}
          <option value={direction}>{direction === 0 ? "Along" : "Against"}</option>
        {/each}
      </select></label>
      <label><span>Side</span><select value={snapshot.road.laneSide}
        onchange={(event) => actions.setRoadSetting("laneSide", event.currentTarget.value as "left" | "right")}>
        <option value="left">Left</option><option value="right">Right</option>
      </select></label>
      {#if snapshot.road.laneChange === "add"}
        <label><span>Width</span><input type="number" min="2.5" step="0.1" value={snapshot.road.laneWidthM}
          onchange={(event) => actions.setRoadSetting("laneWidthM", Number(event.currentTarget.value))} /></label>
      {/if}
    </div>
  {/if}

  <div class="draw-panel-head"><p class="panel-label">MARKING</p></div>
  <label><span>Lateral offset</span><input type="number" step="0.1" value={snapshot.road.manualLineOffsetM}
    onchange={(event) => actions.setRoadSetting("manualLineOffsetM", Number(event.currentTarget.value))} /></label>
  <label><span>Area width</span><input type="number" min="0.2" step="0.2" value={snapshot.road.manualAreaWidthM}
    onchange={(event) => actions.setRoadSetting("manualAreaWidthM", Number(event.currentTarget.value))} /></label>
  <label><span>Area length</span><input type="number" min="0.2" step="0.2" value={snapshot.road.manualAreaLengthM}
    onchange={(event) => actions.setRoadSetting("manualAreaLengthM", Number(event.currentTarget.value))} /></label>

  <div class="draw-panel-head">
    <p class="panel-label">HOUSES</p>
    <strong class="point-count">{snapshot.houses.working === null
      ? `${snapshot.houses.lots.length}区画`
      : `作っています ${snapshot.houses.working.built} / ${snapshot.houses.working.of}区画`}</strong>
  </div>
  <label class="check"><input type="checkbox" checked={snapshot.houses.built}
    onchange={(event) => actions.setHousesBuilt(event.currentTarget.checked)} />道路に囲まれた街区に家を建てる</label>
  <label><span>街の型</span><select value={snapshot.houses.district}
    onchange={(event) => actions.setDistrict(event.currentTarget.value as District)}>
    {#each DISTRICTS as district}<option value={district}>{DISTRICT_LABELS[district]}</option>{/each}
  </select></label>
  {#if snapshot.houses.error}
    <p class="road-preview-issue">{snapshot.houses.error}</p>
  {/if}

  <div class="road-summary">
    <span>segments <strong>{snapshot.road.scene.segmentCount}</strong></span>
    <span>sections <strong>{snapshot.road.scene.roadLayoutTemplateCount}</strong></span>
    <span>transitions <strong>{snapshot.road.scene.transitionCount}</strong></span>
    <span>markings <strong>{snapshot.road.scene.markingCount}</strong></span>
    <span>gates <strong>{snapshot.road.scene.connectionGateCount}</strong></span>
    <span>junctions <strong>{snapshot.road.scene.junctionCount}</strong></span>
  </div>

  {#if snapshot.road.previewIssue}
    <p class="road-preview-issue">{drawIssueText(snapshot.road.previewIssue)}</p>
  {/if}
</section>
