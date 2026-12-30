<script lang="ts">
  import type { ViewerActions } from "../actions/viewer";
  import type { ViewerSnapshot } from "../store/viewer";

  interface Props {
    actions: ViewerActions;
    snapshot: ViewerSnapshot;
  }

  let { actions, snapshot }: Props = $props();

  const SHOWN = [
    ["showGroundGrid", "Ground grid", "Grid that follows the ground"],
    ["showBackboneOverlay", "Backbone overlay", "How the poles are joined. Lines can start from a pole only while this shows"],
    ["solidSupportRender", "Solid support render", "Poles and fittings with their surfaces"]
  ] as const;
  const SELECTABLE = [
    ["selectionIncludePoles", "Select poles"],
    ["selectionIncludeMidair", "Select midair"],
    ["selectionIncludeSpans", "Select spans"]
  ] as const;
</script>

<div class="settings">
  <section>
    <h2>Viewport</h2>
    <label>
      Camera FOV
      <input type="range" min="20" max="110" value={snapshot.cameraFov}
        oninput={(event) => actions.setDrawOption("cameraFov", event.currentTarget.valueAsNumber)} />
      <output>{snapshot.cameraFov.toFixed(0)}</output>
    </label>
    {#each SHOWN as [option, label, title] (option)}
      <label class="check" {title}><input type="checkbox" checked={snapshot[option]}
        onchange={(event) => actions.setDrawOption(option, event.currentTarget.checked)} />
        {label}</label>
    {/each}
  </section>

  <section>
    <h2>Selection</h2>
    {#each SELECTABLE as [option, label] (option)}
      <label class="check"><input type="checkbox" checked={snapshot[option]}
        onchange={(event) => actions.setDrawOption(option, event.currentTarget.checked)} />
        {label}</label>
    {/each}
  </section>
</div>
