<script lang="ts">
  import type { ViewerActions } from "../actions/viewer";
  import { DISTRICTS, type District } from "../houses";
  import { DISTRICT_LABELS } from "../labels";
  import type { ViewerSnapshot } from "../store/viewer";

  interface Props {
    actions: ViewerActions;
    snapshot: ViewerSnapshot;
  }

  let { actions, snapshot }: Props = $props();
</script>

<section class="road-panel">
  <div class="draw-panel-head">
    <p class="panel-label">HOUSES</p>
    <strong class="point-count">{snapshot.houses.lots.length}区画</strong>
  </div>
  <label class="check"><input type="checkbox" checked={snapshot.houses.built}
    onchange={(event) => actions.setHousesBuilt(event.currentTarget.checked)} />道路に囲まれた街区に家を建てる</label>
  <label><span>街の型</span><select value={snapshot.houses.areas.length > 0 ? "" : snapshot.houses.district}
    onchange={(event) => actions.setDistrict(event.currentTarget.value as District)}>
    {#if snapshot.houses.areas.length > 0}<option value="">場所ごとに違う</option>{/if}
    {#each DISTRICTS as district}<option value={district}>{DISTRICT_LABELS[district]}</option>{/each}
  </select></label>
  {#if snapshot.houses.error}
    <p class="road-preview-issue">{snapshot.houses.error}</p>
  {/if}
</section>
