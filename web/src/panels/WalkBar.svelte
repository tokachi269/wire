<script lang="ts">
  import { ArrowUp, X } from "@lucide/svelte";
  import type { ViewerActions } from "../actions/viewer";
  import { WALK_LABELS } from "../labels";
  import type { WalkStyle } from "../store/viewer";

  let { actions, walking }: { actions: ViewerActions; walking: WalkStyle } = $props();
  const styles = Object.entries(WALK_LABELS) as Array<[WalkStyle, { label: string; title: string }]>;
</script>

<div class="walk-ahead">
  <button type="button" aria-label="前へ進む"
    onpointerdown={() => actions.setWalkAhead(true)}
    onpointerup={() => actions.setWalkAhead(false)}
    onpointercancel={() => actions.setWalkAhead(false)}
    onpointerleave={() => actions.setWalkAhead(false)}
    oncontextmenu={(event) => event.preventDefault()}
  ><ArrowUp size={28} aria-hidden="true" /></button>
</div>

<div class="session-controls walk-bar" role="group" aria-label="歩き方">
  {#each styles as [style, { label, title }] (style)}
    <button class="secondary" class:active={walking === style} type="button" {title} aria-pressed={walking === style}
      onclick={() => actions.setWalking(style)}>{label}</button>
  {/each}
  <button class="secondary" type="button" title="Esc" onclick={() => actions.setWalking(null)}>
    <X size={17} aria-hidden="true" />終わる
  </button>
  <span class="walk-keys">W A S D で歩く / マウスで見回す(M で放す) / Shift で速く / Tab で拡大 / H で欄を隠す / Esc で上へ戻る</span>
</div>
