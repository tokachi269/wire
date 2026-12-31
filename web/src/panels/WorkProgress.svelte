<script lang="ts">
  import { PROGRESS_LABELS } from "../labels";
  import type { Progress, ViewerSnapshot } from "../store/viewer";

  let { snapshot }: { snapshot: ViewerSnapshot } = $props();

  const running: Progress[] = $derived([
    ...(snapshot.opening ? [{ what: "parts" as const, done: 0, of: 0 }] : []),
    ...(snapshot.laying === null ? [] : [snapshot.laying]),
    ...(snapshot.houses.working === null
      ? []
      : [{ what: "houses" as const, done: snapshot.houses.working.built, of: snapshot.houses.working.of }])
  ]);
</script>

{#if running.length > 0}
  <div class="work-progress" role="status">
    {#each running as { what, done, of } (what)}
      <div>
        <span>{PROGRESS_LABELS[what].label}</span>
        {#if of > 0}<strong>{done} / {of}{PROGRESS_LABELS[what].unit}</strong>{/if}
        <progress max={of || undefined} value={of > 0 ? done : undefined}></progress>
      </div>
    {/each}
  </div>
{/if}
