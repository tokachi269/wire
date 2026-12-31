import { buildInfo } from "./buildInfo";
import { decodeWorkspaceRecord, type WorkspaceDocument } from "./store/workspace";

export const SAVED_TOWN = "town.bin";

/** The sample town as the published page was built with it, or null where it has to be laid. */
export async function fetchSavedTown(): Promise<WorkspaceDocument | null> {
  // A page being worked on has to show what the roads and the poles come out as now.
  if (!import.meta.env.PROD) return null;
  try {
    const answer = await fetch(`${import.meta.env.BASE_URL}${SAVED_TOWN}?${encodeURIComponent(buildInfo.builtAt)}`);
    return answer.ok ? await openSavedTown(await answer.blob()) : null;
  } catch {
    return null;
  }
}

export async function openSavedTown(packed: Blob): Promise<WorkspaceDocument | null> {
  const record = await new Response(packed.stream().pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();
  return decodeWorkspaceRecord(new Uint8Array(record));
}
