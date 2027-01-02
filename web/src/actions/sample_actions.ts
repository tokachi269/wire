import { framePassed } from "../frames";
import { RESIDENTIAL_STREETS, type StreetArea } from "../street_kinds";
import type { ViewerActionContext } from "./context";
import type { HouseActions } from "./house_actions";
import type { PoleRowActions } from "./pole_row_actions";
import type { RoadActions } from "./road_actions";
import type { WorkspaceActions } from "./workspace_actions";
import type { ViewerSnapshot } from "../store/viewer";
import type { WorkspaceDocument } from "../store/workspace";

export const SAMPLES = ["town"] as const;
export type Sample = (typeof SAMPLES)[number];

export function sampleIn(search: string): Sample | null {
  return SAMPLES.find((sample) => sample === new URLSearchParams(search).get("sample")) ?? null;
}

const TOWN: StreetArea = {
  outline: [[-40, -135], [120, -115], [185, -10], [130, 110], [-60, 135], [-175, -70]],
  beyondM: 45
};
const TOWN_SEED = 4;
// No arterial round so small a town.
const TOWN_STREETS = { ...RESIDENTIAL_STREETS, streets: RESIDENTIAL_STREETS.streets.slice(1) };

/** How the page looks from the start, as changing the weather later draws the sky a second time. */
export const dressedForSample = (snapshot: ViewerSnapshot): ViewerSnapshot => ({
  ...snapshot,
  weather: "fair",
  showLeftPanel: false,
  showRightPanel: false,
  showGroundGrid: false,
  showBackboneOverlay: false
});

/** Lays a whole town with the same edits a person would make, or opens one that was laid that way. */
export class SampleActions {
  private saved: Promise<WorkspaceDocument | null> = Promise.resolve(null);

  constructor(
    private readonly ctx: ViewerActionContext,
    private readonly road: Pick<RoadActions, "layStreets">,
    private readonly houses: Pick<HouseActions, "build" | "entrances">,
    private readonly poles: Pick<PoleRowActions, "layAlongAll">,
    private readonly workspace: Pick<WorkspaceActions, "openRoads" | "openPoles">
  ) {}

  openFrom(saved: Promise<WorkspaceDocument | null>): void {
    this.saved = saved;
  }

  /** The streets and the houses come without waiting for the parts of the poles. */
  async open(_sample: Sample, parts: Promise<void> = Promise.resolve(), stood: () => void = () => undefined): Promise<void> {
    if (this.ctx.readSnapshot().road.scene.segmentCount > 0) return;
    this.ctx.store.update(dressedForSample);
    this.ctx.store.update((current) => ({ ...current, laying: { what: "streets", done: 0, of: 0 } }));
    await framePassed();
    const saved = await this.saved;
    const known = saved !== null && await this.workspace.openRoads(saved) ? saved : null;
    if (known === null) this.road.layStreets(TOWN, TOWN_SEED, TOWN_STREETS);
    this.ctx.store.update((current) => ({ ...current, laying: null }));
    const built = this.houses.build();
    const entrances = this.houses.entrances();
    await parts;
    // Another workspace may have been opened meanwhile.
    if (entrances.gone()) return;
    if (known === null || !await this.workspace.openPoles(known)) await this.poles.layAlongAll(entrances);
    stood();
    await built;
  }
}
