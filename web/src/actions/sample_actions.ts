import type { StreetArea } from "../street_kinds";
import type { ViewerActionContext } from "./context";
import type { HouseActions } from "./house_actions";
import type { PoleRowActions } from "./pole_row_actions";
import type { RoadActions } from "./road_actions";

export const SAMPLES = ["town"] as const;
export type Sample = (typeof SAMPLES)[number];

export function sampleIn(search: string): Sample | null {
  return SAMPLES.find((sample) => sample === new URLSearchParams(search).get("sample")) ?? null;
}

const TOWN: StreetArea = { cornerX: -105, cornerY: -75, alongX: 1, alongY: 0, lengthM: 210, depthM: 150 };
const TOWN_SEED = 7;

/** Lays a whole town with the same edits a person would make. */
export class SampleActions {
  constructor(
    private readonly ctx: ViewerActionContext,
    private readonly road: Pick<RoadActions, "layStreets">,
    private readonly houses: Pick<HouseActions, "build">,
    private readonly poles: Pick<PoleRowActions, "layAlongAll">
  ) {}

  async open(_sample: Sample): Promise<void> {
    if (this.ctx.readSnapshot().road.scene.segmentCount > 0) return;
    this.road.layStreets(TOWN, TOWN_SEED);
    // The poles leave the driveways clear, so these come first.
    await this.houses.build();
    this.poles.layAlongAll();
  }
}
