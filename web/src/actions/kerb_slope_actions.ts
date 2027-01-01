import type { HouseOpening } from "../houses";
import { isSloped, kerbSlopes, type KerbSlope } from "../kerb_slopes";
import type { RoadMeshData } from "../road";
import type { ViewerActionContext } from "./context";

/** Keeps the slopes against the kerbs where the roads are. They are drawn only, and never saved. */
export class KerbSlopeActions {
  private waysIn: readonly HouseOpening[] | null = null;
  private meshes: readonly RoadMeshData[] | null = null;
  private timer: ReturnType<typeof setTimeout> | null = null;
  private known = new Map<number, { openings: HouseOpening[]; drawnAs: RoadMeshData[]; slopes: KerbSlope[] }>();
  private readonly stop: () => void;

  constructor(private readonly ctx: ViewerActionContext) {
    this.stop = ctx.store.value.subscribe(({ houses, road }) => {
      if (houses.waysIn === this.waysIn && road.scene.surfaceMeshes === this.meshes) return;
      this.timer ??= setTimeout(() => {
        this.timer = null;
        this.follow();
      }, 0);
    });
  }

  dispose(): void {
    this.stop();
    if (this.timer !== null) clearTimeout(this.timer);
  }

  /** A road is asked about again only if it, or what opens on it, has changed. */
  private follow(): void {
    const { houses, road } = this.ctx.readSnapshot();
    const openings = houses.waysIn === this.waysIn ? null : byRoad(houses.waysIn.filter(isSloped), ([segment]) => segment);
    this.waysIn = houses.waysIn;
    this.meshes = road.scene.surfaceMeshes;
    if ((openings ?? this.known).size === 0 && this.known.size === 0) return;
    const meshes = byRoad(this.meshes, ({ ownerSegmentId }) => ownerSegmentId);
    const next: typeof this.known = new Map();
    const stale: number[] = [];
    for (const segment of (openings ?? this.known).keys()) {
      const before = this.known.get(segment);
      const wanted = openings?.get(segment) ?? before!.openings;
      const drawnAs = meshes.get(segment) ?? [];
      const same = before !== undefined && sameItems(before.drawnAs, drawnAs) &&
        (before.openings === wanted || JSON.stringify(before.openings) === JSON.stringify(wanted));
      next.set(segment, same ? before : { openings: wanted, drawnAs, slopes: [] });
      if (!same) stale.push(segment);
    }
    const gone = [...this.known.keys()].some((segment) => !next.has(segment));
    this.known = next;
    if (stale.length === 0 && !gone) return;
    const made = kerbSlopes(stale.flatMap((segment) => next.get(segment)!.openings), (asked) => this.ctx.bridge.kerbSteps(asked));
    for (const slope of made) next.get(slope.segment)!.slopes.push(slope);
    this.ctx.store.update((current) => ({ ...current, kerbSlopes: [...next.values()].flatMap(({ slopes }) => slopes) }));
  }
}

function byRoad<T>(items: readonly T[], roadOf: (item: T) => number): Map<number, T[]> {
  const sorted = new Map<number, T[]>();
  for (const item of items) {
    const same = sorted.get(roadOf(item));
    if (same === undefined) sorted.set(roadOf(item), [item]);
    else same.push(item);
  }
  return sorted;
}

const sameItems = <T>(a: readonly T[], b: readonly T[]): boolean => a.length === b.length && a.every((item, index) => item === b[index]);
