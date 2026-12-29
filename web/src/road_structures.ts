import type { RoadSurfaceStyle } from "./road_templates";

export type RoadStructureKind = "elevated" | "cutting" | "tunnel";
export type RoadCarrier = "ground" | RoadStructureKind;

export interface RoadStructureInput {
  kind: RoadStructureKind;
  /** From the edge of the road outwards and round to its underside or ceiling. */
  contour: Array<{ lateralM: number; heightM: number }>;
  material: RoadSurfaceStyle;
  headroomBelowM: number;
  piers: { spacingM: number; columnWidthM: number; clearM: number; reachM: number };
}

const NO_PIERS = { spacingM: 0, columnWidthM: 0, clearM: 0, reachM: 0 };

// Chosen by eye, except the 4.5 m clear below a bridge.
const STRUCTURES: Record<RoadStructureKind, RoadStructureInput> = {
  elevated: {
    kind: "elevated",
    contour: [
      { lateralM: 0, heightM: 0 },
      { lateralM: 0, heightM: 0.9 },
      { lateralM: 0.25, heightM: 0.9 },
      { lateralM: 0.35, heightM: -0.25 },
      { lateralM: 0, heightM: -0.5 },
      { lateralM: 0, heightM: -1.2 }
    ],
    material: "concrete",
    headroomBelowM: 4.5,
    piers: { spacingM: 30, columnWidthM: 2, clearM: 0.5, reachM: 15 }
  },
  cutting: { kind: "cutting", contour: [], material: "concrete", headroomBelowM: 0, piers: NO_PIERS },
  tunnel: {
    kind: "tunnel",
    contour: [{ lateralM: 0, heightM: 0 }, { lateralM: 0, heightM: 5.5 }],
    material: "concrete",
    headroomBelowM: 0,
    piers: NO_PIERS
  }
};

/** What a road can be carried by, and how far from the ground it is then drawn. */
export const ROAD_CARRIERS: Array<{ key: RoadCarrier; label: string; heightM: number }> = [
  { key: "ground", label: "Ground", heightM: 0 },
  { key: "elevated", label: "Elevated", heightM: 7 },
  { key: "cutting", label: "Cutting", heightM: -5 },
  { key: "tunnel", label: "Tunnel", heightM: -9 }
];

export function roadStructure(carrier: RoadCarrier): RoadStructureInput | null {
  return carrier === "ground" ? null : STRUCTURES[carrier];
}
