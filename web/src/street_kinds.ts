import type { TownKind } from "./houses";

export interface StreetChoiceInput {
  roadLayoutTemplateId: number;
  cornerRadiusM: number;
  weight: number;
}

export type StreetForm = "straight" | "curved" | "crooked" | "stepped" | "turned" | "looped" | "blind";

export interface StreetRankInput {
  longM: number;
  shortM: number;
  choices: StreetChoiceInput[];
  mostLeanRad: number;
  mostOffCentre: number;
  forms: Array<{ form: StreetForm; weight: number; choices: StreetChoiceInput[] }>;
}

export interface StreetQuarterInput {
  weight: number;
  ranks: StreetRankInput[];
}

/** A part of the area and the place of its kind in `quarters`. */
export interface PlannedQuarter {
  kind: number;
  outline: Array<[number, number]>;
}

export interface StreetPlanInput {
  /** Convex, counterclockwise. */
  outline: Array<[number, number]>;
  /** How far each side goes on past the corner it ends at. */
  beyondM: number;
  seed: number;
  ranks: StreetRankInput[];
  quarters: StreetQuarterInput[];
}

export interface RefusedStreet {
  startX: number;
  startY: number;
  endX: number;
  endY: number;
  why: string;
}

/** Presets by key, with how often each is drawn against the others. */
export type StreetSections = ReadonlyArray<readonly [key: string, weight: number]>;

export interface StreetKind {
  longM: number;
  shortM: number;
  sections: StreetSections;
  mostLeanRad?: number;
  mostOffCentre?: number;
  /** With sections of their own, or those above. */
  forms?: ReadonlyArray<readonly [form: StreetForm, weight: number, sections?: StreetSections]>;
}

export interface StreetQuarter {
  weight: number;
  streets: readonly StreetKind[];
  /** What the houses there are like. */
  town: TownKind;
}

export interface StreetPattern {
  /** Widest first. */
  streets: readonly StreetKind[];
  quarters: readonly StreetQuarter[];
}

/** docs/road/street_design.md says what each quarter is; its numbers are by eye. */
export const RESIDENTIAL_STREETS: StreetPattern = {
  streets: [
    { longM: 520, shortM: 520, sections: [["shouldered-four-lane", 1]] },
    {
      longM: 250,
      shortM: 175,
      sections: [["urban-two-lane", 2], ["one-walk-two-lane", 1], ["gutter-two-lane", 1]],
      mostLeanRad: 0.2,
      mostOffCentre: 0.12
    }
  ],
  // One town throughout: its parts differ by degrees, never in kind.
  quarters: [
    {
      weight: 2,
      town: { like: "suburb" },
      streets: [{
        longM: 84,
        shortM: 35,
        sections: [["narrow-street", 8], ["local-street", 4], ["alley", 5], ["broad-street", 1]],
        mostLeanRad: 0.08,
        mostOffCentre: 0.08,
        forms: [["straight", 2], ["curved", 2], ["stepped", 1], ["turned", 2],
          ["blind", 2, [["alley", 2], ["narrow-street", 1], ["path", 1]]], ["straight", 1.5, [["path", 1]]]]
      }]
    },
    {
      weight: 1,
      town: { like: "suburb", lot: 104, front: 6.9, coverage: 0.54, green: 0.55, upkeep: 0.42 },
      streets: [{
        longM: 74,
        shortM: 31,
        sections: [["narrow-street", 3], ["alley", 3], ["local-street", 1]],
        mostLeanRad: 0.12,
        mostOffCentre: 0.2,
        forms: [["curved", 3], ["crooked", 1], ["stepped", 2], ["turned", 1],
          ["blind", 3, [["alley", 3], ["path", 2], ["narrow-street", 1]]], ["straight", 2, [["path", 1]]]]
      }]
    },
    {
      weight: 1,
      town: { like: "suburb", lot: 142, front: 8.4, green: 0.6, upkeep: 0.58 },
      streets: [{
        longM: 95,
        shortM: 38,
        sections: [["local-street", 4], ["narrow-street", 5], ["alley", 2], ["broad-street", 1]],
        mostLeanRad: 0.05,
        mostOffCentre: 0.05,
        forms: [["straight", 3], ["curved", 1], ["turned", 2]]
      }]
    }
  ]
};

export function sectionsIn({ streets, quarters }: StreetPattern): Array<readonly [key: string, weight: number]> {
  return [...streets, ...quarters.flatMap((quarter) => quarter.streets)]
    .flatMap(({ sections, forms }) => [...sections, ...(forms ?? []).flatMap(([, , own]) => own ?? [])]);
}

export type StreetArea = Pick<StreetPlanInput, "outline" | "beyondM">;
