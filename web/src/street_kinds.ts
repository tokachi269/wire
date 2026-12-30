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
      longM: 190,
      shortM: 130,
      sections: [["urban-two-lane", 2], ["one-walk-two-lane", 1], ["gutter-two-lane", 1]],
      mostLeanRad: 0.2,
      mostOffCentre: 0.12
    }
  ],
  quarters: [
    {
      weight: 1,
      town: { like: "suburb" },
      streets: [{
        longM: 90,
        shortM: 37,
        sections: [["local-street", 3], ["narrow-street", 2], ["broad-street", 1]],
        mostLeanRad: 0.08,
        forms: [["straight", 1], ["curved", 2], ["stepped", 1], ["turned", 2], ["blind", 1, [["narrow-street", 1]]]]
      }]
    },
    {
      weight: 1,
      town: { like: "inner" },
      streets: [{
        longM: 68,
        shortM: 28,
        sections: [["narrow-street", 3], ["local-street", 2], ["alley", 2]],
        mostLeanRad: 0.14,
        mostOffCentre: 0.28,
        forms: [["curved", 4], ["crooked", 1], ["stepped", 2], ["turned", 1], ["blind", 3, [["alley", 2], ["narrow-street", 1]]]]
      }]
    },
    {
      weight: 1,
      town: { like: "estate" },
      streets: [{
        longM: 105,
        shortM: 35,
        sections: [["estate-street", 3], ["broad-street", 1]],
        mostLeanRad: 0,
        mostOffCentre: 0.06,
        forms: [["straight", 1], ["turned", 2], ["looped", 3]]
      }]
    },
    {
      weight: 0.6,
      town: { like: "villas" },
      streets: [{
        longM: 110,
        shortM: 45,
        sections: [["estate-street", 1], ["broad-street", 2]],
        mostLeanRad: 0.05,
        forms: [["straight", 1], ["curved", 3], ["turned", 1]]
      }]
    }
  ]
};

export function sectionsIn({ streets, quarters }: StreetPattern): Array<readonly [key: string, weight: number]> {
  return [...streets, ...quarters.flatMap((quarter) => quarter.streets)]
    .flatMap(({ sections, forms }) => [...sections, ...(forms ?? []).flatMap(([, , own]) => own ?? [])]);
}

export type StreetArea = Pick<StreetPlanInput, "outline" | "beyondM">;
