// What a street looks like follows from these. docs/street_conditions.md says
// how, and which of them the houses share.

export interface StreetConditions {
  /** Year the area was built up. */
  developed: number;
  /** Year it is seen in. */
  now: number;
  /** 0 to 1: how soon things are cleaned, painted and laid again. */
  upkeep: number;
  /** 0 to 1: how much grows. */
  green: number;
}

export const SUBURB: StreetConditions = { developed: 1978, now: 2025, upkeep: 0.5, green: 0.5 };
