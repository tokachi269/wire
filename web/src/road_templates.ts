// The road cross sections this product offers. Core owns the RoadLayoutTemplate
// type, its validation and its IDs; what a road actually measures — lane and
// sidewalk widths, cross slopes, which lines are painted — is a product choice
// and lives here.
//
// `key` is a Web-side name for a preset. It never crosses into Core, is never
// saved, and is not used to decide whether two roads can connect: that is
// settled by the section contents Core compares.

/** What a road is for. It decides stop lines, crosswalks and corner cuts. */
export type RoadClass = "local" | "collector" | "arterial";
export type RoadStripFunction = "sidewalk" | "shoulder" | "carriageway" | "median";
export type RoadSurfaceStyle = "asphalt" | "sidewalk" | "curb" | "median";
export type RoadBoundaryRole = "outer_edge" | "curb" | "lane_divider" | "median_edge";
export type RoadMarkingRole =
  | "center_line"
  | "lane_separator"
  | "carriageway_edge"
  | "stop_line"
  | "crosswalk";
export type RoadMarkingStyle =
  | "white_solid"
  | "white_dashed"
  | "center_line"
  | "stop_line"
  | "crosswalk";

export interface RoadSectionStripInput {
  id: number;
  function: RoadStripFunction;
  widthM: number;
  crossSlope: number;
  surfaceStyle: RoadSurfaceStyle;
}

export interface RoadSectionLaneInput {
  id: number;
  stripId: number;
  lateralStartM: number;
  lateralEndM: number;
  /** 0 runs with the segment, 1 against it. */
  direction: 0 | 1;
}

/** `inside` and `outside` are toward and away from the carriageway. */
export type RoadMarkingPlacement = "center" | "inside" | "outside";

export interface RoadSectionMarkingInput {
  role: RoadMarkingRole;
  style: RoadMarkingStyle;
  placement: RoadMarkingPlacement;
}

/**
 * One corner of a boundary's cross section, measured from the edge datum — the
 * road-facing vertical face of whatever sits there. Lateral runs the way the
 * section does, left to right, and height is relative to the datum.
 */
export interface RoadProfilePointInput {
  lateralM: number;
  heightM: number;
  /** Surface of the face running to the next point. The last point has none. */
  faceStyle?: RoadSurfaceStyle;
}

export interface RoadSectionBoundaryInput {
  id: number;
  role: RoadBoundaryRole;
  profile: RoadProfilePointInput[];
  marking?: RoadSectionMarkingInput;
}

/** Nothing but a place to paint a line: no structure, no width taken. */
const paintedLine: RoadProfilePointInput[] = [{ lateralM: 0, heightM: 0 }];

/**
 * A curb. Its top face comes out of the walkway beside it rather than being
 * added to the road, so a 2.0m walkway with a 0.2m curb is still 2.0m wide.
 */
function curb(
  side: "left" | "right",
  widthM: number,
  heightM: number
): RoadProfilePointInput[] {
  return side === "left"
    ? [{ lateralM: -widthM, heightM, faceStyle: "curb" }, { lateralM: 0, heightM: 0 }]
    : [{ lateralM: 0, heightM: 0, faceStyle: "curb" }, { lateralM: widthM, heightM }];
}

/**
 * L型側溝, 三和コンクリート工業 鉄筋コンクリート L 250B
 * (JIS A 5371 推奨仕様 C-1 / JIS A 5372 推奨仕様 E-4), w=450mm.
 *
 * Reading the product table: w = b + a + c, the wall stands f above the
 * channel, the channel climbs 10% across a and the road-side lip 5% across c.
 * That reproduces the table's own h and i (55 + 0.10x250 = 80, +0.05x100 = 85).
 *
 * The wall top lands in the walkway and the channel and lip in the roadway, so
 * neither declared width grows. e and g describe the buried block, which the
 * visible section does not carry.
 */
const lsGutter = {
  wallTopM: 0.1, // b
  wallFaceM: 0.1, // f
  channelM: 0.25, // a
  channelGrade: 0.1, // 10%
  lipM: 0.1, // c
  lipGrade: 0.05 // 5%
};

function lGutter(side: "left" | "right"): RoadProfilePointInput[] {
  const channelDrop = -lsGutter.wallFaceM;
  const channelEnd = channelDrop + lsGutter.channelM * lsGutter.channelGrade;
  const lipEnd = channelEnd + lsGutter.lipM * lsGutter.lipGrade;
  const outward: RoadProfilePointInput[] = [
    { lateralM: -lsGutter.wallTopM, heightM: 0, faceStyle: "curb" },
    { lateralM: 0, heightM: 0, faceStyle: "curb" },
    { lateralM: 0, heightM: channelDrop, faceStyle: "curb" },
    { lateralM: lsGutter.channelM, heightM: channelEnd, faceStyle: "curb" },
    { lateralM: lsGutter.channelM + lsGutter.lipM, heightM: lipEnd }
  ];
  if (side === "left") return outward;
  return outward
    .map((point) => ({ lateralM: -point.lateralM, heightM: point.heightM }))
    .reverse()
    .map((point, index, all) => (index + 1 === all.length ? point : { ...point, faceStyle: "curb" as const }));
}

/** The same gutter where the road ends: its back stands on the outer end. */
function endGutter(side: "left" | "right"): RoadProfilePointInput[] {
  const inward = side === "left" ? lsGutter.wallTopM : -lsGutter.wallTopM;
  return lGutter(side).map((point) => ({ ...point, lateralM: point.lateralM + inward }));
}

export interface RoadSectionInput {
  roadClass: RoadClass;
  strips: RoadSectionStripInput[];
  laneBands: RoadSectionLaneInput[];
  /** One per gap between strips, plus the road's two outer ends. */
  boundaries: RoadSectionBoundaryInput[];
  /**
   * Where the segment alignment runs through the section, measured from the
   * left outer end looking along the segment. Every section here puts it on the
   * middle of the total width, which is what these roads mean; a section that
   * wanted the alignment somewhere else would say so here rather than have Core
   * infer it.
   */
  alignmentOffsetFromLeftM: number;
}

export interface RoadTemplatePreset {
  key: string;
  label: string;
  initial: boolean;
  parts: RoadSectionParts;
  section: RoadSectionInput;
  junctionCornerRadiusM: number;
}

const outerLine: RoadSectionMarkingInput = {
  role: "carriageway_edge",
  style: "white_solid",
  placement: "inside"
};
const centerLine: RoadSectionMarkingInput = {
  role: "center_line",
  style: "center_line",
  placement: "center"
};

export type RoadCarriagewayKey =
  | "local-street"
  | "two-lane"
  | "three-lane"
  | "median-two-lane"
  | "four-lane"
  | "six-lane";

export type RoadSideKey = "none" | "gutter" | "shoulder" | "sidewalk" | "shoulder-sidewalk";

export const ROAD_SIDES: ReadonlyArray<{ key: RoadSideKey; label: string }> = [
  { key: "none", label: "None" },
  { key: "gutter", label: "Gutter" },
  { key: "shoulder", label: "Shoulder" },
  { key: "sidewalk", label: "Sidewalk" },
  { key: "shoulder-sidewalk", label: "Shoulder + sidewalk" }
];

/** A section is a carriageway with one side chosen for its left and its right. */
export interface RoadSectionParts {
  carriageway: RoadCarriagewayKey;
  left: RoadSideKey;
  right: RoadSideKey;
}

interface RoadCarriageway {
  label: string;
  roadClass: RoadClass;
  junctionCornerRadiusM: number;
  strips: RoadSectionStripInput[];
  lanes: RoadSectionLaneInput[];
  /** One per gap between the strips above. */
  boundaries: RoadSectionBoundaryInput[];
}

// Strip and boundary IDs are fixed per part, so a section that comes back from
// a saved workspace can still be read as the parts it was made from.
const sideIds = {
  left: { end: 1, curb: 100, edge: 150, sidewalk: 10, shoulder: 15 },
  right: { end: 999, curb: 300, edge: 350, sidewalk: 90, shoulder: 95 }
};

function lanes(
  label: string,
  roadClass: RoadClass,
  against: number[],
  along: number[],
  dividers: Array<RoadSectionBoundaryInput>,
  widthM = 3.0,
  junctionCornerRadiusM = 4
): RoadCarriageway {
  const strips: RoadSectionStripInput[] = [];
  const bands: RoadSectionLaneInput[] = [];
  const add = (ids: number[], direction: 0 | 1, firstLaneId: number): void => {
    ids.forEach((id, index) => {
      strips.push({
        id,
        function: "carriageway",
        widthM,
        crossSlope: direction === 1 ? 0.02 : -0.02,
        surfaceStyle: "asphalt"
      });
      bands.push({
        id: firstLaneId + index * 10,
        stripId: id,
        lateralStartM: 0.0,
        lateralEndM: widthM,
        direction
      });
    });
  };
  add(against, 1, 1000);
  add(along, 0, 1100);
  return { label, roadClass, junctionCornerRadiusM, strips, lanes: bands, boundaries: dividers };
}

const dividers = (...ids: number[]): RoadSectionBoundaryInput[] =>
  ids.map((id) => ({ id, role: "lane_divider", profile: paintedLine, marking: centerLine }));

const twoLane = lanes("JP 2 lane", "collector", [20], [30], dividers(200));

const threeLane = lanes("JP 3 lane", "collector", [20], [30, 35], dividers(200, 250));
// The crown sits on the middle lane.
threeLane.strips[1].crossSlope = 0.0;

const medianTwoLane: RoadCarriageway = {
  ...twoLane,
  label: "JP 2 lane / median",
  strips: [
    twoLane.strips[0],
    { id: 25, function: "median", widthM: 2.0, crossSlope: 0.0, surfaceStyle: "median" },
    twoLane.strips[1]
  ],
  boundaries: [
    { id: 210, role: "median_edge", profile: curb("right", 0.2, 0.12) },
    { id: 220, role: "median_edge", profile: curb("left", 0.2, 0.12) }
  ]
};

const carriageways: Record<RoadCarriagewayKey, RoadCarriageway> = {
  "local-street": lanes(
    "JP local street",
    "local",
    [21],
    [31],
    [{ id: 200, role: "lane_divider", profile: paintedLine }],
    2.0,
    3
  ),
  "two-lane": twoLane,
  "three-lane": threeLane,
  "median-two-lane": medianTwoLane,
  "four-lane": lanes("JP 4 lane", "arterial", [20, 30], [40, 50], dividers(200, 210, 220)),
  "six-lane": lanes(
    "JP 6 lane",
    "arterial",
    [20, 30, 40],
    [50, 60, 70],
    dividers(200, 210, 220, 230, 240)
  )
};

/** What a composed section takes from one the user has already adjusted. */
export interface RoadSectionAdjustments {
  roadClass: RoadClass;
  sidewalkWidthM: number;
  laneWidthM: number;
  medianWidthM: number;
  hasCenterLine: boolean;
  hasOuterLines: boolean;
}

/** One side, ordered from the road's outer end towards the carriageway. */
function roadSide(
  side: "left" | "right",
  key: RoadSideKey
): { strips: RoadSectionStripInput[]; boundaries: RoadSectionBoundaryInput[] } {
  const ids = sideIds[side];
  const slope = side === "left" ? 1 : -1;
  const plainEnd: RoadSectionBoundaryInput = {
    id: ids.end,
    role: "outer_edge",
    profile: paintedLine
  };
  const sidewalk: RoadSectionStripInput = {
    id: ids.sidewalk,
    function: "sidewalk",
    widthM: 2.0,
    crossSlope: 0.01 * slope,
    surfaceStyle: "sidewalk"
  };
  const shoulder: RoadSectionStripInput = {
    id: ids.shoulder,
    function: "shoulder",
    widthM: 0.75,
    crossSlope: 0.02 * slope,
    surfaceStyle: "asphalt"
  };
  const edgeLine: RoadSectionBoundaryInput = {
    id: ids.edge,
    role: "outer_edge",
    profile: paintedLine,
    marking: outerLine
  };
  const gutter: RoadSectionBoundaryInput = {
    id: ids.curb,
    role: "curb",
    profile: lGutter(side)
  };
  switch (key) {
    case "none":
      return { strips: [], boundaries: [plainEnd] };
    case "gutter":
      return {
        strips: [],
        boundaries: [{ ...gutter, profile: endGutter(side), marking: outerLine }]
      };
    case "shoulder":
      return { strips: [shoulder], boundaries: [plainEnd, edgeLine] };
    case "sidewalk":
      return { strips: [sidewalk], boundaries: [plainEnd, { ...gutter, marking: outerLine }] };
    case "shoulder-sidewalk":
      return { strips: [sidewalk, shoulder], boundaries: [plainEnd, gutter, edgeLine] };
  }
}

export function composeRoadSection(
  parts: RoadSectionParts,
  adjusted?: RoadSectionAdjustments
): RoadSectionInput {
  const carriageway = carriageways[parts.carriageway];
  const left = roadSide("left", parts.left);
  const right = roadSide("right", parts.right);
  const widthOf = (strip: RoadSectionStripInput): number => {
    if (adjusted === undefined) return strip.widthM;
    const width =
      strip.function === "sidewalk"
        ? adjusted.sidewalkWidthM
        : strip.function === "carriageway"
          ? adjusted.laneWidthM
          : strip.function === "median"
            ? adjusted.medianWidthM
            : strip.widthM;
    return width > 0 ? width : strip.widthM;
  };
  const strips = [...left.strips, ...carriageway.strips, ...[...right.strips].reverse()].map(
    (strip) => ({ ...strip, widthM: widthOf(strip) })
  );
  const boundaries = [
    ...left.boundaries,
    ...carriageway.boundaries,
    ...[...right.boundaries].reverse()
  ].map((boundary) => {
    if (adjusted === undefined) return boundary;
    if (boundary.role === "lane_divider") {
      return { ...boundary, marking: adjusted.hasCenterLine ? centerLine : undefined };
    }
    return boundary.marking === outerLine && !adjusted.hasOuterLines
      ? { ...boundary, marking: undefined }
      : boundary;
  });
  return {
    roadClass: adjusted?.roadClass ?? carriageway.roadClass,
    strips,
    laneBands: carriageway.lanes.map((lane) => ({
      ...lane,
      lateralEndM: strips.find((strip) => strip.id === lane.stripId)!.widthM
    })),
    boundaries,
    // Only strips carry layout width; a boundary's structure reaches into them.
    alignmentOffsetFromLeftM: strips.reduce((sum, strip) => sum + strip.widthM, 0) / 2
  };
}

const BOUNDARY_ROLE_CURB = 1;

/** The parts a registered section was made from, or null when it was not. */
export function roadSectionParts(section: {
  strips: ReadonlyArray<{ id: number }>;
  boundaries: ReadonlyArray<{ id: number; role: number }>;
}): RoadSectionParts | null {
  const stripIds = section.strips.map((strip) => strip.id);
  const sideOf = (side: "left" | "right"): RoadSideKey => {
    const ids = sideIds[side];
    const sidewalk = stripIds.includes(ids.sidewalk);
    const shoulder = stripIds.includes(ids.shoulder);
    if (sidewalk) return shoulder ? "shoulder-sidewalk" : "sidewalk";
    if (shoulder) return "shoulder";
    const end = section.boundaries.at(side === "left" ? 0 : -1);
    return end?.role === BOUNDARY_ROLE_CURB ? "gutter" : "none";
  };
  const left = sideOf("left");
  const right = sideOf("right");
  for (const carriageway of Object.keys(carriageways) as RoadCarriagewayKey[]) {
    const parts = { carriageway, left, right };
    const candidate = composeRoadSection(parts);
    if (
      candidate.strips.map((strip) => strip.id).join() === stripIds.join() &&
      candidate.boundaries.map((boundary) => boundary.id).join() ===
        section.boundaries.map((boundary) => boundary.id).join()
    ) {
      return parts;
    }
  }
  return null;
}

export function roadCarriagewayCornerRadiusM(key: RoadCarriagewayKey): number {
  return carriageways[key].junctionCornerRadiusM;
}

function sameParts(a: RoadSectionParts, b: RoadSectionParts): boolean {
  return a.carriageway === b.carriageway && a.left === b.left && a.right === b.right;
}

export function roadSectionPartsLabel(parts: RoadSectionParts): string {
  const preset = ROAD_TEMPLATE_PRESETS.find((candidate) => sameParts(candidate.parts, parts));
  if (preset !== undefined) return preset.label;
  const sideLabel = (key: RoadSideKey): string =>
    ROAD_SIDES.find((side) => side.key === key)!.label.toLowerCase();
  return `${carriageways[parts.carriageway].label} / ${sideLabel(parts.left)} | ${sideLabel(parts.right)}`;
}

export interface SeededRoadSections {
  labels: Record<number, string>;
  junctionCornerRadiusDefaults: Record<number, number>;
  initialId: number;
}

/**
 * Registers the catalogue into a road state that has none, and reports the IDs
 * Core assigned. Callers hold those IDs; nothing here assumes what they will be.
 * Returns the reason on the first rejection so the caller can discard the state.
 */
export function seedRoadSections(
  addRoadLayoutTemplate: (
    section: RoadSectionInput
  ) => { ok: boolean; error: string; roadLayoutTemplateId?: number }
): { ok: true; sections: SeededRoadSections } | { ok: false; error: string } {
  const labels: Record<number, string> = {};
  const junctionCornerRadiusDefaults: Record<number, number> = {};
  let initialId = 0;
  for (const preset of ROAD_TEMPLATE_PRESETS) {
    const result = addRoadLayoutTemplate(preset.section);
    if (!result.ok || result.roadLayoutTemplateId === undefined) {
      return { ok: false, error: `road section "${preset.label}": ${result.error}` };
    }
    labels[result.roadLayoutTemplateId] = preset.label;
    junctionCornerRadiusDefaults[result.roadLayoutTemplateId] =
      preset.junctionCornerRadiusM;
    if (preset.initial) initialId = result.roadLayoutTemplateId;
  }
  return {
    ok: true,
    sections: { labels, junctionCornerRadiusDefaults, initialId }
  };
}

function preset(
  key: string,
  label: string,
  carriageway: RoadCarriagewayKey,
  left: RoadSideKey,
  right: RoadSideKey,
  initial = false
): RoadTemplatePreset {
  const parts = { carriageway, left, right };
  return {
    key,
    label,
    initial,
    parts,
    section: composeRoadSection(parts),
    junctionCornerRadiusM: roadCarriagewayCornerRadiusM(carriageway)
  };
}

export const ROAD_TEMPLATE_PRESETS: readonly RoadTemplatePreset[] = [
  preset("urban-two-lane", "JP 2 lane", "two-lane", "sidewalk", "sidewalk", true),
  preset("three-lane", "JP 3 lane", "three-lane", "sidewalk", "sidewalk"),
  preset("no-left-sidewalk", "JP 2 lane / no left sidewalk", "two-lane", "none", "sidewalk"),
  preset("median-two-lane", "JP 2 lane / median", "median-two-lane", "sidewalk", "sidewalk"),
  preset("shouldered-two-lane", "JP 2 lane / shoulder", "two-lane", "shoulder-sidewalk", "shoulder-sidewalk"),
  preset("shouldered-four-lane", "JP 4 lane / shoulder", "four-lane", "shoulder-sidewalk", "shoulder-sidewalk"),
  preset("shouldered-six-lane", "JP 6 lane / shoulder", "six-lane", "shoulder-sidewalk", "shoulder-sidewalk"),
  preset("local-street", "JP local street", "local-street", "gutter", "gutter")
];
