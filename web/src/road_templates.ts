// The road cross sections this product offers. Core owns the RoadLayoutTemplate
// type, its validation and its IDs; what a road actually measures — lane and
// sidewalk widths, cross slopes, which lines are painted — is a product choice
// and lives here.
//
// `key` is a Web-side name for a preset. It never crosses into Core, is never
// saved, and is not used to decide whether two roads can connect: that is
// settled by the section contents Core compares.

/** What a road is for. It decides stop lines, crosswalks and corner cuts. */
export type RoadClass = "local" | "collector" | "arterial" | "ramp" | "motorway";

export const ROAD_CLASSES: ReadonlyArray<{ key: RoadClass; label: string }> = [
  { key: "local", label: "Local" },
  { key: "collector", label: "Collector" },
  { key: "arterial", label: "Arterial" },
  { key: "ramp", label: "Ramp" },
  { key: "motorway", label: "Motorway" }
];

export type RoadStripFunction = "sidewalk" | "shoulder" | "carriageway" | "median";
export type RoadSurfaceStyle = "asphalt" | "sidewalk" | "curb" | "median" | "concrete";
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

/** `dashM` and `gapM` are 0 for an unbroken line, `pairGapM` for a single one. */
export interface RoadLinePaintInput {
  widthM: number;
  dashM: number;
  gapM: number;
  pairGapM: number;
}

export interface RoadSectionMarkingInput {
  role: RoadMarkingRole;
  style: RoadMarkingStyle;
  placement: RoadMarkingPlacement;
  paint: RoadLinePaintInput;
}

/** What the road paints where it enters a junction, measured from its mouth. */
export interface RoadJunctionPaintInput {
  stopLineStyle: RoadMarkingStyle;
  crosswalkStyle: RoadMarkingStyle;
  stopLineWidthM: number;
  stopLineFromMouthM: number;
  stopLineBeforeCrosswalkM: number;
  crosswalkFromMouthM: number;
  crosswalkDepthM: number;
  stripeWidthM: number;
  stripeGapM: number;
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

/** Where the edge of a road steps down for vehicles to cross it. */
export interface RoadEdgeOpening {
  lengthM: number;
  edgeStepM: number;
  rampM: number;
}

/** docs/road/street_design.md says where the step comes from; one block makes the ramp. */
export const DRIVEWAY: RoadEdgeOpening = { lengthM: 4.0, edgeStepM: 0.05, rampM: 0.6 };

/** One length of something modelled, standing in for the swept face of a profile. */
export interface RoadRunShapeInput {
  name: string;
  material: RoadSurfaceStyle;
  lengthM: number;
  roundingM: number;
  contour: Array<{ lateralM: number; heightM: number }>;
  vertices: number[];
  normals: number[];
  uv0: number[];
  indices: number[];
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
  const batterM = 0.02;
  return side === "left"
    ? [
        { lateralM: -widthM, heightM, faceStyle: "curb" },
        { lateralM: -batterM, heightM, faceStyle: "curb" },
        { lateralM: 0, heightM: 0 }
      ]
    : [
        { lateralM: 0, heightM: 0, faceStyle: "curb" },
        { lateralM: batterM, heightM, faceStyle: "curb" },
        { lateralM: widthM, heightM }
      ];
}

interface GutterShape {
  /** Width of the top, which lies in the walkway. */
  topM: number;
  faceM: number;
  /** How far the foot of the face stands out from its top. */
  batterM: number;
  /** Width and grade of each part of the channel, from the face outwards. */
  channel: ReadonlyArray<readonly [widthM: number, grade: number]>;
}

/**
 * L型側溝, 三和コンクリート工業 鉄筋コンクリート L 250B
 * (JIS A 5371 推奨仕様 C-1 / JIS A 5372 推奨仕様 E-4), w=450mm.
 */
const streetGutter: GutterShape = {
  topM: 0.1,
  faceM: 0.1,
  batterM: 0,
  channel: [
    [0.25, 0.1],
    [0.1, 0.05]
  ]
};

/** L型側溝 PL3 B500-H150, 長野県 標準設計 第2編. A walkway kerb stands 15cm or more. */
const walkwayGutter: GutterShape = {
  topM: 0.15,
  faceM: 0.15,
  batterM: 0.015,
  channel: [[0.5, 0.06]]
};

function lGutter(side: "left" | "right", shape: GutterShape): RoadProfilePointInput[] {
  const outward: RoadProfilePointInput[] = [
    { lateralM: -shape.topM, heightM: 0, faceStyle: "curb" },
    { lateralM: 0, heightM: 0, faceStyle: "curb" }
  ];
  let lateralM = shape.batterM;
  let heightM = -shape.faceM;
  for (const [widthM, grade] of shape.channel) {
    outward.push({ lateralM, heightM, faceStyle: "curb" });
    lateralM += widthM;
    heightM += widthM * grade;
  }
  outward.push({ lateralM, heightM });
  if (side === "left") return outward;
  return outward
    .map((point) => ({ lateralM: -point.lateralM, heightM: point.heightM }))
    .reverse()
    .map((point, index, all) => (index + 1 === all.length ? point : { ...point, faceStyle: "curb" as const }));
}

/** The same gutter where the road ends: its back stands on the outer end. */
function endGutter(side: "left" | "right"): RoadProfilePointInput[] {
  const inward = side === "left" ? streetGutter.topM : -streetGutter.topM;
  return lGutter(side, streetGutter).map((point) => ({ ...point, lateralM: point.lateralM + inward }));
}

export interface RoadSectionInput {
  roadClass: RoadClass;
  strips: RoadSectionStripInput[];
  laneBands: RoadSectionLaneInput[];
  /** One per gap between strips, plus the road's two outer ends. */
  boundaries: RoadSectionBoundaryInput[];
  junctionPaint: RoadJunctionPaintInput;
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

const line = (widthM: number, dashM = 0, gapM = 0, pairGapM = 0): RoadLinePaintInput => ({
  widthM,
  dashM,
  gapM,
  pairGapM
});

// The sizes below and where they come from are in docs/road/street_design.md.
const outerLine: RoadSectionMarkingInput = {
  role: "carriageway_edge",
  style: "white_solid",
  placement: "inside",
  paint: line(0.15)
};
/** Between two lanes running the same way. */
export const LANE_LINE: RoadSectionMarkingInput = {
  role: "lane_separator",
  style: "white_dashed",
  placement: "center",
  paint: line(0.15, 6, 9)
};
const centerLine = (laneCount: number): RoadSectionMarkingInput => ({
  role: "center_line",
  style: "center_line",
  placement: "center",
  paint: laneCount < 3 ? line(0.15, 5, 5) : laneCount === 3 ? line(0.2) : line(0.15, 0, 0, 0.15)
});
const LEAST_WIDTH_WITH_LINES_M = 5.5;

const junctionPaint = (laneCount: number): RoadJunctionPaintInput => ({
  stopLineStyle: "stop_line",
  crosswalkStyle: "crosswalk",
  stopLineWidthM: 0.45,
  stopLineFromMouthM: 0.3,
  stopLineBeforeCrosswalkM: 2,
  crosswalkFromMouthM: 0.6,
  crosswalkDepthM: laneCount < 4 ? 3 : 4,
  stripeWidthM: 0.45,
  stripeGapM: 0.45
});

/** The lines that belong between the strips of a section, by boundary. */
export function roadSectionLines(
  section: {
    strips: ReadonlyArray<{ id: number; function: RoadStripFunction }>;
    lanes: ReadonlyArray<{ stripId: number; direction: 0 | 1 }>;
    boundaries: ReadonlyArray<{ id: number }>;
  },
  wanted: { between: boolean; outer: boolean }
): Map<number, RoadSectionMarkingInput> {
  const lines = new Map<number, RoadSectionMarkingInput>();
  const directionAt = (index: number): 0 | 1 | undefined =>
    section.lanes.find((lane) => lane.stripId === section.strips[index]?.id)?.direction;
  const carriageway = (index: number): boolean =>
    section.strips[index]?.function === "carriageway";
  section.boundaries.forEach(({ id }, index) => {
    const before = directionAt(index - 1);
    const after = directionAt(index);
    if (before !== undefined && after !== undefined) {
      if (wanted.between)
        lines.set(id, before === after ? LANE_LINE : centerLine(section.lanes.length));
      return;
    }
    const beside = section.strips[carriageway(index - 1) ? index : index - 1];
    if (carriageway(index - 1) !== carriageway(index) && beside?.function !== "median" && wanted.outer)
      lines.set(id, outerLine);
  });
  return lines;
}

export type RoadCarriagewayKey =
  | "path"
  | "alley"
  | "narrow-street"
  | "local-street"
  | "one-way-street"
  | "broad-street"
  | "estate-street"
  | "two-lane"
  | "three-lane"
  | "median-two-lane"
  | "four-lane"
  | "median-four-lane"
  | "six-lane"
  | "motorway-two-lane"
  | "ramp";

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

interface RoadShoulder {
  widthM: number;
  crossSlope: number;
}

interface RoadCarriageway {
  label: string;
  roadClass: RoadClass;
  junctionCornerRadiusM: number;
  strips: RoadSectionStripInput[];
  lanes: RoadSectionLaneInput[];
  /** One per gap between the strips above. */
  boundaries: RoadSectionBoundaryInput[];
  shoulders?: { left: RoadShoulder; right: RoadShoulder };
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

/** Traffic both ways over one strip, which is too narrow to be divided. */
function sharedLane(label: string, laneStripId: number, widthM: number, junctionCornerRadiusM: number): RoadCarriageway {
  const road = lanes(label, "local", [], [laneStripId], [], widthM, junctionCornerRadiusM);
  const [along] = road.lanes;
  return {
    ...road,
    lanes: [
      { ...along, id: 1000, lateralEndM: widthM / 2, direction: 1 },
      { ...along, lateralStartM: widthM / 2 }
    ]
  };
}

const dividers = (...ids: number[]): RoadSectionBoundaryInput[] =>
  ids.map((id) => ({ id, role: "lane_divider", profile: paintedLine }));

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

const fourLane = lanes("JP 4 lane", "arterial", [20, 30], [40, 50], dividers(200, 210, 220));

/** Wide enough for a turning lane to be taken out of the median. */
const medianFourLane: RoadCarriageway = {
  ...fourLane,
  label: "JP 4 lane / median",
  strips: [
    ...fourLane.strips.slice(0, 2),
    { id: 25, function: "median", widthM: 4.0, crossSlope: 0.0, surfaceStyle: "median" },
    ...fourLane.strips.slice(2)
  ],
  boundaries: [
    ...dividers(200),
    { id: 240, role: "median_edge", profile: curb("right", 0.2, 0.12) },
    { id: 250, role: "median_edge", profile: curb("left", 0.2, 0.12) },
    ...dividers(220)
  ]
};

/** All one way, so it falls to one side and its shoulders differ. */
function oneWay(carriageway: RoadCarriageway, besideTrafficM: number, farM: number): RoadCarriageway {
  const crossSlope = carriageway.strips[0].crossSlope;
  return {
    ...carriageway,
    shoulders: { left: { widthM: farM, crossSlope }, right: { widthM: besideTrafficM, crossSlope } }
  };
}

const carriageways: Record<RoadCarriagewayKey, RoadCarriageway> = {
  path: sharedLane("JP path 1.8 m", 45, 1.8, 1),
  alley: sharedLane("JP alley 2.7 m", 43, 2.7, 2),
  "narrow-street": sharedLane("JP narrow street 3.6 m", 44, 3.6, 2),
  "broad-street": lanes("JP street 5 m", "local", [23], [37], dividers(200), 2.5, 3),
  "estate-street": lanes("JP street 6 m", "local", [24], [38], dividers(200), 3.0, 3),
  "local-street": lanes(
    "JP local street",
    "local",
    [21],
    [31],
    dividers(200),
    2.0,
    3
  ),
  "one-way-street": lanes("JP one-way street", "local", [], [33], [], 4.0, 3),
  "two-lane": twoLane,
  "three-lane": threeLane,
  "median-two-lane": medianTwoLane,
  "four-lane": fourLane,
  "median-four-lane": medianFourLane,
  "six-lane": lanes(
    "JP 6 lane",
    "arterial",
    [20, 30, 40],
    [50, 60, 70],
    dividers(200, 210, 220, 230, 240)
  ),
  "motorway-two-lane": oneWay(
    lanes("JP motorway 2 lane", "motorway", [], [22, 32], dividers(200), 3.5),
    1.75,
    0.75
  ),
  "ramp": oneWay(lanes("JP ramp", "ramp", [], [42], [], 3.5), 1.25, 0.75)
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
  key: RoadSideKey,
  ownShoulder?: RoadShoulder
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
    widthM: ownShoulder?.widthM ?? 0.75,
    crossSlope: ownShoulder?.crossSlope ?? 0.02 * slope,
    surfaceStyle: "asphalt"
  };
  const edgeLine: RoadSectionBoundaryInput = {
    id: ids.edge,
    role: "outer_edge",
    profile: paintedLine
  };
  const gutter: RoadSectionBoundaryInput = {
    id: ids.curb,
    role: "curb",
    profile: lGutter(side, walkwayGutter)
  };
  switch (key) {
    case "none":
      return { strips: [], boundaries: [plainEnd] };
    case "gutter":
      return {
        strips: [],
        boundaries: [{ ...gutter, profile: endGutter(side) }]
      };
    case "shoulder":
      return { strips: [shoulder], boundaries: [plainEnd, edgeLine] };
    case "sidewalk":
      return { strips: [sidewalk], boundaries: [plainEnd, gutter] };
    case "shoulder-sidewalk":
      return { strips: [sidewalk, shoulder], boundaries: [plainEnd, gutter, edgeLine] };
  }
}

export function composeRoadSection(
  parts: RoadSectionParts,
  adjusted?: RoadSectionAdjustments
): RoadSectionInput {
  const carriageway = carriageways[parts.carriageway];
  const left = roadSide("left", parts.left, carriageway.shoulders?.left);
  const right = roadSide("right", parts.right, carriageway.shoulders?.right);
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
  // Rain has to reach the only gutter there is.
  const drainsLeft = carriageway.strips.length === 1 && carriageway.shoulders === undefined &&
    parts.right === "none" && parts.left !== "none";
  const carriagewayStrips = drainsLeft
    ? carriageway.strips.map((strip) => ({ ...strip, crossSlope: Math.abs(strip.crossSlope) }))
    : carriageway.strips;
  const strips = [...left.strips, ...carriagewayStrips, ...[...right.strips].reverse()].map(
    (strip) => ({ ...strip, widthM: widthOf(strip) })
  );
  const boundaries = [
    ...left.boundaries,
    ...carriageway.boundaries,
    ...[...right.boundaries].reverse()
  ];
  const carriagewayWidthM = strips
    .filter((strip) => strip.function === "carriageway")
    .reduce((sum, strip) => sum + strip.widthM, 0);
  const wide = carriagewayWidthM >= LEAST_WIDTH_WITH_LINES_M && carriageway.roadClass !== "local";
  const shouldered = strips.some((strip) => strip.function === "shoulder");
  // A road that simply ends beside its lanes has no edge to paint until asked.
  const open = new Set(
    [parts.left === "none" ? sideIds.left.end : 0, parts.right === "none" ? sideIds.right.end : 0]
  );
  const lines = roadSectionLines(
    { strips, lanes: carriageway.lanes, boundaries },
    {
      between: adjusted?.hasCenterLine ?? wide,
      outer: adjusted?.hasOuterLines ?? (wide || shouldered)
    }
  );
  return {
    roadClass: adjusted?.roadClass ?? carriageway.roadClass,
    strips,
    laneBands: carriageway.lanes.map((lane) => {
      const widthIn = (all: readonly RoadSectionStripInput[]) => all.find((strip) => strip.id === lane.stripId)!.widthM;
      const scale = widthIn(strips) / widthIn(carriageway.strips);
      return { ...lane, lateralStartM: lane.lateralStartM * scale, lateralEndM: lane.lateralEndM * scale };
    }),
    boundaries: boundaries.map((boundary) => ({
      ...boundary,
      marking: open.has(boundary.id) ? undefined : lines.get(boundary.id)
    })),
    junctionPaint: junctionPaint(carriageway.lanes.length),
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
  preset("median-four-lane", "JP 4 lane / median", "median-four-lane", "shoulder-sidewalk", "shoulder-sidewalk"),
  preset("shouldered-six-lane", "JP 6 lane / shoulder", "six-lane", "shoulder-sidewalk", "shoulder-sidewalk"),
  preset("local-street", "JP local street", "local-street", "gutter", "gutter"),
  preset("path", "JP path 1.8 m", "path", "gutter", "none"),
  preset("alley", "JP alley 2.7 m", "alley", "gutter", "none"),
  preset("narrow-street", "JP narrow street 3.6 m", "narrow-street", "gutter", "gutter"),
  preset("broad-street", "JP street 5 m", "broad-street", "gutter", "gutter"),
  preset("estate-street", "JP street 6 m", "estate-street", "gutter", "gutter"),
  preset("gutter-two-lane", "JP 2 lane / gutter", "two-lane", "gutter", "gutter"),
  preset("one-walk-two-lane", "JP 2 lane / one sidewalk", "two-lane", "sidewalk", "gutter"),
  preset("one-way-street", "JP one-way street", "one-way-street", "gutter", "gutter"),
  preset("side-road", "JP one-way side road", "one-way-street", "sidewalk", "gutter"),
  preset("motorway-two-lane", "JP motorway 2 lane", "motorway-two-lane", "shoulder", "shoulder"),
  preset("ramp", "JP ramp", "ramp", "shoulder", "shoulder")
];

/** What the catalogue has gained since a workspace was seeded from it. */
export function presetsNotIn(
  registered: ReadonlyArray<Parameters<typeof roadSectionParts>[0]>
): RoadTemplatePreset[] {
  const known = registered.map(roadSectionParts);
  return ROAD_TEMPLATE_PRESETS.filter(({ parts }) =>
    !known.some((other) => other !== null && sameParts(other, parts)));
}
