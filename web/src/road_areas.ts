import type { RoadLayoutTemplateData, RoadPoint, RoadSceneData } from "./road";

export type AreaBayKind = "parallel" | "angled" | "sawtooth";

export interface RoadAreaBaysData {
  kind: AreaBayKind;
  count: number;
  startM: number;
  lengthM: number;
  widthM: number;
  angleRad: number;
  reversed: boolean;
  lineWidthM: number;
}

/** A corner, with what stands along the edge from it to the next one. */
export interface RoadAreaPointData extends RoadPoint {
  z: number;
  radiusM: number;
  mouths: number[];
  bays: RoadAreaBaysData | null;
}

export interface RoadAreaRingData {
  points: RoadAreaPointData[];
  edgeTemplateId: number;
  edgeSide: "left" | "right";
}

/** Rings run counterclockwise. */
export interface RoadAreaData {
  id: number;
  outline: RoadAreaRingData;
  islands: RoadAreaRingData[];
  elevationM: number;
}

export type AreaChoice = "area" | "island" | AreaBayKind | "no-bays" | "remove";

/** The section whose side stands round areas and islands. */
export const AREA_EDGE_PRESET = "urban-two-lane";

// Sized by eye for a small square, not by a standard.
const AREA = { widthM: 72, depthM: 48, radiusM: 6, reachM: 30 };
const ISLAND = { lengthM: 38, widthM: 9, radiusM: 1.5 };
// The sizes for a car and for a bus in the guideline for car parks of the
// transport ministry. The angles are by eye.
// https://www.mlit.go.jp/notice/noticedata/sgml/072/79000171/79000171.html
const BAYS: Record<AreaBayKind, Pick<RoadAreaBaysData, "lengthM" | "widthM" | "angleRad">> = {
  parallel: { lengthM: 6, widthM: 2.5, angleRad: 0 },
  angled: { lengthM: 6, widthM: 2.5, angleRad: Math.PI / 3 },
  sawtooth: { lengthM: 13, widthM: 3.3, angleRad: Math.PI / 15 }
};
const BAY_LINE_WIDTH_M = 0.15;
const LEAST_FACING = 0.4;

interface RingEdge {
  /** Zero is the outline, and the islands follow. */
  ring: number;
  index: number;
  from: RoadPoint;
  along: RoadPoint;
  lengthM: number;
}

/** The end of a road that nothing goes on from. */
export interface LooseEnd {
  nodeId: number;
  at: RoadPoint;
  z: number;
  /** The way the road would go on. */
  onward: RoadPoint;
  widthM: number;
  cornerRadiusM: number;
}

const ringsOf = (area: RoadAreaData): RoadAreaRingData[] => [area.outline, ...area.islands];
const leftOf = (along: RoadPoint): RoadPoint => ({ x: -along.y, y: along.x });
const move = (from: RoadPoint, along: RoadPoint, alongM: number, leftM = 0): RoadPoint => ({
  x: from.x + along.x * alongM - along.y * leftM,
  y: from.y + along.y * alongM + along.x * leftM
});
const dot = (a: RoadPoint, b: RoadPoint): number => a.x * b.x + a.y * b.y;

function edgesOf(area: RoadAreaData): RingEdge[] {
  return ringsOf(area).flatMap((ring, at) => ring.points.map((from, index) => {
    const to = ring.points[(index + 1) % ring.points.length];
    const lengthM = Math.hypot(to.x - from.x, to.y - from.y);
    return { ring: at, index, from, lengthM,
             along: { x: (to.x - from.x) / lengthM, y: (to.y - from.y) / lengthM } };
  }));
}

function edgeNear(area: RoadAreaData, point: RoadPoint): { edge: RingEdge; alongM: number; distanceM: number } {
  return edgesOf(area).map((edge) => {
    const alongM = Math.max(0, Math.min(edge.lengthM, dot({ x: point.x - edge.from.x, y: point.y - edge.from.y }, edge.along)));
    const at = move(edge.from, edge.along, alongM);
    return { edge, alongM, distanceM: Math.hypot(at.x - point.x, at.y - point.y) };
  }).reduce((best, item) => item.distanceM < best.distanceM ? item : best);
}

function holds(points: readonly RoadPoint[], at: RoadPoint): boolean {
  let inside = false;
  points.forEach((a, index) => {
    const b = points[(index + 1) % points.length];
    if ((a.y > at.y) !== (b.y > at.y) && at.x < a.x + ((b.x - a.x) * (at.y - a.y)) / (b.y - a.y)) inside = !inside;
  });
  return inside;
}

export function areaAt(scene: RoadSceneData, at: RoadPoint): RoadAreaData | null {
  return scene.areas.find((area) => holds(area.outline.points, at)) ?? null;
}

const point = (at: RoadPoint, radiusM: number, z: number): RoadAreaPointData =>
  ({ x: at.x, y: at.y, z, radiusM, mouths: [], bays: null });

function sideWidthM(template: RoadLayoutTemplateData | undefined): number {
  const strip = template?.strips.at(0);
  return strip?.function === "sidewalk" ? strip.widthM : 0;
}

export function looseEnd(scene: RoadSceneData, nodeId: number, cornerRadiusM = 0): LooseEnd | null {
  const node = scene.nodes.find((item) => item.id === nodeId);
  const roads = scene.editableSegments.filter((item) => item.nodeAId === nodeId || item.nodeBId === nodeId);
  const taken = scene.areas.some((area) => area.outline.points.some((item) => item.mouths.includes(nodeId)));
  if (node === undefined || roads.length !== 1 || taken) return null;
  const [road] = roads;
  const points = road.nodeAId === nodeId ? road.points : [...road.points].reverse();
  const before = points.find((item) => Math.hypot(item.x - node.x, item.y - node.y) > 1e-3);
  if (before === undefined) return null;
  const lengthM = Math.hypot(node.x - before.x, node.y - before.y);
  const corridor = scene.corridors.find((item) => item.segments.some((ref) => ref.segmentId === road.id));
  const template = scene.roadLayoutTemplates.find((item) => item.id === corridor?.roadLayoutTemplateId);
  return {
    nodeId,
    at: { x: node.x, y: node.y },
    z: node.z,
    onward: { x: (node.x - before.x) / lengthM, y: (node.y - before.y) / lengthM },
    widthM: template?.strips.reduce((sum, strip) => sum + strip.widthM, 0) ?? 0,
    cornerRadiusM
  };
}

/** The corners of a new area across the end of a road, first edge first. */
export function cornersAhead(end: LooseEnd, edgeWidthM: number): RoadPoint[] {
  const along = { x: end.onward.y, y: -end.onward.x };
  const gapM = Math.max(0, end.cornerRadiusM - edgeWidthM);
  const start = move(end.at, end.onward, gapM);
  const widthM = Math.max(AREA.widthM, end.widthM + 4 * AREA.radiusM);
  return [[-0.5, 0], [0.5, 0], [0.5, 1], [-0.5, 1]].map(([across, inward]) =>
    move(move(start, along, across * widthM), end.onward, inward * AREA.depthM));
}

/** From the two ends of the first side and a point as far in as the area goes. */
export function cornersFrom(from: RoadPoint, to: RoadPoint, inside: RoadPoint): RoadPoint[] | null {
  const lengthM = Math.hypot(to.x - from.x, to.y - from.y);
  if (lengthM < 1) return null;
  const along = { x: (to.x - from.x) / lengthM, y: (to.y - from.y) / lengthM };
  const depthM = along.x * (inside.y - from.y) - along.y * (inside.x - from.x);
  if (Math.abs(depthM) < 1) return null;
  const first = depthM > 0 ? [from, to] : [to, from];
  return [...first, move(first[1], along, 0, depthM), move(first[0], along, 0, depthM)];
}

export function newArea(corners: readonly RoadPoint[], edgeTemplateId: number, elevationM: number, end: LooseEnd | null): RoadAreaData {
  const points = corners.map((corner) => point(corner, AREA.radiusM, elevationM));
  if (end !== null) points[0].mouths = [end.nodeId];
  return { id: 0, outline: { points, edgeTemplateId, edgeSide: "right" }, islands: [], elevationM };
}

/** The edge of an area that the road would run into, if one lies ahead of it. */
export function areaAhead(scene: RoadSceneData, end: LooseEnd): { area: RoadAreaData; edge: number } | null {
  let best: { area: RoadAreaData; edge: number; distanceM: number } | null = null;
  for (const area of scene.areas) {
    for (const edge of edgesOf(area)) {
      const facing = dot(end.onward, leftOf(edge.along));
      if (edge.ring !== 0 || facing < LEAST_FACING) continue;
      const between = { x: edge.from.x - end.at.x, y: edge.from.y - end.at.y };
      const distanceM = dot(between, leftOf(edge.along)) / facing;
      const met = move(end.at, end.onward, distanceM);
      const alongM = dot({ x: met.x - edge.from.x, y: met.y - edge.from.y }, edge.along);
      if (distanceM < 0 || distanceM > AREA.reachM || alongM < 0 || alongM > edge.lengthM) continue;
      if (best === null || distanceM < best.distanceM) best = { area, edge: edge.index, distanceM };
    }
  }
  return best;
}

export function withMouth(area: RoadAreaData, edge: number, nodeId: number): RoadAreaData {
  return withRings(area, (ring, at) => at !== 0 ? ring : {
    ...ring,
    points: ring.points.map((item, index) => index === edge ? { ...item, mouths: [...item.mouths, nodeId] } : item)
  });
}

function withRings(area: RoadAreaData, change: (ring: RoadAreaRingData, at: number) => RoadAreaRingData): RoadAreaData {
  const [outline, ...islands] = ringsOf(area).map(change);
  return { ...area, outline, islands };
}

/** An island along the nearest edge of the outline. */
export function islandCorners(area: RoadAreaData, at: RoadPoint): RoadPoint[] {
  const { edge } = edgeNear({ ...area, islands: [] }, at);
  return [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([along, across]) =>
    move(at, edge.along, (along * ISLAND.lengthM) / 2, (across * ISLAND.widthM) / 2));
}

export function withIsland(area: RoadAreaData, at: RoadPoint): RoadAreaData {
  const points = islandCorners(area, at).map((corner) => point(corner, ISLAND.radiusM, 0));
  return { ...area, islands: [...area.islands, { points, edgeTemplateId: area.outline.edgeTemplateId, edgeSide: "right" }] };
}

export function edgeLine(area: RoadAreaData, at: RoadPoint): RoadPoint[] {
  const { edge } = edgeNear(area, at);
  return [edge.from, move(edge.from, edge.along, edge.lengthM)];
}

/** Without the island the point is in, or null where that is the area itself. */
export function withoutIsland(area: RoadAreaData, at: RoadPoint): RoadAreaData | null {
  const island = area.islands.findIndex((ring) => holds(ring.points, at));
  return island < 0 ? null : { ...area, islands: area.islands.filter((_, index) => index !== island) };
}

export function ringAt(area: RoadAreaData, at: RoadPoint): RoadPoint[] {
  return (area.islands.find((ring) => holds(ring.points, at)) ?? area.outline).points;
}

/**
 * As many vehicles as stand along the edge nearest to the point. Asked again,
 * they face the other way. Null where none fits.
 */
export function withBays(area: RoadAreaData, scene: RoadSceneData, at: RoadPoint, kind: AreaBayKind | null): RoadAreaData | null {
  const { edge, alongM } = edgeNear(area, at);
  const ring = ringsOf(area)[edge.ring];
  const put = (bays: RoadAreaBaysData | null): RoadAreaData => withRings(area, (item, index) => index !== edge.ring ? item : {
    ...item,
    points: item.points.map((corner, place) => place === edge.index ? { ...corner, bays } : corner)
  });
  if (kind === null) return put(null);
  const edgeWidthM = edge.ring === 0
    ? sideWidthM(scene.roadLayoutTemplates.find((item) => item.id === ring.edgeTemplateId))
    : 0;
  const count = ring.points.length;
  const clearOf = (index: number): number => {
    const corner = ring.points[index];
    const [before, after] = [ring.points[(index + count - 1) % count], ring.points[(index + 1) % count]];
    const turn = Math.atan2(
      (corner.x - before.x) * (after.y - corner.y) - (corner.y - before.y) * (after.x - corner.x),
      (corner.x - before.x) * (after.x - corner.x) + (corner.y - before.y) * (after.y - corner.y)
    );
    return (corner.radiusM + edgeWidthM + 0.5) * Math.tan(Math.abs(turn) / 2) + 0.2;
  };
  let [fromM, toM] = [clearOf(edge.index), edge.lengthM - clearOf((edge.index + 1) % count)];
  for (const nodeId of ring.points[edge.index].mouths) {
    const end = looseEnd({ ...scene, areas: [] }, nodeId);
    if (end === null) continue;
    const facing = Math.max(LEAST_FACING, dot(end.onward, leftOf(edge.along)));
    const distanceM = dot({ x: edge.from.x - end.at.x, y: edge.from.y - end.at.y }, leftOf(edge.along)) / facing;
    const met = move(end.at, end.onward, distanceM);
    const mouthM = dot({ x: met.x - edge.from.x, y: met.y - edge.from.y }, edge.along);
    const halfM = (end.widthM / 2 + AREA.radiusM) / facing;
    if (alongM < mouthM) toM = Math.min(toM, mouthM - halfM);
    else fromM = Math.max(fromM, mouthM + halfM);
  }
  const { lengthM, widthM, angleRad } = BAYS[kind];
  const stepM = kind === "angled" ? widthM / Math.sin(angleRad) : lengthM / Math.cos(angleRad);
  const leanM = kind === "angled" ? lengthM * Math.cos(angleRad) : 0;
  const fits = Math.floor((toM - fromM - leanM) / stepM);
  if (fits < 1) return null;
  // Traffic keeps left, so the kerb is on the left of a vehicle.
  const usual = edge.ring === 0;
  const stood = ring.points[edge.index].bays;
  return put({
    kind, count: fits, lengthM, widthM, angleRad, lineWidthM: BAY_LINE_WIDTH_M,
    startM: fromM + (toM - fromM - leanM - fits * stepM) / 2,
    reversed: stood?.kind === kind ? !stood.reversed : usual
  });
}

/** Every corner, then the middle of each island, which takes the island along. */
export function areaHandles(area: RoadAreaData): Array<RoadPoint & { z: number }> {
  return [
    ...ringsOf(area).flatMap((ring) => ring.points.map(({ x, y, z }) => ({ x, y, z }))),
    ...area.islands.map((ring) => {
      const middle = (of: (item: RoadAreaPointData) => number): number =>
        ring.points.reduce((sum, item) => sum + of(item), 0) / ring.points.length;
      return { x: middle((item) => item.x), y: middle((item) => item.y), z: middle((item) => item.z) };
    })
  ];
}

export function withHandle(area: RoadAreaData, handle: number, to: RoadPoint): RoadAreaData {
  const corners = ringsOf(area).reduce((sum, ring) => sum + ring.points.length, 0);
  const from = areaHandles(area)[handle];
  let first = 0;
  return withRings(area, (ring, at) => {
    const start = first;
    first += ring.points.length;
    return {
      ...ring,
      points: ring.points.map((item, index) => {
        if (start + index === handle) return { ...item, x: to.x, y: to.y };
        return at > 0 && corners + at - 1 === handle
          ? { ...item, x: item.x + to.x - from.x, y: item.y + to.y - from.y }
          : item;
      })
    };
  });
}

export function outlineOf(points: readonly RoadPoint[], z: number): Float64Array {
  return Float64Array.from([...points, points[0]].flatMap((item) => [item.x, item.y, z]));
}
