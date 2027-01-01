import { beforeAll, describe, expect, it } from "vitest";
import { makeTraceGeometries } from "../src/render/scene";
import { LAYERED_CELLS, makeSurfaceNoise, NOISE_PX } from "../src/render/surfaceNoise";
import { traceOf, TRACES } from "../src/render/weathering";

describe("the picture of the noise", () => {
  let data: Uint8Array;
  beforeAll(async () => { data = (await makeSurfaceNoise()).image.data as Uint8Array; });
  const layered = (x: number, y: number) => data[((y % NOISE_PX) * NOISE_PX + (x % NOISE_PX)) * 2 + 1];

  it("is as even as what was worked out at each pixel", () => {
    for (const [channel, spread] of [[0, 0.289], [1, 0.13]]) {
      let sum = 0;
      let squares = 0;
      for (let at = channel; at < data.length; at += 2) {
        sum += data[at] / 255;
        squares += (data[at] / 255) ** 2;
      }
      const mean = sum / (data.length / 2);
      expect(mean).toBeCloseTo(0.5, 1);
      expect(Math.sqrt(squares / (data.length / 2) - mean * mean)).toBeCloseTo(spread, 1);
    }
  });

  it("goes on over its edges as it does inside", () => {
    const step = (x: number, along: boolean) => {
      let sum = 0;
      for (let y = 0; y < NOISE_PX; y += 1) sum += Math.abs(along ? layered(x, y) - layered(x + 1, y) : layered(y, x) - layered(y, x + 1));
      return sum / NOISE_PX;
    };
    // At the edge of a cell like any other.
    const inside = NOISE_PX / LAYERED_CELLS * 20 - 1;
    for (const along of [true, false]) expect(step(NOISE_PX - 1, along) / step(inside, along)).toBeCloseTo(1, 0);
  });
});

describe("the traces on a road", () => {
  const square = (kind: number, at: number) => ({
    vertices: [at, 0, 0, at + 1, 0, 0, at + 1, 1, 0, at, 1, 0], uv0: [0, 0, 1, 0, 1, 1, 0, 1],
    marks: Array.from({ length: 4 }, () => [1, 1, kind + 0.5, 0.25]).flat()
  });

  it("are each drawn by the shader that knows them, and none is lost", () => {
    const kinds = Array.from({ length: 17 }, (_, kind) => kind);
    const squares = kinds.map((kind) => square(kind, kind * 2));
    const apart = makeTraceGeometries({
      ownerSegmentId: 1,
      vertices: Float64Array.from(squares.flatMap(({ vertices }) => vertices)),
      uv0: Float64Array.from(squares.flatMap(({ uv0 }) => uv0)),
      marks: Float64Array.from(squares.flatMap(({ marks }) => marks)),
      indices: Uint32Array.from(kinds.flatMap((kind) => [0, 1, 2, 0, 2, 3].map((corner) => kind * 4 + corner)))
    });
    expect([...apart.keys()].sort()).toEqual([...TRACES].sort());
    const seen: number[] = [];
    for (const [trace, geometry] of apart) {
      const { position, mark, uv0 } = geometry.attributes;
      expect(position.count).toBe(geometry.index!.count / 6 * 4);
      for (let corner = 0; corner < geometry.index!.count; corner += 6) {
        const first = geometry.index!.getX(corner);
        const kind = Math.floor(mark.getZ(first));
        expect(traceOf(kind)).toBe(trace);
        expect([position.getX(first), uv0.getX(first), mark.getW(first)]).toEqual([kind * 2, 0, 0.25]);
        seen.push(kind);
      }
      // What was laid later lies over what was before it.
      expect(seen.slice(-geometry.index!.count / 6)).toEqual([...seen.slice(-geometry.index!.count / 6)].sort((a, b) => a - b));
    }
    expect(seen.sort((a, b) => a - b)).toEqual(kinds);
  });
});
