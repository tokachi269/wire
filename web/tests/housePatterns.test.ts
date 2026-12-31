import { readFile } from "node:fs/promises";
import { expect, it } from "vitest";
import { GRAINS, PATTERNS, interleave } from "../src/render/housePatterns";
import { HOUSE_KINDS, houseKindTable } from "../src/render/houseSurface";

/** Of a WebP picture, lossy or lossless. */
async function sizeOf(name: string): Promise<[width: number, height: number]> {
  const data = await readFile(new URL(`../src/assets/houses/${name}.webp`, import.meta.url));
  if (data.toString("latin1", 12, 16) === "VP8L") {
    const bits = data.readUInt32LE(21);
    return [(bits & 0x3fff) + 1, ((bits >>> 14) & 0x3fff) + 1];
  }
  return [data.readUInt16LE(26) & 0x3fff, data.readUInt16LE(28) & 0x3fff];
}

it.each([["patterns", PATTERNS], ["grains", GRAINS]] as const)("has a square of four channels for each of the %s listed", async (name, listed) => {
  const [width, height] = await sizeOf(name);
  expect(height).toBe((width / 4) * Object.keys(listed).length);
});

it("puts grey pictures that lie side by side into the channels of one", () => {
  const grey = new Uint8ClampedArray(8 * 2 * 4);
  for (let at = 0; at < 16; at += 1) grey.fill(at, at * 4, at * 4 + 4);
  const data = new Uint8Array(16);
  interleave(grey, 2, data);
  expect([...data]).toEqual([0, 2, 4, 6, 1, 3, 5, 7, 8, 10, 12, 14, 9, 11, 13, 15]);
});

it("has a full line of numbers for every kind of surface, with sizes to divide by", () => {
  const table = houseKindTable();
  const line = table.length / HOUSE_KINDS.length;
  expect(line % 4).toBe(0);
  expect(line).toBe(44);
  expect(table.every(Number.isFinite)).toBe(true);
  HOUSE_KINDS.forEach((kind, at) => {
    const [, , rows, , wide, high, , , grainWide, grainHigh] = table.subarray(at * line);
    expect(Math.min(rows, wide, high, grainWide, grainHigh), kind).toBeGreaterThan(0);
  });
});
