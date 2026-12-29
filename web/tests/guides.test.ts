import * as THREE from "three";
import { Line2 } from "three/examples/jsm/lines/Line2.js";
import { describe, expect, it } from "vitest";
import { GuideMarks, GuideSegments, guideBand, guideLine, moveGuideLine } from "../src/render/guides";
import { THIN_LAYER } from "../src/render/thinWire";

const at = (x: number) => new THREE.Vector3(x, 0, 0);

function segments(lines: GuideSegments): string[] {
  const geometry = (lines.object.children[0] as Line2).geometry;
  const start = geometry.getAttribute("instanceStart");
  const end = geometry.getAttribute("instanceEnd");
  return Array.from({ length: geometry.instanceCount }, (_, index) => `${start.getX(index)}-${end.getX(index)}`).sort();
}

describe("guides", () => {
  it("keeps the other lines when some change, go and come back", () => {
    const lines = new GuideSegments({ color: 0xffffff });
    expect(lines.object.visible).toBe(false);
    for (let index = 0; index < 200; index += 1) lines.put(`${index}`, at(index), at(index + 1));
    for (let index = 0; index < 200; index += 1) if (index % 3 !== 0) lines.drop(`${index}`);
    lines.drop("none");
    lines.put("0", at(500), at(501));
    lines.put("new", at(700), at(701));
    const kept = Array.from({ length: 66 }, (_, index) => `${(index + 1) * 3}-${(index + 1) * 3 + 1}`);
    expect(segments(lines)).toEqual([...kept, "500-501", "700-701"].sort());
    expect(lines.count).toBe(68);
  });

  it("changes one line without sending the rest again", () => {
    const lines = new GuideSegments({ color: 0xffffff });
    for (let index = 0; index < 40; index += 1) lines.put(`${index}`, at(index), at(index + 1));
    const data = ((lines.object.children[0] as Line2).geometry
      .getAttribute("instanceStart") as THREE.InterleavedBufferAttribute).data;
    data.clearUpdateRanges();
    lines.put("7", at(70), at(71));
    expect(data.updateRanges).toEqual([{ start: 42, count: 6 }]);
  });

  it("keeps the other marks when one goes", () => {
    const marks = new GuideMarks({ color: 0xffffff, sizePx: [6, 12] });
    for (let index = 0; index < 100; index += 1) marks.put(`${index}`, at(index));
    marks.drop("0");
    const position = marks.object.geometry.getAttribute("position");
    const seen = Array.from({ length: marks.count }, (_, index) => position.getX(index)).sort((a, b) => a - b);
    expect(seen).toEqual(Array.from({ length: 99 }, (_, index) => index + 1));
    expect(marks.object.geometry.drawRange.count).toBe(99);
  });

  it("draws a line over a wider dark one, out of the corner darkening", () => {
    const line = guideLine([0, 0, 0, 1, 0, 0, 2, 0, 0], { color: 0x112233, widthPx: 4 });
    const [under, over] = line.children as Line2[];
    expect(under.material.linewidth).toBeGreaterThan(over.material.linewidth);
    expect(under.renderOrder).toBeLessThan(over.renderOrder);
    expect(over.layers.isEnabled(THIN_LAYER)).toBe(true);
    expect(over.layers.isEnabled(0)).toBe(false);
    moveGuideLine(line, [5, 0, 0, 6, 0, 0, 7, 0, 0]);
    const { geometry } = over;
    expect([geometry.getAttribute("instanceStart").getX(1), geometry.getAttribute("instanceEnd").getX(1)]).toEqual([6, 7]);
  });

  it("fills the whole width between two edges", () => {
    const band = guideBand([at(0), at(10), at(20)], [0, 10, 20].map((x) => new THREE.Vector3(x, -4, 0)), 0xffffff, 40);
    const position = band.geometry.getAttribute("position");
    const index = band.geometry.getIndex()!;
    let area = 0;
    for (let corner = 0; corner < index.count; corner += 3) {
      const [a, b, c] = [0, 1, 2].map((next) => new THREE.Vector3().fromBufferAttribute(position, index.getX(corner + next)));
      area += new THREE.Triangle(a, b, c).getArea();
    }
    expect(area).toBeCloseTo(80);
  });
});
