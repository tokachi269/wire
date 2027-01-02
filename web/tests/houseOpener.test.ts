import { afterEach, beforeEach, expect, it, vi } from "vitest";
import type { Opened, Opening } from "../src/render/houseOpener";

const made: FakeWorker[] = [];

class FakeWorker {
  onmessage: ((event: { data: Opened[] }) => void) | null = null;
  onerror: ((event: { message: string }) => void) | null = null;
  readonly sent: Opening[][] = [];
  constructor() {
    made.push(this);
  }
  postMessage(work: Opening[]): void {
    this.sent.push(work);
  }
  answer(at: number, file: (work: Opening) => Partial<Opened>): void {
    this.onmessage?.({ data: this.sent[at].map((work) => ({ id: work.id, ...file(work) }) as Opened) });
  }
}

beforeEach(() => {
  made.length = 0;
  vi.resetModules();
  vi.stubGlobal("Worker", FakeWorker);
});
afterEach(() => vi.unstubAllGlobals());

const packed = (size: number) => new Blob([new Uint8Array(size)]);

it("sends a town in few messages and gives each asker its own file", async () => {
  const { openAside } = await import("../src/render/houseOpener");
  const files = Array.from({ length: 50 }, (_, index) => openAside(packed(index), "mid"));
  await vi.waitFor(() => expect(made[0].sent.length).toBe(3));
  expect(made[0].sent.flat()).toHaveLength(50);
  for (const at of [2, 0, 1]) made[0].answer(at, (work) => ({ file: new ArrayBuffer("packed" in work ? work.packed.size : 99) }));
  expect((await Promise.all(files)).map(({ byteLength }) => byteLength)).toEqual(files.map((_, index) => index));
});

it("fails only for the file that cannot be read, and keeps plants out of the way of houses", async () => {
  const { buildPlantAside, openAside } = await import("../src/render/houseOpener");
  const [whole, broken] = [openAside(packed(1), "mid"), openAside(packed(2), "mid")];
  void buildPlantAside(new ArrayBuffer(0), false);
  await vi.waitFor(() => expect(made.map(({ sent }) => sent.length)).toEqual([1, 1]));
  made[0].answer(0, (work) => "packed" in work && work.packed.size === 2 ? { failed: "torn" } : { file: new ArrayBuffer(3) });
  expect((await whole).byteLength).toBe(3);
  await expect(broken).rejects.toThrow("torn");
});

it("says so to all who wait when the worker stops", async () => {
  const { openAside } = await import("../src/render/houseOpener");
  const file = openAside(packed(1), "mid");
  await vi.waitFor(() => expect(made[0].sent.length).toBe(1));
  made[0].onerror?.({ message: "gone" });
  await expect(file).rejects.toThrow("gone");
});

it("gives each file of a whole town once, whether it is asked for before or after it has come", async () => {
  vi.stubGlobal("location", { href: "http://here/wire/" });
  const { TownFiles } = await import("../src/render/houseOpener");
  const town = new TownFiles("/wire/houses/town.rough?1", "rough");
  await vi.waitFor(() => expect(made[0].sent).toMatchObject([[{ town: "http://here/wire/houses/town.rough?1", part: "rough" }]]));
  const early = town.file("b");
  expect([town.has("a"), town.has("b")]).toEqual([true, false]);
  made[0].answer(0, () => ({ some: [["a", new ArrayBuffer(1)], ["b", new ArrayBuffer(2)], ["d", new ArrayBuffer(4)]] }));
  expect([(await early).byteLength, (await town.file("a")).byteLength]).toEqual([2, 1]);
  expect(["a", "b", "c", "d"].map((name) => town.has(name))).toEqual([false, false, true, true]);
  const late = town.file("c");
  const never = town.file("x");
  made[0].answer(0, () => ({ some: [["c", new ArrayBuffer(3)]] }));
  expect((await late).byteLength).toBe(3);
  made[0].answer(0, () => ({ some: [] }));
  await expect(never).rejects.toThrow("no more");
  expect(["c", "d", "x"].map((name) => town.has(name))).toEqual([false, true, false]);
  expect((await town.file("d")).byteLength).toBe(4);
});
