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

it("sends a town in few messages and gives each asker its own file", async () => {
  const { unpackAside } = await import("../src/render/houseOpener");
  const files = Array.from({ length: 50 }, (_, index) => unpackAside(Uint8Array.of(index)));
  await vi.waitFor(() => expect(made[0].sent.length).toBe(3));
  expect(made[0].sent.flat()).toHaveLength(50);
  for (const at of [2, 0, 1]) made[0].answer(at, (work) => ({ file: ("mixed" in work ? work.mixed : new Uint8Array()).buffer as ArrayBuffer }));
  expect((await Promise.all(files)).map((file) => new Uint8Array(file)[0])).toEqual(files.map((_, index) => index));
});

it("fails only for the file that cannot be read, and keeps plants out of the way of houses", async () => {
  const { buildPlantAside, unpackAside } = await import("../src/render/houseOpener");
  const [whole, broken] = [unpackAside(Uint8Array.of(1)), unpackAside(Uint8Array.of(2))];
  void buildPlantAside(new ArrayBuffer(0), false);
  await vi.waitFor(() => expect(made.map(({ sent }) => sent.length)).toEqual([1, 1]));
  made[0].answer(0, (work) => "mixed" in work && work.mixed[0] === 2 ? { failed: "torn" } : { file: new ArrayBuffer(3) });
  expect((await whole).byteLength).toBe(3);
  await expect(broken).rejects.toThrow("torn");
});

it("says so to all who wait when the worker stops", async () => {
  const { unpackAside } = await import("../src/render/houseOpener");
  const file = unpackAside(Uint8Array.of(1));
  await vi.waitFor(() => expect(made[0].sent.length).toBe(1));
  made[0].onerror?.({ message: "gone" });
  await expect(file).rejects.toThrow("gone");
});
