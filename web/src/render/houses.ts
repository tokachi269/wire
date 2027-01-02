import * as THREE from "three";
import { blockOf, meshAddress, type HouseLevel, type HouseLot, type HousePart } from "../houses";
import { joinHouses, type HouseFile, type JoinedFaces, type JoinedHouses } from "./houseMesh";
import { Footing } from "./footing";
import { TownFiles, buildPlantAside, joinAside, openAside } from "./houseOpener";
import { PlainHouses } from "./plainHouses";
import { drawnFirstAs } from "./standIns";
import { isOnCard, onlyOnCard } from "./onlyOnCard";
import { sparsePlant } from "./plantBuild";
import { Plants, standing, type SeenLot, type Standing } from "./plants";
import { THIN_LAYER } from "./thinWire";
import { weathered } from "./weathering";

// Pieces of a roof are gone by here, and the pattern below them is seen.
const PIECES_M = 18;
const STEP_M = 4;
// Houses come one after the other, and to go through all that grows for each of them would take every frame.
const GROWN_LASTS_MS = 250;
const TURN_RAD = 0.15;
// The view may have turned on by the time the plants to the side are put there.
const ASIDE_RAD = 0.3;
// From the coarsest on: how near a shape is asked for, and what is drawn as one.
const LEVELS: ReadonlyArray<{ part: HouseLevel; reachM: number; together: (lot: HouseLot) => string }> = [
  { part: "rough", reachM: Infinity, together: ({ key }) => blockOf(key) },
  { part: "far", reachM: Infinity, together: ({ key }) => blockOf(key) },
  { part: "mid", reachM: 90, together: ({ key }) => `${blockOf(key)} ${Math.floor(Number(key.slice(key.lastIndexOf("/") + 1)) / NEIGHBOURS)}` },
  { part: "near", reachM: 50, together: ({ key }) => key },
  { part: "mesh", reachM: PIECES_M + STEP_M, together: ({ key }) => key }
];
// Of a block, where not all of it is as near.
const NEIGHBOURS = 8;
// A step back and forth would load and drop the same block.
const LET_GO = 1.4;
// Lots of a block come one after the other while it is being built.
const SETTLE_MS = 200;
// What the eye is past again so soon is not asked for.
const PASSED_MS = 2000;
const FILES_AT_ONCE = 8;
const DRAWS_LAST_MS = 4;
const DRAWS_APART_MS = 12;

export type FetchHouse = (mesh: string, part: HousePart) => Promise<ArrayBuffer>;

/** All that the whole town takes from afar is in one file of the published page for each part, nearest first. */
const bundledPart = (part: HousePart): boolean => import.meta.env.PROD && (part === "far" || part === "rough" || part === "sparse");

export const fetchHouse: FetchHouse = async (mesh, part) => {
  if (bundledPart(part)) return fromBundle(mesh, part);
  const response = await fetch(meshAddress(mesh, part));
  if (!response.ok) throw new Error(`house ${mesh}: ${response.status}`);
  if (import.meta.env.PROD) return openAside(await response.blob(), part);
  const data = await response.arrayBuffer();
  return part === "sparse" ? sparsePlant(data) : data;
};

const towns = new Map<HousePart, TownFiles>();

/** Begins to read what is seen first of the sample town, which takes longer than all that has to be known before. */
export function fetchTownAhead(): void {
  if (bundledPart("rough")) townFiles("rough");
}

function townFiles(part: HousePart): TownFiles {
  const files = new TownFiles(meshAddress("town", part), part);
  towns.set(part, files);
  return files;
}

async function fromBundle(name: string, part: HousePart): Promise<ArrayBuffer> {
  const files = towns.get(part);
  return (files?.has(name) ? files : townFiles(part)).file(name);
}

interface Lot {
  source: HouseLot;
  middle: [number, number];
  /** How far its corners are from there. */
  reachM: number;
  plants: Standing[];
  /** Its part of each mesh drawn of the block; no indices where it is the only lot of that mesh. */
  parts: Array<{ mesh: THREE.Mesh; first: number; indices: Uint32Array | null }>;
  hidden: boolean;
}

interface Block {
  /** Its place in LEVELS. */
  level: number;
  wanted: readonly HouseLot[];
  drawn: THREE.Mesh[];
  lots: Lot[];
  loading: Set<string>;
  settling: boolean;
  /** How many loads of it have not ended. */
  loads: number;
  /** Which of several loads of this block is the last. */
  turn: number;
  /** Whether it is near enough for its level. */
  within: boolean;
}

export function houseGeometry({ faces, around: { center, radius } }: Omit<JoinedFaces, "counts">): THREE.BufferGeometry {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(faces.positions, 3));
  geometry.setAttribute("normal", new THREE.BufferAttribute(faces.normals, 4, true));
  geometry.setAttribute("paint", new THREE.BufferAttribute(faces.paint, 4, true));
  geometry.setAttribute("made", new THREE.BufferAttribute(faces.made, 4, true));
  geometry.setAttribute("laid", new THREE.BufferAttribute(faces.laid, 4, true));
  geometry.setIndex(new THREE.BufferAttribute(faces.indices, 1));
  return onlyOnCard(geometry, new THREE.Sphere(new THREE.Vector3(...center), radius));
}

/** Where the eye looks, and how far to the side it sees. */
export interface View {
  towards: THREE.Vector3;
  spreadRad: number;
}

const SHEET = {
  // A lit wall drawn into the shadow map would stripe itself.
  side: THREE.DoubleSide, shadowSide: THREE.BackSide
};

// Drawn in one go: three.js would make the material anew for each side of each mesh, in every frame.
const PANE = { side: THREE.DoubleSide, transparent: true, depthWrite: false, forceSinglePass: true };

/** In the colours of its paint alone, which takes a shader a small part of what the surfaces do. */
function painted(material: THREE.MeshLambertMaterial): THREE.MeshLambertMaterial {
  material.onBeforeCompile = (shader) => {
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nattribute vec4 paint;\nvarying vec3 vPainted;")
      .replace("#include <begin_vertex>", "#include <begin_vertex>\nvPainted = paint.rgb;");
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nvarying vec3 vPainted;")
      .replace("#include <color_fragment>", "diffuseColor.rgb = sRGBTransferEOTF(vec4(vPainted, 1.0)).rgb;");
  };
  material.customProgramCacheKey = () => "painted";
  return material;
}

/** The houses of the town, each lot in the finest of its shapes that is there. docs/houses/architecture.md. */
export class Houses {
  readonly group = new THREE.Group();
  readonly solid = drawnFirstAs(weathered(new THREE.MeshStandardMaterial(SHEET), "house"), painted(new THREE.MeshLambertMaterial(SHEET)));
  /** What casts no shadow, the pieces of roofs that dissolve, and nets, which are cut out and so need no order. */
  readonly fine = weathered(new THREE.MeshStandardMaterial({ ...SHEET, alphaToCoverage: true }), "house");
  readonly clear = drawnFirstAs(
    weathered(new THREE.MeshStandardMaterial(PANE), "house"), painted(new THREE.MeshLambertMaterial({ ...PANE, opacity: 0.35 })));
  readonly plants: Plants;
  readonly plain = new PlainHouses();
  private covered: ReadonlySet<string> = new Set();
  private lots: ReadonlyMap<string, HouseLot> = new Map();
  private readonly grown = new Map<string, { source: HouseLot; plants: Standing[] }>();
  private readonly blocks = new Map<string, Block>();
  private readonly seenFrom = new THREE.Vector3(Infinity, 0, 0);
  private comeLately = false;
  private lastMs = -Infinity;
  private readonly seenTowards = new THREE.Vector3();
  private disposed = false;
  private eye: THREE.Vector3 | null = null;
  private busy = 0;
  private readonly waiting: Array<{ block: Block; start: () => void }> = [];
  private readonly unsent = new Set<THREE.Mesh>();
  private readonly underfoot = new Map<string, Footing>();
  private stood: ReadonlySet<string> = new Set();
  private due = 0;
  private sending: THREE.Mesh | null = null;

  /** What has come and is not drawn yet. */
  private readonly come: Array<() => void> = [];

  constructor(
    private readonly load: FetchHouse = fetchHouse,
    private readonly join: (...of: Parameters<typeof joinHouses>) => JoinedHouses | Promise<JoinedHouses> = typeof Worker === "undefined" ? joinHouses : joinAside
  ) {
    Object.assign(this.fine, { defines: { STANDARD: "", HOUSE_FINE: "", PIECES_M: PIECES_M.toFixed(1) } });
    this.plants = new Plants((file, part) => this.load(file, part), () => { this.comeLately = true; },
      import.meta.env.PROD ? buildPlantAside : undefined);
    this.group.add(this.plain.group, this.plants.group);
  }

  /** The lots with a house of their own on the scene. The same set until they are others. */
  get standing(): ReadonlySet<string> {
    return this.stood;
  }

  /** How many more will have one, as far as is known. */
  get coming(): number {
    return this.due;
  }

  /** Lots whose house is yet to be built, or is not to be had, are shown plain. */
  sync(lots: readonly HouseLot[], covered: ReadonlySet<string> = new Set()): void {
    this.covered = covered;
    this.lots = new Map(lots.map((lot) => [lot.key, lot]));
    for (const key of this.grown.keys()) if (!this.lots.has(key)) this.grown.delete(key);
    const wanted = new Map<string, { level: number; lots: HouseLot[] }>();
    LEVELS.forEach(({ part, together }, level) => {
      for (const lot of lots) {
        const name = `${part} ${together(lot)}`;
        const block = wanted.get(name);
        if (block === undefined) wanted.set(name, { level, lots: [lot] });
        else block.lots.push(lot);
      }
    });
    for (const [key, block] of this.blocks) {
      if (wanted.has(key)) continue;
      block.turn += 1;
      block.wanted = [];
      this.clearBlock(block);
      this.blocks.delete(key);
      this.seenFrom.setX(Infinity);
    }
    const changed: Block[] = [];
    for (const [key, { level, lots: next }] of wanted) {
      const block = this.blocks.get(key);
      if (block !== undefined && sameLots(block.wanted, next)) continue;
      const kept = block ?? { level, wanted: [], drawn: [], lots: [], loading: new Set(), settling: false, loads: 0, turn: 0, within: false };
      kept.wanted = next;
      kept.within = this.reaches(kept);
      this.blocks.set(key, kept);
      changed.push(kept);
    }
    for (const block of this.nearestFirst(changed)) void this.settle(block);
    this.show();
  }

  /** After the card has lost everything: nothing is kept here to fill it from. */
  drawAgain(): void {
    for (const block of this.blocks.values()) {
      block.turn += 1;
      this.clearBlock(block);
    }
    this.blocks.clear();
    this.plants.clear();
    this.sync([...this.lots.values()], this.covered);
  }

  /** What is drawn is what is wanted, though the shapes come later. */
  private show(): void {
    const finest = new Map<string, { lot: Lot; level: number }>();
    for (const { level, lots } of this.blocks.values()) {
      for (const lot of lots) {
        const source = this.lots.get(lot.source.key);
        if (source === undefined || !sameLot(lot.source, source) || (finest.get(source.key)?.level ?? -1) > level) continue;
        finest.set(source.key, { lot, level });
      }
    }
    let changed = false;
    for (const { lots, drawn } of this.blocks.values()) {
      const seen = new Set<THREE.Mesh>();
      for (const lot of lots) {
        const { key } = lot.source;
        changed = this.hide(lot, this.covered.has(key) || finest.get(key)?.lot !== lot) || changed;
        if (!lot.hidden) for (const { mesh } of lot.parts) seen.add(mesh);
      }
      for (const mesh of drawn) mesh.visible = seen.has(mesh);
    }
    const all = [...this.lots.values()];
    const without = all.filter((lot) => !finest.has(lot.key) && !this.comes(lot));
    this.plain.show(without.filter(({ key }) => !this.covered.has(key)), all.filter(({ key }) => this.covered.has(key)));
    this.due = all.length - finest.size - without.length;
    if (finest.size !== this.stood.size || [...finest.keys()].some((key) => !this.stood.has(key))) this.stood = new Set(finest.keys());
    this.comeLately ||= changed;
  }

  /** One of another shape in the meantime would only change under the eye. */
  private comes(lot: HouseLot): boolean {
    return lot.mesh !== null && LEVELS.some(({ part, reachM, together }) => {
      const block = reachM === Infinity ? this.blocks.get(`${part} ${together(lot)}`) : undefined;
      return block !== undefined && (block.settling || block.loads > 0);
    });
  }

  private hide(lot: Lot, hidden: boolean): boolean {
    if (lot.hidden === hidden) return false;
    lot.hidden = hidden;
    for (const { mesh, first, indices } of lot.parts) {
      if (indices === null) continue;
      const index = mesh.geometry.index!;
      if (hidden) (index.array as Uint32Array).fill(0, first, first + indices.length);
      else (index.array as Uint32Array).set(indices, first);
      index.addUpdateRange(first, indices.length);
      index.needsUpdate = true;
    }
    return true;
  }

  /** A block is put together once all of it is there; what comes before that stands by itself. */
  private async settle(block: Block): Promise<void> {
    if (block.settling) return;
    block.settling = true;
    await new Promise((resolve) => setTimeout(resolve, SETTLE_MS));
    block.settling = false;
    if (this.disposed || !block.within) return;
    if (block.wanted.every(({ mesh }) => mesh !== null)) return this.loadBlock(block);
    for (const source of block.wanted) {
      if (source.mesh === null || block.loading.has(source.mesh) || block.lots.some((lot) => sameLot(lot.source, source))) continue;
      void this.loadLot(block, source);
    }
  }

  private async loadLot(block: Block, source: HouseLot): Promise<void> {
    block.loading.add(source.mesh!);
    const joined = await this.read(block, [source]);
    block.loading.delete(source.mesh!);
    this.inGoodTime(block, () => this.drawLot(block, source, joined));
  }

  private drawLot(block: Block, source: HouseLot, joined: JoinedHouses | null): void {
    const stands = block.lots.find((lot) => lot.source.key === source.key);
    if (joined === null || !block.within || !block.wanted.some((lot) => sameLot(lot, source)) ||
      (stands !== undefined && sameLot(stands.source, source))) return;
    if (stands !== undefined) {
      this.hide(stands, true);
      block.lots.splice(block.lots.indexOf(stands), 1);
    }
    this.draw(block, [source], joined);
  }

  private async loadBlock(block: Block): Promise<void> {
    const turn = ++block.turn;
    const wanted = block.wanted;
    const joined = await this.read(block, wanted);
    this.inGoodTime(block, () => {
      if (joined === null || block.turn !== turn) return;
      this.clearBlock(block);
      this.draw(block, wanted, joined);
    });
  }

  /** Many come between two frames, and drawn in one go they would stop the view. */
  private inGoodTime(block: Block, draw: () => void): void {
    const first = this.come.push(() => {
      block.loads -= 1;
      draw();
    }) === 1;
    if (first) setTimeout(() => this.drawCome());
  }

  private drawCome(): void {
    if (this.disposed) return;
    const from = performance.now();
    do this.come[0]();
    while (this.come.shift() !== undefined && this.come.length > 0 && performance.now() - from < DRAWS_LAST_MS);
    this.show();
    if (this.come.length > 0) setTimeout(() => this.drawCome(), DRAWS_APART_MS);
  }

  /** Null where one of them cannot be had, or the block is left behind on the way. */
  private async read(block: Block, lots: readonly HouseLot[]): Promise<JoinedHouses | null> {
    block.loads += 1;
    try {
      const { part } = LEVELS[block.level];
      // What comes in one file comes in the order of that file.
      const ask = <T>(load: () => Promise<T>) => bundledPart(part) ? load() : this.inTurn(block, load);
      const files = await Promise.all(lots.map(({ mesh, groundM }) => ask(async () =>
        block.within ? { data: await this.load(mesh!, part), groundM } : null)));
      const here = files.filter((file) => file !== null);
      return here.length < lots.length || !block.within ? null : await this.join(here, part === "near" ? lots[0].ring : null);
    } catch (error) {
      console.warn("[houses]", error);
      return null;
    }
  }

  /** Every lot gets a shape first; after that the nearest block is next, whatever was asked for before it. */
  private async inTurn<T>(block: Block, load: () => Promise<T>): Promise<T> {
    if (this.busy < FILES_AT_ONCE) this.busy += 1;
    else await new Promise<void>((start) => this.waiting.push({ block, start }));
    try {
      return await load();
    } finally {
      const away = new Map([...new Set(this.waiting.map((item) => item.block))].map((item) => [item, this.awayM(item)]));
      const before = (a: Block, b: Block) => (a.level === 0) !== (b.level === 0) ? a.level === 0 :
        away.get(a)! < away.get(b)! || (away.get(a) === away.get(b) && a.level > b.level);
      const next = this.waiting.reduce((best, item, index) =>
        best < 0 || before(item.block, this.waiting[best].block) ? index : best, -1);
      if (next < 0) this.busy -= 1;
      else this.waiting.splice(next, 1)[0].start();
    }
  }

  /** What is here already is drawn in the order it is asked for. */
  private nearestFirst(blocks: readonly Block[]): Block[] {
    const away = new Map(blocks.map((block) => [block, this.awayM(block)]));
    return [...blocks].sort((a, b) => a.level - b.level || (away.get(a)! - away.get(b)! || 0));
  }

  private awayM({ wanted }: Block): number {
    const { eye } = this;
    if (eye === null) return Infinity;
    return Math.min(...wanted.map(({ ring, groundM }) =>
      Math.hypot(Math.min(...ring.map(([x, y]) => Math.hypot(x - eye.x, y - eye.y))), groundM - eye.z)));
  }

  private reaches(block: Block): boolean {
    const { reachM } = LEVELS[block.level];
    return reachM === Infinity || this.awayM(block) < reachM * (block.within ? LET_GO : 1);
  }

  private follow(camera: THREE.Vector3, afterMs: number): void {
    const goneM = this.eye === null ? 0 : this.eye.distanceTo(camera);
    this.eye = (this.eye ?? new THREE.Vector3()).copy(camera);
    let left = false;
    for (const block of this.blocks.values()) {
      const within = this.reaches(block);
      if (within === block.within) continue;
      // A view that swings round is past it again before it is drawn.
      if (goneM * PASSED_MS > LEVELS[block.level].reachM * afterMs) {
        this.comeLately = true;
        continue;
      }
      block.within = within;
      if (within) {
        void this.settle(block);
        continue;
      }
      block.turn += 1;
      this.clearBlock(block);
      left = true;
    }
    if (left) this.show();
  }

  /** The same in every shape of a house but the first, which has none. */
  private grownOn(source: HouseLot, { props }: Pick<HouseFile, "props">, level: number): Standing[] {
    if (LEVELS[level].part === "rough") return [];
    const known = this.grown.get(source.key);
    if (known !== undefined && sameLot(known.source, source)) return known.plants;
    const plants = props.map(standing);
    this.grown.set(source.key, { source, plants });
    return plants;
  }

  private draw(block: Block, sources: readonly HouseLot[], { files, groups, footing }: JoinedHouses): void {
    const lots: Lot[] = sources.map((source, index) => ({
      source, middle: files[index].origin, reachM: reachOf(source, files[index].origin), plants: this.grownOn(source, files[index], block.level),
      parts: [], hidden: false
    }));
    block.lots.push(...lots);
    if (footing !== null) this.underfoot.set(sources[0].key, new Footing(sources[0].ring, sources[0].groundM, footing));
    for (const { plants } of files) this.plants.want(plants, LEVELS[block.level].reachM <= 50);
    for (const [name, material] of [["big", this.solid], ["narrow", this.fine], ["clear", this.clear]] as const) {
      const { faces: { indices: corners }, counts } = groups[name];
      if (corners.length === 0) continue;
      const mesh = new THREE.Mesh(houseGeometry(groups[name]), material);
      mesh.castShadow = name === "big";
      mesh.receiveShadow = true;
      // Glass writes no depth, so the dark corners behind it would be laid over it.
      if (name === "clear") {
        mesh.layers.set(THIN_LAYER);
        // By distance, panes and wires would take turns, and each turn costs more than to draw a pane.
        mesh.renderOrder = -1;
      }
      this.group.add(mesh);
      block.drawn.push(mesh);
      this.unsent.add(mesh);
      let first = 0;
      counts.forEach((count, index) => {
        const indices = files.length === 1 ? null : corners.slice(first, first + count);
        if (count > 0) lots[index].parts.push({ mesh, first, indices });
        first += count;
      });
    }
    this.comeLately = true;
  }

  /** The leaves go on changing while the eye moves between two updates. */
  see(camera: THREE.Vector3): void {
    this.plants.see(camera);
    this.sendOne();
  }

  /**
   * What is out of view goes to the card as it comes into it, and a turn of the head would bring a
   * hundred houses at once. So one in each frame is drawn there unseen.
   */
  private sendOne(): void {
    if (this.sending !== null) this.sending.frustumCulled = true;
    this.sending = null;
    for (const mesh of this.unsent) {
      if (isOnCard(mesh.geometry)) this.unsent.delete(mesh);
      else if (mesh.visible) {
        this.sending = mesh;
        mesh.frustumCulled = false;
        return;
      }
    }
  }

  /** Where one can walk on this lot, for those nearby whose shape is here. */
  footingOf(lot: string): Footing | null {
    return this.underfoot.get(lot) ?? null;
  }

  /** Without a view the eye is taken to see all round. */
  update(camera: THREE.Vector3, view?: View): void {
    const turned = view !== undefined && this.seenTowards.angleTo(view.towards) > TURN_RAD;
    const late = this.comeLately && performance.now() - this.lastMs > GROWN_LASTS_MS;
    if (this.seenFrom.distanceTo(camera) < STEP_M && !turned && !late) return;
    this.comeLately = false;
    const now = performance.now();
    this.follow(camera, now - this.lastMs);
    this.lastMs = now;
    this.seenFrom.copy(camera);
    if (view !== undefined) this.seenTowards.copy(view.towards);
    const grown: SeenLot[] = [];
    for (const block of this.blocks.values()) {
      for (const lot of block.lots) {
        if (lot.hidden) continue;
        const far = Math.hypot(lot.middle[0] - camera.x, lot.middle[1] - camera.y, lot.source.groundM - camera.z);
        grown.push({ plants: lot.plants, awayM: Math.max(0, far - lot.reachM), seen: view === undefined || sees(camera, view, lot, far) });
      }
    }
    this.plants.update(camera, STEP_M, grown, view === undefined ? Infinity : 0);
  }

  private clearBlock(block: Block): void {
    if (LEVELS[block.level].part === "near") for (const { source } of block.lots) this.underfoot.delete(source.key);
    for (const mesh of block.drawn) this.drop(mesh);
    block.drawn = [];
    block.lots = [];
  }

  private drop(mesh: THREE.Mesh): void {
    this.unsent.delete(mesh);
    mesh.removeFromParent();
    mesh.geometry.dispose();
  }

  dispose(): void {
    this.disposed = true;
    this.plain.dispose();
    for (const block of this.blocks.values()) this.clearBlock(block);
    this.blocks.clear();
    this.plants.dispose();
    for (const material of [this.solid, this.fine, this.clear]) material.dispose();
  }
}

function sees(eye: THREE.Vector3, { towards, spreadRad }: View, { middle, reachM, source }: Lot, farM: number): boolean {
  // Plants lean over the edge of their lot, and the eye moves on before the next look.
  const roomM = reachM + STEP_M + 3;
  if (farM <= roomM) return true;
  const along = ((middle[0] - eye.x) * towards.x + (middle[1] - eye.y) * towards.y + (source.groundM - eye.z) * towards.z) / farM;
  return Math.acos(THREE.MathUtils.clamp(along, -1, 1)) < spreadRad + ASIDE_RAD + Math.asin(roomM / farM);
}

function reachOf({ ring }: HouseLot, [x, y]: [number, number]): number {
  return Math.max(0, ...ring.map(([px, py]) => Math.hypot(px - x, py - y)));
}

function sameLots(a: readonly HouseLot[], b: readonly HouseLot[]): boolean {
  return a.length === b.length && a.every((lot, index) => sameLot(lot, b[index]));
}

function sameLot(a: HouseLot, b: HouseLot): boolean {
  return a.key === b.key && a.mesh === b.mesh && a.groundM === b.groundM;
}
