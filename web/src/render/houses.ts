import * as THREE from "three";
import { blockOf, meshAddress, type HouseLot } from "../houses";
import { joinFaces, readHouseFile, type HouseFaces, type HouseFile } from "./houseMesh";
import { unpackHouse } from "./housePack";
import { PlainHouses } from "./plainHouses";
import { drawnFirstAs } from "./standIns";
import { Plants, standing, type Standing } from "./plants";
import { weathered } from "./weathering";

// No thing that is only worth loading nearby is drawn beyond this from the eye.
const FINE_M = 45;
const STEP_M = 4;
const TURN_RAD = 0.15;
const NEAR_M = FINE_M + STEP_M;
// Further than NEAR_M, or a step back and forth would load and drop the same lot.
const LEAVE_M = 65;
// From here on the things of the group below the big ones are thinner than a point of the picture.
const WIDE_M = 170;
// Lots of a block come one after the other while it is being built.
const SETTLE_MS = 200;
const FILES_AT_ONCE = 8;
/** A phone has neither the memory nor the line for a whole town. */
export const PHONE_REACH_M = 40;
// Further than the reach, or a step back and forth would load and drop the same block.
const LET_GO = 1.4;

export type FetchHouse = (mesh: string, part: "mesh" | "near" | "plant") => Promise<ArrayBuffer>;

export const fetchHouse: FetchHouse = async (mesh, part) => {
  const response = await fetch(meshAddress(mesh, part));
  if (!response.ok) throw new Error(`house ${mesh}: ${response.status}`);
  return import.meta.env.PROD ? openHouseFile(await response.blob(), part) : response.arrayBuffer();
};

export async function openHouseFile(packed: Blob, part: Parameters<FetchHouse>[1]): Promise<ArrayBuffer> {
  const data = await new Response(packed.stream().pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();
  return part === "plant" ? data : unpackHouse(new Uint8Array(data)).buffer;
}

interface Lot {
  source: HouseLot;
  middle: [number, number];
  /** How far its corners are from there. */
  reachM: number;
  plants: Standing[];
  near: THREE.Mesh | "loading" | null;
  /** Its part of each mesh drawn of the block. */
  parts: Array<{ mesh: THREE.Mesh; first: number; indices: Uint32Array }>;
  hidden: boolean;
}

interface Block {
  wanted: readonly HouseLot[];
  drawn: THREE.Mesh[];
  lots: Lot[];
  loading: Set<string>;
  settling: boolean;
  /** Which of several loads of this block is the last. */
  turn: number;
  /** Whether it is near enough to be drawn as built. */
  within: boolean;
}

export function houseGeometry(faces: HouseFaces): THREE.BufferGeometry {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(faces.positions, 3));
  geometry.setAttribute("normal", new THREE.BufferAttribute(faces.normals, 4, true));
  geometry.setAttribute("paint", new THREE.BufferAttribute(faces.paint, 4, true));
  geometry.setAttribute("made", new THREE.BufferAttribute(faces.made, 4, true));
  geometry.setAttribute("laid", new THREE.BufferAttribute(faces.laid, 4, true));
  geometry.setIndex(new THREE.BufferAttribute(faces.indices, 1));
  geometry.computeBoundingSphere();
  return geometry;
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

const PANE = { side: THREE.DoubleSide, transparent: true, depthWrite: false };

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

/** The houses of the town: whole blocks from afar, the fine parts of a lot only close by. */
export class Houses {
  readonly group = new THREE.Group();
  readonly solid = drawnFirstAs(weathered(new THREE.MeshStandardMaterial(SHEET), "house"), painted(new THREE.MeshLambertMaterial(SHEET)));
  /** What dissolves before it is thinner than a point of the picture. */
  readonly fine = weathered(new THREE.MeshStandardMaterial(SHEET), "house");
  readonly clear = drawnFirstAs(
    weathered(new THREE.MeshStandardMaterial(PANE), "house"), painted(new THREE.MeshLambertMaterial({ ...PANE, opacity: 0.35 })));
  readonly plants: Plants;
  readonly plain = new PlainHouses();
  private covered: ReadonlySet<string> = new Set();
  private readonly blocks = new Map<string, Block>();
  private readonly seenFrom = new THREE.Vector3(Infinity, 0, 0);
  private readonly seenTowards = new THREE.Vector3();
  private disposed = false;
  private eye: THREE.Vector3 | null = null;
  private busy = 0;
  private readonly waiting: Array<{ block: Block; start: () => void }> = [];

  constructor(private readonly load: FetchHouse = fetchHouse, private readonly reachM = Infinity) {
    Object.assign(this.fine, { defines: { STANDARD: "", HOUSE_FINE: "", FINE_M: FINE_M.toFixed(1) } });
    this.plants = new Plants((file) => this.load(file, "plant"), () => this.seenFrom.setX(Infinity));
    this.group.add(this.plain.group, this.plants.group);
  }

  /** Lots without a house, or whose house is still on its way, are shown plain. */
  sync(lots: readonly HouseLot[], covered: ReadonlySet<string> = new Set()): void {
    this.covered = covered;
    const wanted = new Map<string, HouseLot[]>();
    for (const lot of lots) {
      const name = this.reachM === Infinity ? blockOf(lot.key) : lot.key;
      const block = wanted.get(name);
      if (block === undefined) wanted.set(name, [lot]);
      else block.push(lot);
    }
    for (const [key, block] of this.blocks) {
      if (wanted.has(key)) continue;
      block.turn += 1;
      block.wanted = [];
      this.clearBlock(block);
      this.blocks.delete(key);
      this.seenFrom.setX(Infinity);
    }
    for (const [key, next] of wanted) {
      const block = this.blocks.get(key);
      if (block !== undefined && sameLots(block.wanted, next)) continue;
      const kept = block ?? { wanted: [], drawn: [], lots: [], loading: new Set(), settling: false, turn: 0, within: false };
      kept.wanted = next;
      kept.within = this.reaches(kept);
      this.blocks.set(key, kept);
      void this.settle(kept);
    }
    this.show();
  }

  /** What is drawn is what is wanted, though the shapes come later. */
  private show(): void {
    const plain: HouseLot[] = [];
    const covered: HouseLot[] = [];
    let changed = false;
    for (const { wanted, lots } of this.blocks.values()) {
      const drawn = new Map(lots.map((lot) => [lot.source.key, lot]));
      for (const source of wanted) {
        const lot = drawn.get(source.key);
        const over = this.covered.has(source.key);
        if (over) covered.push(source);
        else if (lot === undefined || !sameLot(lot.source, source)) plain.push(source);
        if (lot !== undefined && !over && sameLot(lot.source, source)) {
          changed = this.hide(lot, false) || changed;
          drawn.delete(source.key);
        }
      }
      for (const lot of drawn.values()) changed = this.hide(lot, true) || changed;
    }
    this.plain.show(plain, covered);
    if (changed) this.seenFrom.setX(Infinity);
  }

  private hide(lot: Lot, hidden: boolean): boolean {
    if (lot.hidden === hidden) return false;
    lot.hidden = hidden;
    for (const { mesh, first, indices } of lot.parts) {
      const index = mesh.geometry.index!;
      if (hidden) (index.array as Uint32Array).fill(0, first, first + indices.length);
      else (index.array as Uint32Array).set(indices, first);
      index.addUpdateRange(first, indices.length);
      index.needsUpdate = true;
    }
    if (lot.near instanceof THREE.Mesh) lot.near.visible = !hidden;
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
    const [file] = await this.read(block, [source]);
    block.loading.delete(source.mesh!);
    const stands = block.lots.find((lot) => lot.source.key === source.key);
    if (file === undefined || this.disposed || !block.within || !block.wanted.some((lot) => sameLot(lot, source)) ||
      (stands !== undefined && sameLot(stands.source, source))) return;
    if (stands !== undefined) {
      this.hide(stands, true);
      if (stands.near instanceof THREE.Mesh) this.drop(stands.near);
      block.lots.splice(block.lots.indexOf(stands), 1);
    }
    this.draw(block, [source], [file]);
  }

  private async loadBlock(block: Block): Promise<void> {
    const turn = ++block.turn;
    const wanted = block.wanted;
    const files = await this.read(block, wanted);
    if (files.length < wanted.length || this.disposed || block.turn !== turn) return;
    this.clearBlock(block);
    this.draw(block, wanted, files);
  }

  /** None where one of them cannot be had, or the block is left behind on the way. */
  private async read(block: Block, lots: readonly HouseLot[]): Promise<HouseFile[]> {
    try {
      const files = await Promise.all(lots.map(({ mesh, groundM }) => this.inTurn(block, async () =>
        block.within ? readHouseFile(await this.load(mesh!, "mesh"), groundM) : null)));
      return files.filter((file) => file !== null);
    } catch (error) {
      console.warn("[houses]", error);
      return [];
    }
  }

  /** The nearest block first, whatever was asked for before it. */
  private async inTurn<T>(block: Block, load: () => Promise<T>): Promise<T> {
    if (this.busy < FILES_AT_ONCE) this.busy += 1;
    else await new Promise<void>((start) => this.waiting.push({ block, start }));
    try {
      return await load();
    } finally {
      const away = new Map([...new Set(this.waiting.map((item) => item.block))].map((item) => [item, this.awayM(item)]));
      const next = this.waiting.reduce((best, item, index) =>
        best < 0 || away.get(item.block)! < away.get(this.waiting[best].block)! ? index : best, -1);
      if (next < 0) this.busy -= 1;
      else this.waiting.splice(next, 1)[0].start();
    }
  }

  private awayM({ wanted }: Block): number {
    const { eye } = this;
    if (eye === null) return Infinity;
    return Math.min(...wanted.map(({ ring, groundM }) =>
      Math.hypot(Math.min(...ring.map(([x, y]) => Math.hypot(x - eye.x, y - eye.y))), groundM - eye.z)));
  }

  private reaches(block: Block): boolean {
    return this.reachM === Infinity || this.awayM(block) < this.reachM * (block.within ? LET_GO : 1);
  }

  private follow(camera: THREE.Vector3): void {
    this.eye = (this.eye ?? new THREE.Vector3()).copy(camera);
    let left = false;
    for (const block of this.blocks.values()) {
      const within = this.reaches(block);
      if (within === block.within) continue;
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

  private draw(block: Block, sources: readonly HouseLot[], files: readonly HouseFile[]): void {
    const lots: Lot[] = sources.map((source, index) => ({
      source, middle: files[index].origin, reachM: reachOf(source, files[index].origin), plants: files[index].props.map(standing),
      near: null, parts: [], hidden: false
    }));
    block.lots.push(...lots);
    for (const { plants } of files) this.plants.want(plants);
    for (const [name, material] of [["big", this.solid], ["wide", this.solid], ["clear", this.clear]] as const) {
      const faces = joinFaces(files.map((file) => file.groups[name]));
      if (faces.indices.length === 0) continue;
      const mesh = new THREE.Mesh(houseGeometry(faces), material);
      mesh.castShadow = name !== "clear";
      if (name === "wide") mesh.userData.withinM = WIDE_M;
      mesh.receiveShadow = true;
      this.group.add(mesh);
      block.drawn.push(mesh);
      let first = 0;
      files.forEach((file, index) => {
        const count = file.groups[name].indices.length;
        const indices = faces.indices.slice(first, first + count);
        if (count > 0) lots[index].parts.push({ mesh, first, indices });
        first += count;
      });
    }
    this.seenFrom.setX(Infinity);
    this.show();
  }

  /** Without a view the eye is taken to see all round. */
  update(camera: THREE.Vector3, view?: View): void {
    this.plants.see(camera);
    const turned = view !== undefined && this.seenTowards.angleTo(view.towards) > TURN_RAD;
    if (this.seenFrom.distanceTo(camera) < STEP_M && !turned) return;
    this.follow(camera);
    this.seenFrom.copy(camera);
    if (view !== undefined) this.seenTowards.copy(view.towards);
    const grown: Array<{ plants: readonly Standing[]; awayM: number; seen: boolean }> = [];
    for (const block of this.blocks.values()) {
      for (const mesh of block.drawn) {
        const { center, radius } = mesh.geometry.boundingSphere!;
        mesh.visible = center.distanceTo(camera) - radius < (mesh.userData.withinM as number ?? Infinity);
      }
      for (const lot of block.lots) {
        if (lot.hidden) continue;
        const far = Math.hypot(lot.middle[0] - camera.x, lot.middle[1] - camera.y, lot.source.groundM - camera.z);
        const edge = far - lot.reachM;
        if (edge < NEAR_M && lot.near === null) void this.loadNear(lot, block);
        if (edge > LEAVE_M && lot.near instanceof THREE.Mesh) {
          this.drop(lot.near);
          lot.near = null;
        }
        grown.push({ plants: lot.plants, awayM: Math.max(0, edge), seen: view === undefined || sees(camera, view, lot, far) });
      }
    }
    this.plants.update(camera, STEP_M, grown);
  }

  private async loadNear(lot: Lot, block: Block): Promise<void> {
    lot.near = "loading";
    try {
      const { groups } = readHouseFile(await this.load(lot.source.mesh!, "near"), lot.source.groundM);
      if (this.disposed || !block.lots.includes(lot)) return;
      const mesh = new THREE.Mesh(houseGeometry(groups.narrow), this.fine);
      mesh.receiveShadow = true;
      mesh.visible = !lot.hidden;
      this.group.add(mesh);
      lot.near = mesh;
    } catch (error) {
      console.warn("[houses]", error);
    }
  }

  private clearBlock(block: Block): void {
    for (const mesh of block.drawn) this.drop(mesh);
    for (const { near } of block.lots) if (near instanceof THREE.Mesh) this.drop(near);
    block.drawn = [];
    block.lots = [];
  }

  private drop(mesh: THREE.Mesh): void {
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
  return Math.acos(THREE.MathUtils.clamp(along, -1, 1)) < spreadRad + TURN_RAD + Math.asin(roomM / farM);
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
