import * as THREE from "three";
import { blockOf, meshAddress, type HouseLot } from "../houses";
import { joinFaces, readHouseFile, type HouseFaces, type HouseFile, type HouseProp } from "./houseMesh";
import { PlainHouses } from "./plainHouses";
import { plantShape, type PlantDetail } from "./plants";
import { weathered } from "./weathering";

const NEAR_M = 45;
// Further than NEAR_M, or a step back and forth would load and drop the same lot.
const LEAVE_M = 60;
const STEP_M = 4;
const WEED_M = 40;
const PLANT_M = 220;
const LEAF_M = 18;
// Lots of a block come one after the other while it is being built.
const SETTLE_MS = 200;

export type FetchHouse = (mesh: string, part: "mesh" | "near") => Promise<ArrayBuffer>;

const fetchHouse: FetchHouse = async (mesh, part) => {
  const response = await fetch(meshAddress(mesh, part));
  if (!response.ok) throw new Error(`house ${mesh}: ${response.status}`);
  return response.arrayBuffer();
};

interface Lot {
  source: HouseLot;
  middle: [number, number];
  props: HouseProp[];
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
}

export function houseGeometry(faces: HouseFaces): THREE.BufferGeometry {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(faces.positions, 3));
  geometry.setAttribute("normal", new THREE.BufferAttribute(faces.normals, 4, true));
  geometry.setAttribute("paint", new THREE.BufferAttribute(faces.paint, 4, true));
  geometry.setAttribute("made", new THREE.BufferAttribute(faces.made, 4));
  geometry.setIndex(new THREE.BufferAttribute(faces.indices, 1));
  geometry.computeBoundingSphere();
  return geometry;
}

/** The houses of the town: whole blocks from afar, the fine parts of a lot only close by. */
export class Houses {
  readonly group = new THREE.Group();
  readonly solid = weathered(new THREE.MeshStandardMaterial({
    // A lit wall drawn into the shadow map would stripe itself.
    side: THREE.DoubleSide, shadowSide: THREE.BackSide
  }), "house");
  readonly clear = weathered(new THREE.MeshStandardMaterial({ side: THREE.DoubleSide, transparent: true, depthWrite: false }), "house");
  readonly leaves = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.75, side: THREE.DoubleSide });
  readonly plain = new PlainHouses();
  private covered: ReadonlySet<string> = new Set();
  private readonly blocks = new Map<string, Block>();
  private readonly plants = new Map<string, THREE.InstancedMesh>();
  private readonly shapes = new Map<string, THREE.BufferGeometry>();
  private readonly seenFrom = new THREE.Vector3(Infinity, 0, 0);
  private disposed = false;

  constructor(private readonly load: FetchHouse = fetchHouse) {
    this.group.add(this.plain.group);
  }

  /** Lots without a house, or whose house is still on its way, are shown plain. */
  sync(lots: readonly HouseLot[], covered: ReadonlySet<string> = new Set()): void {
    this.covered = covered;
    const wanted = new Map<string, HouseLot[]>();
    for (const lot of lots) {
      const block = wanted.get(blockOf(lot.key));
      if (block === undefined) wanted.set(blockOf(lot.key), [lot]);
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
      const kept = block ?? { wanted: [], drawn: [], lots: [], loading: new Set(), settling: false, turn: 0 };
      kept.wanted = next;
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
    if (this.disposed) return;
    if (block.wanted.every(({ mesh }) => mesh !== null)) return this.loadBlock(block);
    for (const source of block.wanted) {
      if (source.mesh === null || block.loading.has(source.mesh) || block.lots.some((lot) => sameLot(lot.source, source))) continue;
      void this.loadLot(block, source);
    }
  }

  private async loadLot(block: Block, source: HouseLot): Promise<void> {
    block.loading.add(source.mesh!);
    const [file] = await this.read([source]);
    block.loading.delete(source.mesh!);
    const stands = block.lots.find((lot) => lot.source.key === source.key);
    if (file === undefined || this.disposed || !block.wanted.some((lot) => sameLot(lot, source)) ||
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
    const files = await this.read(wanted);
    if (files.length < wanted.length || this.disposed || block.turn !== turn) return;
    this.clearBlock(block);
    this.draw(block, wanted, files);
  }

  /** None where one of them cannot be had. */
  private async read(lots: readonly HouseLot[]): Promise<HouseFile[]> {
    try {
      return await Promise.all(lots.map(async ({ mesh, groundM }) => readHouseFile(await this.load(mesh!, "mesh"), groundM)));
    } catch (error) {
      console.warn("[houses]", error);
      return [];
    }
  }

  private draw(block: Block, sources: readonly HouseLot[], files: readonly HouseFile[]): void {
    const lots: Lot[] = sources.map((source, index) => ({
      source, middle: files[index].origin, props: files[index].props, near: null, parts: [], hidden: false
    }));
    block.lots.push(...lots);
    for (const [name, material] of [["wide", this.solid], ["clear", this.clear]] as const) {
      const faces = joinFaces(files.map((file) => file.groups[name]));
      if (faces.indices.length === 0) continue;
      const mesh = new THREE.Mesh(houseGeometry(faces), material);
      mesh.castShadow = name === "wide";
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

  update(camera: THREE.Vector3): void {
    if (this.seenFrom.distanceTo(camera) < STEP_M) return;
    this.seenFrom.copy(camera);
    const plants = new Map<string, HouseProp[]>();
    for (const block of this.blocks.values()) {
      for (const lot of block.lots) {
        if (lot.hidden) continue;
        const far = Math.hypot(lot.middle[0] - camera.x, lot.middle[1] - camera.y, lot.source.groundM - camera.z);
        if (far < NEAR_M && lot.near === null) void this.loadNear(lot, block);
        if (far > LEAVE_M && lot.near instanceof THREE.Mesh) {
          this.drop(lot.near);
          lot.near = null;
        }
        if (far > PLANT_M) continue;
        for (const prop of lot.props) {
          if (prop[0] === "weed" && far > WEED_M) continue;
          const close = Math.hypot(prop[1] - camera.x, prop[2] - camera.y) < LEAF_M && camera.z - prop[3] < LEAF_M;
          const drawn = `${prop[0]}/${close ? "near" : "far"}`;
          const same = plants.get(drawn);
          if (same === undefined) plants.set(drawn, [prop]);
          else same.push(prop);
        }
      }
    }
    for (const kind of new Set([...this.plants.keys(), ...plants.keys()])) this.plant(kind, plants.get(kind) ?? []);
  }

  private async loadNear(lot: Lot, block: Block): Promise<void> {
    lot.near = "loading";
    try {
      const { groups } = readHouseFile(await this.load(lot.source.mesh!, "near"), lot.source.groundM);
      if (this.disposed || !block.lots.includes(lot)) return;
      const mesh = new THREE.Mesh(houseGeometry(groups.narrow), this.solid);
      mesh.receiveShadow = true;
      mesh.visible = !lot.hidden;
      this.group.add(mesh);
      lot.near = mesh;
    } catch (error) {
      console.warn("[houses]", error);
    }
  }

  private plant(drawn: string, props: HouseProp[]): void {
    let mesh = this.plants.get(drawn);
    if (mesh === undefined || mesh.instanceMatrix.count < props.length) {
      if (mesh !== undefined) {
        mesh.removeFromParent();
        mesh.dispose();
      }
      const [kind, detail] = drawn.split("/") as [string, PlantDetail];
      let shape = this.shapes.get(drawn);
      if (shape === undefined) this.shapes.set(drawn, shape = plantShape(kind, detail));
      mesh = new THREE.InstancedMesh(shape, this.leaves, Math.max(32, props.length * 2));
      mesh.castShadow = kind !== "weed";
      mesh.receiveShadow = true;
      // Lies all round the camera, so it is never all out of view.
      mesh.frustumCulled = false;
      this.plants.set(drawn, mesh);
      this.group.add(mesh);
    }
    const matrix = new THREE.Matrix4();
    const size = new THREE.Vector3();
    props.forEach(([, x, y, z, scale, turn], index) => {
      matrix.makeRotationZ(turn).scale(size.setScalar(scale)).setPosition(x, y, z);
      mesh.setMatrixAt(index, matrix);
    });
    mesh.count = props.length;
    mesh.instanceMatrix.needsUpdate = true;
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
    for (const mesh of this.plants.values()) mesh.dispose();
    for (const shape of this.shapes.values()) shape.dispose();
    for (const material of [this.solid, this.clear, this.leaves]) material.dispose();
  }
}

function sameLots(a: readonly HouseLot[], b: readonly HouseLot[]): boolean {
  return a.length === b.length && a.every((lot, index) => sameLot(lot, b[index]));
}

function sameLot(a: HouseLot, b: HouseLot): boolean {
  return a.key === b.key && a.mesh === b.mesh && a.groundM === b.groundM;
}
