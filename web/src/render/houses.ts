import * as THREE from "three";
import { blockOf, meshAddress, type HouseLot } from "../houses";
import { joinFaces, readHouseFile, type HouseFaces, type HouseFile, type HouseProp } from "./houseMesh";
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
}

interface Block {
  wanted: readonly HouseLot[];
  drawn: THREE.Mesh[];
  lots: Lot[];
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
  readonly solid = weathered(new THREE.MeshStandardMaterial({ side: THREE.DoubleSide }), "house");
  readonly clear = weathered(new THREE.MeshStandardMaterial({ side: THREE.DoubleSide, transparent: true, depthWrite: false }), "house");
  readonly leaves = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.75, side: THREE.DoubleSide });
  private readonly blocks = new Map<string, Block>();
  private readonly plants = new Map<string, THREE.InstancedMesh>();
  private readonly shapes = new Map<string, THREE.BufferGeometry>();
  private readonly seenFrom = new THREE.Vector3(Infinity, 0, 0);
  private disposed = false;

  constructor(private readonly load: FetchHouse = fetchHouse) {}

  sync(lots: readonly HouseLot[]): void {
    const wanted = new Map<string, HouseLot[]>();
    for (const lot of lots) {
      const block = wanted.get(blockOf(lot.key));
      if (block === undefined) wanted.set(blockOf(lot.key), [lot]);
      else block.push(lot);
    }
    for (const [key, block] of this.blocks) {
      if (wanted.has(key)) continue;
      block.turn += 1;
      this.clearBlock(block);
      this.blocks.delete(key);
      this.seenFrom.setX(Infinity);
    }
    for (const [key, next] of wanted) {
      const block = this.blocks.get(key);
      if (block !== undefined && sameLots(block.wanted, next)) continue;
      const kept = block ?? { wanted: [], drawn: [], lots: [], turn: 0 };
      kept.wanted = next;
      this.blocks.set(key, kept);
      void this.loadBlock(kept);
    }
  }

  private async loadBlock(block: Block): Promise<void> {
    const turn = ++block.turn;
    await new Promise((resolve) => setTimeout(resolve, block.drawn.length === 0 ? 0 : SETTLE_MS));
    if (this.disposed || block.turn !== turn) return;
    const { wanted } = block;
    let files: HouseFile[];
    try {
      files = await Promise.all(wanted.map(async ({ mesh, groundM }) => readHouseFile(await this.load(mesh, "mesh"), groundM)));
    } catch (error) {
      console.warn("[houses]", error);
      return;
    }
    if (this.disposed || block.turn !== turn) return;
    this.clearBlock(block);
    block.lots = wanted.map((source, index) => ({
      source, middle: files[index].origin, props: files[index].props, near: null
    }));
    for (const [name, material] of [["wide", this.solid], ["clear", this.clear]] as const) {
      const faces = joinFaces(files.map((file) => file.groups[name]));
      if (faces.indices.length === 0) continue;
      const mesh = new THREE.Mesh(houseGeometry(faces), material);
      mesh.castShadow = name === "wide";
      mesh.receiveShadow = true;
      this.group.add(mesh);
      block.drawn.push(mesh);
    }
    this.seenFrom.setX(Infinity);
  }

  update(camera: THREE.Vector3): void {
    if (this.seenFrom.distanceTo(camera) < STEP_M) return;
    this.seenFrom.copy(camera);
    const plants = new Map<string, HouseProp[]>();
    for (const block of this.blocks.values()) {
      for (const lot of block.lots) {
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
      const { groups } = readHouseFile(await this.load(lot.source.mesh, "near"), lot.source.groundM);
      if (this.disposed || !block.lots.includes(lot)) return;
      const mesh = new THREE.Mesh(houseGeometry(groups.narrow), this.solid);
      mesh.receiveShadow = true;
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
    for (const block of this.blocks.values()) this.clearBlock(block);
    this.blocks.clear();
    for (const mesh of this.plants.values()) mesh.dispose();
    for (const shape of this.shapes.values()) shape.dispose();
    for (const material of [this.solid, this.clear, this.leaves]) material.dispose();
  }
}

function sameLots(a: readonly HouseLot[], b: readonly HouseLot[]): boolean {
  return a.length === b.length &&
    a.every((lot, index) => lot.key === b[index].key && lot.mesh === b[index].mesh && lot.groundM === b[index].groundM);
}
