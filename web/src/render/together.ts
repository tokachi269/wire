import * as THREE from "three";
import { CASTS, fromM, type Coarse, type Coarser } from "./coarser";
import type { Sight } from "./sight";

// Three.js gives each draw one matrix. Here a draw has many copies, whose numbers follow each other in the
// same list: a turn of the head then sends numbers to the card, and the matrices stay there.
const chunks = THREE.ShaderChunk as Record<string, string>;
chunks.batching_vertex = chunks.batching_vertex
  .replace("getIndirectIndex( gl_DrawID )", "getIndirectIndex( int( getIndirectIndex( gl_DrawID ) ) + gl_InstanceID )");
// Where a draw has no number, its vertices have: to tell the card before each takes longer than the draw.
chunks.batching_pars_vertex = chunks.batching_pars_vertex
  .replace("#define gl_DrawID _gl_DrawID", "#define gl_DrawID int( partIndex )")
  .replace("uniform int _gl_DrawID;", "attribute float partIndex;");

/**
 * Of an InstancedMesh: which of its corners are drawn for how many of these copies.
 * Each part starts with the same copy, so those that are to have the most come first.
 */
export interface Drawing {
  copies: ArrayLike<number>;
  parts: ReadonlyArray<readonly [start: number, count: number, copies: number]>;
}

/** What is seen of a mesh, and what casts its shadow, where these differ or are more than one part. */
export interface Drawings {
  seen: Drawing;
  shaded: Drawing;
}

/** What can be seen of copies that stand all over a town, and their shapes for further away. */
export interface Outlook {
  sight: Sight;
  coarser: Coarser;
}

/** Of a mesh that stands for another: how far off its shape may be where it is drawn. */
interface Range {
  fromOffM: number;
  toOffM: number;
  casts: boolean;
}

interface Draws {
  starts: Int32Array;
  counts: Int32Array;
  copies: Int32Array;
  used: number;
}

const noDraws = (room: number): Draws =>
  ({ starts: new Int32Array(room), counts: new Int32Array(room), copies: new Int32Array(room), used: 0 });

/** The same with one draw for all that lie side by side, which only those of a single copy can share. */
function joined({ starts, counts, copies, used }: Draws): Draws {
  const all = noDraws(starts.length);
  const order = Array.from({ length: used }, (_, draw) => draw)
    .filter((draw) => counts[draw] > 0 && copies[draw] > 0).sort((a, b) => starts[a] - starts[b]);
  for (const draw of order) {
    const last = all.used - 1;
    if (last >= 0 && copies[draw] === 1 && all.copies[last] === 1 && all.starts[last] + all.counts[last] * 4 === starts[draw]) {
      all.counts[last] += counts[draw];
      continue;
    }
    [all.starts[all.used], all.counts[all.used], all.copies[all.used]] = [starts[draw], counts[draw], copies[draw]];
    all.used += 1;
  }
  return all;
}

/** Free and used parts of a long array. */
class Room {
  private free: Array<[at: number, length: number]> = [];
  constructor(size: number) {
    this.free.push([0, size]);
  }

  take(length: number): number | null {
    const which = this.free.findIndex(([, free]) => free >= length);
    if (which < 0) return null;
    const gap = this.free[which];
    const at = gap[0];
    gap[0] += length;
    gap[1] -= length;
    if (gap[1] === 0) this.free.splice(which, 1);
    return at;
  }

  give(at: number, length: number): void {
    if (length === 0) return;
    let before = this.free.findIndex(([start]) => start > at);
    if (before < 0) before = this.free.length;
    this.free.splice(before, 0, [at, length]);
    for (let index = Math.min(before + 1, this.free.length - 1); index > Math.max(0, before - 1); index -= 1) {
      const [low, high] = [this.free[index - 1], this.free[index]];
      if (low[0] + low[1] !== high[0]) continue;
      low[1] += high[1];
      this.free.splice(index, 1);
    }
  }

  largest(): number {
    return this.free.reduce((most, [, length]) => Math.max(most, length), 0);
  }
}

interface Held {
  vertexAt: number;
  vertices: number;
  indexAt: number;
  indices: number;
  written: number;
  part: number;
}

const SHADOW = new THREE.MeshDepthMaterial({ depthPacking: THREE.RGBADepthPacking });
const isCut = (material: THREE.Material | THREE.Material[]) =>
  [material].flat().some(({ alphaTest, alphaToCoverage }) => alphaTest > 0 || alphaToCoverage);

type Numbers = Float32Array | Uint8Array | Int8Array | Uint16Array | Int16Array | Uint32Array | Int32Array;

/**
 * A buffer of the card cannot be made longer, and to send a long one again stops the view.
 * So what comes later goes into another of no more than so many vertices.
 */
const PAGE_VERTICES = 1 << 17;
/** How many times the room that is needed may be taken before what is out of view has to go. */
const SPARE = 2.5;
/** One draw call for many meshes of a material, each in its place in one long set of vertices. */
class Batch extends THREE.Mesh {
  readonly isBatchedMesh = true;
  readonly _colorsTexture = null;
  // Anything but null has the material worked out anew at every draw.
  readonly colorTexture = null;
  _matricesTexture: THREE.DataTexture;
  _indirectTexture: THREE.DataTexture;
  _multiDrawStarts!: Int32Array;
  _multiDrawCounts!: Int32Array;
  _multiDrawInstances!: Int32Array;
  _multiDrawCount = 0;
  private readonly held = new Map<string, Held>();
  /** Of these, what nobody will ask for again. */
  private readonly over = new Set<string>();
  private readonly vertices: Room;
  private readonly corners: Room;
  private seen = noDraws(16);
  private shading = noDraws(16);
  /** Where the copies of each draw begin, and then the copies, for what is seen and for the shadow. */
  private readonly lists = [list(16), list(16)];
  private sources: THREE.Mesh[] = [];
  private places: string[] = [];
  private readonly listed: number[] = [];
  private readonly laid: number[] = [];
  /** Where the matrices of each mesh begin. */
  private bases: number[] = [];
  /** Whether a shape lies elsewhere than when the list was made. */
  private moved = false;
  private parts = 0;
  private readonly freeParts: number[] = [];

  constructor(like: THREE.Mesh, readonly size: number, corners: number, private readonly outlook: Outlook | null) {
    super(new THREE.BufferGeometry(), like.material);
    this.vertices = new Room(size);
    this.corners = new Room(corners);
    for (const [name, from] of Object.entries(like.geometry.attributes)) {
      const array = new (arrayOf(from).constructor as Float32ArrayConstructor)(size * from.itemSize);
      this.geometry.setAttribute(name, new THREE.BufferAttribute(array, from.itemSize, from.normalized));
    }
    if (!Together.numbered) this.geometry.setAttribute("partIndex", new THREE.BufferAttribute(new Float32Array(size), 1));
    this.geometry.setIndex(new THREE.BufferAttribute(new Uint32Array(corners), 1));
    this.castShadow = like.castShadow;
    this.receiveShadow = like.receiveShadow;
    this.renderOrder = like.renderOrder;
    this.layers.mask = like.layers.mask;
    // The one three.js has for all others would be worked out anew at each change between them and these.
    this.customDepthMaterial = like.customDepthMaterial ?? (isCut(like.material) ? undefined : SHADOW);
    // The parts lie all over the town.
    this.frustumCulled = false;
    this.matrixAutoUpdate = false;
    this.boundingSphere = new THREE.Sphere();
    this.geometry.boundingSphere = this.boundingSphere;
    this._matricesTexture = matrices(64);
    this._indirectTexture = this.lists[0];
    this.use(this.seen);
  }

  boundingSphere: THREE.Sphere;

  override onBeforeShadow = (): void => this.use(this.shading);
  override onAfterShadow = (): void => this.use(this.seen);

  private use(draws: Draws): void {
    const { starts, counts, copies, used } = draws;
    this._indirectTexture = this.lists[draws === this.seen ? 0 : 1];
    // Three.js draws all there are where it has to do so one by one.
    this._multiDrawStarts = starts.subarray(0, used);
    this._multiDrawCounts = counts.subarray(0, used);
    this._multiDrawInstances = copies.subarray(0, used);
    this._multiDrawCount = used;
  }

  /** Which of these it has as they are now. */
  kept(wanted: ReadonlyMap<string, THREE.BufferGeometry>): string[] {
    return [...this.held].flatMap(([shape, { written }]) => {
      const geometry = wanted.get(shape);
      if (geometry === undefined) {
        if (this.over.has(shape)) this.letGo(shape);
        return [];
      }
      if (versionOf(geometry) === written) return [shape];
      this.letGo(shape);
      return [];
    });
  }

  /**
   * Lets go of every shape that is not among these. Most of them come back as the eye moves, and sending
   * them anew each time takes longer than all the drawing, so they stay until there is no room.
   */
  clearFor(wanted: ReadonlyMap<string, THREE.BufferGeometry>): void {
    for (const shape of [...this.held.keys()]) if (!wanted.has(shape)) this.letGo(shape);
  }

  fits(geometry: THREE.BufferGeometry): boolean {
    return this.vertices.largest() >= verticesOf(geometry) && this.corners.largest() >= indicesOf(geometry);
  }

  show(sources: THREE.Mesh[], places: string[]): void {
    const same = places.length === this.places.length && places.every((place, index) => place === this.places[index]);
    // The list goes to the card whole, and of many of them most stay as they were.
    if (!noted(sources, this.listed) && same && !this.moved) return;
    this.moved = false;
    this.sources = sources;
    this.places = places;
    if (changedMatrices(sources, this.laid)) this.lay();
    this.list(1);
    this.list(0);
    this.visible = sources.length > 0;
  }

  /** What is seen has changed, and nothing else. */
  lookAgain(): void {
    if (this.outlook !== null && this.sources.length > 0) this.list(0);
  }

  private lay(): void {
    const all = new Map<object, number>();
    let copies = 0;
    // The shapes for near and far stand in the same places.
    this.bases = this.sources.map((mesh) => {
      const held = matricesOf(mesh);
      if (!all.has(held)) {
        all.set(held, copies);
        copies += copiesOf(mesh);
      }
      return all.get(held)!;
    });
    if (copies > capacity(this._matricesTexture) / 4) {
      this._matricesTexture.dispose();
      this._matricesTexture = matrices(Math.ceil(copies * 1.5));
    }
    const places = this._matricesTexture.image.data as unknown as Float32Array;
    this.sources.forEach((mesh, index) => {
      if (!(mesh instanceof THREE.InstancedMesh)) mesh.matrixWorld.toArray(places, this.bases[index] * 16);
      else if (all.delete(mesh.instanceMatrix)) places.set((mesh.instanceMatrix.array as Float32Array).subarray(0, mesh.count * 16), this.bases[index] * 16);
    });
    this._matricesTexture.needsUpdate = true;
  }

  private list(which: 0 | 1): void {
    const wanted = Math.max(this.parts, this.sources.reduce((sum, mesh) =>
      sum + (drawingsOf(mesh)?.[which === 0 ? "seen" : "shaded"].parts.length ?? 1), 0));
    let draws = which === 0 ? this.seen : this.shading;
    if (wanted > draws.starts.length) draws = noDraws(Math.ceil(wanted * 1.5));
    draws.used = 0;
    const most = wanted + this.sources.reduce((sum, mesh) => sum + Math.max(copiesOf(mesh), drawingsOf(mesh)?.[which === 0 ? "seen" : "shaded"].copies.length ?? 0), 0);
    if (most > scratch.length) scratch = new Uint32Array(Math.ceil(most * 1.5));
    let end = wanted;
    this.sources.forEach((mesh, index) => {
      const held = this.held.get(this.places[index])!;
      const base = this.bases[index];
      const first = end;
      const drawing = drawingsOf(mesh)?.[which === 0 ? "seen" : "shaded"];
      if (drawing !== undefined) for (let at = 0; at < drawing.copies.length; at += 1) scratch[end++] = base + drawing.copies[at];
      else if (which === 0 && this.outlook !== null && mesh instanceof THREE.InstancedMesh) end = listSeen(mesh, this.outlook.sight, base, end);
      else if (which === 0 || rangeOf(mesh)?.casts !== false) for (let copy = 0; copy < copiesOf(mesh); copy += 1) scratch[end++] = base + copy;
      for (const [start, count, copies] of drawing?.parts ?? [[0, held.indices, end - first] as const]) {
        scratch[Together.numbered ? draws.used : held.part] = first;
        draws.starts[draws.used] = (held.indexAt + start) * 4;
        draws.counts[draws.used] = count;
        draws.copies[draws.used] = copies;
        draws.used += 1;
      }
    });
    if (!Together.numbered) draws = joined(draws);
    if (end > capacity(this.lists[which])) {
      this.lists[which].dispose();
      this.lists[which] = list(Math.ceil(end * 1.5));
    }
    (this.lists[which].image.data as unknown as Uint32Array).set(scratch.subarray(0, end));
    this.lists[which].needsUpdate = true;
    if (which === 0) this.use(this.seen = draws);
    else this.shading = draws;
  }

  hold(shape: string, geometry: THREE.BufferGeometry): void {
    this.moved = true;
    const written = versionOf(geometry);
    const [vertices, indices] = [verticesOf(geometry), indicesOf(geometry)];
    const vertexAt = this.vertices.take(vertices)!;
    const indexAt = this.corners.take(indices)!;
    for (const [name, from] of Object.entries(geometry.attributes)) {
      const to = this.geometry.getAttribute(name) as THREE.BufferAttribute;
      copy(from, vertices, to.array as Numbers, vertexAt);
      to.addUpdateRange(vertexAt * to.itemSize, vertices * to.itemSize);
      to.needsUpdate = true;
    }
    const part = this.freeParts.pop() ?? this.parts++;
    const parts = this.geometry.getAttribute("partIndex") as THREE.BufferAttribute | undefined;
    if (parts !== undefined) {
      (parts.array as Float32Array).fill(part, vertexAt, vertexAt + vertices);
      parts.addUpdateRange(vertexAt, vertices);
      parts.needsUpdate = true;
    }
    const to = this.geometry.index!;
    for (let index = 0; index < indices; index += 1) {
      (to.array as Uint32Array)[indexAt + index] = vertexAt + (geometry.index === null ? index : geometry.index.array[index]);
    }
    to.addUpdateRange(indexAt, indices);
    to.needsUpdate = true;
    this.held.set(shape, { vertexAt, vertices, indexAt, indices, written, part });
    this.over.delete(shape);
    geometry.addEventListener("dispose", this.end);
  }

  private readonly end = ({ target }: { target: THREE.BufferGeometry }): void => {
    target.removeEventListener("dispose", this.end);
    const shape = shapeOf(target);
    for (const held of this.held.keys()) if (held === shape || held.startsWith(`${shape}@`)) this.over.add(held);
  };

  private letGo(shape: string): void {
    const held = this.held.get(shape)!;
    this.over.delete(shape);
    this.vertices.give(held.vertexAt, held.vertices);
    this.corners.give(held.indexAt, held.indices);
    this.freeParts.push(held.part);
    this.held.delete(shape);
  }

  dispose(): void {
    this.geometry.dispose();
    this._matricesTexture.dispose();
    for (const texture of this.lists) texture.dispose();
  }
}

/**
 * Draws the meshes of a group that is not itself in the scene, all of a material in one call:
 * the browser spends its time on calls, not on triangles.
 */
export class Together {
  /** Firefox cannot draw many parts in one call and tell them apart by their number. */
  static numbered = true;
  readonly group = new THREE.Group();
  private readonly batches = new Map<string, { batches: Batch[]; drawn: number[] }>();
  private readonly kinds = new WeakMap<THREE.Mesh, { key: string; material: unknown; geometry: THREE.BufferGeometry; casts: boolean }>();

  private readonly leveled = new WeakMap<THREE.Mesh, { levels: readonly Coarse[]; meshes: THREE.InstancedMesh[] }>();
  private readonly deaf: () => void;

  /** With an `outlook`, copies that are out of sight only cast their shadows. */
  constructor(private readonly sources: THREE.Object3D, private readonly outlook: Outlook | null = null) {
    this.deaf = outlook?.sight.hear(() => {
      for (const { batches } of this.batches.values()) for (const batch of batches) batch.lookAgain();
    }) ?? (() => undefined);
  }

  /** Cheap where nothing has changed, so nobody has to tell. Says whether something has. */
  update(): boolean {
    let changed = false;
    const wanted = new Map<string, THREE.Mesh[]>();
    for (const child of this.sources.children) {
      const mesh = child as THREE.Mesh;
      if (!mesh.visible || copiesOf(mesh) === 0) continue;
      const key = this.kindOf(mesh);
      const same = wanted.get(key);
      if (same === undefined) wanted.set(key, [...this.levelsOf(mesh)]);
      else same.push(...this.levelsOf(mesh));
    }
    for (const [key, held] of this.batches) {
      if (wanted.has(key)) continue;
      for (const batch of held.batches) this.remove(batch);
      this.batches.delete(key);
      changed = true;
    }
    for (const [key, meshes] of wanted) {
      let held = this.batches.get(key);
      if (held === undefined) {
        held = { batches: [], drawn: [] };
        this.batches.set(key, held);
      }
      if (!noted(meshes, held.drawn)) continue;
      held.batches = this.spread(meshes, held.batches);
      changed = true;
    }
    return changed;
  }

  /** Puts what came at different times into as few draws as there can be. All of it is sent again. */
  pack(): void {
    for (const { batches } of this.batches.values()) for (const batch of batches) this.remove(batch);
    this.batches.clear();
  }

  /** What is drawn for it, each where its shape is right. */
  private levelsOf(mesh: THREE.Mesh): readonly THREE.Mesh[] {
    const levels = this.outlook?.coarser.of(mesh.geometry) ?? [];
    if (levels.length === 0 || !(mesh instanceof THREE.InstancedMesh)) return [mesh];
    let known = this.leveled.get(mesh);
    if (known === undefined || known.levels !== levels) {
      known = { levels, meshes: [] };
      let last: THREE.InstancedMesh | null = null;
      for (const [level, { geometry, offM }] of [{ geometry: mesh.geometry, offM: 0 }, ...levels].entries()) {
        if (last === null || last.geometry !== geometry) {
          if (last !== null) rangeOf(last)!.toOffM = offM;
          last = new THREE.InstancedMesh(geometry, mesh.material, 0);
          last.customDepthMaterial = mesh.customDepthMaterial;
          last.userData.range = { fromOffM: offM, toOffM: Infinity, casts: false } satisfies Range;
          known!.meshes.push(last);
        }
        if (level === CASTS) rangeOf(last)!.casts = true;
      }
      this.leveled.set(mesh, known);
    }
    for (const one of known.meshes) {
      one.instanceMatrix = mesh.instanceMatrix;
      one.count = mesh.count;
      one.castShadow = mesh.castShadow;
      one.receiveShadow = mesh.receiveShadow;
    }
    return known.meshes;
  }

  private spread(meshes: THREE.Mesh[], before: readonly Batch[]): Batch[] {
    const batches = [...before];
    const places = placesOf(meshes);
    const wanted = new Map(meshes.map((mesh, index) => [places[index], mesh.geometry]));
    const fresh = new Map(wanted);
    const home = new Map<string, Batch>();
    for (const batch of batches) {
      for (const shape of batch.kept(wanted)) {
        home.set(shape, batch);
        fresh.delete(shape);
      }
    }
    let cleared = false;
    const all = [...wanted.values()].reduce((sum, geometry) => sum + verticesOf(geometry), 0);
    let [vertices, corners] = [0, 0];
    for (const geometry of fresh.values()) {
      vertices += verticesOf(geometry);
      corners += indicesOf(geometry);
    }
    for (const [shape, geometry] of fresh) {
      let batch = batches.find((one) => one.fits(geometry));
      if (batch === undefined && !cleared && batches.reduce((sum, { size }) => sum + size, 0) > SPARE * all) {
        cleared = true;
        for (const one of batches) one.clearFor(wanted);
        batch = batches.find((one) => one.fits(geometry));
      }
      if (batch === undefined) {
        // As much again as there is already, or what comes one by one would each get its own.
        const wantedSize = Math.max(1.5 * vertices, batches.reduce((sum, { size }) => sum + size, 0));
        const share = Math.min(wantedSize, PAGE_VERTICES) / vertices;
        const room = (all: number, own: number) => Math.max(own, Math.ceil(all * share));
        batch = new Batch(meshes[0], room(vertices, verticesOf(geometry)), room(corners, indicesOf(geometry)), this.outlook);
        batches.push(batch);
        this.group.add(batch);
      }
      batch.hold(shape, geometry);
      home.set(shape, batch);
      vertices -= verticesOf(geometry);
      corners -= indicesOf(geometry);
    }
    const shown = new Map(batches.map((batch) => [batch, { meshes: [] as THREE.Mesh[], places: [] as string[] }]));
    meshes.forEach((mesh, index) => {
      const own = shown.get(home.get(places[index])!)!;
      own.meshes.push(mesh);
      own.places.push(places[index]);
    });
    for (const [batch, own] of shown) batch.show(own.meshes, own.places);
    if (!cleared) return batches;
    return batches.filter((batch) => {
      if (shown.get(batch)!.meshes.length > 0) return true;
      this.remove(batch);
      return false;
    });
  }

  private remove(batch: Batch): void {
    batch.removeFromParent();
    batch.dispose();
  }

  private kindOf(mesh: THREE.Mesh): string {
    const known = this.kinds.get(mesh);
    if (known !== undefined && known.material === mesh.material && known.geometry === mesh.geometry && known.casts === mesh.castShadow) return known.key;
    mesh.updateMatrixWorld(true);
    const key = [
      [mesh.material].flat().map(({ uuid }) => uuid).join("+"), mesh.customDepthMaterial?.uuid,
      mesh.castShadow, mesh.receiveShadow, mesh.renderOrder, mesh.layers.mask,
      ...Object.entries(mesh.geometry.attributes).map(([name, attribute]) =>
        `${name}:${arrayOf(attribute).constructor.name}:${attribute.itemSize}:${attribute.normalized}`).sort()
    ].join();
    this.kinds.set(mesh, { key, material: mesh.material, geometry: mesh.geometry, casts: mesh.castShadow });
    return key;
  }

  dispose(): void {
    for (const { batches } of this.batches.values()) for (const batch of batches) batch.dispose();
    this.batches.clear();
    this.group.clear();
    this.deaf();
  }
}

/** Has shaders made for what will be drawn together later. */
export function samplesTogether(meshes: readonly THREE.Mesh[]): THREE.Group {
  const together = new Together(new THREE.Group().add(...meshes));
  together.update();
  return together.group;
}

const verticesOf = (geometry: THREE.BufferGeometry) => geometry.getAttribute("position").count;
const indicesOf = (geometry: THREE.BufferGeometry) => geometry.index?.count ?? verticesOf(geometry);

const rangeOf = (mesh: THREE.Mesh) => mesh.userData.range as Range | undefined;

/** Numbers that are on their way to the card. */
let scratch = new Uint32Array(1024);

interface Spheres {
  version: number;
  of: THREE.Sphere;
  /** Middle and reach of each copy. */
  all: Float32Array;
  sizes: Float32Array;
  aways: Float32Array;
  by: Sight | null;
  taken: number;
}

const spheres = new WeakMap<THREE.BufferAttribute, Spheres>();

function spheresOf(mesh: THREE.InstancedMesh): Spheres {
  if (mesh.geometry.boundingSphere === null) mesh.geometry.computeBoundingSphere();
  const of = mesh.geometry.boundingSphere!;
  const { array, version } = mesh.instanceMatrix;
  const before = spheres.get(mesh.instanceMatrix);
  if (before?.version === version && before.of === of && before.sizes.length >= mesh.count) return before;
  const [all, sizes] = [new Float32Array(mesh.count * 4), new Float32Array(mesh.count)];
  for (let copy = 0; copy < mesh.count; copy += 1) {
    const start = copy * 16;
    for (let row = 0; row < 3; row += 1) {
      all[copy * 4 + row] = array[start + row] * of.center.x + array[start + 4 + row] * of.center.y + array[start + 8 + row] * of.center.z + array[start + 12 + row];
    }
    sizes[copy] = Math.max(...[0, 4, 8].map((axis) => Math.hypot(array[start + axis], array[start + axis + 1], array[start + axis + 2])));
    all[copy * 4 + 3] = of.radius * sizes[copy];
  }
  const made = { version, of, all, sizes, aways: new Float32Array(mesh.count), by: null, taken: 0 };
  spheres.set(mesh.instanceMatrix, made);
  return made;
}

/** Puts the numbers of the copies in sight at the end of the list, and says where it ends now. */
function listSeen(mesh: THREE.InstancedMesh, sight: Sight, base: number, end: number): number {
  const range = rangeOf(mesh);
  const nearM = range === undefined ? 0 : fromM(range.fromOffM);
  const farM = range === undefined ? Infinity : fromM(range.toOffM);
  const known = spheresOf(mesh);
  const { aways, sizes } = known;
  // The shapes for near and far ask for the same.
  if (known.by !== sight || known.taken !== sight.taken) {
    sight.look(known.all, sizes.length, aways);
    known.by = sight;
    known.taken = sight.taken;
  }
  for (let copy = 0; copy < mesh.count; copy += 1) {
    const away = aways[copy];
    const size = sizes[copy];
    // One of no size stands for what has been taken away.
    if (away >= nearM * size && away < farM * size && size > 0) scratch[end++] = base + copy;
  }
  return end;
}

const matricesOf = (mesh: THREE.Mesh): object => mesh instanceof THREE.InstancedMesh ? mesh.instanceMatrix : mesh;

const copiesOf = (mesh: THREE.Mesh) => mesh instanceof THREE.InstancedMesh ? mesh.count : 1;
const drawingsOf = (mesh: THREE.Mesh) => mesh.userData.drawings as Drawings | undefined;

/** Writes down how these meshes are, and tells whether that is new. */
function noted(meshes: readonly THREE.Mesh[], drawn: number[]): boolean {
  return changedIn(drawn, meshes, (mesh, note) => {
    note(mesh.id);
    note(mesh.geometry.id);
    note(versionOf(mesh.geometry));
    note(copiesOf(mesh));
    note(mesh instanceof THREE.InstancedMesh ? mesh.instanceMatrix.version : -1);
    const drawings = drawingsOf(mesh);
    note(drawings === undefined ? -1 : numberOf(drawings));
  });
}

const changedMatrices = (meshes: readonly THREE.Mesh[], laid: number[]): boolean => changedIn(laid, meshes, (mesh, note) => {
  note(numberOf(matricesOf(mesh)));
  note(copiesOf(mesh));
  note(mesh instanceof THREE.InstancedMesh ? mesh.instanceMatrix.version : -1);
});

function changedIn(
  noted: number[], meshes: readonly THREE.Mesh[], each: (mesh: THREE.Mesh, note: (value: number) => void) => void
): boolean {
  let changed = false;
  let at = 0;
  for (const mesh of meshes) {
    each(mesh, (value) => {
      if (noted[at] !== value) changed = true;
      noted[at] = value;
      at += 1;
    });
  }
  if (noted.length !== at) changed = true;
  noted.length = at;
  return changed;
}

const shapes = new WeakMap<THREE.BufferGeometry, string>();
const numbers = new WeakMap<object, number>();
let last = 0;
const numberOf = (thing: object) => {
  if (!numbers.has(thing)) numbers.set(thing, last += 1);
  return numbers.get(thing)!;
};

/** What each of these needs to have vertices for. Those that have a number of their own can be used by one draw only. */
function placesOf(meshes: readonly THREE.Mesh[]): string[] {
  const used = new Map<string, number>();
  return meshes.map(({ geometry }) => {
    const shape = shapeOf(geometry);
    if (Together.numbered) return shape;
    const before = used.get(shape) ?? 0;
    used.set(shape, before + 1);
    return `${shape}@${before}`;
  });
}

function shapeOf(geometry: THREE.BufferGeometry): string {
  let shape = shapes.get(geometry);
  if (shape === undefined) {
    shape = `${numberOf(geometry.getAttribute("position"))}:${geometry.index === null ? "" : numberOf(geometry.index)}`;
    shapes.set(geometry, shape);
  }
  return shape;
}

function versionOf(geometry: THREE.BufferGeometry): number {
  let version = geometry.index?.version ?? 0;
  for (const name in geometry.attributes) {
    const attribute = geometry.attributes[name];
    version += attribute instanceof THREE.InterleavedBufferAttribute ? attribute.data.version : attribute.version;
  }
  return version;
}

const arrayOf = (attribute: THREE.BufferAttribute | THREE.InterleavedBufferAttribute): Numbers =>
  (attribute instanceof THREE.InterleavedBufferAttribute ? attribute.data.array : attribute.array) as Numbers;

function copy(from: THREE.BufferAttribute | THREE.InterleavedBufferAttribute, count: number, to: Numbers, vertexAt: number): void {
  const { itemSize } = from;
  const array = arrayOf(from);
  if (!(from instanceof THREE.InterleavedBufferAttribute)) {
    to.set(array.subarray(0, count * itemSize), vertexAt * itemSize);
    return;
  }
  const { offset, data: { stride } } = from;
  for (let vertex = 0; vertex < count; vertex += 1) {
    for (let part = 0; part < itemSize; part += 1) to[(vertexAt + vertex) * itemSize + part] = array[vertex * stride + offset + part];
  }
}

const capacity = ({ image }: THREE.DataTexture) => image.width * image.height;

function matrices(copies: number): THREE.DataTexture {
  // A matrix is four texels, and none goes over the end of a row.
  const side = Math.max(4, Math.ceil(Math.sqrt(copies * 4) / 4) * 4);
  const texture = new THREE.DataTexture(new Float32Array(side * side * 4), side, side, THREE.RGBAFormat, THREE.FloatType);
  texture.needsUpdate = true;
  return texture;
}

function list(numbers: number): THREE.DataTexture {
  const side = Math.ceil(Math.sqrt(numbers));
  const texture = new THREE.DataTexture(new Uint32Array(side * side), side, side, THREE.RedIntegerFormat, THREE.UnsignedIntType);
  texture.needsUpdate = true;
  return texture;
}
