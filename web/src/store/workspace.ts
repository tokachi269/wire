import type { WeatherName } from "../daylight";
import type {
  RightPanelMode,
  SelectionKind,
  ViewerSnapshot
} from "./viewer";
import type { HousesDocument } from "../houses";
import type { BundlePlacement } from "../model";

export const WORKSPACE_CACHE_KEY = "wire.workspace.v1";
export const WORKSPACE_SET_ASIDE_KEY = "wire.workspace.v1.unread-roads";
const WORKSPACE_VERSION = 1;
const CACHE_RECORD_MAGIC = "wire.workspace.bytes.v1\n";

export type WorkspaceRecord = Uint8Array;

export interface WorkspaceStorage {
  get(key: string): Promise<WorkspaceRecord | null>;
  set(key: string, value: WorkspaceRecord): Promise<void>;
  remove(key: string): Promise<void>;
}

const WORKSPACE_DB_NAME = "wire.workspace";
const WORKSPACE_STORE_NAME = "documents";

export class IndexedDbWorkspaceStorage implements WorkspaceStorage {
  private database: Promise<IDBDatabase> | null = null;

  async get(key: string): Promise<WorkspaceRecord | null> {
    const store = await this.store("readonly");
    const value = await requestResult(store.get(key));
    return value instanceof Uint8Array ? value : null;
  }

  async set(key: string, value: WorkspaceRecord): Promise<void> {
    const store = await this.store("readwrite");
    await requestResult(store.put(value, key));
  }

  async remove(key: string): Promise<void> {
    const store = await this.store("readwrite");
    await requestResult(store.delete(key));
  }

  private async store(mode: IDBTransactionMode): Promise<IDBObjectStore> {
    const database = await (this.database ??= openWorkspaceDatabase());
    return database.transaction(WORKSPACE_STORE_NAME, mode).objectStore(WORKSPACE_STORE_NAME);
  }
}

export interface WorkspacePreferences {
  selectedBundleTemplateId: number | null;
  drawBundlePlacements?: BundlePlacement[];
  selectedDrawBundleTemplateIds?: number[];
  drawBundleCounts?: Record<number, number>;
  selectedCableTemplateId: number | null;
  selectedPoleTemplateId: number | null;
  selection: { kind: SelectionKind; id: string } | null;
  cameraFov: number;
  showBackboneOverlay: boolean;
  showGroundGrid?: boolean;
  showPreview: boolean;
  keepPathAfterGenerate: boolean;
  drawPlaneZ: number;
  intervalM: number;
  clickedPointsOnly: boolean;
  directionMode: number;
  maxTiltDeg: number;
  solidSupportRender: boolean;
  selectionIncludePoles: boolean;
  selectionIncludeMidair: boolean;
  selectionIncludeSpans: boolean;
  showLeftPanel: boolean;
  showRightPanel: boolean;
  autoSaveWorkspace?: boolean;
  rightPanelMode?: RightPanelMode;
  weather?: WeatherName;
  panini?: boolean;
  activeTool?: "wire" | "road" | "ground";
  workspaceLeftWidth: number;
  workspaceWidth: number;
}

export interface WorkspaceDocument {
  version: 1;
  coreState: Uint8Array;
  roadState?: string;
  terrainState?: string;
  houses?: HousesDocument;
  viewer: WorkspacePreferences;
}

export function createWorkspaceDocument(
  coreState: Uint8Array,
  snapshot: ViewerSnapshot,
  roadState?: string,
  terrainState?: string
): WorkspaceDocument {
  const { built, district, areas, seed, plan } = snapshot.houses;
  return {
    version: WORKSPACE_VERSION,
    coreState,
    ...(roadState === undefined ? {} : { roadState }),
    ...(terrainState === undefined ? {} : { terrainState }),
    ...(built || plan !== null ? { houses: { built, district, areas, seed, plan } } : {}),
    viewer: captureWorkspacePreferences(snapshot)
  };
}

export function captureWorkspacePreferences(
  snapshot: ViewerSnapshot
): WorkspacePreferences {
  return {
    selectedBundleTemplateId: snapshot.selectedBundleTemplateId,
    drawBundlePlacements: snapshot.drawBundlePlacements,
    selectedCableTemplateId: snapshot.selectedCableTemplateId,
    selectedPoleTemplateId: snapshot.selectedPoleTemplateId,
    selection: snapshot.selection,
    cameraFov: snapshot.cameraFov,
    showBackboneOverlay: snapshot.showBackboneOverlay,
    showGroundGrid: snapshot.showGroundGrid,
    showPreview: snapshot.showPreview,
    keepPathAfterGenerate: snapshot.keepPathAfterGenerate,
    drawPlaneZ: snapshot.drawPlaneZ,
    intervalM: snapshot.intervalM,
    clickedPointsOnly: snapshot.clickedPointsOnly,
    directionMode: snapshot.directionMode,
    maxTiltDeg: snapshot.maxTiltDeg,
    solidSupportRender: snapshot.solidSupportRender,
    selectionIncludePoles: snapshot.selectionIncludePoles,
    selectionIncludeMidair: snapshot.selectionIncludeMidair,
    selectionIncludeSpans: snapshot.selectionIncludeSpans,
    showLeftPanel: snapshot.showLeftPanel,
    showRightPanel: snapshot.showRightPanel,
    autoSaveWorkspace: snapshot.autoSaveWorkspace,
    rightPanelMode: snapshot.rightPanelMode,
    weather: snapshot.weather,
    panini: snapshot.panini,
    activeTool: snapshot.activeTool,
    workspaceLeftWidth: snapshot.workspaceLeftWidth,
    workspaceWidth: snapshot.workspaceWidth
  };
}

// A workspace is the saved state's own bytes with a short header in front, so
// storing one neither builds a JavaScript string nor packs one into JSON.
export function encodeWorkspaceRecord(document: WorkspaceDocument): Uint8Array {
  const { coreState, ...rest } = document;
  const header = JSON.stringify(rest);
  const front = new TextEncoder().encode(`${CACHE_RECORD_MAGIC}${header}\n`);
  const record = new Uint8Array(front.length + coreState.length);
  record.set(front);
  record.set(coreState, front.length);
  return record;
}

export function decodeWorkspaceRecord(record: Uint8Array): WorkspaceDocument | null {
  const magic = new TextEncoder().encode(CACHE_RECORD_MAGIC);
  if (record.length < magic.length) return null;
  for (let i = 0; i < magic.length; ++i) {
    if (record[i] !== magic[i]) return null;
  }
  const headerEnd = record.indexOf(10, magic.length);
  if (headerEnd < 0) return null;
  const decoder = new TextDecoder();
  const value: unknown = JSON.parse(decoder.decode(record.subarray(magic.length, headerEnd)));
  if (typeof value !== "object" || value === null) return null;
  const header = value as Omit<WorkspaceDocument, "coreState">;
  const document = { ...header, coreState: record.subarray(headerEnd + 1) };
  return isWorkspaceDocument(document) ? document : null;
}

export class WorkspaceCache {
  private pending: Promise<void> = Promise.resolve();

  constructor(private readonly storage: WorkspaceStorage) {}

  async read(): Promise<WorkspaceDocument | null> {
    let record: WorkspaceRecord | null;
    try {
      await this.pending;
      record = await this.storage.get(WORKSPACE_CACHE_KEY);
    } catch {
      return null;
    }
    if (record === null) return null;
    try {
      const document = decodeWorkspaceRecord(record);
      if (document === null) {
        void this.clear();
        return null;
      }
      return document;
    } catch {
      void this.clear();
      return null;
    }
  }

  write(
    coreState: Uint8Array,
    snapshot: ViewerSnapshot,
    roadState?: string,
    terrainState?: string
  ): Promise<void> {
    if (coreState.length === 0) return Promise.resolve();
    const record = encodeWorkspaceRecord(createWorkspaceDocument(coreState, snapshot, roadState, terrainState));
    return this.enqueue(() => this.storage.set(WORKSPACE_CACHE_KEY, record));
  }

  /** Keeps the stored workspace out of reach of later saves. */
  setAside(): Promise<void> {
    return this.enqueue(async () => {
      const record = await this.storage.get(WORKSPACE_CACHE_KEY);
      if (record !== null) await this.storage.set(WORKSPACE_SET_ASIDE_KEY, record);
    });
  }

  clear(): Promise<void> {
    return this.enqueue(() => this.storage.remove(WORKSPACE_CACHE_KEY));
  }

  private enqueue(operation: () => Promise<void>): Promise<void> {
    const next = this.pending.then(operation, operation);
    this.pending = next.catch(() => undefined);
    return next;
  }
}

function openWorkspaceDatabase(): Promise<IDBDatabase> {
  return new Promise((resolve, reject) => {
    const request = indexedDB.open(WORKSPACE_DB_NAME, 1);
    request.onupgradeneeded = () => {
      const database = request.result;
      if (!database.objectStoreNames.contains(WORKSPACE_STORE_NAME)) {
        database.createObjectStore(WORKSPACE_STORE_NAME);
      }
    };
    request.onsuccess = () => resolve(request.result);
    request.onerror = () => reject(request.error ?? new Error("IndexedDB open failed"));
  });
}

function requestResult<T>(request: IDBRequest<T>): Promise<T> {
  return new Promise((resolve, reject) => {
    request.onsuccess = () => resolve(request.result);
    request.onerror = () => reject(request.error ?? new Error("IndexedDB request failed"));
  });
}

function isWorkspaceDocument(value: unknown): value is WorkspaceDocument {
  if (typeof value !== "object" || value === null) return false;
  const candidate = value as Partial<WorkspaceDocument>;
  return candidate.version === WORKSPACE_VERSION &&
    candidate.coreState instanceof Uint8Array &&
    candidate.coreState.length > 0 &&
    (candidate.roadState === undefined || typeof candidate.roadState === "string") &&
    (candidate.terrainState === undefined || typeof candidate.terrainState === "string") &&
    typeof candidate.viewer === "object" &&
    candidate.viewer !== null;
}
