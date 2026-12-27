import type { VisualModelInstanceInfo, VisualPartInfo } from "../model";
import type { PackedList, WireStateHandle } from "./wasm";
import type {
  BackboneEdgeInfo,
  PoleInfo,
  PortInfo,
  SpanInfo,
  SupportNodeInfo
} from "../model";

// Each list arrives as one number buffer and one newline separated text block,
// with the fields below in the order the wasm side writes them.
const kPartFieldCount = 13;
const kPartTextCount = 6;
const kModelFieldCount = 9;
const kModelTextCount = 3;

export function decodeVisualParts(visual: {
  partCount: number;
  partFields: Float64Array;
  partText: string;
}): VisualPartInfo[] {
  const text = visual.partText.split("\n");
  const fields = visual.partFields;
  const out: VisualPartInfo[] = new Array(visual.partCount);
  for (let index = 0; index < visual.partCount; index += 1) {
    const f = index * kPartFieldCount;
    const t = index * kPartTextCount;
    out[index] = {
      partKey: text[t],
      sourceVersion: text[t + 1],
      sourceNodeId: text[t + 2],
      sourceEdgeId: text[t + 3],
      sourceSpanId: text[t + 4],
      sourceBundleId: text[t + 5],
      sampleOffset: fields[f],
      sampleCount: fields[f + 1],
      kind: fields[f + 2],
      supplementalKind: fields[f + 3],
      wireRadius: fields[f + 4],
      materialStyle: fields[f + 5],
      colorRgba: fields[f + 6],
      bundleTemplateId: fields[f + 7],
      laneIndex: fields[f + 8],
      runId: fields[f + 9],
      resolvedHelixRadius: fields[f + 10],
      fittingCount: fields[f + 11],
      tiedToMessenger: fields[f + 12] !== 0
    };
  }
  return out;
}

export function decodeVisualModels(visual: {
  modelCount: number;
  modelFields: Float64Array;
  modelText: string;
}): VisualModelInstanceInfo[] {
  const text = visual.modelText.split("\n");
  const fields = visual.modelFields;
  const out: VisualModelInstanceInfo[] = new Array(visual.modelCount);
  for (let index = 0; index < visual.modelCount; index += 1) {
    const f = index * kModelFieldCount;
    const t = index * kModelTextCount;
    out[index] = {
      stableKey: text[t],
      modelKey: text[t + 1],
      contentVersion: text[t + 2],
      positionX: fields[f],
      positionY: fields[f + 1],
      positionZ: fields[f + 2],
      rotationX: fields[f + 3],
      rotationY: fields[f + 4],
      rotationZ: fields[f + 5],
      scaleX: fields[f + 6],
      scaleY: fields[f + 7],
      scaleZ: fields[f + 8]
    };
  }
  return out;
}
// What the viewer and the tests both read: the packed scene, unpacked.
export function visualSceneOf(state: WireStateHandle): {
  parts: VisualPartInfo[];
  models: VisualModelInstanceInfo[];
  samples: Float64Array;
} {
  const visual = state.visualScene();
  const samples = new Float64Array(visual.samples);
  return { parts: decodeVisualParts(visual), models: decodeVisualModels(visual), samples };
}

export function decodePoles(list: PackedList): PoleInfo[] {
  const text = list.text.split("\n");
  const fields = list.fields;
  const out: PoleInfo[] = new Array(list.count);
  for (let index = 0; index < list.count; index += 1) {
    const f = index * 11;
    out[index] = {
      id: text[index],
      poleTypeId: fields[f],
      height: fields[f + 1],
      positionX: fields[f + 2],
      positionY: fields[f + 3],
      positionZ: fields[f + 4],
      rotationX: fields[f + 5],
      rotationY: fields[f + 6],
      rotationZ: fields[f + 7],
      scaleX: fields[f + 8],
      scaleY: fields[f + 9],
      scaleZ: fields[f + 10]
    };
  }
  return out;
}

export function decodePorts(list: PackedList): PortInfo[] {
  const text = list.text.split("\n");
  const fields = list.fields;
  const out: PortInfo[] = new Array(list.count);
  for (let index = 0; index < list.count; index += 1) {
    const f = index * 5;
    const t = index * 2;
    out[index] = {
      id: text[t],
      ownerPoleId: text[t + 1],
      x: fields[f],
      y: fields[f + 1],
      z: fields[f + 2],
      category: fields[f + 3],
      layer: fields[f + 4]
    };
  }
  return out;
}

export function decodeSpans(list: PackedList): SpanInfo[] {
  const text = list.text.split("\n");
  const out: SpanInfo[] = new Array(list.count);
  for (let index = 0; index < list.count; index += 1) {
    const t = index * 4;
    out[index] = {
      id: text[t],
      portAId: text[t + 1],
      portBId: text[t + 2],
      bundleId: text[t + 3]
    };
  }
  return out;
}

export function decodeSupportNodes(list: PackedList): SupportNodeInfo[] {
  const text = list.text.split("\n");
  const fields = list.fields;
  const out: SupportNodeInfo[] = new Array(list.count);
  for (let index = 0; index < list.count; index += 1) {
    const f = index * 4;
    const t = index * 2;
    out[index] = {
      id: text[t],
      poleId: text[t + 1],
      kind: fields[f],
      x: fields[f + 1],
      y: fields[f + 2],
      z: fields[f + 3]
    };
  }
  return out;
}

export function decodeBackboneEdges(list: PackedList): BackboneEdgeInfo[] {
  const text = list.text.split("\n");
  const out: BackboneEdgeInfo[] = new Array(list.count);
  for (let index = 0; index < list.count; index += 1) {
    const t = index * 3;
    const bundles = text[t + 2];
    out[index] = {
      nodeAId: text[t],
      nodeBId: text[t + 1],
      bundleIds: bundles.length === 0 ? [] : bundles.split(",")
    };
  }
  return out;
}
