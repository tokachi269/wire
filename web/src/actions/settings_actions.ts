import type { ViewerActionContext } from "./context";
import type { GeometrySettings, LayoutSettings, VariationSettings, VisualSettings } from "../model";
import type { WalkStyle } from "../store/viewer";

export class SettingsActions {
  constructor(private readonly ctx: ViewerActionContext) {}

  setDrawOption(
    param:
      | "cameraFov"
      | "showBackboneOverlay"
      | "showGroundGrid"
      | "showPreview"
      | "keepPathAfterGenerate"
      | "drawPlaneZ"
      | "intervalM"
      | "clickedPointsOnly"
      | "directionMode"
      | "maxTiltDeg"
      | "solidSupportRender"
      | "selectionIncludePoles"
      | "selectionIncludeMidair"
      | "selectionIncludeSpans"
      | "showLeftPanel"
      | "showRightPanel"
      | "autoSaveWorkspace"
      | "rightPanelMode"
      | "weather"
      | "panini"
      | "activeTool"
      | "workspaceLeftWidth"
      | "workspaceWidth",
    value: number | boolean | string
  ): void {
    this.ctx.store.update((current) => ({ ...current, [param]: value }));
  }

  setWalking(walking: WalkStyle | null): void {
    this.ctx.store.update((current) => ({ ...current, walking, walkAhead: false }));
  }

  setWalkAhead(walkAhead: boolean): void {
    this.ctx.store.update((current) => ({ ...current, walkAhead: walkAhead && current.walking !== null }));
  }

  previewGeometry<K extends keyof GeometrySettings>(
    param: K,
    value: GeometrySettings[K]
  ): void {
    this.ctx.previewSetting(
      `geometry.${String(param)}`,
      String(param),
      value,
      33,
      (current) => current.geometry[param],
      (current, next) => ({ ...current, geometry: { ...current.geometry, [param]: next } }),
      () => this.ctx.bridge.updateGeometrySettings(this.ctx.readSnapshot().geometry)
    );
  }

  commitGeometry<K extends keyof GeometrySettings>(
    param: K,
    value: GeometrySettings[K]
  ): void {
    this.ctx.commitSetting(
      `geometry.${String(param)}`,
      value,
      (current, next) => ({ ...current, geometry: { ...current.geometry, [param]: next } }),
      () => this.ctx.bridge.updateGeometrySettings(this.ctx.readSnapshot().geometry),
      () =>
        this.ctx.store.update((current) => ({
          ...current,
          geometry: this.ctx.bridge.geometrySettings()
        }))
    );
  }

  commitLayout<K extends keyof LayoutSettings>(
    param: K,
    value: LayoutSettings[K]
  ): void {
    this.ctx.commitSetting(
      `layout.${String(param)}`,
      value,
      (current, next) => ({ ...current, layout: { ...current.layout, [param]: next } }),
      () => this.ctx.bridge.updateLayoutSettings(this.ctx.readSnapshot().layout),
      () =>
        this.ctx.store.update((current) => ({
          ...current,
          layout: this.ctx.bridge.layoutSettings()
        }))
    );
  }

  previewVisual<K extends keyof VisualSettings>(
    param: K,
    value: VisualSettings[K]
  ): void {
    this.ctx.previewSetting(
      `visual.${String(param)}`,
      String(param),
      value,
      33,
      (current) => current.visual[param],
      (current, next) => ({ ...current, visual: { ...current.visual, [param]: next } }),
      () => this.ctx.bridge.updateVisualSettings(this.ctx.readSnapshot().visual)
    );
  }

  commitVisual<K extends keyof VisualSettings>(
    param: K,
    value: VisualSettings[K]
  ): void {
    this.ctx.commitSetting(
      `visual.${String(param)}`,
      value,
      (current, next) => ({ ...current, visual: { ...current.visual, [param]: next } }),
      () => this.ctx.bridge.updateVisualSettings(this.ctx.readSnapshot().visual),
      () =>
        this.ctx.store.update((current) => ({
          ...current,
          visual: this.ctx.bridge.visualSettings()
        }))
    );
  }

  previewVariation<K extends keyof VariationSettings>(
    param: K,
    value: VariationSettings[K]
  ): void {
    this.ctx.previewSetting(
      `variation.${String(param)}`,
      String(param),
      value,
      33,
      (current) => current.variation[param],
      (current, next) => ({ ...current, variation: { ...current.variation, [param]: next } }),
      () => this.ctx.bridge.updateVariationSettings(this.ctx.readSnapshot().variation)
    );
  }

  commitVariation<K extends keyof VariationSettings>(
    param: K,
    value: VariationSettings[K]
  ): void {
    this.ctx.commitSetting(
      `variation.${String(param)}`,
      value,
      (current, next) => ({ ...current, variation: { ...current.variation, [param]: next } }),
      () => this.ctx.bridge.updateVariationSettings(this.ctx.readSnapshot().variation),
      () => this.ctx.store.update((current) => ({
        ...current,
        variation: this.ctx.bridge.variationSettings()
      }))
    );
  }
}
