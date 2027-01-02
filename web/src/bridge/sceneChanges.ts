import type { VisualModelInstanceInfo } from "../model";
import type { VisualPartData } from "./wire";

export interface ChangedSince {
  revision: number;
  /** What each is now, or null where it is gone. */
  parts: ReadonlyMap<string, VisualPartData | null>;
  models: ReadonlyMap<string, VisualModelInstanceInfo | null>;
}

interface Change<T> {
  revision: number;
  key: string;
  now: T | null;
}

/** What changed in the scene lists, for the one who draws them not to go through them whole. */
export class SceneChanges {
  private known = 0;
  private revision = 0;
  private parts: Change<VisualPartData>[] = [];
  private models: Change<VisualModelInstanceInfo>[] = [];

  next(revision: number): void {
    this.revision = revision;
  }

  /** Whatever was there before has to be looked up in the lists. */
  forget(): void {
    this.known = this.revision;
    this.parts = [];
    this.models = [];
  }

  part(key: string, now: VisualPartData | null): void {
    this.parts.push({ revision: this.revision, key, now });
  }

  model(key: string, now: VisualModelInstanceInfo | null): void {
    this.models.push({ revision: this.revision, key, now });
  }

  /** Null where more has changed than is still known. What was before the given revision is not kept any longer. */
  since(revision: number): ChangedSince | null {
    if (revision < this.known) return null;
    this.known = revision;
    this.parts = this.parts.filter((change) => change.revision > revision);
    this.models = this.models.filter((change) => change.revision > revision);
    return {
      revision: this.revision,
      parts: new Map(this.parts.map(({ key, now }) => [key, now])),
      models: new Map(this.models.map(({ key, now }) => [key, now]))
    };
  }
}
