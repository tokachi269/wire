import * as THREE from "three";
import grainsUrl from "../assets/houses/grains.webp";
import patternsUrl from "../assets/houses/patterns.webp";
import list from "../assets/houses/patterns.json";

interface Piece { width: number; height: number; rows: number; shift: number }
interface Skin { width: number; height: number }
export type PatternName = keyof typeof list.patterns;
export type GrainName = keyof typeof list.grains;

export const MOST_SHADE = list.mostShade;
export const MOST_LEAN = list.mostLean;
export const PATTERNS: Readonly<Record<PatternName, Piece>> = list.patterns;
export const GRAINS: Readonly<Record<GrainName, Skin>> = list.grains;
/** The pictures lie one above the other in the order of the list. */
export const patternLayer = (name: PatternName): number => Object.keys(list.patterns).indexOf(name);
export const grainLayer = (name: GrainName): number => Object.keys(list.grains).indexOf(name);

const CHANNELS = 4;
// Shade 1, no second colour, level.
const NOTHING = [255 / MOST_SHADE, 0, 128, 128];

export const housePictures = {
  uPatterns: { value: stack(new Uint8Array(NOTHING), 1, 1) },
  uGrains: { value: stack(new Uint8Array(NOTHING), 1, 1) }
};

let loaded: Promise<void> | null = null;

export function loadHousePictures(): Promise<void> {
  loaded ??= Promise.all([
    take(patternsUrl, Object.keys(PATTERNS).length, housePictures.uPatterns.value),
    take(grainsUrl, Object.keys(GRAINS).length, housePictures.uGrains.value)
  ]).then(() => undefined);
  return loaded;
}

function stack(data: Uint8Array<ArrayBuffer>, size: number, layers: number): THREE.DataArrayTexture {
  const texture = new THREE.DataArrayTexture(data, size, size, layers);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.magFilter = THREE.LinearFilter;
  texture.minFilter = THREE.LinearMipmapLinearFilter;
  texture.generateMipmaps = true;
  texture.anisotropy = 8;
  texture.needsUpdate = true;
  return texture;
}

async function take(url: string, layers: number, texture: THREE.DataArrayTexture): Promise<void> {
  const picture = await createImageBitmap(await (await fetch(url)).blob(), { colorSpaceConversion: "none" });
  const size = picture.width / CHANNELS;
  const canvas = document.createElement("canvas");
  canvas.width = picture.width;
  canvas.height = size;
  const context = canvas.getContext("2d", { willReadFrequently: true })!;
  const data = new Uint8Array(size * size * CHANNELS * layers);
  for (let layer = 0; layer < layers; layer += 1) {
    context.drawImage(picture, 0, -layer * size);
    interleave(context.getImageData(0, 0, canvas.width, size).data, size, data.subarray(layer * size * size * CHANNELS));
  }
  picture.close();
  // A picture of another size cannot take the place of one already handed over.
  texture.dispose();
  texture.image = { data, width: size, height: size, depth: layers };
  texture.needsUpdate = true;
}

/** From grey pictures side by side to one of four channels. */
export function interleave(grey: Uint8ClampedArray, size: number, into: Uint8Array): void {
  for (let y = 0; y < size; y += 1) {
    for (let x = 0; x < size; x += 1) {
      for (let channel = 0; channel < CHANNELS; channel += 1) {
        into[(y * size + x) * CHANNELS + channel] = grey[(y * size * CHANNELS + channel * size + x) * 4];
      }
    }
  }
}
