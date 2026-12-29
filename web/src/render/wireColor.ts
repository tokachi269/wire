import * as THREE from "three";

/** Sun-worn covering: every cable is nearly black, and only leans towards its own colour. */
export function colorFromRgba(rgba: number): { color: THREE.Color; opacity: number } {
  const red = (rgba >>> 24) & 0xff;
  const green = (rgba >>> 16) & 0xff;
  const blue = (rgba >>> 8) & 0xff;
  const alpha = rgba & 0xff;
  const source = new THREE.Color(red / 255, green / 255, blue / 255);
  const nearBlack = new THREE.Color(12 / 255, 14 / 255, 16 / 255);
  return { color: nearBlack.lerp(source, 0.12), opacity: Math.max(210, alpha) / 255 };
}
