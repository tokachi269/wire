import * as THREE from "three";

/** Keeps no second copy of the vertices once they are drawn. Nothing may read or change them after that, and who draws them makes them anew when the card loses them. */
export function onlyOnCard(geometry: THREE.BufferGeometry, around: THREE.Sphere): THREE.BufferGeometry {
  geometry.boundingSphere = around;
  for (const attribute of Object.values(geometry.attributes)) {
    (attribute as THREE.BufferAttribute).onUpload(function (this: THREE.BufferAttribute) {
      this.array = new (this.array.constructor as Uint8ArrayConstructor)(0);
    });
  }
  return geometry;
}

export const isOnCard = (geometry: THREE.BufferGeometry): boolean => geometry.getAttribute("position").array.length === 0;
