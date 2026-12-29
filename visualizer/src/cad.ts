// CAD import. Every file becomes a list of named parts in metres, Z up.
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { OBJLoader } from 'three/addons/loaders/OBJLoader.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';

export interface CadPart {
  file: string;
  name: string; // empty when the file is a single unnamed solid
  object: THREE.Object3D; // file units, file axes
}

export const UNITS = { mm: 0.001, cm: 0.01, m: 1, in: 0.0254 } as const;
export type Unit = keyof typeof UNITS;

const extension = (file: string) => file.split('.').pop()!.toLowerCase();
export const isCad = (file: string) => /^(stl|obj|glb|gltf|step|stp)$/.test(extension(file));

/** STL and OBJ carry no units; STEP and glTF are always read in metres. */
export const defaultUnit = (file: string): Unit => (/^(stl|obj)$/.test(extension(file)) ? 'mm' : 'm');
export const hasFixedUnit = (file: string) => defaultUnit(file) === 'm';
/** glTF is Y up by specification; Onshape models and its other exports are Z up. */
export const defaultUp = (file: string): 'y' | 'z' => (/^gl(b|tf)$/.test(extension(file)) ? 'y' : 'z');

const material = (color = 0xb4bcc4) => new THREE.MeshStandardMaterial({ color, metalness: 0.35, roughness: 0.55, side: THREE.DoubleSide });

function uniqueNames(parts: CadPart[]): CadPart[] {
  const seen = new Map<string, number>();
  for (const part of parts) {
    const count = (seen.get(part.name) ?? 0) + 1;
    seen.set(part.name, count);
    if (count > 1) {
      part.name += ` (${count})`;
    }
  }
  return parts;
}

export async function loadCad(file: string, data: ArrayBuffer): Promise<CadPart[]> {
  switch (extension(file)) {
    case 'stl': {
      const geometry = new STLLoader().parse(data);
      if (!geometry.getAttribute('position')?.count) {
        throw new Error(`${file} contains no triangles`);
      }
      geometry.computeVertexNormals(); // stored normals are often missing or wrong
      return [{ file, name: '', object: new THREE.Mesh(geometry, material()) }];
    }
    case 'obj': {
      const group = new OBJLoader().parse(new TextDecoder().decode(data));
      group.traverse((object) => {
        if (object instanceof THREE.Mesh) {
          object.material = material();
        }
      });
      const children = [...group.children];
      if (!children.length) {
        throw new Error(`${file} contains no geometry`);
      }
      if (children.length === 1) {
        return [{ file, name: '', object: children[0] }];
      }
      return uniqueNames(children.map((object, i) => ({ file, name: object.name || `Part ${i + 1}`, object })));
    }
    case 'glb':
    case 'gltf': {
      const { scene } = await new GLTFLoader().parseAsync(data, '');
      return splitScene(file, scene);
    }
    default:
      return loadStep(file, data);
  }
}

function splitScene(file: string, scene: THREE.Object3D): CadPart[] {
  scene.updateMatrixWorld(true);

  // Exporters often wrap everything in a root node; look inside it.
  let level: THREE.Object3D = scene;
  while (level.children.length === 1 && !(level.children[0] instanceof THREE.Mesh)) {
    level = level.children[0];
  }

  // The transforms of the nodes above a child are lost with them, so give it its world transform.
  const parts = [...level.children].map((child, i) => {
    const world = child.matrixWorld.clone();
    child.removeFromParent();
    world.decompose(child.position, child.quaternion, child.scale);
    const holder = new THREE.Group();
    holder.add(child);
    return { file, name: child.name || `Part ${i + 1}`, object: holder };
  });
  if (!parts.length) {
    throw new Error(`${file} contains no geometry`);
  }
  return uniqueNames(parts);
}

async function loadStep(file: string, data: ArrayBuffer): Promise<CadPart[]> {
  // OpenCascade is several megabytes, so it is only fetched when needed.
  const [{ default: init }, { default: wasm }] = await Promise.all([import('occt-import-js'), import('occt-import-js/dist/occt-import-js.wasm?url')]);

  // Read the file in metres, whatever unit it declares.
  const occt = await init({ locateFile: () => wasm });
  const result = occt.ReadStepFile(new Uint8Array(data), { linearUnit: 'meter' });
  if (!result.success || !result.meshes.length) {
    throw new Error(`${file} could not be read as STEP`);
  }
  return uniqueNames(
    result.meshes.map((mesh, i) => {
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute('position', new THREE.Float32BufferAttribute(mesh.attributes.position.array, 3));
      if (mesh.attributes.normal) {
        geometry.setAttribute('normal', new THREE.Float32BufferAttribute(mesh.attributes.normal.array, 3));
      }
      geometry.setIndex(mesh.index.array);
      if (!mesh.attributes.normal) {
        geometry.computeVertexNormals();
      }

      const color = mesh.color ? new THREE.Color(...mesh.color).getHex() : undefined;
      return { file, name: mesh.name || `Part ${i + 1}`, object: new THREE.Mesh(geometry, material(color)) };
    }),
  );
}
