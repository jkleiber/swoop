// The 3D view: CAD parts and collision shapes, posed by the C++ kinematics.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { UNITS, defaultUnit, defaultUp, hasFixedUnit, type CadPart } from './cad';
import type { ShapeConfig, Visual } from './config';
import type { CollisionShape, Contact } from './core';

const LINK_COLORS = [0x7d8894, 0x4fa3d9, 0x5bbf8a, 0xc58be0, 0xe0b34f, 0x6fd0d0, 0xd98a6a];
const COLLISION = new THREE.Color(0xff4433);
const GOAL = 0xf2a33a;
const SELECTED = 0x19e3ff; // --selected in style.css

/** Surface of a box (any side may be zero) inflated by a radius. */
function roundedBox(half: ArrayLike<number>, radius: number): THREE.BufferGeometry {
  if (radius === 0) {
    return new THREE.BoxGeometry(2 * half[0], 2 * half[1], 2 * half[2]);
  }
  // Push each octant of a sphere out to its corner of the core box. An even
  // segment count puts seams on the coordinate planes, where faces stretch.
  const sphere = new THREE.BoxGeometry(2, 2, 2, 9, 9, 9);
  const p = sphere.getAttribute('position');
  const v = new THREE.Vector3();
  for (let i = 0; i < p.count; i++) {
    v.fromBufferAttribute(p, i).normalize();
    p.setXYZ(i, v.x * radius + Math.sign(v.x) * half[0], v.y * radius + Math.sign(v.y) * half[1], v.z * radius + Math.sign(v.z) * half[2]);
  }
  sphere.computeVertexNormals();
  return sphere;
}

function dispose(root: THREE.Object3D) {
  root.traverse((o) => {
    if (!(o instanceof THREE.Mesh)) {
      return;
    }
    o.geometry.dispose();
    for (const m of [o.material].flat()) {
      m.dispose();
    }
  });
}

/** Rewrites a shape for another body's frame so that it stays where it is. */
export function reframeShape(shape: ShapeConfig, poses: Float64Array, from: number, to: number): ShapeConfig {
  const pose = (body: number) => new THREE.Matrix4().fromArray(poses, 16 * body);
  const change = pose(to).invert().multiply(pose(from));
  const round = (v: number[]) => v.map((x) => Math.round(x * 1e6) / 1e6 + 0); // + 0 turns -0 into 0
  const point = (p: number[]) => round(new THREE.Vector3(...p).applyMatrix4(change).toArray());
  const out = structuredClone(shape);
  if (shape.type === 'box') {
    const m = new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(...((shape.origin?.rpy ?? [0, 0, 0]) as [number, number, number]), 'ZYX'));
    const e = new THREE.Euler().setFromRotationMatrix(m.premultiply(change), 'ZYX');
    out.origin = { xyz: point(shape.origin?.xyz ?? [0, 0, 0]), rpy: round([e.x, e.y, e.z]) };
  } else if (shape.type === 'sphere') {
    out.center = point(shape.center ?? [0, 0, 0]);
  } else {
    out.from = point(shape.from!);
    out.to = point(shape.to!);
  }
  return out;
}

const pieces = new WeakMap<THREE.BufferGeometry, Int32Array>();

/** Labels each triangle with the connected piece of the mesh it belongs to. */
function pieceLabels(geometry: THREE.BufferGeometry): Int32Array {
  const known = pieces.get(geometry);
  if (known) {
    return known;
  }
  const p = geometry.getAttribute('position');
  const index = geometry.getIndex();
  // Meshes repeat a vertex for every face using it, so join vertices by position.
  geometry.computeBoundingSphere();
  const grid = 1 / Math.max(geometry.boundingSphere!.radius * 1e-5, 1e-12);
  const ids = new Map<string, number>();
  const vertex = Int32Array.from({ length: p.count }, (_, i) => {
    const key = `${Math.round(p.getX(i) * grid)},${Math.round(p.getY(i) * grid)},${Math.round(p.getZ(i) * grid)}`;
    let id = ids.get(key);
    if (id === undefined) {
      ids.set(key, (id = ids.size));
    }
    return id;
  });
  const parent = Int32Array.from({ length: ids.size }, (_, i) => i);
  const find = (i: number) => {
    while (parent[i] !== i) {
      i = parent[i] = parent[parent[i]];
    }
    return i;
  };
  const corner = (i: number) => vertex[index ? index.getX(i) : i];
  const triangles = Math.floor((index ? index.count : p.count) / 3);
  for (let t = 0; t < triangles; t++) {
    const a = find(corner(3 * t));
    parent[find(corner(3 * t + 1))] = a;
    parent[find(corner(3 * t + 2))] = a;
  }
  const labels = Int32Array.from({ length: triangles }, (_, t) => find(corner(3 * t)));
  pieces.set(geometry, labels);
  return labels;
}

export interface Piece {
  part: CadPart;
  body: number;
  bounds: THREE.Box3; // in the body's frame, metres
}

export class RobotView {
  readonly scene = new THREE.Scene();
  private readonly camera = new THREE.PerspectiveCamera(45, 1, 0.01, 100);
  private readonly renderer = new THREE.WebGLRenderer({ antialias: true });
  private readonly controls: OrbitControls;
  private bodies: THREE.Group[] = [];
  private ghosts: THREE.Group[] = [];
  private shapes: { mesh: THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>; body: number; name: string; color: THREE.Color; obstacle: boolean }[] =
    [];
  private placed: { part: CadPart; holder: THREE.Group; body: number }[] = [];
  private highlight: THREE.Mesh[] = [];
  private showShapes = true;
  private stopPicking: (() => void) | null = null;

  constructor(private readonly host: HTMLElement) {
    THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(2.5, -3.2, 1.9);
    this.scene.background = new THREE.Color(0x15181c);
    host.append(this.renderer.domElement);
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(0.05, 0, 0.85);

    const key = new THREE.DirectionalLight(0xffffff, 2.2);
    key.position.set(3, -4, 6);
    const grid = new THREE.GridHelper(4, 20, 0x4a535d, 0x2b3138);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = 0.002; // just above a floor obstacle at z = 0
    this.scene.add(new THREE.HemisphereLight(0xe8f0ff, 0x39332c, 1.6), key, grid, new THREE.AxesHelper(0.2));

    new ResizeObserver(() => this.resize()).observe(host);
    this.resize();
    this.renderer.setAnimationLoop(() => {
      this.controls.update();
      this.renderer.render(this.scene, this.camera);
    });
  }

  private resize() {
    const { clientWidth: w, clientHeight: h } = this.host;
    if (!w || !h) {
      return;
    }
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  setRobot(bodyCount: number, shapes: CollisionShape[]) {
    this.cancelPick();
    this.setParts([]);
    for (const g of [...this.bodies, ...this.ghosts]) {
      g.removeFromParent();
      dispose(g);
    }
    const group = () => {
      const g = new THREE.Group();
      g.matrixAutoUpdate = false;
      this.scene.add(g);
      return g;
    };
    this.bodies = Array.from({ length: bodyCount }, group);
    this.ghosts = Array.from({ length: bodyCount }, group);
    this.shapes = shapes.map((s) => {
      const color = new THREE.Color(s.obstacle ? 0x59626c : LINK_COLORS[s.body % LINK_COLORS.length]);
      const mesh = new THREE.Mesh(roundedBox(s.half, s.radius), new THREE.MeshStandardMaterial({ color, roughness: 0.8, transparent: true }));
      mesh.applyMatrix4(new THREE.Matrix4().fromArray(s.matrix));
      this.bodies[s.body].add(mesh);
      if (s.body > 0) {
        const ghost = new THREE.Mesh(mesh.geometry.clone(), new THREE.MeshBasicMaterial({ color: GOAL, transparent: true, opacity: 0.16, depthWrite: false }));
        ghost.applyMatrix4(new THREE.Matrix4().fromArray(s.matrix));
        this.ghosts[s.body].add(ghost);
      }
      return { mesh, body: s.body, name: s.name, color, obstacle: s.obstacle };
    });
    this.updateOpacity();
  }

  /** Places CAD parts. `zeroPoses` are the body poses with every joint at zero. */
  setParts(parts: { part: CadPart; body: number; visual: Visual }[], zeroPoses?: Float64Array) {
    this.select(null);
    for (const { holder } of this.placed) {
      holder.removeFromParent();
    }
    this.placed = parts.map(({ part, body, visual }) => {
      const [x, y, z] = visual.origin?.xyz ?? [0, 0, 0];
      const [r, p, w] = visual.origin?.rpy ?? [0, 0, 0];
      const unit = hasFixedUnit(part.file) ? 'm' : (visual.units ?? defaultUnit(part.file));
      const m = new THREE.Matrix4();
      if (visual.frame === 'base' && zeroPoses) {
        m.fromArray(zeroPoses, 16 * body).invert(); // modelled in place on the assembled robot
      }
      m.multiply(new THREE.Matrix4().makeTranslation(x, y, z));
      m.multiply(new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(r, p, w, 'ZYX')));
      if ((visual.up ?? defaultUp(part.file)) === 'y') {
        m.multiply(new THREE.Matrix4().makeRotationX(Math.PI / 2));
      }
      m.scale(new THREE.Vector3().setScalar(UNITS[unit]));
      const holder = new THREE.Group();
      holder.matrixAutoUpdate = false;
      holder.matrix.copy(m);
      holder.add(part.object);
      this.bodies[body].add(holder);
      return { part, holder, body };
    });
    this.updateOpacity();
  }

  /** Highlights a part, or any number of collision shapes. */
  select(target: CadPart | { body: number; name: string; obstacle: boolean }[] | null) {
    for (const mesh of this.highlight) {
      mesh.removeFromParent();
      (mesh.material as THREE.Material).dispose(); // the geometry belongs to the target
    }
    this.highlight = [];
    if (!target) {
      return;
    }
    if (Array.isArray(target)) {
      for (const s of this.shapes) {
        if (target.some((t) => s.body === t.body && s.name === t.name && s.obstacle === t.obstacle)) {
          this.addHighlight(s.mesh, s.body, false);
        }
      }
    } else {
      for (const p of this.placed) {
        if (p.part === target) {
          this.addHighlight(p.holder, p.body, true);
        }
      }
    }
  }

  /** Shows faintly through whatever is in front; `solid` also covers what is visible. */
  private addHighlight(root: THREE.Object3D, bodyIndex: number, solid: boolean) {
    const body = this.bodies[bodyIndex];
    const added: THREE.Mesh[] = [];
    root.updateWorldMatrix(true, true);
    const toBody = body.matrixWorld.clone().invert();
    root.traverse((o) => {
      if (!(o instanceof THREE.Mesh)) {
        return;
      }
      const add = (material: THREE.Material, renderOrder: number) => {
        const mesh = new THREE.Mesh(o.geometry, material);
        mesh.matrixAutoUpdate = false;
        mesh.matrix.multiplyMatrices(toBody, o.matrixWorld);
        mesh.renderOrder = renderOrder;
        added.push(mesh);
      };
      if (solid) {
        add(
          new THREE.MeshStandardMaterial({
            color: SELECTED,
            emissive: SELECTED,
            emissiveIntensity: 0.35,
            side: THREE.DoubleSide,
            polygonOffset: true,
            polygonOffsetFactor: -1,
            polygonOffsetUnits: -1,
          }),
          0,
        );
      }
      add(new THREE.MeshBasicMaterial({ color: SELECTED, transparent: true, opacity: solid ? 0.3 : 0.5, depthTest: false, depthWrite: false }), 1);
    });
    if (added.length) {
      body.add(...added);
    }
    this.highlight.push(...added);
  }

  /** The connected piece of CAD under the pointer. */
  private pieceAt(e: PointerEvent): Piece | null {
    const r = this.renderer.domElement.getBoundingClientRect();
    const ray = new THREE.Raycaster();
    ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, 1 - ((e.clientY - r.top) / r.height) * 2), this.camera);
    this.scene.updateMatrixWorld();
    const hit = ray.intersectObjects(this.placed.map((p) => p.holder))[0];
    if (!hit || hit.faceIndex == null || !(hit.object instanceof THREE.Mesh)) {
      return null;
    }
    let root: THREE.Object3D | null = hit.object;
    while (root && !this.placed.some((p) => p.holder === root)) {
      root = root.parent;
    }
    const { part, body } = this.placed.find((p) => p.holder === root)!;

    const geometry: THREE.BufferGeometry = hit.object.geometry;
    const labels = pieceLabels(geometry);
    const position = geometry.getAttribute('position');
    const index = geometry.getIndex();
    const toBody = this.bodies[body].matrixWorld.clone().invert().multiply(hit.object.matrixWorld);
    const bounds = new THREE.Box3();
    const v = new THREE.Vector3();
    for (let t = 0; t < labels.length; t++) {
      if (labels[t] !== labels[hit.faceIndex]) {
        continue;
      }
      for (let i = 3 * t; i < 3 * t + 3; i++) {
        bounds.expandByPoint(v.fromBufferAttribute(position, index ? index.getX(i) : i).applyMatrix4(toBody));
      }
    }
    return { part, body, bounds };
  }

  /** Previews the box around the piece under the pointer until one is clicked (or null: cancelled). */
  pickPiece(done: (piece: Piece | null) => void) {
    this.stopPicking?.();
    const canvas = this.renderer.domElement;
    const preview = new THREE.Mesh(
      new THREE.BoxGeometry(),
      new THREE.MeshBasicMaterial({ color: SELECTED, transparent: true, opacity: 0.5, depthTest: false, depthWrite: false }),
    );
    preview.renderOrder = 1;
    const listeners = new AbortController();
    const finish = (piece: Piece | null) => {
      this.stopPicking = null;
      listeners.abort();
      preview.removeFromParent();
      dispose(preview);
      canvas.style.cursor = '';
      done(piece);
    };
    this.stopPicking = () => finish(null);
    canvas.style.cursor = 'crosshair';
    const { signal } = listeners;
    let down: PointerEvent | null = null;
    canvas.addEventListener(
      'pointermove',
      (e) => {
        if (e.buttons) {
          return; // orbiting
        }
        const piece = this.pieceAt(e);
        preview.removeFromParent();
        if (!piece) {
          return;
        }
        piece.bounds.getCenter(preview.position);
        piece.bounds.getSize(preview.scale);
        this.bodies[piece.body].add(preview);
      },
      { signal },
    );
    canvas.addEventListener('pointerdown', (e) => (down = e), { signal });
    canvas.addEventListener(
      'pointerup',
      (e) => {
        if (!down || down.button !== 0 || Math.hypot(e.clientX - down.clientX, e.clientY - down.clientY) > 4) {
          return; // orbiting
        }
        const piece = this.pieceAt(e);
        if (piece) {
          finish(piece);
        }
      },
      { signal },
    );
  }

  cancelPick() {
    this.stopPicking?.();
  }

  /** Bounding box of a placed part in its body's frame, in metres. */
  partBounds(part: CadPart): THREE.Box3 | undefined {
    const placed = this.placed.find((p) => p.part === part);
    if (!placed) {
      return;
    }
    const box = new THREE.Box3();
    const v = new THREE.Vector3();
    const visit = (o: THREE.Object3D, parent: THREE.Matrix4) => {
      if (o.matrixAutoUpdate) {
        o.updateMatrix();
      }
      const m = parent.clone().multiply(o.matrix);
      if (o instanceof THREE.Mesh) {
        const p = o.geometry.getAttribute('position');
        for (let i = 0; i < p.count; i++) {
          box.expandByPoint(v.fromBufferAttribute(p, i).applyMatrix4(m));
        }
      }
      for (const c of o.children) {
        visit(c, m);
      }
    };
    visit(placed.holder, new THREE.Matrix4());
    return box;
  }

  setPose(poses: Float64Array, contacts: Contact[]) {
    this.apply(this.bodies, poses);
    for (const s of this.shapes) {
      const hit = contacts.some((c) => (c.bodyA === s.body && c.shapeA === s.name) || (c.bodyB === s.body && c.shapeB === s.name));
      s.mesh.material.color.copy(hit ? COLLISION : s.color);
      s.mesh.visible = hit || s.obstacle || this.showShapes;
    }
  }

  /** Shows the goal as a ghost, in red if the arm cannot go there. */
  setGoal(poses: Float64Array | null, unreachable = false) {
    for (const g of this.ghosts) {
      for (const mesh of g.children as THREE.Mesh<THREE.BufferGeometry, THREE.MeshBasicMaterial>[]) {
        mesh.material.color.set(unreachable ? COLLISION : GOAL);
        mesh.material.opacity = unreachable ? 0.35 : 0.16;
      }
    }
    for (const g of this.ghosts) {
      g.visible = poses !== null;
    }
    if (poses) {
      this.apply(this.ghosts, poses);
    }
  }

  setShowShapes(show: boolean) {
    this.showShapes = show;
  }

  private updateOpacity() {
    const covered = new Set(this.placed.map((p) => p.body));
    for (const s of this.shapes) {
      s.mesh.material.opacity = s.obstacle ? 0.5 : covered.has(s.body) ? 0.28 : 1;
      s.mesh.material.depthWrite = s.mesh.material.opacity === 1;
    }
  }

  private apply(groups: THREE.Group[], poses: Float64Array) {
    groups.forEach((g, i) => {
      g.matrix.fromArray(poses, 16 * i);
      g.matrixWorldNeedsUpdate = true;
    });
  }
}
