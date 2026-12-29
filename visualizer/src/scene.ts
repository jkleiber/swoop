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
  const positions = sphere.getAttribute('position');
  const normal = new THREE.Vector3();
  for (let i = 0; i < positions.count; i++) {
    normal.fromBufferAttribute(positions, i).normalize();
    const x = normal.x * radius + Math.sign(normal.x) * half[0];
    const y = normal.y * radius + Math.sign(normal.y) * half[1];
    const z = normal.z * radius + Math.sign(normal.z) * half[2];
    positions.setXYZ(i, x, y, z);
  }
  sphere.computeVertexNormals();
  return sphere;
}

/** Frees the graphics memory of everything under `root`. */
export function dispose(root: THREE.Object3D) {
  root.traverse((object) => {
    if (!(object instanceof THREE.Mesh)) {
      return;
    }
    object.geometry.dispose();
    for (const material of [object.material].flat()) {
      material.dispose();
    }
  });
}

/** Rewrites a shape for another body's frame so that it stays where it is. */
export function reframeShape(shape: ShapeConfig, poses: Float64Array, fromBody: number, toBody: number): ShapeConfig {
  const pose = (body: number) => new THREE.Matrix4().fromArray(poses, 16 * body);
  const change = pose(toBody).invert().multiply(pose(fromBody));

  const round = (values: number[]) => values.map((value) => Math.round(value * 1e6) / 1e6 + 0); // + 0 turns -0 into 0
  const movePoint = (point: number[]) => round(new THREE.Vector3(...point).applyMatrix4(change).toArray());

  const moved = structuredClone(shape);
  if (shape.type === 'box') {
    const [roll, pitch, yaw] = shape.origin?.rpy ?? [0, 0, 0];
    const rotation = new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(roll, pitch, yaw, 'ZYX'));
    const euler = new THREE.Euler().setFromRotationMatrix(rotation.premultiply(change), 'ZYX');
    moved.origin = { xyz: movePoint(shape.origin?.xyz ?? [0, 0, 0]), rpy: round([euler.x, euler.y, euler.z]) };
  } else if (shape.type === 'sphere') {
    moved.center = movePoint(shape.center ?? [0, 0, 0]);
  } else {
    moved.from = movePoint(shape.from!);
    moved.to = movePoint(shape.to!);
  }
  return moved;
}

const pieces = new WeakMap<THREE.BufferGeometry, Int32Array>();

/** Labels each triangle with the connected piece of the mesh it belongs to. */
function pieceLabels(geometry: THREE.BufferGeometry): Int32Array {
  const known = pieces.get(geometry);
  if (known) {
    return known;
  }

  const positions = geometry.getAttribute('position');
  const index = geometry.getIndex();

  // Meshes repeat a vertex for every face using it, so join vertices by position.
  geometry.computeBoundingSphere();
  const cellsPerUnit = 1 / Math.max(geometry.boundingSphere!.radius * 1e-5, 1e-12);
  const ids = new Map<string, number>();
  const mergedIds = Int32Array.from({ length: positions.count }, (_, i) => {
    const cell = [positions.getX(i), positions.getY(i), positions.getZ(i)].map((value) => Math.round(value * cellsPerUnit));
    const key = cell.join(',');
    const merged = ids.get(key) ?? ids.size;
    ids.set(key, merged);
    return merged;
  });

  // Union-find: join the three vertices of every triangle.
  const parent = Int32Array.from({ length: ids.size }, (_, i) => i);
  const findRoot = (vertex: number) => {
    while (parent[vertex] !== vertex) {
      parent[vertex] = parent[parent[vertex]]; // shorten the chain for next time
      vertex = parent[vertex];
    }
    return vertex;
  };

  // Triangle number n has corners 3n to 3n + 2.
  const rootOfCorner = (corner: number) => findRoot(mergedIds[index ? index.getX(corner) : corner]);
  const triangleCount = Math.floor((index ? index.count : positions.count) / 3);
  for (let i = 0; i < triangleCount; i++) {
    const root = rootOfCorner(3 * i);
    parent[rootOfCorner(3 * i + 1)] = root;
    parent[rootOfCorner(3 * i + 2)] = root;
  }

  const labels = Int32Array.from({ length: triangleCount }, (_, i) => rootOfCorner(3 * i));
  pieces.set(geometry, labels);
  return labels;
}

interface Piece {
  part: CadPart;
  body: number;
  bounds: THREE.Box3; // in the body's frame, metres
}

interface ShapeMesh {
  mesh: THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>;
  body: number;
  name: string;
  color: THREE.Color;
  obstacle: boolean;
}

export class RobotView {
  private readonly scene = new THREE.Scene();
  private readonly camera = new THREE.PerspectiveCamera(45, 1, 0.01, 100);
  private readonly renderer = new THREE.WebGLRenderer({ antialias: true });
  private readonly controls: OrbitControls;
  private bodies: THREE.Group[] = [];
  private ghosts: THREE.Group[] = [];
  private shapes: ShapeMesh[] = [];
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
    const { clientWidth: width, clientHeight: height } = this.host;
    if (!width || !height) {
      return;
    }

    this.renderer.setSize(width, height);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
  }

  setRobot(bodyCount: number, shapes: CollisionShape[]) {
    this.cancelPick();
    this.setParts([]);
    for (const group of [...this.bodies, ...this.ghosts]) {
      group.removeFromParent();
      dispose(group);
    }

    // One group per body for the arm, and one for the ghost that shows the goal.
    const addGroup = () => {
      const group = new THREE.Group();
      group.matrixAutoUpdate = false;
      this.scene.add(group);
      return group;
    };
    this.bodies = Array.from({ length: bodyCount }, addGroup);
    this.ghosts = Array.from({ length: bodyCount }, addGroup);

    this.shapes = shapes.map(({ body, name, obstacle, half, radius, matrix }) => {
      const color = new THREE.Color(obstacle ? 0x59626c : LINK_COLORS[body % LINK_COLORS.length]);
      const mesh = new THREE.Mesh(roundedBox(half, radius), new THREE.MeshStandardMaterial({ color, roughness: 0.8, transparent: true }));
      mesh.applyMatrix4(new THREE.Matrix4().fromArray(matrix));
      this.bodies[body].add(mesh);

      // Body 0 is fixed, so its shapes have no ghost.
      if (body > 0) {
        const material = new THREE.MeshBasicMaterial({ color: GOAL, transparent: true, opacity: 0.16, depthWrite: false });
        const ghost = new THREE.Mesh(mesh.geometry.clone(), material);
        ghost.applyMatrix4(new THREE.Matrix4().fromArray(matrix));
        this.ghosts[body].add(ghost);
      }
      return { mesh, body, name, color, obstacle };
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
      const [roll, pitch, yaw] = visual.origin?.rpy ?? [0, 0, 0];
      const unit = hasFixedUnit(part.file) ? 'm' : (visual.units ?? defaultUnit(part.file));

      // From file coordinates to the body's frame. Reading upwards: unit, up axis, rotation, offset, base frame.
      const matrix = new THREE.Matrix4();
      if (visual.frame === 'base' && zeroPoses) {
        matrix.fromArray(zeroPoses, 16 * body).invert(); // modelled in place on the assembled robot
      }
      matrix.multiply(new THREE.Matrix4().makeTranslation(x, y, z));
      matrix.multiply(new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(roll, pitch, yaw, 'ZYX')));
      if ((visual.up ?? defaultUp(part.file)) === 'y') {
        matrix.multiply(new THREE.Matrix4().makeRotationX(Math.PI / 2));
      }
      matrix.scale(new THREE.Vector3().setScalar(UNITS[unit]));

      const holder = new THREE.Group();
      holder.matrixAutoUpdate = false;
      holder.matrix.copy(matrix);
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
      const isWanted = (shape: ShapeMesh) =>
        target.some(({ body, name, obstacle }) => shape.body === body && shape.name === name && shape.obstacle === obstacle);
      for (const shape of this.shapes.filter(isWanted)) {
        this.addHighlight(shape.mesh, shape.body, false);
      }
      return;
    }
    for (const { part, holder, body } of this.placed) {
      if (part === target) {
        this.addHighlight(holder, body, true);
      }
    }
  }

  /** Shows faintly through whatever is in front; `solid` also covers what is visible. */
  private addHighlight(root: THREE.Object3D, bodyIndex: number, solid: boolean) {
    // The copies are attached to the body, so that they move with it.
    const body = this.bodies[bodyIndex];
    const added: THREE.Mesh[] = [];
    root.updateWorldMatrix(true, true);
    const toBody = body.matrixWorld.clone().invert();

    root.traverse((object) => {
      if (!(object instanceof THREE.Mesh)) {
        return;
      }
      const addCopy = (material: THREE.Material, renderOrder: number) => {
        const copy = new THREE.Mesh(object.geometry, material);
        copy.matrixAutoUpdate = false;
        copy.matrix.multiplyMatrices(toBody, object.matrixWorld);
        copy.renderOrder = renderOrder;
        added.push(copy);
      };

      // Solid copy, visible only where nothing is in front.
      if (solid) {
        addCopy(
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

      // Transparent copy, drawn over everything.
      const opacity = solid ? 0.3 : 0.5;
      addCopy(new THREE.MeshBasicMaterial({ color: SELECTED, transparent: true, opacity, depthTest: false, depthWrite: false }), 1);
    });

    // Not while traversing, which would visit them too.
    if (added.length) {
      body.add(...added);
    }
    this.highlight.push(...added);
  }

  /** The connected piece of CAD under the pointer. */
  private pieceAt(event: PointerEvent): Piece | null {
    // three.js wants the pointer in coordinates from -1 to 1, with y up.
    const canvasBounds = this.renderer.domElement.getBoundingClientRect();
    const x = ((event.clientX - canvasBounds.left) / canvasBounds.width) * 2 - 1;
    const y = 1 - ((event.clientY - canvasBounds.top) / canvasBounds.height) * 2;
    const ray = new THREE.Raycaster();
    ray.setFromCamera(new THREE.Vector2(x, y), this.camera);

    this.scene.updateMatrixWorld();
    const holders = this.placed.map(({ holder }) => holder);
    const hit = ray.intersectObjects(holders)[0];
    if (!hit || hit.faceIndex == null || !(hit.object instanceof THREE.Mesh)) {
      return null;
    }

    // The mesh can be several levels below the holder of its part.
    let root: THREE.Object3D | null = hit.object;
    while (root && !this.placed.some(({ holder }) => holder === root)) {
      root = root.parent;
    }
    const { part, body } = this.placed.find(({ holder }) => holder === root)!;

    // Bound every triangle with the same piece label, in the body's frame.
    const geometry: THREE.BufferGeometry = hit.object.geometry;
    const labels = pieceLabels(geometry);
    const positions = geometry.getAttribute('position');
    const index = geometry.getIndex();
    const toBody = this.bodies[body].matrixWorld.clone().invert().multiply(hit.object.matrixWorld);
    const bounds = new THREE.Box3();
    const point = new THREE.Vector3();
    for (let i = 0; i < 3 * labels.length; i++) {
      const triangle = Math.floor(i / 3);
      if (labels[triangle] === labels[hit.faceIndex]) {
        const vertex = index ? index.getX(i) : i;
        point.fromBufferAttribute(positions, vertex).applyMatrix4(toBody);
        bounds.expandByPoint(point);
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
    const showPreview = (event: PointerEvent) => {
      if (event.buttons) {
        return; // orbiting
      }
      const piece = this.pieceAt(event);
      preview.removeFromParent();
      if (!piece) {
        return;
      }

      // The preview is a box with sides of 1, so its scale is its size.
      piece.bounds.getCenter(preview.position);
      piece.bounds.getSize(preview.scale);
      this.bodies[piece.body].add(preview);
    };
    canvas.addEventListener('pointermove', showPreview, { signal });

    let pressed: PointerEvent | null = null;
    const rememberPress = (event: PointerEvent) => {
      pressed = event;
    };
    const choosePiece = (event: PointerEvent) => {
      if (!pressed || pressed.button !== 0) {
        return;
      }
      const travel = Math.hypot(event.clientX - pressed.clientX, event.clientY - pressed.clientY);
      if (travel > 4) {
        return; // over 4 pixels it is a drag, which orbits the view
      }

      const piece = this.pieceAt(event);
      if (piece) {
        finish(piece);
      }
    };
    canvas.addEventListener('pointerdown', rememberPress, { signal });
    canvas.addEventListener('pointerup', choosePiece, { signal });
  }

  cancelPick() {
    this.stopPicking?.();
  }

  /** Bounding box of a placed part in its body's frame, in metres. */
  partBounds(part: CadPart): THREE.Box3 | undefined {
    const match = this.placed.find((placed) => placed.part === part);
    if (!match) {
      return;
    }

    // Bound the transformed vertices. Transforming the mesh's own box would give a larger one.
    const box = new THREE.Box3();
    const point = new THREE.Vector3();
    const visit = (object: THREE.Object3D, parentMatrix: THREE.Matrix4) => {
      if (object.matrixAutoUpdate) {
        object.updateMatrix();
      }

      const matrix = parentMatrix.clone().multiply(object.matrix);
      if (object instanceof THREE.Mesh) {
        const positions = object.geometry.getAttribute('position');
        for (let i = 0; i < positions.count; i++) {
          point.fromBufferAttribute(positions, i).applyMatrix4(matrix);
          box.expandByPoint(point);
        }
      }
      for (const child of object.children) {
        visit(child, matrix);
      }
    };

    visit(match.holder, new THREE.Matrix4());
    return box;
  }

  /** Moves the arm to `poses` and colours shapes in contact red. */
  setPose(poses: Float64Array, contacts: Contact[]) {
    this.applyPoses(this.bodies, poses);
    for (const shape of this.shapes) {
      const isTouching = contacts.some((contact) => {
        const isA = contact.bodyA === shape.body && contact.shapeA === shape.name;
        const isB = contact.bodyB === shape.body && contact.shapeB === shape.name;
        return isA || isB;
      });
      shape.mesh.material.color.copy(isTouching ? COLLISION : shape.color);
      shape.mesh.visible = isTouching || shape.obstacle || this.showShapes;
    }
  }

  /** Shows the goal as a ghost, in red if the arm cannot go there. */
  setGoal(poses: Float64Array | null, unreachable = false) {
    for (const ghost of this.ghosts) {
      ghost.visible = poses !== null;
      for (const mesh of ghost.children as THREE.Mesh<THREE.BufferGeometry, THREE.MeshBasicMaterial>[]) {
        mesh.material.color.set(unreachable ? COLLISION : GOAL);
        mesh.material.opacity = unreachable ? 0.35 : 0.16;
      }
    }
    if (poses) {
      this.applyPoses(this.ghosts, poses);
    }
  }

  setShowShapes(show: boolean) {
    this.showShapes = show;
  }

  private updateOpacity() {
    const covered = new Set(this.placed.map(({ body }) => body));
    for (const { mesh, body, obstacle } of this.shapes) {
      let opacity = 1;
      if (obstacle) {
        opacity = 0.5;
      } else if (covered.has(body)) {
        opacity = 0.28; // let the CAD show through
      }
      mesh.material.opacity = opacity;
      mesh.material.depthWrite = opacity === 1;
    }
  }

  private applyPoses(groups: THREE.Group[], poses: Float64Array) {
    groups.forEach((group, i) => {
      group.matrix.fromArray(poses, 16 * i);
      group.matrixWorldNeedsUpdate = true;
    });
  }
}
