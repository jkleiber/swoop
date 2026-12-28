// The 3D view: CAD parts and collision shapes, posed by the C++ kinematics.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { UNITS, defaultUnit, defaultUp, hasFixedUnit, type CadPart } from './cad';
import type { Visual } from './config';
import type { CollisionShape, Contact } from './core';

const LINK_COLORS = [0x7d8894, 0x4fa3d9, 0x5bbf8a, 0xc58be0, 0xe0b34f, 0x6fd0d0, 0xd98a6a];
const COLLISION = new THREE.Color(0xff4433);

/** Surface of a box (any side may be zero) inflated by a radius. */
function roundedBox(half: ArrayLike<number>, radius: number): THREE.BufferGeometry {
  if (radius === 0) return new THREE.BoxGeometry(2 * half[0], 2 * half[1], 2 * half[2]);
  // Push each octant of a sphere out to its corner of the core box. An even
  // segment count puts seams on the coordinate planes, where faces stretch.
  const sphere = new THREE.BoxGeometry(2, 2, 2, 9, 9, 9);
  const p = sphere.getAttribute('position');
  const v = new THREE.Vector3();
  for (let i = 0; i < p.count; i++) {
    v.fromBufferAttribute(p, i).normalize();
    p.setXYZ(
      i,
      v.x * radius + Math.sign(v.x) * half[0],
      v.y * radius + Math.sign(v.y) * half[1],
      v.z * radius + Math.sign(v.z) * half[2],
    );
  }
  sphere.computeVertexNormals();
  return sphere;
}

function dispose(root: THREE.Object3D) {
  root.traverse((o) => {
    if (!(o instanceof THREE.Mesh)) return;
    o.geometry.dispose();
    for (const m of [o.material].flat()) m.dispose();
  });
}

export class RobotView {
  readonly scene = new THREE.Scene();
  private readonly camera = new THREE.PerspectiveCamera(45, 1, 0.01, 100);
  private readonly renderer = new THREE.WebGLRenderer({ antialias: true });
  private readonly controls: OrbitControls;
  private bodies: THREE.Group[] = [];
  private ghosts: THREE.Group[] = [];
  private shapes: { mesh: THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>; body: number; name: string; color: THREE.Color; obstacle: boolean }[] = [];
  private placed: { part: CadPart; holder: THREE.Group; body: number }[] = [];
  private showShapes = true;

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
    if (!w || !h) return;
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  setRobot(bodyCount: number, shapes: CollisionShape[]) {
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
      const mesh = new THREE.Mesh(
        roundedBox(s.half, s.radius),
        new THREE.MeshStandardMaterial({ color, roughness: 0.8, transparent: true }),
      );
      mesh.applyMatrix4(new THREE.Matrix4().fromArray(s.matrix));
      this.bodies[s.body].add(mesh);
      if (s.body > 0) {
        const ghost = new THREE.Mesh(
          mesh.geometry.clone(),
          new THREE.MeshBasicMaterial({ color: 0xf2a33a, transparent: true, opacity: 0.16, depthWrite: false }),
        );
        ghost.applyMatrix4(new THREE.Matrix4().fromArray(s.matrix));
        this.ghosts[s.body].add(ghost);
      }
      return { mesh, body: s.body, name: s.name, color, obstacle: s.obstacle };
    });
    this.updateOpacity();
  }

  /** Places CAD parts. `zeroPoses` are the body poses with every joint at zero. */
  setParts(parts: { part: CadPart; body: number; visual: Visual }[], zeroPoses?: Float64Array) {
    for (const { holder } of this.placed) holder.removeFromParent();
    this.placed = parts.map(({ part, body, visual }) => {
      const [x, y, z] = visual.origin?.xyz ?? [0, 0, 0];
      const [r, p, w] = visual.origin?.rpy ?? [0, 0, 0];
      const unit = hasFixedUnit(part.file) ? 'm' : (visual.units ?? defaultUnit(part.file));
      const m = new THREE.Matrix4();
      if (visual.frame === 'base' && zeroPoses)
        m.fromArray(zeroPoses, 16 * body).invert(); // modelled in place on the assembled robot
      m.multiply(new THREE.Matrix4().makeTranslation(x, y, z));
      m.multiply(new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(r, p, w, 'ZYX')));
      if ((visual.up ?? defaultUp(part.file)) === 'y') m.multiply(new THREE.Matrix4().makeRotationX(Math.PI / 2));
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

  /** Bounding box of a placed part in its body's frame, in metres. */
  partBounds(part: CadPart): THREE.Box3 | undefined {
    const placed = this.placed.find((p) => p.part === part);
    if (!placed) return;
    const box = new THREE.Box3();
    const v = new THREE.Vector3();
    const visit = (o: THREE.Object3D, parent: THREE.Matrix4) => {
      if (o.matrixAutoUpdate) o.updateMatrix();
      const m = parent.clone().multiply(o.matrix);
      if (o instanceof THREE.Mesh) {
        const p = o.geometry.getAttribute('position');
        for (let i = 0; i < p.count; i++) box.expandByPoint(v.fromBufferAttribute(p, i).applyMatrix4(m));
      }
      for (const c of o.children) visit(c, m);
    };
    visit(placed.holder, new THREE.Matrix4());
    return box;
  }

  setPose(poses: Float64Array, contacts: Contact[]) {
    this.apply(this.bodies, poses);
    for (const s of this.shapes) {
      const hit = contacts.some(
        (c) => (c.bodyA === s.body && c.shapeA === s.name) || (c.bodyB === s.body && c.shapeB === s.name),
      );
      s.mesh.material.color.copy(hit ? COLLISION : s.color);
      s.mesh.visible = hit || s.obstacle || this.showShapes;
    }
  }

  setGoal(poses: Float64Array | null) {
    for (const g of this.ghosts) g.visible = poses !== null;
    if (poses) this.apply(this.ghosts, poses);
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
