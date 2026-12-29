// The parts of the configuration file that the visualizer reads and edits.
// Everything else is validated by the C++ core.
import type { Unit } from './cad';

export interface Visual {
  mesh: string; // file name
  part?: string; // one part of a multi-part file; omitted means all of it
  frame?: 'link' | 'base';
  units?: Unit;
  up?: 'y' | 'z';
  origin?: { xyz?: number[]; rpy?: number[] };
}

/** A collision shape; which fields it has depends on its type. Metres and radians. */
export interface ShapeConfig {
  name?: string;
  type: 'box' | 'capsule' | 'sphere';
  size?: number[];
  origin?: { xyz?: number[]; rpy?: number[] };
  from?: number[];
  to?: number[];
  center?: number[];
  radius?: number;
}

/** Owner of the fixed obstacles; other owners are body numbers. */
export const WORLD = -1;

interface Body {
  collision?: ShapeConfig[];
  visual?: Visual[];
}

/** Metres or radians, and seconds. */
interface Limits {
  position: [number, number];
  velocity: number;
  acceleration: number;
}

export interface RobotConfig {
  name?: string;
  base?: Body;
  stages: (Body & { name: string; limits?: Limits })[];
  obstacles?: ShapeConfig[];
  collision?: { ignore?: [string, string][]; pairs?: { a: string; b: string; margin?: number }[]; [key: string]: unknown };
  [key: string]: unknown;
}

const VISUAL_KEYS = ['mesh', 'part', 'frame', 'units', 'up', 'origin'];

export function bodyConfig(config: RobotConfig, body: number): Body {
  if (body > 0) {
    return config.stages[body - 1];
  }
  config.base ??= {};
  return config.base;
}

export const bodyCount = (config: RobotConfig) => config.stages.length + 1;

export function ownerName(config: RobotConfig, owner: number) {
  if (owner === WORLD) {
    return 'world';
  }
  return owner === 0 ? 'base' : config.stages[owner - 1].name;
}

/** The owner's collision shapes, creating the list if there is none. */
export function shapeList(config: RobotConfig, owner: number): ShapeConfig[] {
  if (owner === WORLD) {
    config.obstacles ??= [];
    return config.obstacles;
  }
  const body = bodyConfig(config, owner);
  body.collision ??= [];
  return body.collision;
}

/** The core names unnamed shapes by position. */
export const shapeName = (shape: ShapeConfig, index: number) => shape.name ?? `shape${index}`;

export function uniqueShapeName(config: RobotConfig, owner: number, base: string) {
  const taken = new Set(shapeList(config, owner).map(shapeName));
  let name = base;
  for (let i = 2; taken.has(name); i++) {
    name = `${base} ${i}`;
  }
  return name;
}

/**
 * Replaces a shape, moves it to another owner, or removes it (`next` null), and
 * keeps the ignore and pair rules that mention it valid. Returns its new name.
 */
export function changeShape(config: RobotConfig, owner: number, index: number, next: { owner: number; shape: ShapeConfig } | null) {
  const list = shapeList(config, owner);

  // Name every shape first: removing one must not rename the others.
  list.forEach((s, i) => {
    s.name = shapeName(s, i);
  });

  const before = `${ownerName(config, owner)}/${list[index].name}`;
  let after: string | null = null;
  if (next?.owner === owner) {
    list[index] = next.shape;
    after = `${ownerName(config, owner)}/${next.shape.name}`;
  } else {
    list.splice(index, 1);
    if (next) {
      next.shape.name = uniqueShapeName(config, next.owner, next.shape.name!);
      shapeList(config, next.owner).push(next.shape);
      after = `${ownerName(config, next.owner)}/${next.shape.name}`;
    }
  }

  const rules = config.collision;
  if (!rules) {
    return next?.shape.name;
  }

  // A rule is dropped when it no longer matches a shape, or pairs a body with itself.
  const emptied = shapeList(config, owner).length ? null : ownerName(config, owner);
  const rename = (name: string) => {
    if (name === before) {
      return after;
    }
    return name === emptied ? null : name;
  };
  const body = (name: string) => name.split('/')[0].replace(/^world$/, 'base'); // both are fixed
  const keep = (a: string | null, b: string | null) => a !== null && b !== null && body(a) !== body(b);

  if (rules.ignore) {
    rules.ignore = rules.ignore.flatMap(([a, b]): [string, string][] => {
      const newA = rename(a);
      const newB = rename(b);
      const unchanged = newA === a && newB === b;
      return unchanged || keep(newA, newB) ? [[newA!, newB!]] : [];
    });
  }

  if (rules.pairs) {
    rules.pairs = rules.pairs.flatMap((p) => {
      const newA = rename(p.a);
      const newB = rename(p.b);
      const unchanged = newA === p.a && newB === p.b;
      return unchanged || keep(newA, newB) ? [{ ...p, a: newA!, b: newB! }] : [];
    });
  }
  return next?.shape.name;
}

/** The core ignores `visual`, so mistakes in it are caught here. */
export function checkVisuals(config: RobotConfig) {
  for (let b = 0; b < bodyCount(config); b++) {
    const where = b === 0 ? 'base' : `stages[${b - 1}]`;
    const visuals = bodyConfig(config, b).visual ?? [];
    if (!Array.isArray(visuals)) {
      throw new Error(`${where}.visual: expected an array`);
    }
    visuals.forEach((v, i) => {
      const at = `${where}.visual[${i}]`;
      if (typeof v.mesh !== 'string') {
        throw new Error(`${at}.mesh: expected a file name`);
      }

      for (const key of Object.keys(v)) {
        if (!VISUAL_KEYS.includes(key)) {
          throw new Error(`${at}.${key}: unknown field`);
        }
      }

      const oneOf = (key: 'frame' | 'units' | 'up', allowed: string[]) => {
        if (v[key] !== undefined && !allowed.includes(v[key]!)) {
          throw new Error(`${at}.${key}: expected ${allowed.join(' or ')}`);
        }
      };
      oneOf('frame', ['link', 'base']);
      oneOf('units', ['mm', 'cm', 'm', 'in']);
      oneOf('up', ['y', 'z']);
      for (const a of [v.origin?.xyz, v.origin?.rpy]) {
        if (a && !(Array.isArray(a) && a.length === 3 && a.every(Number.isFinite))) {
          throw new Error(`${at}.origin: expected arrays of 3 numbers`);
        }
      }
    });
  }
}

/** The visual that places a given CAD part, if any, and the body it is on. */
export function findVisual(config: RobotConfig, file: string, part: string) {
  let whole: { body: number; visual: Visual } | undefined;
  for (let body = 0; body < bodyCount(config); body++) {
    for (const visual of bodyConfig(config, body).visual ?? []) {
      if (visual.mesh !== file) {
        continue;
      }
      if (visual.part === part) {
        return { body, visual };
      }
      if (visual.part === undefined) {
        whole ??= { body, visual };
      }
    }
  }
  return whole;
}
