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
  if (body === 0) {
    config.base ??= {};
    return config.base;
  }
  return config.stages[body - 1];
}

export const bodyCount = (config: RobotConfig) => config.stages.length + 1;

/** The body whose frame an owner's shapes are given in. Obstacles are fixed, like the base, which is body 0. */
export const bodyOf = (owner: number) => (owner === WORLD ? 0 : owner);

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

export function uniqueShapeName(config: RobotConfig, owner: number, baseName: string) {
  const taken = new Set(shapeList(config, owner).map(shapeName));
  let name = baseName;
  for (let i = 2; taken.has(name); i++) {
    name = `${baseName} ${i}`;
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
  list.forEach((shape, i) => {
    shape.name = shapeName(shape, i);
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

  // The new form of a name in a rule, or null if there is no longer a shape that it matches.
  const emptied = shapeList(config, owner).length ? null : ownerName(config, owner);
  const rename = (name: string) => {
    if (name === before) {
      return after;
    }
    return name === emptied ? null : name;
  };

  // Changes both names of a rule. Drops the rule (null) if a name is gone, or if both are now on the same body.
  const bodyName = (name: string) => name.split('/')[0].replace(/^world$/, 'base'); // both are fixed
  const renameBoth = (nameA: string, nameB: string): [string, string] | null => {
    const renamedA = rename(nameA);
    const renamedB = rename(nameB);
    if (renamedA === nameA && renamedB === nameB) {
      return [nameA, nameB]; // not affected, so not ours to drop
    }
    if (renamedA === null || renamedB === null || bodyName(renamedA) === bodyName(renamedB)) {
      return null;
    }
    return [renamedA, renamedB];
  };

  if (rules.ignore) {
    rules.ignore = rules.ignore.flatMap(([nameA, nameB]) => {
      const renamed = renameBoth(nameA, nameB);
      return renamed ? [renamed] : [];
    });
  }

  if (rules.pairs) {
    rules.pairs = rules.pairs.flatMap((pair) => {
      const renamed = renameBoth(pair.a, pair.b);
      return renamed ? [{ ...pair, a: renamed[0], b: renamed[1] }] : [];
    });
  }
  return next?.shape.name;
}

/** The core ignores `visual`, so mistakes in it are caught here. */
export function checkVisuals(config: RobotConfig) {
  for (let body = 0; body < bodyCount(config); body++) {
    const where = body === 0 ? 'base' : `stages[${body - 1}]`;
    const visuals = bodyConfig(config, body).visual ?? [];
    if (!Array.isArray(visuals)) {
      throw new Error(`${where}.visual: expected an array`);
    }
    visuals.forEach((visual, i) => {
      checkVisual(visual, `${where}.visual[${i}]`);
    });
  }
}

function checkVisual(visual: Visual, path: string) {
  if (typeof visual.mesh !== 'string') {
    throw new Error(`${path}.mesh: expected a file name`);
  }

  for (const key of Object.keys(visual)) {
    if (!VISUAL_KEYS.includes(key)) {
      throw new Error(`${path}.${key}: unknown field`);
    }
  }

  const oneOf = (key: 'frame' | 'units' | 'up', allowed: string[]) => {
    if (visual[key] !== undefined && !allowed.includes(visual[key]!)) {
      throw new Error(`${path}.${key}: expected ${allowed.join(' or ')}`);
    }
  };
  oneOf('frame', ['link', 'base']);
  oneOf('units', ['mm', 'cm', 'm', 'in']);
  oneOf('up', ['y', 'z']);

  for (const vector of [visual.origin?.xyz, visual.origin?.rpy]) {
    if (vector && !(Array.isArray(vector) && vector.length === 3 && vector.every(Number.isFinite))) {
      throw new Error(`${path}.origin: expected arrays of 3 numbers`);
    }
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
