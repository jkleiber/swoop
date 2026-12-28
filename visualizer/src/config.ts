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

interface Body {
  collision?: Record<string, unknown>[];
  visual?: Visual[];
}

export interface RobotConfig {
  name?: string;
  base?: Body;
  stages: (Body & { name: string })[];
  collision?: { ignore?: [string, string][]; [key: string]: unknown };
  [key: string]: unknown;
}

const VISUAL_KEYS = ['mesh', 'part', 'frame', 'units', 'up', 'origin'];

export const bodyConfig = (config: RobotConfig, body: number): Body =>
  body === 0 ? (config.base ??= {}) : config.stages[body - 1];

export const bodyCount = (config: RobotConfig) => config.stages.length + 1;

/** The core ignores `visual`, so mistakes in it are caught here. */
export function checkVisuals(config: RobotConfig) {
  for (let b = 0; b < bodyCount(config); b++) {
    const where = b === 0 ? 'base' : `stages[${b - 1}]`;
    const visuals = bodyConfig(config, b).visual ?? [];
    if (!Array.isArray(visuals)) throw new Error(`${where}.visual: expected an array`);
    visuals.forEach((v, i) => {
      const at = `${where}.visual[${i}]`;
      if (typeof v.mesh !== 'string') throw new Error(`${at}.mesh: expected a file name`);
      for (const key of Object.keys(v)) if (!VISUAL_KEYS.includes(key)) throw new Error(`${at}.${key}: unknown field`);
      const oneOf = (key: 'frame' | 'units' | 'up', allowed: string[]) => {
        if (v[key] !== undefined && !allowed.includes(v[key]!)) throw new Error(`${at}.${key}: expected ${allowed.join(' or ')}`);
      };
      oneOf('frame', ['link', 'base']);
      oneOf('units', ['mm', 'cm', 'm', 'in']);
      oneOf('up', ['y', 'z']);
      for (const a of [v.origin?.xyz, v.origin?.rpy])
        if (a && !(Array.isArray(a) && a.length === 3 && a.every(Number.isFinite)))
          throw new Error(`${at}.origin: expected arrays of 3 numbers`);
    });
  }
}

/** The visual that places a given CAD part, if any, and the body it is on. */
export function findVisual(config: RobotConfig, file: string, part: string) {
  let whole: { body: number; visual: Visual } | undefined;
  for (let body = 0; body < bodyCount(config); body++)
    for (const visual of bodyConfig(config, body).visual ?? []) {
      if (visual.mesh !== file) continue;
      if (visual.part === part) return { body, visual };
      if (visual.part === undefined) whole ??= { body, visual };
    }
  return whole;
}
