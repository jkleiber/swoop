// Typed access to the C++ planner compiled to WebAssembly.
import createTrajopt from './wasm/trajopt.js';
import wasmUrl from './wasm/trajopt.wasm?url';

export interface Joint {
  name: string;
  type: 'linear' | 'rotational';
  lower: number;
  upper: number;
}

export interface CollisionShape {
  body: number;
  name: string;
  obstacle: boolean;
  half: Float64Array;
  radius: number;
  matrix: Float64Array;
}

export interface Contact {
  name: string;
  distance: number;
  bodyA: number;
  shapeA: string;
  bodyB: number;
  shapeB: string;
}

export interface Plan {
  ok: boolean;
  status: string;
  message: string;
  solveTime: number;
  duration: number;
  period: number;
  positions: Float64Array; // joints x samples
  minDistance: number;
  closestPair: string;
  peaks: Record<'velocity' | 'acceleration' | 'voltage' | 'statorCurrent' | 'supplyCurrent', Float64Array>;
}

export interface Planner {
  joints(): Joint[];
  bodies(): string[];
  shapes(): CollisionShape[];
  poses(q: number[]): Float64Array;
  contacts(q: number[]): Contact[];
  plan(request: { start: number[]; goal: number[]; velocityScale?: number }, period: number): Plan;
  delete(): void;
}

export interface Core {
  load(json: string): { planner: Planner; config: string; error?: undefined } | { error: string };
}

export const loadCore = (): Promise<Core> => createTrajopt({ locateFile: () => wasmUrl });
