// What the page is showing. The other modules read and change it here.

import type { CadPart } from './cad';
import type { RobotConfig } from './config';
import { type Joint, loadCore, type Plan, type Planner } from './core';
import { $ } from './dom';
import { dispose, RobotView } from './scene';
import { listRobots, type Robot } from './store';

export const [core, { folder, robots }] = await Promise.all([loadCore(), listRobots()]);
export const view = new RobotView($('view'));

class State {
  // The loaded robot. Only robot.ts changes these, as they decide what is written to disk.
  planner!: Planner; // undefined until a configuration has loaded, like `config`
  config!: RobotConfig;
  source = ''; // the text `config` was read from, comments included
  robot: Robot | null = null; // where `source` is saved
  saved = ''; // the text in that file
  broken = false; // `source` could not be read, so `config` and `joints` are still those of the robot before it
  joints: Joint[] = [];

  parts: CadPart[] = [];
  selected: string | null = null; // partKey, shapeKey or pairKey of the highlighted card

  // One value per joint, in metres or radians, and seconds.
  current: number[] = [];
  velocity: number[] = []; // of `current`; the next plan starts with it
  acceleration: number[] | undefined; // undefined when unknown
  goal: number[] = [];

  plan: Plan | null = null;
  playing: number | null = null; // when the plan started, in ms of performance.now(); null when not playing
  refused = false; // the planner could not reach the current goal

  /** Brings the arm to rest in its current pose. */
  halt() {
    this.playing = null;
    this.velocity = this.joints.map(() => 0);
    this.acceleration = this.joints.map(() => 0);
  }

  /** Replaces the CAD, freeing the graphics memory of parts that are no longer listed. */
  setParts(parts: CadPart[]) {
    for (const part of this.parts) {
      if (!parts.includes(part)) {
        dispose(part.object);
      }
    }
    this.parts = parts;
  }
}

export const state = new State();
