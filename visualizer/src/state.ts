// What the page is showing. The other modules read and change it here.

import type { CadPart } from './cad';
import type { RobotConfig } from './config';
import { type Joint, loadCore, type Plan, type Planner } from './core';
import { $ } from './dom';
import { RobotView } from './scene';
import { listRobots, type Robot } from './store';

export const [core, { folder, robots }] = await Promise.all([loadCore(), listRobots()]);
export const view = new RobotView($('view'));

class State {
  planner!: Planner;
  config!: RobotConfig;
  source = ''; // the text `config` was read from, comments included
  robot: Robot | null = null; // where `source` is saved
  saved = ''; // the text in that file
  broken = false; // `source` could not be read, so `config` is not what it says
  joints: Joint[] = [];

  parts: CadPart[] = [];
  selected: string | null = null; // partKey or shapeKey of the highlighted item

  current: number[] = [];
  velocity: number[] = []; // of `current`; the next plan starts with it
  acceleration: number[] | undefined; // undefined when unknown
  goal: number[] = [];

  plan: Plan | null = null;
  playing: number | null = null; // timestamp of t = 0
  refused = false; // the planner could not reach the current goal
}

export const state = new State();
