// Opening robots, configurations and CAD.

import { type CadPart, isCad, loadCad } from './cad';
import { $, clearError } from './dom';
import { rebuildPanel } from './panel/index';
import { loadConfig, mayDiscard, openFile, openText, requireRobot, save } from './robot';
import { state } from './state';
import type { Robot } from './store';

const messageOf = (error: unknown) => (error instanceof Error ? error.message : String(error));

// How many times a robot was opened. Whatever is still loading when this changes was meant for the robot before.
let openings = 0;

export async function addFiles(files: File[]) {
  clearError();
  const configs = files.filter((file) => /\.json$/i.test(file.name));
  const cad = files.filter((file) => isCad(file.name));
  const other = files.filter((file) => !configs.includes(file) && !cad.includes(file));
  if (configs.length > 1) {
    throw new Error('Open one configuration at a time.');
  }
  if (!configs.length) {
    requireRobot();
  }

  // CAD on its own is for the robot that is open now, even if another one was already loading.
  const opening = openings;
  const target = state.robot;
  const isStale = () => opening !== openings || (!configs.length && state.robot !== target);

  // One bad file must not stop the others, so problems are reported together at the end.
  const problems = other.map((file) => `${file.name} is not a supported file type`);
  const added: CadPart[] = [];
  for (const file of cad) {
    try {
      added.push(...(await loadCad(file.name, await file.arrayBuffer())));
    } catch (error) {
      problems.push(`${file.name}: ${messageOf(error)}`);
    }
    if (isStale()) {
      return;
    }
  }

  // Open the configuration before adding the CAD, so that a refused one leaves the page as it was.
  if (configs.length) {
    const text = await configs[0].text();
    if (isStale() || !mayDiscard()) {
      return;
    }
    try {
      openText(configs[0].name, text);
    } catch (error) {
      throw new Error([messageOf(error), ...problems].join('. '));
    }
    openings++;
    showRobotName();
  }

  // A file that is opened again replaces its old parts.
  const reloaded = new Set(added.map((part) => part.file));
  const kept = state.parts.filter((part) => !reloaded.has(part.file));
  state.setParts([...kept, ...added]);
  rebuildPanel();

  if (problems.length) {
    throw new Error(problems.join('. '));
  }
}

export async function openRobot(next: Robot) {
  openings++;
  const opening = openings;
  try {
    // Ask after loading, as the old robot can still be edited until then.
    const text = await next.load();
    if (opening !== openings || !mayDiscard()) {
      return;
    }
    openFile(next, text);
    await addCadOf(next);
  } catch (error) {
    if (opening === openings) {
      throw error;
    }
  } finally {
    if (opening === openings) {
      showRobotName();
    }
  }
}

/** Adds the CAD that is stored with a robot, unless another robot is opened before it arrives. */
async function addCadOf(robot: Robot) {
  const opening = openings;
  const isStale = () => opening !== openings || state.robot !== robot;
  try {
    const files = await robot.cad();
    if (files.length && !isStale()) {
      await addFiles(files);
    }
  } catch (error) {
    if (!isStale()) {
      throw error;
    }
  }
}

/** Applies the text in the editor, and saves it. */
export async function applyText() {
  const wasBroken = state.broken;

  // A text box always uses plain line feeds; keep the file's own.
  const text = $<HTMLTextAreaElement>('config').value;
  loadConfig(state.source.includes('\r\n') ? text.replaceAll('\n', '\r\n') : text);
  void save();

  // The CAD of a robot is not loaded while its file is broken.
  if (wasBroken && state.robot) {
    await addCadOf(state.robot);
  }
}

/** Makes the menu name the robot that is open, whichever was chosen in it. */
function showRobotName() {
  $<HTMLSelectElement>('example').value = state.robot?.name ?? '';
}
