// Loads, edits and saves the robot configuration. Edits made on the page go through editConfig().

import { checkVisuals, type RobotConfig } from './config';
import { $, clearError, el, guard } from './dom';
import { patchJson } from './patch';
import { core, folder, state } from './state';
import type { Robot } from './store';
import { clamp } from './units';

const NOT_SAVED = 'Changes are not saved. Use Download to keep them.';
const BROKEN = 'Correct the configuration first, then press Apply.';

let saving = false;
let saveFailed = false; // the page says that the latest edit is not saved

let onLoad = () => {};

/** Sets what to run after every load, to show the new robot. */
export function setOnLoad(callback: () => void) {
  onLoad = callback;
}

/** Throws if no robot has loaded since the page opened. Without one there is no planner to ask, nor anything to show. */
export function requireRobot() {
  if (!state.planner) {
    throw new Error(state.broken ? BROKEN : 'Open a robot configuration first.');
  }
}

/** Replaces the configuration. Keeps the pose where the joints are unchanged. */
export function loadConfig(json: string) {
  // Validate the new configuration. The old robot stays loaded if this throws.
  const loaded = core.load(json);
  if (loaded.error !== undefined) {
    throw new Error(loaded.error);
  }
  const parsed: RobotConfig = JSON.parse(loaded.config);
  try {
    checkVisuals(parsed);
  } catch (error) {
    loaded.planner.delete();
    throw error;
  }

  // After a broken file, `joints` belong to another robot, whose pose means nothing to this one.
  const oldJoints = state.broken ? [] : state.joints;
  const oldPose = new Map(oldJoints.map((joint, i) => [joint.name, state.current[i]]));
  const oldGoal = new Map(oldJoints.map((joint, i) => [joint.name, state.goal[i]]));

  state.planner?.delete();
  state.planner = loaded.planner;
  state.config = parsed;
  state.source = json;
  state.broken = false;

  // The limits may be new, so clamp what is carried over.
  state.joints = state.planner.joints();
  state.current = state.joints.map((joint) => clamp(oldPose.get(joint.name) ?? 0, joint));
  state.goal = state.joints.map((joint) => clamp(oldGoal.get(joint.name) ?? 0, joint));
  state.plan = null;
  state.halt();

  $<HTMLTextAreaElement>('config').value = json;
  onLoad();
  clearError();
}

/** Opens the text of a robot's file, which later edits are saved to. If it is not valid, throws and leaves it in the editor. */
export function openFile(robot: Robot, text: string) {
  state.robot = robot;
  state.saved = text; // first, so that a file with a mistake in it is never written over
  state.source = text;
  state.broken = true;
  state.selected = null;
  state.setParts([]);
  $<HTMLTextAreaElement>('config').value = text;

  saveFailed = false;
  showSave(robot.save ? `Changes save to ${folder}/${robot.name}` : NOT_SAVED);

  try {
    loadConfig(text);
  } catch (error) {
    // The robot before this one stays in the 3D view, at rest and without its CAD.
    if (state.planner) {
      state.plan = null;
      state.halt();
      onLoad();
    }
    throw error;
  }
}

/** Opens text that has no file to save to. If it is not valid, throws and changes nothing. */
export function openText(name: string, text: string) {
  loadConfig(text);
  state.robot = null;
  state.saved = state.source;
  saveFailed = false;
  showSave(`${name} was opened from this computer, so changes are not saved automatically. Use Download to keep them.`);
}

/** Whether the editor holds text that was typed there and not applied. */
function hasUnappliedText() {
  if (!state.source) {
    return false; // nothing was opened yet, but a browser may have put back the text of an earlier visit
  }
  const shown = state.source.replace(/\r\n?/g, '\n'); // a text box always uses plain line feeds
  return $<HTMLTextAreaElement>('config').value !== shown;
}

/** Applies an edit made through the UI, and reflects it in the JSON editor. */
export function editConfig(edit: (config: RobotConfig) => void) {
  if (state.broken) {
    throw new Error(BROKEN);
  }
  if (hasUnappliedText()) {
    throw new Error('Apply or undo your changes to the configuration text first.');
  }

  // Edit a copy, so that a bad edit changes nothing.
  const next = structuredClone(state.config);
  edit(next);
  loadConfig(patchJson(state.source, next));
  void save();
}

/** Writes the configuration to its file. Edits made meanwhile are saved after. */
export async function save() {
  if (saving) {
    return;
  }
  if (state.source === state.saved) {
    // The edit that could not be saved was undone.
    if (saveFailed) {
      saveFailed = false;
      showSave(state.robot?.save ? `Saved to ${folder}/${state.robot.name}` : NOT_SAVED);
    }
    return;
  }

  const target = state.robot;
  if (!target?.save) {
    saveFailed = true;
    showSave('Not saved: this robot has no file on the server. Use Download to keep your changes.', true);
    return;
  }

  saving = true;
  saveFailed = false;
  try {
    while (state.robot === target && state.source !== state.saved) {
      const text = state.source;
      showSave('Saving…');

      // Another robot may be opened during the write. Its state must not be changed here.
      const theirs = await target.save(state.saved, text);
      if (state.robot !== target) {
        break;
      }

      // The file changed on disk: ask which version to keep, unless both are the same.
      if (theirs !== null && theirs !== text) {
        showConflict(target, theirs);
        break;
      }

      state.saved = text;
      showSave(`Saved to ${folder}/${target.name}`);
    }
  } catch (error) {
    const retry = el('button', { className: 'small', textContent: 'Try again' });
    retry.onclick = () => void save();
    if (state.robot === target) {
      saveFailed = true;
      showSave(`Not saved: ${error instanceof Error ? error.message : error}.`, true, retry);
    }
  } finally {
    saving = false;
  }
  if (state.robot !== target) {
    void save(); // the new robot was edited while this one was saving
  }
}

function showSave(message: string, problem = false, ...actions: Node[]) {
  $('save').className = problem ? 'problem' : '';
  $('save').replaceChildren(el('span', { textContent: message }), ...actions);
}

function showConflict(target: Robot, theirs: string) {
  const load = el('button', { className: 'small', textContent: 'Load the file' });
  load.onclick = guard(() => {
    loadConfig(theirs);
    state.saved = state.source;
    showSave(`Saved to ${folder}/${target.name}`);
  });

  const keep = el('button', { className: 'small', textContent: 'Overwrite it' });
  keep.onclick = () => {
    state.saved = theirs;
    void save();
  };
  showSave(`Not saved: ${target.name} was changed outside this page.`, true, load, keep);
}

export const hasUnsavedChanges = () => state.source !== state.saved || hasUnappliedText();

export const mayDiscard = () => !hasUnsavedChanges() || confirm('Your latest changes are not saved. Discard them?');
