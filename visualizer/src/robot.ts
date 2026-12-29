// Loads, edits and saves the robot configuration. Edits made on the page go through editConfig().

import { checkVisuals, type RobotConfig } from './config';
import { $, clearError, el, guard } from './dom';
import { patchJson } from './patch';
import { core, folder, state } from './state';
import type { Robot } from './store';
import { clamp } from './units';

let onLoad = () => {};

/** Sets what to run after every load, to show the new robot. */
export function setOnLoad(f: () => void) {
  onLoad = f;
}

/** Replaces the robot. Keeps the pose where the joints are unchanged. */
export function loadConfig(json: string) {
  // Validate the new configuration. The old robot stays loaded if this throws.
  const loaded = core.load(json);
  if (loaded.error !== undefined) {
    throw new Error(loaded.error);
  }
  const parsed: RobotConfig = JSON.parse(loaded.config);
  try {
    checkVisuals(parsed);
  } catch (e) {
    loaded.planner.delete();
    throw e;
  }

  state.planner?.delete();
  state.planner = loaded.planner;
  state.config = parsed;
  state.source = json;
  state.broken = false;

  // Carry over positions and goals by joint name, clamped to the new limits.
  const old = new Map(state.joints.map((j, i) => [j.name, [state.current[i], state.goal[i]]]));
  state.joints = state.planner.joints();
  const keep = (i: 0 | 1) => state.joints.map((j) => clamp(old.get(j.name)?.[i] ?? 0, j));
  state.current = keep(0);
  state.goal = keep(1);

  state.velocity = state.joints.map(() => 0);
  state.acceleration = state.joints.map(() => 0);
  state.plan = null;
  state.playing = null;

  $<HTMLTextAreaElement>('config').value = json;
  onLoad();
  clearError();
}

/** Applies an edit made through the UI, and reflects it in the JSON editor. */
export function editConfig(edit: (c: RobotConfig) => void) {
  if (state.broken) {
    throw new Error('Correct the configuration first, then press Apply.');
  }

  // Edit a copy, so that a bad edit changes nothing.
  const next = structuredClone(state.config);
  edit(next);
  loadConfig(patchJson(state.source, next));
  void save();
}

let saving = false;

/** Writes the configuration to its file. Edits made meanwhile are saved after. */
export async function save() {
  if (saving || state.source === state.saved) {
    return;
  }

  const target = state.robot;
  if (!target?.save) {
    showSave('Not saved: this robot has no file on the server. Use Download to keep your changes.', true);
    return;
  }

  // Write repeatedly until the file matches `source`, as edits can arrive during a write.
  saving = true;
  try {
    while (state.robot === target && state.source !== state.saved) {
      const text = state.source;
      showSave('Saving…');

      // Write the file. Stop if another robot was opened meanwhile.
      const theirs = await target.save(state.saved, text);
      if (state.robot !== target) {
        break;
      }

      // The file changed on disk: ask which version to keep.
      if (theirs !== null) {
        showConflict(target, theirs);
        break;
      }

      state.saved = text;
      showSave(`Saved to ${folder}/${target.name}`);
    }
  } catch (e) {
    const retry = el('button', { className: 'small', textContent: 'Try again' });
    retry.onclick = () => void save();
    if (state.robot === target) {
      showSave(`Not saved: ${e instanceof Error ? e.message : e}.`, true, retry);
    }
  } finally {
    saving = false;
  }
  if (state.robot !== target) {
    void save(); // the new robot was edited while this one was saving
  }
}

export function showSave(message: string, problem = false, ...actions: Node[]) {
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

export const mayDiscard = () => state.source === state.saved || confirm('Your latest changes are not saved. Discard them?');
