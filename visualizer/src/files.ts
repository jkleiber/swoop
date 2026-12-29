// Opening robots, configurations and CAD.

import { isCad, loadCad } from './cad';
import { $, clearError } from './dom';
import { placeParts } from './panel/index';
import { loadConfig, mayDiscard, showSave } from './robot';
import { folder, state } from './state';
import type { Robot } from './store';

export async function addFiles(files: File[]) {
  clearError();
  const configs = files.filter((f) => /\.json$/i.test(f.name));
  const cad = files.filter((f) => isCad(f.name));
  const other = files.filter((f) => !configs.includes(f) && !cad.includes(f));
  if (configs.length > 1) {
    throw new Error('Open one configuration at a time.');
  }

  // Load each CAD file, collecting errors to report at the end.
  const problems: string[] = other.map((f) => `${f.name} is not a supported file type`);
  for (const f of cad) {
    try {
      const loaded = await loadCad(f.name, await f.arrayBuffer());
      state.parts = [...state.parts.filter((p) => p.file !== f.name), ...loaded];
    } catch (e) {
      problems.push(`${f.name}: ${e instanceof Error ? e.message : e}`);
    }
  }

  if (configs.length) {
    const text = await configs[0].text();
    if (!mayDiscard()) {
      return;
    }
    loadConfig(text);
    state.robot = null; // browsers do not say where an opened file is
    state.saved = state.source;
    $<HTMLSelectElement>('example').value = '';
    showSave(`${configs[0].name} was opened from this computer, so changes are not saved automatically. Use Download to keep them.`);
  } else {
    placeParts();
  }

  if (problems.length) {
    throw new Error(problems.join('. '));
  }
}

export async function openRobot(next: Robot) {
  // Load the text, then clear the old robot's selection, parts and joints.
  const text = await next.load();
  state.selected = null;
  state.parts = [];
  state.joints = [];

  state.robot = next;
  state.saved = text; // first, so that a file with a mistake in it is never written over
  state.source = text;
  state.broken = true;
  $<HTMLTextAreaElement>('config').value = text;
  showSave(next.save ? `Changes save to ${folder}/${next.name}` : 'Changes are not saved. Use Download to keep them.');

  // Throws if the file is invalid. Its text is already in the editor.
  loadConfig(text);

  // Load the CAD. Skip it if another robot was opened meanwhile.
  const files = await next.cad();
  if (files.length && state.robot === next) {
    await addFiles(files);
  }
}
