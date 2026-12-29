// The "CAD parts" section, and fitting collision boxes to parts.

import { type CadPart, defaultUnit, defaultUp, hasFixedUnit, UNITS } from '../cad';
import { bodyConfig, bodyCount, findVisual, type RobotConfig, type Visual } from '../config';
import { $, el, guard } from '../dom';
import { editConfig } from '../robot';
import { state, view } from '../state';
import { DEGREES } from '../units';
import { card, numbers, replaceCards } from './cards';
import { partKey } from './selection';
import { addBox } from './shapes';

type Option = [value: string, label: string];

/** Puts a part on a body, or on none if it is null, giving it its own entry in the config. */
function placePart(config: RobotConfig, part: CadPart, body: number | null, change: Partial<Visual>) {
  const siblings = state.parts.filter((other) => other.file === part.file);
  const existing = findVisual(config, part.file, part.name);

  // Split an entry covering the whole file so its other parts stay put.
  if (existing && existing.visual.part === undefined && siblings.length > 1) {
    const list = bodyConfig(config, existing.body).visual!;
    const perPart = siblings.map((sibling) => ({ ...structuredClone(existing.visual), part: sibling.name }));
    list.splice(list.indexOf(existing.visual), 1, ...perPart);
  }

  const found = findVisual(config, part.file, part.name);
  if (found) {
    const list = bodyConfig(config, found.body).visual!;
    const index = list.indexOf(found.visual);

    // Keep its place in the list, as a comment in the file may describe that line.
    if (found.body === body) {
      list[index] = { ...found.visual, ...change };
      return;
    }
    list.splice(index, 1);
  }
  if (body === null) {
    return;
  }

  // A file with many parts is usually a whole robot, modelled in place.
  let base: Visual = { mesh: part.file };
  if (found) {
    base = found.visual;
  } else if (siblings.length > 1) {
    base = { mesh: part.file, part: part.name, frame: 'base' };
  }
  const target = bodyConfig(config, body);
  target.visual ??= [];
  target.visual.push({ ...base, ...change });
}

function setVisual(part: CadPart, body: number | null, change: Partial<Visual> = {}) {
  try {
    editConfig((config) => placePart(config, part, body, change));
  } catch (error) {
    buildParts(); // put back the values still in use
    throw error;
  }
}

function pick(label: string, options: Option[], value: string, change: (value: string) => void) {
  const optionElements = options.map(([optionValue, text]) => el('option', { value: optionValue, textContent: text }));
  const select = el('select', { ariaLabel: label, title: label }, ...optionElements);
  select.value = value;
  select.onchange = guard(() => change(select.value));
  return select;
}

/** Tells which CAD files the configuration names that are not loaded. */
function showMissing() {
  const loaded = new Set(state.parts.map((part) => part.file));
  const missing = new Set<string>();
  for (let body = 0; body < bodyCount(state.config); body++) {
    for (const { mesh } of bodyConfig(state.config, body).visual ?? []) {
      if (!loaded.has(mesh)) {
        missing.add(mesh);
      }
    }
  }
  $('cad-hint').textContent = missing.size
    ? `This robot expects ${[...missing].join(', ')}. Drop the files anywhere on the page.`
    : 'Drop STEP, STL, OBJ or glTF files anywhere on the page.';
}

/** The lists for how a placed part was modelled. */
function modelFields(part: CadPart, visual: Visual, update: (change: Partial<Visual>) => void) {
  const frames: Option[] = [
    ['link', 'from its joint'],
    ['base', 'in robot position'],
  ];
  const upAxes: Option[] = [
    ['z', 'Z up'],
    ['y', 'Y up'],
  ];
  const fields = [
    pick('Modelled relative to', frames, visual.frame ?? 'link', (value) => update({ frame: value as Visual['frame'] })),
    pick('Up axis', upAxes, visual.up ?? defaultUp(part.file), (value) => update({ up: value as Visual['up'] })),
  ];

  if (!hasFixedUnit(part.file)) {
    const units = Object.keys(UNITS).map((unit): Option => [unit, unit]);
    fields.push(pick('Units', units, visual.units ?? defaultUnit(part.file), (value) => update({ units: value as Visual['units'] })));
  }
  return fields;
}

function partCard(part: CadPart) {
  const match = findVisual(state.config, part.file, part.name);
  const bodies = state.planner.bodies().map((name, body): Option => [String(body), name]);
  const placement = pick('Moves with', [['', 'Not placed'], ...bodies], match ? String(match.body) : '', (value) =>
    setVisual(part, value === '' ? null : Number(value)),
  );
  const row = el('div', { className: 'row' }, placement);
  const box = card('part', partKey(part), part.name ? `${part.file}: ${part.name}` : part.file, row);
  if (!match) {
    box.append(el('p', { className: 'hint', textContent: 'Not in the 3D view until you choose what it moves with.' }));
    return box;
  }

  const { body, visual } = match;
  const update = (change: Partial<Visual>) => setVisual(part, body, change);
  row.append(...modelFields(part, visual, update));

  const fit = el('button', { className: 'small', textContent: 'Add collision box', title: 'Adds one box around this whole part to the collision shapes' });
  fit.onclick = guard(() => addCollisionBox(part, body));
  row.append(fit);

  const zero = [0, 0, 0];
  const origin = (key: 'xyz' | 'rpy') => (values: number[]) => update({ origin: { ...visual.origin, [key]: values } });
  box.append(numbers('mm', visual.origin?.xyz ?? zero, 1000, origin('xyz')));
  box.append(numbers('degrees', visual.origin?.rpy ?? zero, DEGREES, origin('rpy')));
  return box;
}

export function buildParts() {
  showMissing();
  replaceCards($('parts'), state.parts.map(partCard));
}

function addCollisionBox(part: CadPart, body: number, bounds = view.partBounds(part)) {
  if (!bounds) {
    return;
  }

  const low = bounds.min.toArray();
  const high = bounds.max.toArray();
  const size = high.map((value, axis) => value - low[axis]);
  const center = high.map((value, axis) => (low[axis] + value) / 2);

  // A "/" would separate a body from a shape in the collision rules.
  const name = (part.name || part.file.replace(/\.[^.]+$/, '')).replaceAll('/', '_');
  addBox(body, name, size, center);
}

function showPicking(isPicking: boolean) {
  $('fit-piece').setAttribute('aria-pressed', String(isPicking));
  $('fit-hint').hidden = !isPicking;
}

export function fitPiece() {
  if ($('fit-piece').getAttribute('aria-pressed') === 'true') {
    return view.cancelPick();
  }
  view.pickPiece((piece) => {
    showPicking(false);
    if (piece) {
      void guard(() => addCollisionBox(piece.part, piece.body, piece.bounds))();
    }
  });
  showPicking(true);
}
