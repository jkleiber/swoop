// The "Collision shapes" section.

import { bodyOf, changeShape, findVisual, ownerName, type RobotConfig, type ShapeConfig, shapeList, uniqueShapeName, WORLD } from '../config';
import { $, el, guard } from '../dom';
import { editConfig } from '../robot';
import { reframeShape } from '../scene';
import { state } from '../state';
import { DEGREES } from '../units';
import { card, numbers, replaceCards } from './cards';
import { onEdit } from './fields';
import { allShapes, type NamedShape, partKey, shapeKey } from './selection';

/** Edits the configuration and selects the card whose key `edit` returns. A refused edit keeps the old selection. */
function editAndSelect(edit: (config: RobotConfig) => string | null) {
  const previous = state.selected;
  try {
    editConfig((config) => {
      state.selected = edit(config);
    });
  } catch (error) {
    state.selected = previous;
    throw error;
  }
}

/**
 * Replaces or moves a shape, or removes it if `change` is null. Finds it by name, as an edit or removal can come from a
 * card made before the list last changed. Does nothing if the shape is gone.
 */
function editShape(owner: number, name: string, change: ((shape: ShapeConfig) => { owner: number; shape: ShapeConfig }) | null) {
  const found = allShapes().find((entry) => entry.owner === owner && entry.name === name);
  if (!found) {
    return;
  }

  try {
    const next = change && change({ ...structuredClone(found.shape), name });
    editAndSelect((config) => {
      const newName = changeShape(config, owner, found.index, next);
      return next ? shapeKey(next.owner, newName!) : null;
    });
  } catch (error) {
    buildShapes(); // put back the values still in use
    throw error;
  }
}

/** The number boxes for a shape's size and position, which depend on its type. */
function dimensions(shape: ShapeConfig, update: (change: Partial<ShapeConfig>) => void) {
  const zero = [0, 0, 0];
  const radius = (label: string) => numbers(label, [shape.radius ?? 0], 1000, ([value]) => update({ radius: value }));

  if (shape.type === 'box') {
    const origin = (key: 'xyz' | 'rpy') => (values: number[]) => update({ origin: { ...shape.origin, [key]: values } });
    const fields = [
      numbers('size mm', shape.size!, 1000, (size) => update({ size })),
      numbers('centre mm', shape.origin?.xyz ?? zero, 1000, origin('xyz')),
      numbers('degrees', shape.origin?.rpy ?? zero, DEGREES, origin('rpy')),
    ];
    if (shape.radius) {
      fields.push(radius('padding mm'));
    }
    return fields;
  }

  if (shape.type === 'capsule') {
    const fromField = numbers('from mm', shape.from!, 1000, (values) => update({ from: values }));
    const toField = numbers('to mm', shape.to!, 1000, (values) => update({ to: values }));
    return [fromField, toField, radius('radius mm')];
  }

  return [numbers('centre mm', shape.center ?? zero, 1000, (center) => update({ center })), radius('radius mm')];
}

function nameField(name: string, rename: (newName: string) => void) {
  const input = el('input', { type: 'text', value: name, ariaLabel: 'Name' });
  onEdit(input, () => {
    const newName = input.value.trim();
    if (newName === name) {
      return;
    }
    if (!newName || newName.includes('/')) {
      buildShapes();
      throw new Error('A collision shape needs a name without "/".');
    }
    rename(newName);
  });
  return input;
}

/** The "Moves with" list. Choosing another owner leaves the shape where it is in the world. */
function ownerField(owner: number, name: string) {
  const options = state.planner.bodies().map((label, body) => el('option', { value: String(body), textContent: label }));
  options.push(el('option', { value: String(WORLD), textContent: 'world (obstacle)' }));

  const select = el('select', { ariaLabel: 'Moves with', title: 'Moves with' }, ...options);
  select.value = String(owner);
  select.onchange = guard(() => {
    const newOwner = Number(select.value);
    editShape(owner, name, (shape) => {
      const poses = state.planner.poses(state.current);
      return { owner: newOwner, shape: reframeShape(shape, poses, bodyOf(owner), bodyOf(newOwner)) };
    });
  });
  return select;
}

function shapeCard({ owner, shape, name }: NamedShape) {
  // Pressing Remove right after typing a name applies the name first, and then still runs this card's handler.
  let currentName = name;
  const update = (change: Partial<ShapeConfig>) => editShape(owner, currentName, (latest) => ({ owner, shape: { ...latest, ...change } }));
  const rename = (newName: string) => {
    update({ name: newName });
    currentName = newName;
  };

  const remove = el('button', { className: 'small remove', textContent: 'Remove', ariaLabel: `Remove ${name}` });
  remove.onclick = guard(() => editShape(owner, currentName, null));

  const identity = el('div', { className: 'row' }, nameField(name, rename), ownerField(owner, name));
  const fields = el('div', { className: 'fields' }, identity, ...dimensions(shape, update));
  return card('shape', shapeKey(owner, name), `${ownerName(state.config, owner)}: ${name}`, fields, remove);
}

export function buildShapes() {
  replaceCards($('shapes'), allShapes().map(shapeCard));
}

/** Adds a box, selects it, and leaves its name ready to type over. */
export function addBox(owner: number, baseName: string, size: number[], center: number[]) {
  // To 0.1 mm. Adding 0 turns -0 into 0.
  const round = (values: number[]) => values.map((value) => Math.round(value * 1e4) / 1e4 + 0);
  editAndSelect((config) => {
    const name = uniqueShapeName(config, owner, baseName);
    shapeList(config, owner).push({ name, type: 'box', size: round(size), origin: { xyz: round(center) } });
    return shapeKey(owner, name);
  });

  const added = document.querySelector('.card.selected');
  added?.closest('details')?.setAttribute('open', '');
  added?.scrollIntoView({ block: 'nearest' });
  added?.querySelector('input')?.select();
}

/** Adds a small box on the stage of whatever is selected, or on the base. */
export function blankBox() {
  const selectedShape = allShapes().find((shape) => shapeKey(shape.owner, shape.name) === state.selected);
  const selectedPart = state.parts.find((part) => partKey(part) === state.selected);
  const partBody = selectedPart && findVisual(state.config, selectedPart.file, selectedPart.name)?.body;
  const owner = selectedShape?.owner ?? partBody ?? 0;
  addBox(owner, 'box', [0.1, 0.1, 0.1], [0, 0, 0]);
}
