// The "Collision shapes" section.

import { changeShape, findVisual, ownerName, type ShapeConfig, shapeList, uniqueShapeName, WORLD } from '../config';
import { $, el, guard } from '../dom';
import { editConfig } from '../robot';
import { reframeShape } from '../scene';
import { state } from '../state';
import { DEGREES } from '../units';
import { card, numbers, replaceCards } from './cards';
import { allShapes, partKey, shapeKey } from './selection';

/** The number boxes for a shape's size and position, which depend on its type. */
function dimensions(shape: ShapeConfig, update: (change: Partial<ShapeConfig>) => void) {
  const zero = [0, 0, 0];
  const radius = (label: string) => numbers(label, [shape.radius ?? 0], 1000, ([v]) => update({ radius: v }));

  if (shape.type === 'box') {
    const origin = (key: 'xyz' | 'rpy') => (v: number[]) => update({ origin: { ...shape.origin, [key]: v } });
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
    return [numbers('from mm', shape.from!, 1000, (from) => update({ from })), numbers('to mm', shape.to!, 1000, (to) => update({ to })), radius('radius mm')];
  }

  return [numbers('centre mm', shape.center ?? zero, 1000, (center) => update({ center })), radius('radius mm')];
}

export function buildShapes() {
  const owners = state.planner.bodies().map((name, i): [number, string] => [i, name]);
  owners.push([WORLD, 'world (obstacle)']);

  replaceCards(
    $('shapes'),
    allShapes().map(({ owner, shape, index, name }) => {
      // edit() replaces, moves or removes the shape. If the planner refuses it, restore the card.
      const edit = (next: { owner: number; shape: ShapeConfig } | null) => {
        const previous = state.selected;
        try {
          editConfig((cfg) => {
            const renamed = changeShape(cfg, owner, index, next && structuredClone(next));
            state.selected = next ? shapeKey(next.owner, renamed!) : null;
          });
        } catch (e) {
          state.selected = previous;
          buildShapes(); // put back the values still in use
          throw e;
        }
      };
      const update = (change: Partial<ShapeConfig>) => edit({ owner, shape: { ...shape, name, ...change } });

      const rename = el('input', { type: 'text', value: name, ariaLabel: 'Name' });
      rename.onchange = () =>
        setTimeout(
          guard(() => {
            const next = rename.value.trim();
            if (next === name) {
              return;
            }
            if (!next || next.includes('/')) {
              buildShapes();
              throw new Error('A collision shape needs a name without "/".');
            }
            update({ name: next });
          }),
        );

      // "Moves with" list. Changing it keeps the shape's position in the world.
      const body = el(
        'select',
        { ariaLabel: 'Moves with', title: 'Moves with' },
        ...owners.map(([o, text]) => el('option', { value: String(o), textContent: text })),
      );
      body.value = String(owner);
      body.onchange = guard(() => {
        const to = Number(body.value);

        // Obstacles are fixed like the base, which is body 0.
        const moved = reframeShape({ ...shape, name }, state.planner.poses(state.current), Math.max(owner, 0), Math.max(to, 0));
        edit({ owner: to, shape: moved });
      });

      const remove = el('button', { className: 'small remove', textContent: 'Remove', ariaLabel: `Remove ${name}` });
      remove.onclick = guard(() => edit(null));

      return card(
        'shape',
        shapeKey(owner, name),
        `${ownerName(state.config, owner)}: ${name}`,
        el('div', { className: 'fields' }, el('div', { className: 'row' }, rename, body), ...dimensions(shape, update)),
        remove,
      );
    }),
  );
}

/** Adds a box, selects it, and leaves its name ready to type over. */
export function addBox(owner: number, base: string, size: number[], xyz: number[]) {
  // Add the box, with sizes rounded to 0.1 mm, and select it.
  const round = (v: number[]) => v.map((x) => Math.round(x * 1e4) / 1e4 + 0);
  editConfig((cfg) => {
    const name = uniqueShapeName(cfg, owner, base);
    shapeList(cfg, owner).push({ name, type: 'box', size: round(size), origin: { xyz: round(xyz) } });
    state.selected = shapeKey(owner, name);
  });

  // Open its section, scroll to its card and select the name text.
  const added = document.querySelector('.card.selected');
  added?.closest('details')?.setAttribute('open', '');
  added?.scrollIntoView({ block: 'nearest' });
  document.querySelector<HTMLInputElement>('.card.selected input')?.select();
}

/** On the stage of whatever is selected, or the base. */
export function blankBox() {
  const shape = allShapes().find((s) => shapeKey(s.owner, s.name) === state.selected);
  const part = state.parts.find((p) => partKey(p) === state.selected);
  const partBody = part && findVisual(state.config, part.file, part.name)?.body;
  const owner = shape?.owner ?? partBody ?? 0;
  addBox(owner, 'box', [0.1, 0.1, 0.1], [0, 0, 0]);
}
