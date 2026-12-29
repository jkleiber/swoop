// The "CAD parts" section, and fitting collision boxes to parts.

import { type CadPart, defaultUnit, defaultUp, hasFixedUnit, UNITS } from '../cad';
import { bodyConfig, findVisual, type Visual } from '../config';
import { $, el, guard } from '../dom';
import { editConfig } from '../robot';
import { state, view } from '../state';
import { DEGREES } from '../units';
import { card, numbers, replaceCards } from './cards';
import { partKey } from './selection';
import { addBox } from './shapes';

/** Edits the placement of one part, giving it its own entry in the config. */
function setVisual(part: CadPart, body: number | null, change: Partial<Visual> = {}) {
  editConfig((cfg) => {
    const siblings = state.parts.filter((p) => p.file === part.file);
    const existing = findVisual(cfg, part.file, part.name);

    // Split an entry covering the whole file so its other parts stay put.
    if (existing && existing.visual.part === undefined && siblings.length > 1) {
      const list = bodyConfig(cfg, existing.body).visual!;
      const perPart = siblings.map((s) => ({ ...structuredClone(existing.visual), part: s.name }));
      list.splice(list.indexOf(existing.visual), 1, ...perPart);
    }

    const found = findVisual(cfg, part.file, part.name);
    if (found) {
      const list = bodyConfig(cfg, found.body).visual!;
      list.splice(list.indexOf(found.visual), 1);
    }
    if (body === null) {
      return;
    }

    // Add it to the new stage with its old settings. New parts of a multi-part file default to
    // frame "base": modelled in place on the robot.
    let base: Visual = { mesh: part.file };
    if (found) {
      base = found.visual;
    } else if (siblings.length > 1) {
      base = { mesh: part.file, part: part.name, frame: 'base' };
    }
    const target = bodyConfig(cfg, body);
    target.visual ??= [];
    target.visual.push({ ...base, ...change });
  });
}

export function buildParts() {
  // List CAD files named in the configuration that are not loaded.
  const bodies = state.planner.bodies();
  const missing = new Set<string>();
  for (let b = 0; b < bodies.length; b++) {
    for (const v of bodyConfig(state.config, b).visual ?? []) {
      if (!state.parts.some((p) => p.file === v.mesh)) {
        missing.add(v.mesh);
      }
    }
  }
  $('cad-hint').textContent = missing.size
    ? `This robot expects ${[...missing].join(', ')}. Drop the files anywhere on the page.`
    : 'Drop STEP, STL, OBJ or glTF files anywhere on the page.';

  replaceCards(
    $('parts'),
    state.parts.map((part) => {
      const match = findVisual(state.config, part.file, part.name);
      const visual = match?.visual;

      const pick = (label: string, options: [string, string][], value: string, change: (v: string) => void) => {
        const s = el('select', { ariaLabel: label, title: label }, ...options.map(([v, text]) => el('option', { value: v, textContent: text })));
        s.value = value;
        s.onchange = guard(() => change(s.value));
        return s;
      };

      const row = el(
        'div',
        { className: 'row' },
        pick('Moves with', [['', 'Not placed'], ...bodies.map((b, i): [string, string] => [String(i), b])], match ? String(match.body) : '', (v) =>
          setVisual(part, v === '' ? null : Number(v)),
        ),
      );
      const box = card('part', partKey(part), part.name ? `${part.file}: ${part.name}` : part.file, row);
      if (!match) {
        box.append(el('p', { className: 'hint', textContent: 'Not in the 3D view until you choose what it moves with.' }));
      }
      if (!match || !visual) {
        return box;
      }

      const update = (change: Partial<Visual>) => setVisual(part, match.body, change);

      row.append(
        pick(
          'Modelled relative to',
          [
            ['link', 'from its joint'],
            ['base', 'in robot position'],
          ],
          visual.frame ?? 'link',
          (v) => update({ frame: v as Visual['frame'] }),
        ),
        pick(
          'Up axis',
          [
            ['z', 'Z up'],
            ['y', 'Y up'],
          ],
          visual.up ?? defaultUp(part.file),
          (v) => update({ up: v as Visual['up'] }),
        ),
      );
      if (!hasFixedUnit(part.file)) {
        row.append(
          pick(
            'Units',
            Object.keys(UNITS).map((u) => [u, u]),
            visual.units ?? defaultUnit(part.file),
            (v) => update({ units: v as Visual['units'] }),
          ),
        );
      }

      const fit = el('button', { className: 'small', textContent: 'Add collision box', title: 'Adds one box around this whole part to the collision shapes' });
      fit.onclick = guard(() => addCollisionBox(part, match.body));
      row.append(fit);

      const origin = (key: 'xyz' | 'rpy') => (v: number[]) => update({ origin: { ...visual.origin, [key]: v } });
      const zero = [0, 0, 0];
      box.append(numbers('mm', visual.origin?.xyz ?? zero, 1000, origin('xyz')), numbers('degrees', visual.origin?.rpy ?? zero, DEGREES, origin('rpy')));
      return box;
    }),
  );
}

function addCollisionBox(part: CadPart, body: number, bounds = view.partBounds(part)) {
  if (!bounds) {
    return;
  }

  const pair = [0, 1, 2].map((i) => [bounds.min.getComponent(i), bounds.max.getComponent(i)]);
  const name = (part.name || part.file.replace(/\.[^.]+$/, '')).replaceAll('/', '_');
  addBox(
    body,
    name,
    pair.map(([a, b]) => b - a),
    pair.map(([a, b]) => (a + b) / 2),
  );
}

function showPicking(on: boolean) {
  $('fit-piece').setAttribute('aria-pressed', String(on));
  $('fit-hint').hidden = !on;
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
