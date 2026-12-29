// What the cards in the side panel stand for, and which one is selected.

import type { CadPart } from '../cad';
import { bodyConfig, bodyCount, ownerName, shapeName, WORLD } from '../config';
import { state, view } from '../state';

export const partKey = (p: CadPart) => `part\n${p.file}\n${p.name}`;
export const shapeKey = (owner: number, name: string) => `shape\n${owner}\n${name}`;

/** Every collision shape in the configuration, obstacles last. */
export function allShapes() {
  const owners = [...Array(bodyCount(state.config)).keys(), WORLD];
  return owners.flatMap((owner) => {
    const shapes = owner === WORLD ? state.config.obstacles : bodyConfig(state.config, owner).collision;
    return (shapes ?? []).map((shape, index) => ({ owner, shape, index, name: shapeName(shape, index) }));
  });
}

export type NamedShape = ReturnType<typeof allShapes>[number];
export const fullName = (s: NamedShape) => `${ownerName(state.config, s.owner)}/${s.name}`;
/** Whether a name in a collision rule, "body" or "body/shape", covers a shape. */
export const named = (s: NamedShape, rule: string) => rule === ownerName(state.config, s.owner) || rule === fullName(s);

export function select(key: string | null) {
  state.selected = key;
  const [kind, a, b] = key?.split('\n') ?? [];

  // Highlight the part, the shape, or both sides of an ignored pair in the 3D view.
  const part = state.parts.find((p) => partKey(p) === key);
  if (part) {
    view.select(part);
  } else {
    const isPair = kind === 'pair';
    const shapes = allShapes().filter((s) => (isPair ? named(s, a) || named(s, b) : shapeKey(s.owner, s.name) === key));
    view.select(shapes.map((s) => ({ body: Math.max(s.owner, 0), name: s.name, obstacle: s.owner === WORLD })));
  }

  for (const card of document.querySelectorAll<HTMLElement>('.card')) {
    const on = card.dataset.key === key;
    card.classList.toggle('selected', on);
    card.querySelector('.card-name')!.setAttribute('aria-pressed', String(on));
  }
}
