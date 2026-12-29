// What the cards in the side panel stand for, and which one is selected.

import type { CadPart } from '../cad';
import { bodyConfig, bodyCount, bodyOf, ownerName, shapeName, WORLD } from '../config';
import { state, view } from '../state';

export const partKey = (part: CadPart) => `part\n${part.file}\n${part.name}`;
export const shapeKey = (owner: number, name: string) => `shape\n${owner}\n${name}`;
export const pairKey = (nameA: string, nameB: string) => `pair\n${nameA}\n${nameB}`;

/** Every collision shape in the configuration, obstacles last. `index` is its place in its owner's list. */
export function allShapes() {
  const owners = [...Array(bodyCount(state.config)).keys(), WORLD];
  return owners.flatMap((owner) => {
    const shapes = owner === WORLD ? state.config.obstacles : bodyConfig(state.config, owner).collision;
    return (shapes ?? []).map((shape, index) => ({ owner, shape, index, name: shapeName(shape, index) }));
  });
}

export type NamedShape = ReturnType<typeof allShapes>[number];

export const fullName = (shape: NamedShape) => `${ownerName(state.config, shape.owner)}/${shape.name}`;

/** Whether a name in a collision rule, "body" or "body/shape", covers a shape. */
export const ruleCovers = (shape: NamedShape, rule: string) => rule === ownerName(state.config, shape.owner) || rule === fullName(shape);

/** The shapes that a card stands for: one, or for an ignored pair everything on both sides. */
function shapesOfCard(key: string | null) {
  const [kind, nameA, nameB] = key?.split('\n') ?? [];
  if (kind === 'pair') {
    return allShapes().filter((shape) => ruleCovers(shape, nameA) || ruleCovers(shape, nameB));
  }
  return allShapes().filter((shape) => shapeKey(shape.owner, shape.name) === key);
}

export function select(key: string | null) {
  state.selected = key;

  const selectedPart = state.parts.find((part) => partKey(part) === key);
  if (selectedPart) {
    view.select(selectedPart);
  } else {
    const shapes = shapesOfCard(key);
    view.select(shapes.map(({ owner, name }) => ({ body: bodyOf(owner), name, obstacle: owner === WORLD })));
  }

  for (const card of document.querySelectorAll<HTMLElement>('.card')) {
    const isSelected = card.dataset.key === key;
    card.classList.toggle('selected', isSelected);
    card.querySelector('.card-name')!.setAttribute('aria-pressed', String(isSelected));
  }
}
