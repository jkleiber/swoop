// Building blocks of the side panel lists.

import { el, guard } from '../dom';
import { state } from '../state';
import { select } from './selection';

/** A selectable entry in the side panel. */
export function card(className: string, key: string, label: string, ...children: Node[]) {
  const name = el('button', { className: 'card-name', textContent: label, title: 'Highlight in the 3D view' });
  name.onclick = () => select(state.selected === key ? null : key);

  const box = el('div', { className: `card ${className}` }, name, ...children);
  box.dataset.key = key;
  box.classList.toggle('selected', key === state.selected); // hidden fields cannot take the focus back

  // Working on an item's settings selects it too.
  const activate = (e: Event) => {
    // A click that rebuilt the list still reaches the card it replaced.
    if (e.target !== name && state.selected !== key && box.isConnected && !rebuilding) {
      select(key);
    }
  };
  box.addEventListener('click', activate);
  box.addEventListener('focusin', activate);
  return box;
}

let rebuilding = false;

/** Rebuilds a list, keeping the keyboard focus in the same place. */
export function replaceCards(list: HTMLElement, cards: HTMLElement[]) {
  const controls = () => [...list.querySelectorAll<HTMLElement>('input, select, button')];
  const focused = controls().indexOf(document.activeElement as HTMLElement);

  list.replaceChildren(...cards);

  rebuilding = true; // giving the focus back is not the user picking a card
  if (focused >= 0) {
    controls()[focused]?.focus({ preventScroll: true });
  }
  rebuilding = false;
}

/** A labelled row of number boxes. `scale` converts to the displayed unit. */
export function numbers(label: string, values: number[], scale: number, change: (next: number[]) => void) {
  return el(
    'div',
    { className: 'numbers' },
    label,
    ...values.map((value, axis) => {
      const input = el('input', { type: 'number', step: 'any', ariaLabel: values.length > 1 ? `${label} ${'xyz'[axis]}` : label });
      input.value = String(+(value * scale).toFixed(4));
      input.onchange = () =>
        // Once Tab has moved the focus on, so that rebuilding the list keeps it.
        setTimeout(
          guard(() => {
            if (input.value !== '') {
              change(values.map((v, i) => (i === axis ? Number(input.value) / scale : v)));
            }
          }),
        );
      return input;
    }),
  );
}
