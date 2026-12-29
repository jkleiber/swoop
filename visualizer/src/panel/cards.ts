// Building blocks of the side panel lists.

import { el } from '../dom';
import { state } from '../state';
import { onEdit } from './fields';
import { select } from './selection';

let rebuilding = false;

/** A selectable entry in the side panel. */
export function card(className: string, key: string, label: string, ...children: Node[]) {
  const name = el('button', { className: 'card-name', textContent: label, title: 'Highlight in the 3D view' });
  name.onclick = () => select(state.selected === key ? null : key);

  // The fields of an unselected card are hidden, and replaceCards() cannot give the focus back to a hidden field.
  const box = el('div', { className: `card ${className}` }, name, ...children);
  box.dataset.key = key;
  box.classList.toggle('selected', key === state.selected);

  // Working on an item's settings selects it too.
  const activate = (event: Event) => {
    // A click that rebuilt the list still reaches the card it replaced.
    if (event.target !== name && state.selected !== key && box.isConnected && !rebuilding) {
      select(key);
    }
  };
  box.addEventListener('click', activate);
  box.addEventListener('focusin', (event) => {
    // Pressing a button focuses it too. Selecting now could close a card above and move the button away before the
    // release, which would lose the click. Buttons focused by the mouse do not match :focus-visible.
    if (event.target instanceof Element && event.target.matches(':focus-visible')) {
      activate(event);
    }
  });
  return box;
}

/** Rebuilds a list, keeping the keyboard focus in the same place. */
export function replaceCards(list: HTMLElement, cards: HTMLElement[]) {
  const controls = () => [...list.querySelectorAll<HTMLElement>('input, select, button')];
  const focused = controls().indexOf(document.activeElement as HTMLElement);

  list.replaceChildren(...cards);

  rebuilding = true; // giving the focus back is not the user picking a card
  if (focused >= 0) {
    const control = controls()[focused];
    control?.focus({ preventScroll: true });
    if (control instanceof HTMLInputElement) {
      control.select(); // as Tab does, so that typing replaces the old value
    }
  }
  rebuilding = false;
}

/** A labelled row of number boxes. `scale` converts to the displayed unit. */
export function numbers(label: string, values: number[], scale: number, change: (next: number[]) => void) {
  let latest = values; // with the edits made so far, as a second box can change before the first edit rebuilds the row

  const inputs = values.map((value, axis) => {
    const ariaLabel = values.length > 1 ? `${label} ${'xyz'[axis]}` : label;
    const input = el('input', { type: 'number', step: 'any', ariaLabel });
    const shown = String(+(value * scale).toFixed(4));
    input.value = shown;

    onEdit(input, () => {
      if (input.value === '') {
        input.value = shown;
        throw new Error(`${ariaLabel} needs a number.`);
      }
      const next = [...latest];
      next[axis] = Number(input.value) / scale;
      change(next);
      latest = next;
    });
    return input;
  });
  return el('div', { className: 'numbers' }, label, ...inputs);
}
