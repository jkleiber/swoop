// Decides when a value typed in the side panel is applied.
//
// Applying a value rebuilds the lists. Doing that at once would lose the focus that Tab is moving, so the edit waits for
// Tab to finish. It would also replace a button, box or slider that is being pressed, and lose the click or the drag, so
// the edit then waits for the release. If a button was pressed, the edit is applied just before the button acts.

import { guard } from '../dom';

let pendingEdit: (() => void) | null = null;
let isPressingControl = false;

function applyPending() {
  const edit = pendingEdit;
  pendingEdit = null;
  edit?.();
}

/** Applies the edit in a moment, unless a control is being pressed by then. A busy browser can run timers late. */
function applySoon() {
  setTimeout(() => {
    if (!isPressingControl) {
      applyPending();
    }
  });
}

/** Runs `apply` after the value of a text or number box changes. */
export function onEdit(input: HTMLInputElement, apply: () => void) {
  input.onchange = () => {
    applyPending();
    pendingEdit = () => void guard(apply)();
    applySoon();
  };
}

// Capturing listeners on the window run before those of any button.
addEventListener('click', applyPending, true);
addEventListener(
  'pointerdown',
  (event) => {
    isPressingControl = event.target instanceof Element && event.target.closest('button, input') !== null;
  },
  true,
);

// A press can also end without a click: released elsewhere, turned into a scroll, or interrupted by another window.
for (const type of ['pointerup', 'pointercancel', 'blur']) {
  addEventListener(type, () => {
    isPressingControl = false;
    applySoon();
  });
}
