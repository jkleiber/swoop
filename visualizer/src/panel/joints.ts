// The goal and start velocity of each joint.

import { $, clearError, el, guard } from '../dom';
import { state } from '../state';
import { clearRefusal } from '../status';
import { clamp, DEGREES, format } from '../units';
import { refresh } from './contacts';

export function buildJoints() {
  $('joints').replaceChildren(
    ...state.joints.map((j, i) => {
      const linear = j.type === 'linear';
      const scale = linear ? 1 : DEGREES;
      const shown = (x: number) => String(+(x * scale).toFixed(3));

      // show() writes the goal to both controls.
      const box = el('input', { type: 'number', step: 'any', ariaLabel: `${j.name} goal` });
      const input = el('input', { type: 'range', min: String(j.lower), max: String(j.upper), step: 'any', ariaLabel: `${j.name} goal slider` });
      const show = () => {
        box.value = shown(state.goal[i]);
        input.value = String(state.goal[i]);
      };

      // set() stores the goal and hides the previous plan's failure message.
      const set = (x: number) => {
        state.goal[i] = clamp(x, j);
        clearRefusal();
        refresh();
      };

      input.oninput = () => {
        set(Number(input.value));
        box.value = shown(state.goal[i]);
      };

      // Number typed: refuse it if out of range, else update the goal and the slider.
      box.onfocus = () => box.select();
      box.onchange = guard(() => {
        const x = Number(box.value) / scale;

        // Allow for the rounding in the limits as they are shown.
        if (box.value === '' || Math.abs(x - clamp(x, j)) * scale > 0.01) {
          show();
          throw new Error(`${j.name} goes from ${format(j.lower, j)} to ${format(j.upper, j)}. Its range is under Joint limits.`);
        }
        clearError();
        set(x);
        input.value = String(state.goal[i]);
      });
      show();

      return el(
        'div',
        { className: 'slider' },
        el('span', { textContent: j.name, title: j.name }),
        input,
        el('span', { className: 'value' }, box, el('span', { textContent: linear ? 'm' : '°' })),
      );
    }),
  );

  $('velocities').replaceChildren(
    ...state.joints.map((j, i) => {
      const input = el('input', { type: 'range', min: String(-j.maxVelocity), max: String(j.maxVelocity), step: 'any' });
      input.oninput = () => {
        state.playing = null;
        state.velocity[i] = Number(input.value);
        clearRefusal();
        state.acceleration = undefined; // no longer the state of any motion
        showVelocity();
      };
      return el('label', { className: 'slider' }, el('span', { textContent: j.name, title: j.name }), input, el('output'));
    }),
  );
  showVelocity();
}

export function showVelocity() {
  for (const [i, input] of $('velocities').querySelectorAll('input').entries()) {
    input.value = String(state.velocity[i]);
  }
  for (const [i, output] of $('velocities').querySelectorAll('output').entries()) {
    output.textContent = `${format(state.velocity[i], state.joints[i])}/s`;
  }
}
