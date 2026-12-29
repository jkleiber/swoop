// The goal and start velocity of each joint.

import type { Joint } from '../core';
import { $, clearError, el, guard } from '../dom';
import { showPose } from '../pose';
import { state } from '../state';
import { clearRefusal } from '../status';
import { clamp, DEGREES, format } from '../units';
import { replaceCards } from './cards';

export function buildJoints() {
  replaceCards($('joints'), state.joints.map(goalRow));
  $('velocities').replaceChildren(...state.joints.map(velocityRow));
  showVelocity();
}

/** A slider and a number box for the same goal. */
function goalRow(joint: Joint, index: number) {
  const linear = joint.type === 'linear';
  const scale = linear ? 1 : DEGREES;
  const numberBox = el('input', { type: 'number', step: 'any', ariaLabel: `${joint.name} goal` });
  const slider = el('input', { type: 'range', min: String(joint.lower), max: String(joint.upper), step: 'any', ariaLabel: `${joint.name} goal slider` });

  const showNumber = () => {
    numberBox.value = String(+(state.goal[index] * scale).toFixed(3));
  };
  const showSlider = () => {
    slider.value = String(state.goal[index]);
  };
  const setGoal = (value: number) => {
    state.goal[index] = clamp(value, joint);
    clearRefusal();
    showPose();
  };

  // Each control updates only the other one, as rounding would move the one in use.
  slider.oninput = () => {
    setGoal(Number(slider.value));
    showNumber();
  };

  numberBox.onfocus = () => numberBox.select();
  numberBox.onchange = guard(() => {
    const value = Number(numberBox.value) / scale;

    // The limits are shown rounded, so typing one as shown can be out of range by up to 0.01 of the unit.
    const excess = Math.abs(value - clamp(value, joint)) * scale;
    if (numberBox.value === '' || excess > 0.01) {
      showNumber();
      showSlider();
      throw new Error(`${joint.name} goes from ${format(joint.lower, joint)} to ${format(joint.upper, joint)}. Its range is under Joint limits.`);
    }
    clearError();
    setGoal(value);
    showSlider();
  });

  showNumber();
  showSlider();
  return el(
    'div',
    { className: 'slider' },
    el('span', { textContent: joint.name, title: joint.name }),
    slider,
    el('span', { className: 'value' }, numberBox, el('span', { textContent: linear ? 'm' : '°' })),
  );
}

function velocityRow(joint: Joint, index: number) {
  const slider = el('input', { type: 'range', min: String(-joint.maxVelocity), max: String(joint.maxVelocity), step: 'any' });
  slider.oninput = () => {
    state.playing = null;
    state.velocity[index] = Number(slider.value);
    state.acceleration = undefined; // no longer the state of any motion
    clearRefusal();
    showVelocity();
  };
  return el('label', { className: 'slider' }, el('span', { textContent: joint.name, title: joint.name }), slider, el('output'));
}

export function showVelocity() {
  for (const [i, slider] of $('velocities').querySelectorAll('input').entries()) {
    slider.value = String(state.velocity[i]);
  }
  for (const [i, output] of $('velocities').querySelectorAll('output').entries()) {
    output.textContent = `${format(state.velocity[i], state.joints[i])}/s`;
  }
}
