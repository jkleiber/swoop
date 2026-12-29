// The "Joint limits" section.

import { $, el } from '../dom';
import { editConfig } from '../robot';
import { state } from '../state';
import { DEGREES } from '../units';
import { replaceCards } from './cards';
import { onEdit } from './fields';

// `perTime` follows the joint's own unit, m or °.
const COLUMNS = [
  { title: 'Min', perTime: '' },
  { title: 'Max', perTime: '' },
  { title: 'Speed', perTime: '/s' },
  { title: 'Accel', perTime: '/s²' },
];

function setLimit(stageName: string, column: number, value: number) {
  editConfig((config) => {
    const limits = config.stages.find((stage) => stage.name === stageName)!.limits!;
    const rounded = Math.round(value * 1e6) / 1e6;
    if (column < 2) {
      limits.position[column] = rounded;
    } else if (column === 2) {
      limits.velocity = rounded;
    } else {
      limits.acceleration = rounded;
    }
  });
}

export function buildLimits() {
  const rows = state.config.stages.flatMap((stage) => {
    const joint = state.joints.find((candidate) => candidate.name === stage.name);
    if (!stage.limits || !joint) {
      return []; // follows another stage
    }

    const linear = joint.type === 'linear';
    const scale = linear ? 1 : DEGREES;
    const unit = linear ? 'm' : '°';

    const { position, velocity, acceleration } = stage.limits;
    const inputs = [...position, velocity, acceleration].map((value, column) => {
      const { title, perTime } = COLUMNS[column];
      const label = `${stage.name} ${title.toLowerCase()}`;
      const input = el('input', { type: 'number', step: 'any', ariaLabel: label, title: `${label}, ${unit}${perTime}` });
      input.value = String(+(value * scale).toFixed(3));

      onEdit(input, () => {
        try {
          if (input.value === '') {
            throw new Error(`${label} needs a number.`);
          }
          setLimit(stage.name, column, Number(input.value) / scale);
        } catch (error) {
          buildLimits(); // put back the values still in use
          throw error;
        }
      });
      return input;
    });
    return [el('div', { className: 'limits' }, el('span', { textContent: `${stage.name}, ${unit}`, title: stage.name }), ...inputs)];
  });

  const titles = COLUMNS.map(({ title }) => el('span', { textContent: title }));
  replaceCards($('limits'), [el('div', { className: 'limits muted' }, ...titles), ...rows]);
}
