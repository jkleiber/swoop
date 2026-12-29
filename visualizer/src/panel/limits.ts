// The "Joint limits" section.

import { $, el, guard } from '../dom';
import { editConfig } from '../robot';
import { state } from '../state';
import { DEGREES } from '../units';
import { replaceCards } from './cards';

export function buildLimits() {
  const columns = ['Min', 'Max', 'Speed', 'Accel'];
  const rows = state.config.stages.flatMap((stage) => {
    const joint = state.joints.find((j) => j.name === stage.name);
    if (!stage.limits || !joint) {
      return []; // follows another stage
    }

    const linear = joint.type === 'linear';
    const scale = linear ? 1 : DEGREES;
    const unit = linear ? 'm' : '°';

    const { position, velocity, acceleration } = stage.limits;
    const inputs = [...position, velocity, acceleration].map((value, column) => {
      const label = `${stage.name} ${columns[column].toLowerCase()}`;
      const input = el('input', { type: 'number', step: 'any', ariaLabel: label, title: `${label}, ${unit}${['', '', '/s', '/s²'][column]}` });
      input.value = String(+(value * scale).toFixed(3));

      input.onchange = () =>
        setTimeout(
          guard(() => {
            try {
              if (input.value === '') {
                throw new Error(`${label} needs a number.`);
              }
              editConfig((cfg) => {
                const limits = cfg.stages.find((s) => s.name === stage.name)!.limits!;
                const next = Math.round((Number(input.value) / scale) * 1e6) / 1e6;
                if (column < 2) {
                  limits.position[column] = next;
                } else {
                  limits[column === 2 ? 'velocity' : 'acceleration'] = next;
                }
              });
            } catch (e) {
              buildLimits(); // put back the values still in use
              throw e;
            }
          }),
        );
      return input;
    });
    return [el('div', { className: 'limits' }, el('span', { textContent: `${stage.name}, ${unit}`, title: stage.name }), ...inputs)];
  });

  replaceCards($('limits'), [el('div', { className: 'limits muted' }, ...columns.map((c) => el('span', { textContent: c }))), ...rows]);
}
