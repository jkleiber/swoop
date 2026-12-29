// The "Collisions" section, and the poses in the 3D view that it describes.

import { $, el, guard } from '../dom';
import { editConfig } from '../robot';
import { state, view } from '../state';

export function refresh() {
  // Find contacts at the current pose, and at the goal if it differs.
  const contacts = state.planner.contacts(state.current);
  const atGoal = state.current.every((x, i) => Math.abs(x - state.goal[i]) < 1e-6);
  const goalContacts = atGoal ? [] : state.planner.contacts(state.goal);
  view.setPose(state.planner.poses(state.current), contacts);
  view.setGoal(atGoal ? null : state.planner.poses(state.goal), state.refused || goalContacts.some((c) => c.distance <= 0));

  // Merge both lists, keeping the first entry for each pair.
  const here = contacts.map((c) => ({ ...c, where: '' }));
  const there = goalContacts.map((c) => ({ ...c, where: 'At the goal: ' }));
  const rows = [...here, ...there].filter((c, i, all) => all.findIndex((o) => o.name === c.name) === i);
  $('contact-count').textContent = rows.length ? `(${rows.length})` : ''; // seen when collapsed too
  if (!rows.length) {
    $('contacts').replaceChildren(el('p', { className: 'muted', textContent: 'Clear at the current pose and the goal.' }));
    return;
  }

  $('contacts').replaceChildren(
    ...rows.map((c) => {
      const millimetres = (Math.abs(c.distance) * 1000).toFixed(0);
      const gap = c.distance < 0 ? `overlap by ${millimetres} mm` : `${millimetres} mm apart, inside the margin`;

      const ignore = el('button', { className: 'small', textContent: 'Ignore pair', title: 'Never check these two shapes against each other' });
      ignore.onclick = guard(() =>
        editConfig((cfg) => {
          // "body/shape and body/shape", where a shape's own name may contain " and ".
          const a = `${c.name.split('/')[0]}/${c.shapeA}`;
          const b = c.name.slice(a.length + ' and '.length);
          cfg.collision ??= {};
          cfg.collision.ignore ??= [];
          cfg.collision.ignore.push([a, b]);
        }),
      );
      return el('div', { className: 'contact' }, el('span', { textContent: `${c.where}${c.name} ${gap}` }), ignore);
    }),
  );
}
