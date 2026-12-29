// The "Collisions" section.

import type { Contact } from '../core';
import { $, el, guard } from '../dom';
import { editConfig } from '../robot';

/** Lists the pairs in contact at the current pose, then those only in contact at the goal. */
export function buildContacts(contacts: Contact[], goalContacts: Contact[]) {
  const listed = new Set(contacts.map((contact) => contact.name));
  const onlyAtGoal = goalContacts.filter((contact) => !listed.has(contact.name));
  const rows = [...contacts.map((contact) => contactRow(contact, '')), ...onlyAtGoal.map((contact) => contactRow(contact, 'At the goal: '))];

  $('contact-count').textContent = rows.length ? `(${rows.length})` : ''; // seen when collapsed too
  if (!rows.length) {
    rows.push(el('p', { className: 'muted', textContent: 'Clear at the current pose and the goal.' }));
  }
  $('contacts').replaceChildren(...rows);
}

function contactRow({ name, shapeA, distance }: Contact, where: string): HTMLElement {
  const millimetres = (Math.abs(distance) * 1000).toFixed(0);
  const gap = distance < 0 ? `overlap by ${millimetres} mm` : `${millimetres} mm apart, inside the margin`;

  const ignore = el('button', { className: 'small', textContent: 'Ignore pair', title: 'Never check these two shapes against each other' });
  ignore.onclick = guard(() =>
    editConfig((config) => {
      // "body/shape and body/shape", where a shape's own name may contain " and ".
      const first = `${name.split('/')[0]}/${shapeA}`;
      const second = name.slice(first.length + ' and '.length);
      config.collision ??= {};
      config.collision.ignore ??= [];
      config.collision.ignore.push([first, second]);
    }),
  );
  return el('div', { className: 'contact' }, el('span', { textContent: `${where}${name} ${gap}` }), ignore);
}
