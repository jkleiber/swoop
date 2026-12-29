// The "Ignored pairs" section.

import { ownerName } from '../config';
import { $, el, guard } from '../dom';
import { editConfig } from '../robot';
import { state } from '../state';
import { card, replaceCards } from './cards';
import { allShapes, fullName, named, type NamedShape } from './selection';

/** Lists what is never checked: the ignore rules and, if only listed pairs are checked, all others. */
export function buildIgnored() {
  // isChecked(): whether the planner checks a pair, in either order.
  const pairKey = (a: string, b: string) => `pair\n${a}\n${b}`;
  const checked = new Set(state.planner.checkedPairs());
  const isChecked = (a: NamedShape, b: NamedShape) => {
    const nameA = fullName(a);
    const nameB = fullName(b);
    return checked.has(`${nameA} and ${nameB}`) || checked.has(`${nameB} and ${nameA}`);
  };

  // covers(): whether an ignore rule matches a pair, in either order.
  const shapes = allShapes();
  const rules = state.config.collision?.ignore ?? [];
  const covers = ([x, y]: [string, string], a: NamedShape, b: NamedShape) => {
    const asWritten = named(a, x) && named(b, y);
    const reversed = named(a, y) && named(b, x);
    return asWritten || reversed;
  };

  // Shape pairs that no rule mentions, by the two bodies they are on.
  const unlisted = new Map<string, { a: NamedShape; b: NamedShape; skipped: boolean }[]>();
  shapes.forEach((a, i) => {
    for (const b of shapes.slice(i + 1)) {
      if (Math.max(a.owner, 0) === Math.max(b.owner, 0) || rules.some((r) => covers(r, a, b))) {
        continue;
      }
      const key = `${a.owner} ${b.owner}`;
      if (!unlisted.has(key)) {
        unlisted.set(key, []);
      }
      unlisted.get(key)!.push({ a, b, skipped: !isChecked(a, b) });
    }
  });

  // Unlisted pairs that are not checked. List the two bodies once if all their pairs are skipped.
  const skipped = [...unlisted.values()].flatMap((list): [string, string][] => {
    if (list.every((p) => p.skipped)) {
      const { a, b } = list[0];
      return [[ownerName(state.config, a.owner), ownerName(state.config, b.owner)]];
    }
    return list.filter((p) => p.skipped).map((p) => [fullName(p.a), fullName(p.b)]);
  });

  // One card per ignore rule, with a Remove button, then one per unlisted unchecked pair.
  const cards = [
    ...rules.map(([a, b], index) => {
      const restore = el('button', {
        className: 'small remove',
        textContent: 'Remove',
        title: 'Stop ignoring this pair',
        ariaLabel: `Stop ignoring ${a} and ${b}`,
      });
      restore.onclick = guard(() => editConfig((cfg) => cfg.collision!.ignore!.splice(index, 1)));

      // Add a note if a "pairs" rule still checks some of these shapes.
      const box = card('ignored', pairKey(a, b), `${a} and ${b}`, restore);
      const partly = shapes.some((x) => shapes.some((y) => covers([a, b], x, y) && isChecked(x, y)));
      if (partly) {
        box.append(el('p', { className: 'hint', textContent: 'Still checked where a "pairs" rule says so.' }));
      }
      return box;
    }),
    ...skipped.map(([a, b]) =>
      card(
        'ignored',
        pairKey(a, b),
        `${a} and ${b}`,
        el('span'),
        el('p', { className: 'hint', textContent: 'Not listed under "pairs", and "default" is "none".' }),
      ),
    ),
  ];

  replaceCards($('ignored'), cards);
  if (!cards.length) {
    $('ignored').append(el('p', { className: 'muted', textContent: 'None: every pair of shapes on different stages is checked.' }));
  }
}
