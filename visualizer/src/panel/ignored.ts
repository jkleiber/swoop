// The "Ignored pairs" section.

import { bodyOf, ownerName } from '../config';
import { $, el, guard } from '../dom';
import { editConfig } from '../robot';
import { state } from '../state';
import { card, replaceCards } from './cards';
import { allShapes, fullName, type NamedShape, pairKey, ruleCovers } from './selection';

type Rule = [string, string];
type ShapePair = [NamedShape, NamedShape];

/** Whether an ignore rule covers a pair, in either order. */
function coversPair([ruleA, ruleB]: Rule, [shapeA, shapeB]: ShapePair) {
  const asWritten = ruleCovers(shapeA, ruleA) && ruleCovers(shapeB, ruleB);
  const reversed = ruleCovers(shapeA, ruleB) && ruleCovers(shapeB, ruleA);
  return asWritten || reversed;
}

/** Every pair of shapes on different bodies. Obstacles and the base are both fixed, so they count as one body. */
function pairsOf(shapes: NamedShape[]) {
  const pairs = shapes.flatMap((shapeA, i) => shapes.slice(i + 1).map((shapeB): ShapePair => [shapeA, shapeB]));
  return pairs.filter(([shapeA, shapeB]) => bodyOf(shapeA.owner) !== bodyOf(shapeB.owner));
}

/** Pairs that no ignore rule mentions and that are still not checked, as if they were rules. */
function unlistedPairs(pairs: ShapePair[], rules: Rule[], isChecked: (pair: ShapePair) => boolean): Rule[] {
  const unlisted = pairs.filter((pair) => !rules.some((rule) => coversPair(rule, pair)));
  const byOwners = new Map<string, ShapePair[]>();
  for (const pair of unlisted) {
    const owners = `${pair[0].owner} ${pair[1].owner}`;
    byOwners.set(owners, [...(byOwners.get(owners) ?? []), pair]);
  }

  return [...byOwners.values()].flatMap((group): Rule[] => {
    // Name only the two bodies if nothing on them is checked against each other.
    const skipped = group.filter((pair) => !isChecked(pair));
    if (skipped.length === group.length) {
      const [shapeA, shapeB] = group[0];
      return [[ownerName(state.config, shapeA.owner), ownerName(state.config, shapeB.owner)]];
    }
    return skipped.map(([shapeA, shapeB]) => [fullName(shapeA), fullName(shapeB)]);
  });
}

/** Lists what is never checked: the ignore rules and, if only listed pairs are checked, all others. */
export function buildIgnored() {
  // The planner names a pair in one order only, which need not be the order here.
  const checked = new Set(state.planner.checkedPairs());
  const isChecked = ([shapeA, shapeB]: ShapePair) => {
    const nameA = fullName(shapeA);
    const nameB = fullName(shapeB);
    return checked.has(`${nameA} and ${nameB}`) || checked.has(`${nameB} and ${nameA}`);
  };

  const pairs = pairsOf(allShapes());
  const rules = state.config.collision?.ignore ?? [];

  const ruleCards = rules.map((rule, index) => {
    const [nameA, nameB] = rule;
    const restore = el('button', {
      className: 'small remove',
      textContent: 'Remove',
      title: 'Stop ignoring this pair',
      ariaLabel: `Stop ignoring ${nameA} and ${nameB}`,
    });
    restore.onclick = guard(() => editConfig((config) => config.collision!.ignore!.splice(index, 1)));

    const box = card('ignored', pairKey(nameA, nameB), `${nameA} and ${nameB}`, restore);
    if (pairs.some((pair) => coversPair(rule, pair) && isChecked(pair))) {
      box.append(el('p', { className: 'hint', textContent: 'Still checked where a "pairs" rule says so.' }));
    }
    return box;
  });

  const unlistedCards = unlistedPairs(pairs, rules, isChecked).map(([nameA, nameB]) => {
    const hint = el('p', { className: 'hint', textContent: 'Not listed under "pairs", and "default" is "none".' });
    return card('ignored', pairKey(nameA, nameB), `${nameA} and ${nameB}`, el('span'), hint);
  });

  const cards = [...ruleCards, ...unlistedCards];
  replaceCards($('ignored'), cards);
  if (!cards.length) {
    $('ignored').append(el('p', { className: 'muted', textContent: 'None: every pair of shapes on different stages is checked.' }));
  }
}
