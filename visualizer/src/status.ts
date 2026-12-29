// Says how planning went: the status line, the peaks table and the message over the 3D view.

import type { Plan } from './core';
import { $, el } from './dom';
import { state } from './state';

/** Says over the 3D view, which is always on screen, that there is no plan and why. */
export function showRefusal(p: Plan, moving: boolean) {
  state.refused = true;
  const title = p.status === 'timeout' ? 'No trajectory found in time' : 'No feasible trajectory';
  const reason = (p.message || p.status).replace(/^ran out of time: /, '');
  const outcome = moving ? 'Finishing the previous move.' : 'The arm has not moved.';
  $('infeasible').replaceChildren(el('strong', { textContent: title }), `${reason}. ${outcome}`);
  $('infeasible').hidden = false;

  $('status').textContent = `${title} (after ${(p.solveTime * 1000).toFixed(0)} ms).`;
  $('status').className = 'bad';
}

/** The goal, start or robot changed, so the last answer no longer applies. */
export function clearRefusal() {
  if (!state.refused) {
    return;
  }
  state.refused = false;
  $('infeasible').hidden = true;
  $('status').className = '';
  if (!state.plan?.ok) {
    $('status').textContent = 'Set a goal, then move to it.';
  }
}

export function showPlan() {
  const ok = state.plan?.ok ?? false;
  const time = $<HTMLInputElement>('time');
  $<HTMLButtonElement>('play').disabled = !ok;
  time.disabled = !ok;
  time.max = String(state.plan?.duration || 1);
  time.value = '0';
  $('time-out').textContent = '0.00 s';
  $('peaks').hidden = !ok;

  if (!state.plan) {
    $('status').textContent = 'Set a goal, then move to it.';
    return;
  }
  if (state.plan.duration === 0) {
    $('status').textContent = 'Already at the goal.';
  } else {
    const solve = (state.plan.solveTime * 1000).toFixed(0);
    let summary = `${state.plan.duration.toFixed(2)} s move, planned in ${solve} ms.`;
    if (state.plan.closestPair && state.plan.minDistance < 0.05) {
      const gap = (state.plan.minDistance * 1000).toFixed(0);
      summary += ` Closest approach ${gap} mm, between ${state.plan.closestPair}.`;
    }
    $('status').textContent = summary;
  }

  // Columns of the peaks table. Leave out columns that are zero for every joint.
  const columns = [
    ['Speed', state.plan.peaks.velocity],
    ['Accel', state.plan.peaks.acceleration],
    ['Volts', state.plan.peaks.voltage],
    ['Stator', state.plan.peaks.statorCurrent],
    ['Supply', state.plan.peaks.supplyCurrent],
  ] as const;
  const used = columns.filter(([, v]) => v.some((x) => x > 0));

  const heading = el('tr', {}, el('th', { textContent: 'Peak, % of limit' }), ...used.map(([n]) => el('th', { textContent: n })));
  const percent = (x: number) => (x > 0 ? String(Math.round(x * 100)) : '–');
  const rows = state.joints.map((j, i) => {
    const cells = used.map(([, v]) => el('td', { textContent: percent(v[i]) }));
    return el('tr', {}, el('th', { textContent: j.name }), ...cells);
  });
  $('peaks').replaceChildren(el('thead', {}, heading), el('tbody', {}, ...rows));
}
