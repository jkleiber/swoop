// Says how planning went: the status line, the peaks table and the message over the 3D view.

import type { Plan } from './core';
import { $, el } from './dom';
import { state } from './state';

const NO_PLAN = 'Set a goal, then move to it.'; // also in index.html

const milliseconds = (seconds: number) => `${(seconds * 1000).toFixed(0)} ms`;

/** Says over the 3D view, which is always on screen, that there is no plan and why. */
export function showRefusal(plan: Plan, moving: boolean) {
  state.refused = true;
  const title = plan.status === 'timeout' ? 'No trajectory found in time' : 'No feasible trajectory';
  const reason = (plan.message || plan.status).replace(/^ran out of time: /, '');
  const outcome = moving ? 'Finishing the previous move.' : 'The arm has not moved.';
  $('infeasible').replaceChildren(el('strong', { textContent: title }), `${reason}. ${outcome}`);
  $('infeasible').hidden = false;

  $('status').textContent = `${title} (after ${milliseconds(plan.solveTime)}).`;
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
    $('status').textContent = NO_PLAN;
  }
}

export function showPlan() {
  const { plan } = state;
  const canPlay = plan?.ok ?? false;
  const time = $<HTMLInputElement>('time');
  $<HTMLButtonElement>('play').disabled = !canPlay;
  time.disabled = !canPlay;
  time.max = String(plan?.duration || 1);
  time.value = '0';
  $('time-out').textContent = '0.00 s';
  $('peaks').hidden = !canPlay;

  if (!plan) {
    $('status').textContent = NO_PLAN;
    return;
  }
  $('status').textContent = summarize(plan);
  showPeaks(plan);
}

function summarize(plan: Plan) {
  if (plan.duration === 0) {
    return 'Already at the goal.';
  }
  const summary = `${plan.duration.toFixed(2)} s move, planned in ${milliseconds(plan.solveTime)}.`;

  // Beyond 50 mm the closest approach is of no interest.
  if (!plan.closestPair || plan.minDistance >= 0.05) {
    return summary;
  }
  const gap = (plan.minDistance * 1000).toFixed(0);
  return `${summary} Closest approach ${gap} mm, between ${plan.closestPair}.`;
}

function showPeaks({ peaks }: Plan) {
  const columns = [
    { title: 'Speed', ratios: peaks.velocity },
    { title: 'Accel', ratios: peaks.acceleration },
    { title: 'Volts', ratios: peaks.voltage },
    { title: 'Stator', ratios: peaks.statorCurrent },
    { title: 'Supply', ratios: peaks.supplyCurrent },
  ];

  // Without a motor model the electrical columns are all zero.
  const used = columns.filter(({ ratios }) => ratios.some((ratio) => ratio > 0));

  const titles = used.map(({ title }) => el('th', { textContent: title }));
  const heading = el('tr', {}, el('th', { textContent: 'Peak, % of limit' }), ...titles);

  const percent = (ratio: number) => (ratio > 0 ? String(Math.round(ratio * 100)) : '–');
  const rows = state.joints.map((joint, i) => {
    const cells = used.map(({ ratios }) => el('td', { textContent: percent(ratios[i]) }));
    return el('tr', {}, el('th', { textContent: joint.name }), ...cells);
  });
  $('peaks').replaceChildren(el('thead', {}, heading), el('tbody', {}, ...rows));
}
