// Planning a move and playing it back.

import { $ } from './dom';
import { refresh } from './panel/contacts';
import { buildJoints, showVelocity } from './panel/joints';
import { state } from './state';
import { clearRefusal, showPlan, showRefusal } from './status';

export function makePlan() {
  clearRefusal();

  const speed = Number($<HTMLInputElement>('speed').value);
  const request = { start: state.current, startVelocity: state.velocity, startAcceleration: state.acceleration, goal: state.goal, velocityScale: speed };
  const next = state.planner.plan(request, 1 / 240);

  // Failed: show why. A motion already playing continues.
  if (!next.ok) {
    const moving = state.playing !== null; // a motion in progress carries on rather than freeze mid-air
    if (!moving) {
      state.plan = null;
      showPlan();
    }
    showRefusal(next, moving);
    refresh();
    return;
  }

  state.plan = next;
  state.playing = performance.now();
  showPlan();
}

export function showTime(t: number) {
  if (!state.plan?.ok) {
    return;
  }

  // Samples i and k are the ones before and after time t.
  const n = state.joints.length;
  const last = state.plan.positions.length / n - 1;
  const x = Math.min(t / state.plan.period, last);
  const i = Math.min(Math.floor(x), Math.max(last - 1, 0));
  const k = Math.min(i + 1, last);

  const at = (samples: Float64Array) =>
    state.joints.map((_, j) => {
      const from = samples[i * n + j];
      const to = samples[k * n + j];
      return from + (x - i) * (to - from);
    });

  // Set the joint state. At the end the arm is at rest.
  const done = t >= state.plan.duration; // holding still, whatever the braking was
  state.current = at(state.plan.positions);
  state.velocity = done ? state.joints.map(() => 0) : at(state.plan.velocities);
  state.acceleration = done ? state.joints.map(() => 0) : at(state.plan.accelerations);

  showVelocity();
  $<HTMLInputElement>('time').value = String(t);
  $('time-out').textContent = `${t.toFixed(2)} s`;
  refresh();
}

export function animate(now: number) {
  requestAnimationFrame(animate);
  if (state.playing === null || !state.plan?.ok) {
    return;
  }

  // Show the state at the elapsed time. Stop at the end of the plan.
  const t = Math.min((now - state.playing) / 1000, state.plan.duration);
  showTime(Math.max(t, 0));
  if (t >= state.plan.duration) {
    state.playing = null;
  }
}

export function randomGoal() {
  // Draw random poses until one is collision-free, at most 1000 times.
  for (let i = 0; i < 1000; i++) {
    state.goal = state.joints.map((j) => j.lower + Math.random() * (j.upper - j.lower));
    if (!state.planner.contacts(state.goal).length) {
      break;
    }
  }
  clearRefusal();
  buildJoints();
  refresh();
}
