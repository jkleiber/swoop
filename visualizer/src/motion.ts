// Planning a move and playing it back.

import { $ } from './dom';
import { buildJoints, showVelocity } from './panel/joints';
import { showPose } from './pose';
import { state } from './state';
import { clearRefusal, showPlan, showRefusal } from './status';

const SAMPLE_PERIOD = 1 / 240; // seconds

export function makePlan() {
  clearRefusal();

  const request = {
    start: state.current,
    startVelocity: state.velocity,
    startAcceleration: state.acceleration,
    goal: state.goal,
    velocityScale: Number($<HTMLInputElement>('speed').value),
  };
  const next = state.planner.plan(request, SAMPLE_PERIOD);

  // A motion already playing carries on after a failure, rather than freeze mid-air.
  if (!next.ok) {
    const moving = state.playing !== null;
    if (!moving) {
      state.plan = null;
      showPlan();
    }
    showRefusal(next, moving);
    showPose();
    return;
  }

  state.plan = next;
  replay();
  showPlan();
}

export function replay() {
  state.playing = performance.now();
}

export function stopMotion() {
  state.halt();
  clearRefusal();
  showVelocity();
}

/** Moves the arm to where it is `time` seconds into the plan. Playback stops at the end. */
export function showTime(time: number) {
  if (!state.plan?.ok) {
    return;
  }
  const { positions, velocities, accelerations, period, duration } = state.plan;

  // Find the samples on either side of `time`, and how far it is from one to the other.
  const jointCount = state.joints.length;
  const last = positions.length / jointCount - 1;
  const sample = Math.min(time / period, last);
  const before = Math.min(Math.floor(sample), Math.max(last - 1, 0));
  const after = Math.min(before + 1, last);
  const fraction = sample - before;

  const interpolate = (samples: Float64Array) =>
    state.joints.map((_, joint) => {
      const valueBefore = samples[before * jointCount + joint];
      const valueAfter = samples[after * jointCount + joint];
      return valueBefore + fraction * (valueAfter - valueBefore);
    });

  state.current = interpolate(positions);
  if (time >= duration) {
    state.halt(); // the last sample may still be braking
  } else {
    state.velocity = interpolate(velocities);
    state.acceleration = interpolate(accelerations);
  }

  showVelocity();
  $<HTMLInputElement>('time').value = String(time);
  $('time-out').textContent = `${time.toFixed(2)} s`;
  showPose();
}

/** Runs on every frame of the browser. `now` is in ms, on the clock of `state.playing`. */
export function animate(now: number) {
  requestAnimationFrame(animate);
  if (state.playing === null || !state.plan?.ok) {
    return;
  }

  // The first frame can carry a time from just before the button was pressed.
  const elapsed = Math.max((now - state.playing) / 1000, 0);
  showTime(Math.min(elapsed, state.plan.duration));
}

/** Sets a random goal, clear of collisions unless 1000 tries do not find one. */
export function randomGoal() {
  for (let i = 0; i < 1000; i++) {
    state.goal = state.joints.map((joint) => joint.lower + Math.random() * (joint.upper - joint.lower));
    if (!state.planner.contacts(state.goal).length) {
      break;
    }
  }
  clearRefusal();
  buildJoints();
  showPose();
}
