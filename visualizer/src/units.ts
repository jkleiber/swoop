// Joint values as shown on the page: metres, or degrees for radians.

import type { Joint } from './core';

export const DEGREES = 180 / Math.PI;

/** Keeps a value within the range of a joint. */
export const clamp = (value: number, joint: Joint) => Math.min(Math.max(value, joint.lower), joint.upper);

export const format = (value: number, joint: Joint) => {
  if (joint.type === 'linear') {
    return `${value.toFixed(3)} m`;
  }
  return `${(value * DEGREES).toFixed(1)}°`;
};
