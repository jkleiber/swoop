// Joint values as shown on the page: metres, or degrees for radians.

import type { Joint } from './core';

export const DEGREES = 180 / Math.PI;

/** Keeps x within the range of a joint. */
export const clamp = (x: number, j: Joint) => Math.min(Math.max(x, j.lower), j.upper);

export const format = (x: number, j: Joint) => {
  if (j.type === 'linear') {
    return `${x.toFixed(3)} m`;
  }
  const degrees = (x * 180) / Math.PI;
  return `${degrees.toFixed(1)}°`;
};
