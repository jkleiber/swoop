// Rebuilds every list in the side panel that follows the configuration.

import { findVisual } from '../config';
import { state, view } from '../state';
import { refresh } from './contacts';
import { buildIgnored } from './ignored';
import { buildLimits } from './limits';
import { buildParts } from './parts';
import { select } from './selection';
import { buildShapes } from './shapes';

export function placeParts() {
  // Place each CAD part that has a `visual` entry in the configuration.
  const zero = state.planner.poses(state.joints.map(() => 0));
  const placed = state.parts.flatMap((part) => {
    const match = findVisual(state.config, part.file, part.name);
    return match ? [{ part, ...match }] : [];
  });
  view.setParts(placed, zero);

  buildParts();
  buildLimits();
  buildShapes();
  buildIgnored();
  select(state.selected);
  refresh();
}
