// Rebuilds every list in the side panel that follows the configuration, and places the CAD in the 3D view.

import { findVisual } from '../config';
import { showPose } from '../pose';
import { state, view } from '../state';
import { buildIgnored } from './ignored';
import { buildLimits } from './limits';
import { buildParts } from './parts';
import { select } from './selection';
import { buildShapes } from './shapes';

export function rebuildPanel() {
  // CAD without a `visual` entry in the configuration is listed, but not shown in the 3D view.
  const zeroPoses = state.planner.poses(state.joints.map(() => 0));
  const placed = state.parts.flatMap((part) => {
    const match = findVisual(state.config, part.file, part.name);
    return match ? [{ part, ...match }] : [];
  });
  view.setParts(placed, zeroPoses);

  buildParts();
  buildLimits();
  buildShapes();
  buildIgnored();
  select(state.selected);
  showPose();
}
