// Shows the current pose and the goal, in the 3D view and in the list of collisions.

import { buildContacts } from './panel/contacts';
import { state, view } from './state';

export function showPose() {
  const contacts = state.planner.contacts(state.current);
  view.setPose(state.planner.poses(state.current), contacts);

  // At the goal the ghost would only cover the arm, and every contact would be listed twice.
  const atGoal = state.current.every((value, i) => Math.abs(value - state.goal[i]) < 1e-6);
  if (atGoal) {
    view.setGoal(null);
    buildContacts(contacts, []);
    return;
  }

  // Contacts include pairs that are only within their margin. Those do not make a goal unreachable.
  const goalContacts = state.planner.contacts(state.goal);
  const isBlocked = goalContacts.some((contact) => contact.distance <= 0);
  view.setGoal(state.planner.poses(state.goal), state.refused || isBlocked);
  buildContacts(contacts, goalContacts);
}
