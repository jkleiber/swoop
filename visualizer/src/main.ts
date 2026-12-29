// Starts the page: connects its buttons to the other modules and opens the first robot.

import { $, el, guard, showError } from './dom';
import { addFiles, applyText, openRobot } from './files';
import { animate, makePlan, randomGoal, replay, showTime, stopMotion } from './motion';
import { rebuildPanel } from './panel/index';
import { buildJoints } from './panel/joints';
import { fitPiece } from './panel/parts';
import { blankBox } from './panel/shapes';
import { showPose } from './pose';
import { hasUnsavedChanges, requireRobot, setOnLoad } from './robot';
import { folder, robots, state, view } from './state';
import { clearRefusal, showPlan } from './status';

setOnLoad(() => {
  clearRefusal();
  view.setRobot(state.planner.bodies().length, state.planner.shapes());
  buildJoints();
  showPlan();
  rebuildPanel();
});

addEventListener('beforeunload', (event) => {
  if (hasUnsavedChanges()) {
    event.preventDefault();
  }
});

const exampleSelect = $<HTMLSelectElement>('example');
for (const { name } of robots) {
  const label = name.replace('.json', '').replaceAll('_', ' ');
  exampleSelect.append(el('option', { value: name, textContent: label }));
}
exampleSelect.onchange = guard(() => openRobot(robots.find((robot) => robot.name === exampleSelect.value)!));

$('open').onclick = () => $('files').click();
$<HTMLInputElement>('files').onchange = guard(async () => {
  const input = $<HTMLInputElement>('files');
  const files = [...input.files!];
  input.value = ''; // so that choosing the same file again is a change
  await addFiles(files);
});

addEventListener('dragover', (event) => {
  event.preventDefault();
  $('view').classList.add('dragging');
});
addEventListener('dragleave', (event) => {
  // Without a related target the pointer has left the window, not just moved to another element.
  if (!event.relatedTarget) {
    $('view').classList.remove('dragging');
  }
});

addEventListener('drop', (event) => {
  event.preventDefault();
  $('view').classList.remove('dragging');
  const files = [...(event.dataTransfer?.files ?? [])];
  if (files.length) {
    void guard(() => addFiles(files))();
  }
});

// Sections stay open or closed between visits.
for (const section of document.querySelectorAll<HTMLDetailsElement>('aside details')) {
  const title = section.querySelector('summary')!.firstChild!.textContent!.trim();
  const key = `section:${section.id || title}`;
  const stored = localStorage.getItem(key);
  if (stored) {
    section.open = stored === 'open';
  }
  section.addEventListener('toggle', () => localStorage.setItem(key, section.open ? 'open' : 'closed'));
}

/** An event handler for what only works once a robot has loaded. */
const withRobot = (action: () => void) =>
  guard(() => {
    requireRobot();
    action();
  });

$('plan').onclick = withRobot(makePlan);
$('random').onclick = withRobot(randomGoal);
$('stop').onclick = stopMotion;
$('play').onclick = replay;

$('time').oninput = () => {
  state.playing = null;
  showTime(Number($<HTMLInputElement>('time').value));
};

$('speed').oninput = () => {
  const speed = Number($<HTMLInputElement>('speed').value);
  $('speed-out').textContent = `${Math.round(speed * 100)}%`;
};

$('fit-piece').onclick = withRobot(fitPiece);
$('blank-box').onclick = withRobot(blankBox);
addEventListener('keydown', (event) => {
  if (event.key === 'Escape') {
    view.cancelPick();
  }
});

$('show-shapes').onchange = guard(() => {
  view.setShowShapes($<HTMLInputElement>('show-shapes').checked); // even without a robot, as the next one follows it
  requireRobot();
  showPose();
});

$('apply').onclick = guard(applyText);

$('download').onclick = () => {
  // `config` is undefined if nothing has loaded yet, but then the text comes from a robot's file.
  let fileName = state.robot?.name;
  if (!fileName) {
    const title = state.config?.name ?? 'robot';
    fileName = `${title.replace(/[^\w-]+/g, '_')}.json`;
  }

  const url = URL.createObjectURL(new Blob([state.source], { type: 'application/json' }));
  el('a', { href: url, download: fileName }).click();
  URL.revokeObjectURL(url);
};

requestAnimationFrame(animate);
if (robots.length) {
  await guard(() => openRobot(robots[0]))();
} else {
  showError(`There are no robot configurations in ${folder}.`);
}
document.body.dataset.ready = 'true';
