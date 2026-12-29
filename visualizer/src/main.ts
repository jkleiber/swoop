import { defaultUnit, defaultUp, hasFixedUnit, isCad, loadCad, UNITS, type CadPart } from './cad';
import {
  bodyConfig,
  bodyCount,
  changeShape,
  checkVisuals,
  findVisual,
  ownerName,
  shapeList,
  shapeName,
  uniqueShapeName,
  WORLD,
  type RobotConfig,
  type ShapeConfig,
  type Visual,
} from './config';
import { loadCore, type Joint, type Plan, type Planner } from './core';
import { patchJson } from './patch';
import { reframeShape, RobotView } from './scene';
import { listRobots, type Robot } from './store';

const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;
const el = <K extends keyof HTMLElementTagNameMap>(tag: K, props: Record<string, unknown> = {}, ...children: (Node | string)[]) => {
  const e = Object.assign(document.createElement(tag), props);
  e.append(...children);
  return e;
};

const [core, { folder, robots }] = await Promise.all([loadCore(), listRobots()]);
const view = new RobotView($('view'));

let planner: Planner;
let config: RobotConfig;
let source = ''; // the text `config` was read from, comments included
let robot: Robot | null = null; // where `source` is saved
let saved = ''; // the text in that file
let broken = false; // `source` could not be read, so `config` is not what it says
let joints: Joint[] = [];

let parts: CadPart[] = [];
let selected: string | null = null; // partKey or shapeKey of the highlighted item

let current: number[] = [];
let velocity: number[] = []; // of `current`; the next plan starts with it
let acceleration: number[] | undefined; // undefined when unknown
let goal: number[] = [];

let plan: Plan | null = null;
let playing: number | null = null; // timestamp of t = 0
let refused = false; // the planner could not reach the current goal

// ---------------------------------------------------------------- errors

function showError(error: unknown) {
  const message = error instanceof Error ? error.message : String(error);
  $('error').textContent = message;
  $('error').hidden = false;
}
const clearError = () => ($('error').hidden = true);

const guard = (f: () => void | Promise<void>) => async () => {
  try {
    await f();
  } catch (e) {
    showError(e);
  }
};

// ---------------------------------------------------------------- robot

/** Replaces the robot. Keeps the pose where the joints are unchanged. */
function loadConfig(json: string) {
  // Validate the new configuration. The old robot stays loaded if this throws.
  const loaded = core.load(json);
  if (loaded.error !== undefined) {
    throw new Error(loaded.error);
  }
  const parsed: RobotConfig = JSON.parse(loaded.config);
  try {
    checkVisuals(parsed);
  } catch (e) {
    loaded.planner.delete();
    throw e;
  }

  planner?.delete();
  planner = loaded.planner;
  config = parsed;
  source = json;
  broken = false;

  // Carry over positions and goals by joint name, clamped to the new limits.
  const old = new Map(joints.map((j, i) => [j.name, [current[i], goal[i]]]));
  joints = planner.joints();
  const keep = (i: 0 | 1) => joints.map((j) => clamp(old.get(j.name)?.[i] ?? 0, j));
  current = keep(0);
  goal = keep(1);
  clearRefusal();

  velocity = joints.map(() => 0);
  acceleration = joints.map(() => 0);
  plan = null;
  playing = null;

  $<HTMLTextAreaElement>('config').value = json;
  view.setRobot(planner.bodies().length, planner.shapes());
  buildJoints();
  showPlan();
  placeParts();
  clearError();
}

/** Applies an edit made through the UI, and reflects it in the JSON editor. */
function editConfig(edit: (c: RobotConfig) => void) {
  if (broken) {
    throw new Error('Correct the configuration first, then press Apply.');
  }

  // Edit a copy, so that a bad edit changes nothing.
  const next = structuredClone(config);
  edit(next);
  loadConfig(patchJson(source, next));
  void save();
}

// ---------------------------------------------------------------- saving

let saving = false;

/** Writes the configuration to its file. Edits made meanwhile are saved after. */
async function save() {
  if (saving || source === saved) {
    return;
  }

  const target = robot;
  if (!target?.save) {
    showSave('Not saved: this robot has no file on the server. Use Download to keep your changes.', true);
    return;
  }

  // Write repeatedly until the file matches `source`, as edits can arrive during a write.
  saving = true;
  try {
    while (robot === target && source !== saved) {
      const text = source;
      showSave('Saving…');

      // Write the file. Stop if another robot was opened meanwhile.
      const theirs = await target.save(saved, text);
      if (robot !== target) {
        break;
      }

      // The file changed on disk: ask which version to keep.
      if (theirs !== null) {
        showConflict(target, theirs);
        break;
      }

      saved = text;
      showSave(`Saved to ${folder}/${target.name}`);
    }
  } catch (e) {
    const retry = el('button', { className: 'small', textContent: 'Try again' });
    retry.onclick = () => void save();
    if (robot === target) {
      showSave(`Not saved: ${e instanceof Error ? e.message : e}.`, true, retry);
    }
  } finally {
    saving = false;
  }
  if (robot !== target) {
    void save(); // the new robot was edited while this one was saving
  }
}

function showSave(message: string, problem = false, ...actions: Node[]) {
  $('save').className = problem ? 'problem' : '';
  $('save').replaceChildren(el('span', { textContent: message }), ...actions);
}

function showConflict(target: Robot, theirs: string) {
  const load = el('button', { className: 'small', textContent: 'Load the file' });
  load.onclick = guard(() => {
    loadConfig(theirs);
    saved = source;
    showSave(`Saved to ${folder}/${target.name}`);
  });

  const keep = el('button', { className: 'small', textContent: 'Overwrite it' });
  keep.onclick = () => {
    saved = theirs;
    void save();
  };
  showSave(`Not saved: ${target.name} was changed outside this page.`, true, load, keep);
}

const mayDiscard = () => source === saved || confirm('Your latest changes are not saved. Discard them?');
addEventListener('beforeunload', (e) => {
  if (source !== saved) {
    e.preventDefault();
  }
});

const DEGREES = 180 / Math.PI;
const clamp = (x: number, j: Joint) => Math.min(Math.max(x, j.lower), j.upper);
const format = (x: number, j: Joint) => {
  if (j.type === 'linear') {
    return `${x.toFixed(3)} m`;
  }
  const degrees = (x * 180) / Math.PI;
  return `${degrees.toFixed(1)}°`;
};

function buildJoints() {
  $('joints').replaceChildren(
    ...joints.map((j, i) => {
      const linear = j.type === 'linear';
      const scale = linear ? 1 : DEGREES;
      const shown = (x: number) => String(+(x * scale).toFixed(3));

      // show() writes the goal to both controls.
      const box = el('input', { type: 'number', step: 'any', ariaLabel: `${j.name} goal` });
      const input = el('input', { type: 'range', min: String(j.lower), max: String(j.upper), step: 'any', ariaLabel: `${j.name} goal slider` });
      const show = () => {
        box.value = shown(goal[i]);
        input.value = String(goal[i]);
      };

      // set() stores the goal and hides the previous plan's failure message.
      const set = (x: number) => {
        goal[i] = clamp(x, j);
        clearRefusal();
        refresh();
      };

      input.oninput = () => {
        set(Number(input.value));
        box.value = shown(goal[i]);
      };

      // Number typed: refuse it if out of range, else update the goal and the slider.
      box.onfocus = () => box.select();
      box.onchange = guard(() => {
        const x = Number(box.value) / scale;

        // Allow for the rounding in the limits as they are shown.
        if (box.value === '' || Math.abs(x - clamp(x, j)) * scale > 0.01) {
          show();
          throw new Error(`${j.name} goes from ${format(j.lower, j)} to ${format(j.upper, j)}. Its range is under Joint limits.`);
        }
        clearError();
        set(x);
        input.value = String(goal[i]);
      });
      show();

      return el(
        'div',
        { className: 'slider' },
        el('span', { textContent: j.name, title: j.name }),
        input,
        el('span', { className: 'value' }, box, el('span', { textContent: linear ? 'm' : '°' })),
      );
    }),
  );

  $('velocities').replaceChildren(
    ...joints.map((j, i) => {
      const input = el('input', { type: 'range', min: String(-j.maxVelocity), max: String(j.maxVelocity), step: 'any' });
      input.oninput = () => {
        playing = null;
        velocity[i] = Number(input.value);
        clearRefusal();
        acceleration = undefined; // no longer the state of any motion
        showVelocity();
      };
      return el('label', { className: 'slider' }, el('span', { textContent: j.name, title: j.name }), input, el('output'));
    }),
  );
  showVelocity();
}

function showVelocity() {
  for (const [i, input] of $('velocities').querySelectorAll('input').entries()) {
    input.value = String(velocity[i]);
  }
  for (const [i, output] of $('velocities').querySelectorAll('output').entries()) {
    output.textContent = `${format(velocity[i], joints[i])}/s`;
  }
}

function refresh() {
  // Find contacts at the current pose, and at the goal if it differs.
  const contacts = planner.contacts(current);
  const atGoal = current.every((x, i) => Math.abs(x - goal[i]) < 1e-6);
  const goalContacts = atGoal ? [] : planner.contacts(goal);
  view.setPose(planner.poses(current), contacts);
  view.setGoal(atGoal ? null : planner.poses(goal), refused || goalContacts.some((c) => c.distance <= 0));

  // Merge both lists, keeping the first entry for each pair.
  const here = contacts.map((c) => ({ ...c, where: '' }));
  const there = goalContacts.map((c) => ({ ...c, where: 'At the goal: ' }));
  const rows = [...here, ...there].filter((c, i, all) => all.findIndex((o) => o.name === c.name) === i);
  $('contact-count').textContent = rows.length ? `(${rows.length})` : ''; // seen when collapsed too
  if (!rows.length) {
    $('contacts').replaceChildren(el('p', { className: 'muted', textContent: 'Clear at the current pose and the goal.' }));
    return;
  }

  $('contacts').replaceChildren(
    ...rows.map((c) => {
      const millimetres = (Math.abs(c.distance) * 1000).toFixed(0);
      const gap = c.distance < 0 ? `overlap by ${millimetres} mm` : `${millimetres} mm apart, inside the margin`;

      const ignore = el('button', { className: 'small', textContent: 'Ignore pair', title: 'Never check these two shapes against each other' });
      ignore.onclick = guard(() =>
        editConfig((cfg) => {
          // "body/shape and body/shape", where a shape's own name may contain " and ".
          const a = `${c.name.split('/')[0]}/${c.shapeA}`;
          const b = c.name.slice(a.length + ' and '.length);
          cfg.collision ??= {};
          cfg.collision.ignore ??= [];
          cfg.collision.ignore.push([a, b]);
        }),
      );
      return el('div', { className: 'contact' }, el('span', { textContent: `${c.where}${c.name} ${gap}` }), ignore);
    }),
  );
}

// ---------------------------------------------------------------- motion

/** Says over the 3D view, which is always on screen, that there is no plan and why. */
function showRefusal(p: Plan, moving: boolean) {
  refused = true;
  const title = p.status === 'timeout' ? 'No trajectory found in time' : 'No feasible trajectory';
  const reason = (p.message || p.status).replace(/^ran out of time: /, '');
  const outcome = moving ? 'Finishing the previous move.' : 'The arm has not moved.';
  $('infeasible').replaceChildren(el('strong', { textContent: title }), `${reason}. ${outcome}`);
  $('infeasible').hidden = false;

  $('status').textContent = `${title} (after ${(p.solveTime * 1000).toFixed(0)} ms).`;
  $('status').className = 'bad';
}

/** The goal, start or robot changed, so the last answer no longer applies. */
function clearRefusal() {
  if (!refused) {
    return;
  }
  refused = false;
  $('infeasible').hidden = true;
  $('status').className = '';
  if (!plan?.ok) {
    $('status').textContent = 'Set a goal, then move to it.';
  }
}

function makePlan() {
  clearRefusal();

  const speed = Number($<HTMLInputElement>('speed').value);
  const request = { start: current, startVelocity: velocity, startAcceleration: acceleration, goal, velocityScale: speed };
  const next = planner.plan(request, 1 / 240);

  // Failed: show why. A motion already playing continues.
  if (!next.ok) {
    const moving = playing !== null; // a motion in progress carries on rather than freeze mid-air
    if (!moving) {
      plan = null;
      showPlan();
    }
    showRefusal(next, moving);
    refresh();
    return;
  }

  plan = next;
  playing = performance.now();
  showPlan();
}

function showPlan() {
  const ok = plan?.ok ?? false;
  const time = $<HTMLInputElement>('time');
  $<HTMLButtonElement>('play').disabled = !ok;
  time.disabled = !ok;
  time.max = String(plan?.duration || 1);
  time.value = '0';
  $('time-out').textContent = '0.00 s';
  $('peaks').hidden = !ok;

  if (!plan) {
    $('status').textContent = 'Set a goal, then move to it.';
    return;
  }
  if (plan.duration === 0) {
    $('status').textContent = 'Already at the goal.';
  } else {
    const solve = (plan.solveTime * 1000).toFixed(0);
    let summary = `${plan.duration.toFixed(2)} s move, planned in ${solve} ms.`;
    if (plan.closestPair && plan.minDistance < 0.05) {
      const gap = (plan.minDistance * 1000).toFixed(0);
      summary += ` Closest approach ${gap} mm, between ${plan.closestPair}.`;
    }
    $('status').textContent = summary;
  }

  // Columns of the peaks table. Leave out columns that are zero for every joint.
  const columns = [
    ['Speed', plan.peaks.velocity],
    ['Accel', plan.peaks.acceleration],
    ['Volts', plan.peaks.voltage],
    ['Stator', plan.peaks.statorCurrent],
    ['Supply', plan.peaks.supplyCurrent],
  ] as const;
  const used = columns.filter(([, v]) => v.some((x) => x > 0));

  const heading = el('tr', {}, el('th', { textContent: 'Peak, % of limit' }), ...used.map(([n]) => el('th', { textContent: n })));
  const percent = (x: number) => (x > 0 ? String(Math.round(x * 100)) : '–');
  const rows = joints.map((j, i) => {
    const cells = used.map(([, v]) => el('td', { textContent: percent(v[i]) }));
    return el('tr', {}, el('th', { textContent: j.name }), ...cells);
  });
  $('peaks').replaceChildren(el('thead', {}, heading), el('tbody', {}, ...rows));
}

function showTime(t: number) {
  if (!plan?.ok) {
    return;
  }

  // Samples i and k are the ones before and after time t.
  const n = joints.length;
  const last = plan.positions.length / n - 1;
  const x = Math.min(t / plan.period, last);
  const i = Math.min(Math.floor(x), Math.max(last - 1, 0));
  const k = Math.min(i + 1, last);

  const at = (samples: Float64Array) =>
    joints.map((_, j) => {
      const from = samples[i * n + j];
      const to = samples[k * n + j];
      return from + (x - i) * (to - from);
    });

  // Set the joint state. At the end the arm is at rest.
  const done = t >= plan.duration; // holding still, whatever the braking was
  current = at(plan.positions);
  velocity = done ? joints.map(() => 0) : at(plan.velocities);
  acceleration = done ? joints.map(() => 0) : at(plan.accelerations);

  showVelocity();
  $<HTMLInputElement>('time').value = String(t);
  $('time-out').textContent = `${t.toFixed(2)} s`;
  refresh();
}

function animate(now: number) {
  requestAnimationFrame(animate);
  if (playing === null || !plan?.ok) {
    return;
  }

  // Show the state at the elapsed time. Stop at the end of the plan.
  const t = Math.min((now - playing) / 1000, plan.duration);
  showTime(Math.max(t, 0));
  if (t >= plan.duration) {
    playing = null;
  }
}

function randomGoal() {
  // Draw random poses until one is collision-free, at most 1000 times.
  for (let i = 0; i < 1000; i++) {
    goal = joints.map((j) => j.lower + Math.random() * (j.upper - j.lower));
    if (!planner.contacts(goal).length) {
      break;
    }
  }
  clearRefusal();
  buildJoints();
  refresh();
}

// ---------------------------------------------------------------- CAD

function placeParts() {
  // Place each CAD part that has a `visual` entry in the configuration.
  const zero = planner.poses(joints.map(() => 0));
  const placed = parts.flatMap((part) => {
    const match = findVisual(config, part.file, part.name);
    return match ? [{ part, ...match }] : [];
  });
  view.setParts(placed, zero);

  buildParts();
  buildLimits();
  buildShapes();
  buildIgnored();
  select(selected);
  refresh();
}

/** Edits the placement of one part, giving it its own entry in the config. */
function setVisual(part: CadPart, body: number | null, change: Partial<Visual> = {}) {
  editConfig((cfg) => {
    const siblings = parts.filter((p) => p.file === part.file);
    const existing = findVisual(cfg, part.file, part.name);

    // Split an entry covering the whole file so its other parts stay put.
    if (existing && existing.visual.part === undefined && siblings.length > 1) {
      const list = bodyConfig(cfg, existing.body).visual!;
      const perPart = siblings.map((s) => ({ ...structuredClone(existing.visual), part: s.name }));
      list.splice(list.indexOf(existing.visual), 1, ...perPart);
    }

    const found = findVisual(cfg, part.file, part.name);
    if (found) {
      const list = bodyConfig(cfg, found.body).visual!;
      list.splice(list.indexOf(found.visual), 1);
    }
    if (body === null) {
      return;
    }

    // Add it to the new stage with its old settings. New parts of a multi-part file default to
    // frame "base": modelled in place on the robot.
    let base: Visual = { mesh: part.file };
    if (found) {
      base = found.visual;
    } else if (siblings.length > 1) {
      base = { mesh: part.file, part: part.name, frame: 'base' };
    }
    const target = bodyConfig(cfg, body);
    target.visual ??= [];
    target.visual.push({ ...base, ...change });
  });
}

const partKey = (p: CadPart) => `part\n${p.file}\n${p.name}`;
const shapeKey = (owner: number, name: string) => `shape\n${owner}\n${name}`;

/** Every collision shape in the configuration, obstacles last. */
function allShapes() {
  const owners = [...Array(bodyCount(config)).keys(), WORLD];
  return owners.flatMap((owner) => {
    const shapes = owner === WORLD ? config.obstacles : bodyConfig(config, owner).collision;
    return (shapes ?? []).map((shape, index) => ({ owner, shape, index, name: shapeName(shape, index) }));
  });
}

type NamedShape = ReturnType<typeof allShapes>[number];
const fullName = (s: NamedShape) => `${ownerName(config, s.owner)}/${s.name}`;
/** Whether a name in a collision rule, "body" or "body/shape", covers a shape. */
const named = (s: NamedShape, rule: string) => rule === ownerName(config, s.owner) || rule === fullName(s);

function select(key: string | null) {
  selected = key;
  const [kind, a, b] = key?.split('\n') ?? [];

  // Highlight the part, the shape, or both sides of an ignored pair in the 3D view.
  const part = parts.find((p) => partKey(p) === key);
  if (part) {
    view.select(part);
  } else {
    const isPair = kind === 'pair';
    const shapes = allShapes().filter((s) => (isPair ? named(s, a) || named(s, b) : shapeKey(s.owner, s.name) === key));
    view.select(shapes.map((s) => ({ body: Math.max(s.owner, 0), name: s.name, obstacle: s.owner === WORLD })));
  }

  for (const card of document.querySelectorAll<HTMLElement>('.card')) {
    const on = card.dataset.key === key;
    card.classList.toggle('selected', on);
    card.querySelector('.card-name')!.setAttribute('aria-pressed', String(on));
  }
}

/** A selectable entry in the side panel. */
function card(className: string, key: string, label: string, ...children: Node[]) {
  const name = el('button', { className: 'card-name', textContent: label, title: 'Highlight in the 3D view' });
  name.onclick = () => select(selected === key ? null : key);

  const box = el('div', { className: `card ${className}` }, name, ...children);
  box.dataset.key = key;
  box.classList.toggle('selected', key === selected); // hidden fields cannot take the focus back

  // Working on an item's settings selects it too.
  const activate = (e: Event) => {
    // A click that rebuilt the list still reaches the card it replaced.
    if (e.target !== name && selected !== key && box.isConnected && !rebuilding) {
      select(key);
    }
  };
  box.addEventListener('click', activate);
  box.addEventListener('focusin', activate);
  return box;
}

let rebuilding = false;

/** Rebuilds a list, keeping the keyboard focus in the same place. */
function replaceCards(list: HTMLElement, cards: HTMLElement[]) {
  const controls = () => [...list.querySelectorAll<HTMLElement>('input, select, button')];
  const focused = controls().indexOf(document.activeElement as HTMLElement);

  list.replaceChildren(...cards);

  rebuilding = true; // giving the focus back is not the user picking a card
  if (focused >= 0) {
    controls()[focused]?.focus({ preventScroll: true });
  }
  rebuilding = false;
}

/** A labelled row of number boxes. `scale` converts to the displayed unit. */
function numbers(label: string, values: number[], scale: number, change: (next: number[]) => void) {
  return el(
    'div',
    { className: 'numbers' },
    label,
    ...values.map((value, axis) => {
      const input = el('input', { type: 'number', step: 'any', ariaLabel: values.length > 1 ? `${label} ${'xyz'[axis]}` : label });
      input.value = String(+(value * scale).toFixed(4));
      input.onchange = () =>
        // Once Tab has moved the focus on, so that rebuilding the list keeps it.
        setTimeout(
          guard(() => {
            if (input.value !== '') {
              change(values.map((v, i) => (i === axis ? Number(input.value) / scale : v)));
            }
          }),
        );
      return input;
    }),
  );
}

function buildLimits() {
  const columns = ['Min', 'Max', 'Speed', 'Accel'];
  const rows = config.stages.flatMap((stage) => {
    const joint = joints.find((j) => j.name === stage.name);
    if (!stage.limits || !joint) {
      return []; // follows another stage
    }

    const linear = joint.type === 'linear';
    const scale = linear ? 1 : DEGREES;
    const unit = linear ? 'm' : '°';

    const { position, velocity, acceleration } = stage.limits;
    const inputs = [...position, velocity, acceleration].map((value, column) => {
      const label = `${stage.name} ${columns[column].toLowerCase()}`;
      const input = el('input', { type: 'number', step: 'any', ariaLabel: label, title: `${label}, ${unit}${['', '', '/s', '/s²'][column]}` });
      input.value = String(+(value * scale).toFixed(3));

      input.onchange = () =>
        setTimeout(
          guard(() => {
            try {
              if (input.value === '') {
                throw new Error(`${label} needs a number.`);
              }
              editConfig((cfg) => {
                const limits = cfg.stages.find((s) => s.name === stage.name)!.limits!;
                const next = Math.round((Number(input.value) / scale) * 1e6) / 1e6;
                if (column < 2) {
                  limits.position[column] = next;
                } else {
                  limits[column === 2 ? 'velocity' : 'acceleration'] = next;
                }
              });
            } catch (e) {
              buildLimits(); // put back the values still in use
              throw e;
            }
          }),
        );
      return input;
    });
    return [el('div', { className: 'limits' }, el('span', { textContent: `${stage.name}, ${unit}`, title: stage.name }), ...inputs)];
  });

  replaceCards($('limits'), [el('div', { className: 'limits muted' }, ...columns.map((c) => el('span', { textContent: c }))), ...rows]);
}

/** Lists what is never checked: the ignore rules and, if only listed pairs are checked, all others. */
function buildIgnored() {
  // isChecked(): whether the planner checks a pair, in either order.
  const pairKey = (a: string, b: string) => `pair\n${a}\n${b}`;
  const checked = new Set(planner.checkedPairs());
  const isChecked = (a: NamedShape, b: NamedShape) => {
    const nameA = fullName(a);
    const nameB = fullName(b);
    return checked.has(`${nameA} and ${nameB}`) || checked.has(`${nameB} and ${nameA}`);
  };

  // covers(): whether an ignore rule matches a pair, in either order.
  const shapes = allShapes();
  const rules = config.collision?.ignore ?? [];
  const covers = ([x, y]: [string, string], a: NamedShape, b: NamedShape) => {
    const asWritten = named(a, x) && named(b, y);
    const reversed = named(a, y) && named(b, x);
    return asWritten || reversed;
  };

  // Shape pairs that no rule mentions, by the two bodies they are on.
  const unlisted = new Map<string, { a: NamedShape; b: NamedShape; skipped: boolean }[]>();
  shapes.forEach((a, i) => {
    for (const b of shapes.slice(i + 1)) {
      if (Math.max(a.owner, 0) === Math.max(b.owner, 0) || rules.some((r) => covers(r, a, b))) {
        continue;
      }
      const key = `${a.owner} ${b.owner}`;
      if (!unlisted.has(key)) {
        unlisted.set(key, []);
      }
      unlisted.get(key)!.push({ a, b, skipped: !isChecked(a, b) });
    }
  });

  // Unlisted pairs that are not checked. List the two bodies once if all their pairs are skipped.
  const skipped = [...unlisted.values()].flatMap((list): [string, string][] => {
    if (list.every((p) => p.skipped)) {
      const { a, b } = list[0];
      return [[ownerName(config, a.owner), ownerName(config, b.owner)]];
    }
    return list.filter((p) => p.skipped).map((p) => [fullName(p.a), fullName(p.b)]);
  });

  // One card per ignore rule, with a Remove button, then one per unlisted unchecked pair.
  const cards = [
    ...rules.map(([a, b], index) => {
      const restore = el('button', {
        className: 'small remove',
        textContent: 'Remove',
        title: 'Stop ignoring this pair',
        ariaLabel: `Stop ignoring ${a} and ${b}`,
      });
      restore.onclick = guard(() => editConfig((cfg) => cfg.collision!.ignore!.splice(index, 1)));

      // Add a note if a "pairs" rule still checks some of these shapes.
      const box = card('ignored', pairKey(a, b), `${a} and ${b}`, restore);
      const partly = shapes.some((x) => shapes.some((y) => covers([a, b], x, y) && isChecked(x, y)));
      if (partly) {
        box.append(el('p', { className: 'hint', textContent: 'Still checked where a "pairs" rule says so.' }));
      }
      return box;
    }),
    ...skipped.map(([a, b]) =>
      card(
        'ignored',
        pairKey(a, b),
        `${a} and ${b}`,
        el('span'),
        el('p', { className: 'hint', textContent: 'Not listed under "pairs", and "default" is "none".' }),
      ),
    ),
  ];

  replaceCards($('ignored'), cards);
  if (!cards.length) {
    $('ignored').append(el('p', { className: 'muted', textContent: 'None: every pair of shapes on different stages is checked.' }));
  }
}

/** The number boxes for a shape's size and position, which depend on its type. */
function dimensions(shape: ShapeConfig, update: (change: Partial<ShapeConfig>) => void) {
  const zero = [0, 0, 0];
  const radius = (label: string) => numbers(label, [shape.radius ?? 0], 1000, ([v]) => update({ radius: v }));

  if (shape.type === 'box') {
    const origin = (key: 'xyz' | 'rpy') => (v: number[]) => update({ origin: { ...shape.origin, [key]: v } });
    const fields = [
      numbers('size mm', shape.size!, 1000, (size) => update({ size })),
      numbers('centre mm', shape.origin?.xyz ?? zero, 1000, origin('xyz')),
      numbers('degrees', shape.origin?.rpy ?? zero, DEGREES, origin('rpy')),
    ];
    if (shape.radius) {
      fields.push(radius('padding mm'));
    }
    return fields;
  }

  if (shape.type === 'capsule') {
    return [numbers('from mm', shape.from!, 1000, (from) => update({ from })), numbers('to mm', shape.to!, 1000, (to) => update({ to })), radius('radius mm')];
  }

  return [numbers('centre mm', shape.center ?? zero, 1000, (center) => update({ center })), radius('radius mm')];
}

function buildShapes() {
  const owners = planner.bodies().map((name, i): [number, string] => [i, name]);
  owners.push([WORLD, 'world (obstacle)']);

  replaceCards(
    $('shapes'),
    allShapes().map(({ owner, shape, index, name }) => {
      // edit() replaces, moves or removes the shape. If the planner refuses it, restore the card.
      const edit = (next: { owner: number; shape: ShapeConfig } | null) => {
        const previous = selected;
        try {
          editConfig((cfg) => {
            const renamed = changeShape(cfg, owner, index, next && structuredClone(next));
            selected = next ? shapeKey(next.owner, renamed!) : null;
          });
        } catch (e) {
          selected = previous;
          buildShapes(); // put back the values still in use
          throw e;
        }
      };
      const update = (change: Partial<ShapeConfig>) => edit({ owner, shape: { ...shape, name, ...change } });

      const rename = el('input', { type: 'text', value: name, ariaLabel: 'Name' });
      rename.onchange = () =>
        setTimeout(
          guard(() => {
            const next = rename.value.trim();
            if (next === name) {
              return;
            }
            if (!next || next.includes('/')) {
              buildShapes();
              throw new Error('A collision shape needs a name without "/".');
            }
            update({ name: next });
          }),
        );

      // "Moves with" list. Changing it keeps the shape's position in the world.
      const body = el(
        'select',
        { ariaLabel: 'Moves with', title: 'Moves with' },
        ...owners.map(([o, text]) => el('option', { value: String(o), textContent: text })),
      );
      body.value = String(owner);
      body.onchange = guard(() => {
        const to = Number(body.value);

        // Obstacles are fixed like the base, which is body 0.
        const moved = reframeShape({ ...shape, name }, planner.poses(current), Math.max(owner, 0), Math.max(to, 0));
        edit({ owner: to, shape: moved });
      });

      const remove = el('button', { className: 'small remove', textContent: 'Remove', ariaLabel: `Remove ${name}` });
      remove.onclick = guard(() => edit(null));

      return card(
        'shape',
        shapeKey(owner, name),
        `${ownerName(config, owner)}: ${name}`,
        el('div', { className: 'fields' }, el('div', { className: 'row' }, rename, body), ...dimensions(shape, update)),
        remove,
      );
    }),
  );
}

function buildParts() {
  // List CAD files named in the configuration that are not loaded.
  const bodies = planner.bodies();
  const missing = new Set<string>();
  for (let b = 0; b < bodies.length; b++) {
    for (const v of bodyConfig(config, b).visual ?? []) {
      if (!parts.some((p) => p.file === v.mesh)) {
        missing.add(v.mesh);
      }
    }
  }
  $('cad-hint').textContent = missing.size
    ? `This robot expects ${[...missing].join(', ')}. Drop the files anywhere on the page.`
    : 'Drop STEP, STL, OBJ or glTF files anywhere on the page.';

  replaceCards(
    $('parts'),
    parts.map((part) => {
      const match = findVisual(config, part.file, part.name);
      const visual = match?.visual;

      const pick = (label: string, options: [string, string][], value: string, change: (v: string) => void) => {
        const s = el('select', { ariaLabel: label, title: label }, ...options.map(([v, text]) => el('option', { value: v, textContent: text })));
        s.value = value;
        s.onchange = guard(() => change(s.value));
        return s;
      };

      const row = el(
        'div',
        { className: 'row' },
        pick('Moves with', [['', 'Not placed'], ...bodies.map((b, i): [string, string] => [String(i), b])], match ? String(match.body) : '', (v) =>
          setVisual(part, v === '' ? null : Number(v)),
        ),
      );
      const box = card('part', partKey(part), part.name ? `${part.file}: ${part.name}` : part.file, row);
      if (!match) {
        box.append(el('p', { className: 'hint', textContent: 'Not in the 3D view until you choose what it moves with.' }));
      }
      if (!match || !visual) {
        return box;
      }

      const update = (change: Partial<Visual>) => setVisual(part, match.body, change);

      row.append(
        pick(
          'Modelled relative to',
          [
            ['link', 'from its joint'],
            ['base', 'in robot position'],
          ],
          visual.frame ?? 'link',
          (v) => update({ frame: v as Visual['frame'] }),
        ),
        pick(
          'Up axis',
          [
            ['z', 'Z up'],
            ['y', 'Y up'],
          ],
          visual.up ?? defaultUp(part.file),
          (v) => update({ up: v as Visual['up'] }),
        ),
      );
      if (!hasFixedUnit(part.file)) {
        row.append(
          pick(
            'Units',
            Object.keys(UNITS).map((u) => [u, u]),
            visual.units ?? defaultUnit(part.file),
            (v) => update({ units: v as Visual['units'] }),
          ),
        );
      }

      const fit = el('button', { className: 'small', textContent: 'Add collision box', title: 'Adds one box around this whole part to the collision shapes' });
      fit.onclick = guard(() => addCollisionBox(part, match.body));
      row.append(fit);

      const origin = (key: 'xyz' | 'rpy') => (v: number[]) => update({ origin: { ...visual.origin, [key]: v } });
      const zero = [0, 0, 0];
      box.append(numbers('mm', visual.origin?.xyz ?? zero, 1000, origin('xyz')), numbers('degrees', visual.origin?.rpy ?? zero, DEGREES, origin('rpy')));
      return box;
    }),
  );
}

function addCollisionBox(part: CadPart, body: number, bounds = view.partBounds(part)) {
  if (!bounds) {
    return;
  }

  const pair = [0, 1, 2].map((i) => [bounds.min.getComponent(i), bounds.max.getComponent(i)]);
  const name = (part.name || part.file.replace(/\.[^.]+$/, '')).replaceAll('/', '_');
  addBox(
    body,
    name,
    pair.map(([a, b]) => b - a),
    pair.map(([a, b]) => (a + b) / 2),
  );
}

/** Adds a box, selects it, and leaves its name ready to type over. */
function addBox(owner: number, base: string, size: number[], xyz: number[]) {
  // Add the box, with sizes rounded to 0.1 mm, and select it.
  const round = (v: number[]) => v.map((x) => Math.round(x * 1e4) / 1e4 + 0);
  editConfig((cfg) => {
    const name = uniqueShapeName(cfg, owner, base);
    shapeList(cfg, owner).push({ name, type: 'box', size: round(size), origin: { xyz: round(xyz) } });
    selected = shapeKey(owner, name);
  });

  // Open its section, scroll to its card and select the name text.
  const added = document.querySelector('.card.selected');
  added?.closest('details')?.setAttribute('open', '');
  added?.scrollIntoView({ block: 'nearest' });
  document.querySelector<HTMLInputElement>('.card.selected input')?.select();
}

function showPicking(on: boolean) {
  $('fit-piece').setAttribute('aria-pressed', String(on));
  $('fit-hint').hidden = !on;
}

function fitPiece() {
  if ($('fit-piece').getAttribute('aria-pressed') === 'true') {
    return view.cancelPick();
  }
  view.pickPiece((piece) => {
    showPicking(false);
    if (piece) {
      void guard(() => addCollisionBox(piece.part, piece.body, piece.bounds))();
    }
  });
  showPicking(true);
}

/** On the stage of whatever is selected, or the base. */
function blankBox() {
  const shape = allShapes().find((s) => shapeKey(s.owner, s.name) === selected);
  const part = parts.find((p) => partKey(p) === selected);
  const partBody = part && findVisual(config, part.file, part.name)?.body;
  const owner = shape?.owner ?? partBody ?? 0;
  addBox(owner, 'box', [0.1, 0.1, 0.1], [0, 0, 0]);
}

// ---------------------------------------------------------------- files

async function addFiles(files: File[]) {
  clearError();
  const configs = files.filter((f) => /\.json$/i.test(f.name));
  const cad = files.filter((f) => isCad(f.name));
  const other = files.filter((f) => !configs.includes(f) && !cad.includes(f));
  if (configs.length > 1) {
    throw new Error('Open one configuration at a time.');
  }

  // Load each CAD file, collecting errors to report at the end.
  const problems: string[] = other.map((f) => `${f.name} is not a supported file type`);
  for (const f of cad) {
    try {
      const loaded = await loadCad(f.name, await f.arrayBuffer());
      parts = [...parts.filter((p) => p.file !== f.name), ...loaded];
    } catch (e) {
      problems.push(`${f.name}: ${e instanceof Error ? e.message : e}`);
    }
  }

  if (configs.length) {
    const text = await configs[0].text();
    if (!mayDiscard()) {
      return;
    }
    loadConfig(text);
    robot = null; // browsers do not say where an opened file is
    saved = source;
    exampleSelect.value = '';
    showSave(`${configs[0].name} was opened from this computer, so changes are not saved automatically. Use Download to keep them.`);
  } else {
    placeParts();
  }

  if (problems.length) {
    throw new Error(problems.join('. '));
  }
}

async function openRobot(next: Robot) {
  // Load the text, then clear the old robot's selection, parts and joints.
  const text = await next.load();
  selected = null;
  parts = [];
  joints = [];

  robot = next;
  saved = text; // first, so that a file with a mistake in it is never written over
  source = text;
  broken = true;
  $<HTMLTextAreaElement>('config').value = text;
  showSave(next.save ? `Changes save to ${folder}/${next.name}` : 'Changes are not saved. Use Download to keep them.');

  // Throws if the file is invalid. Its text is already in the editor.
  loadConfig(text);

  // Load the CAD. Skip it if another robot was opened meanwhile.
  const files = await next.cad();
  if (files.length && robot === next) {
    await addFiles(files);
  }
}

const exampleSelect = $<HTMLSelectElement>('example');
for (const { name } of robots) {
  const label = name.replace('.json', '').replaceAll('_', ' ');
  exampleSelect.append(el('option', { value: name, textContent: label }));
}
exampleSelect.onchange = guard(async () => {
  if (mayDiscard()) {
    await openRobot(robots.find((r) => r.name === exampleSelect.value)!);
  } else {
    exampleSelect.value = robot?.name ?? '';
  }
});

$('open').onclick = () => $('files').click();
$<HTMLInputElement>('files').onchange = guard(async () => {
  const input = $<HTMLInputElement>('files');
  const files = [...input.files!];
  input.value = '';
  await addFiles(files);
});

addEventListener('dragover', (e) => {
  e.preventDefault();
  $('view').classList.add('dragging');
});
addEventListener('dragleave', (e) => {
  if (!e.relatedTarget) {
    $('view').classList.remove('dragging');
  }
});

addEventListener('drop', (e) => {
  e.preventDefault();
  $('view').classList.remove('dragging');
  const files = [...(e.dataTransfer?.files ?? [])];
  if (files.length) {
    void guard(() => addFiles(files))();
  }
});

// ---------------------------------------------------------------- controls

// Sections stay open or closed between visits.
for (const section of document.querySelectorAll<HTMLDetailsElement>('aside details')) {
  const title = section.querySelector('summary')!.firstChild!.textContent!.trim();
  const key = `section:${section.id || title}`;
  const state = localStorage.getItem(key);
  if (state) {
    section.open = state === 'open';
  }
  section.addEventListener('toggle', () => localStorage.setItem(key, section.open ? 'open' : 'closed'));
}

$('plan').onclick = guard(makePlan);
$('random').onclick = randomGoal;
$('stop').onclick = () => {
  playing = null;
  clearRefusal();
  velocity = joints.map(() => 0);
  acceleration = joints.map(() => 0);
  showVelocity();
};
$('play').onclick = () => {
  playing = performance.now();
};

$('time').oninput = () => {
  playing = null;
  showTime(Number($<HTMLInputElement>('time').value));
};

$('speed').oninput = () => {
  const speed = Number($<HTMLInputElement>('speed').value);
  $('speed-out').textContent = `${Math.round(speed * 100)}%`;
};

$('fit-piece').onclick = fitPiece;
$('blank-box').onclick = guard(blankBox);
addEventListener('keydown', (e) => {
  if (e.key === 'Escape') {
    view.cancelPick();
  }
});

$('show-shapes').onchange = () => {
  view.setShowShapes($<HTMLInputElement>('show-shapes').checked);
  refresh();
};

$('apply').onclick = guard(() => {
  // A text box always uses plain line feeds; keep the file's own.
  const text = $<HTMLTextAreaElement>('config').value;
  loadConfig(source.includes('\r\n') ? text.replaceAll('\n', '\r\n') : text);
  void save();
});

$('download').onclick = () => {
  const url = URL.createObjectURL(new Blob([source], { type: 'application/json' }));
  const fallback = `${(config.name ?? 'robot').replace(/[^\w-]+/g, '_')}.json`;
  el('a', { href: url, download: robot?.name ?? fallback }).click();
  URL.revokeObjectURL(url);
};

requestAnimationFrame(animate);
if (robots.length) {
  await guard(() => openRobot(robots[0]))();
} else {
  showError(`There are no robot configurations in ${folder}.`);
}
document.body.dataset.ready = 'true';
