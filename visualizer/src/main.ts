import { defaultUnit, defaultUp, hasFixedUnit, isCad, loadCad, UNITS, type CadPart } from './cad';
import { bodyConfig, changeShape, checkVisuals, findVisual, ownerName, shapeList, shapeName, uniqueShapeName, WORLD, type RobotConfig, type ShapeConfig, type Visual } from './config';
import { loadCore, type Joint, type Plan, type Planner } from './core';
import { reframeShape, RobotView } from './scene';

const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;
const el = <K extends keyof HTMLElementTagNameMap>(
  tag: K,
  props: Record<string, unknown> = {},
  ...children: (Node | string)[]
) => {
  const e = Object.assign(document.createElement(tag), props);
  e.append(...children);
  return e;
};

const examples = import.meta.glob<string>('../../examples/*.json', { query: '?raw', import: 'default' });
const exampleCad = import.meta.glob<string>('../../examples/cad/**/*', { query: '?url', import: 'default' });

const core = await loadCore();
const view = new RobotView($('view'));

let planner: Planner;
let config: RobotConfig;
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
  const loaded = core.load(json);
  if (loaded.error !== undefined) throw new Error(loaded.error);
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
  $<HTMLTextAreaElement>('config').value = json.trim();
  view.setRobot(planner.bodies().length, planner.shapes());
  buildJoints();
  showPlan();
  placeParts();
  clearError();
}

/** Applies an edit made through the UI, and reflects it in the JSON editor. */
function editConfig(edit: (c: RobotConfig) => void) {
  const next = structuredClone(config);
  edit(next);
  loadConfig(JSON.stringify(next, null, 2));
}

const clamp = (x: number, j: Joint) => Math.min(Math.max(x, j.lower), j.upper);
const format = (x: number, j: Joint) =>
  j.type === 'linear' ? `${x.toFixed(3)} m` : `${((x * 180) / Math.PI).toFixed(1)}°`;

function buildJoints() {
  $('joints').replaceChildren(
    ...joints.map((j, i) => {
      const out = el('output', { textContent: format(goal[i], j) });
      const input = el('input', { type: 'range', min: String(j.lower), max: String(j.upper), step: 'any' });
      input.value = String(goal[i]);
      input.oninput = () => {
        goal[i] = Number(input.value);
        clearRefusal();
        out.textContent = format(goal[i], j);
        refresh();
      };
      return el('label', { className: 'slider' }, el('span', { textContent: j.name, title: j.name }), input, out);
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
  $('velocities').querySelectorAll('input').forEach((e, i) => (e.value = String(velocity[i])));
  $('velocities').querySelectorAll('output').forEach((e, i) => (e.textContent = `${format(velocity[i], joints[i])}/s`));
}

function refresh() {
  const contacts = planner.contacts(current);
  const atGoal = current.every((x, i) => Math.abs(x - goal[i]) < 1e-6);
  const goalContacts = atGoal ? [] : planner.contacts(goal);
  view.setPose(planner.poses(current), contacts);
  view.setGoal(atGoal ? null : planner.poses(goal), refused || goalContacts.some((c) => c.distance <= 0));

  const rows = [
    ...contacts.map((c) => ({ ...c, where: '' })),
    ...goalContacts.map((c) => ({ ...c, where: 'At the goal: ' })),
  ].filter((c, i, all) => all.findIndex((o) => o.name === c.name) === i);
  if (!rows.length) {
    $('contacts').replaceChildren(el('p', { className: 'muted', textContent: 'Clear at the current pose and the goal.' }));
    return;
  }
  $('contacts').replaceChildren(
    ...rows.map((c) => {
      const gap = c.distance < 0 ? `overlap by ${(-c.distance * 1000).toFixed(0)} mm` : `${(c.distance * 1000).toFixed(0)} mm apart, inside the margin`;
      const ignore = el('button', { className: 'small', textContent: 'Ignore pair', title: 'Never check these two shapes against each other' });
      ignore.onclick = guard(() =>
        editConfig((cfg) => {
          // "body/shape and body/shape", where a shape's own name may contain " and ".
          const a = `${c.name.split('/')[0]}/${c.shapeA}`;
          const b = c.name.slice(a.length + ' and '.length);
          ((cfg.collision ??= {}).ignore ??= []).push([a, b]);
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
  const reason = `${(p.message || p.status).replace(/^ran out of time: /, '')}. ${moving ? 'Finishing the previous move.' : 'The arm has not moved.'}`;
  $('infeasible').replaceChildren(el('strong', { textContent: title }), reason);
  $('infeasible').hidden = false;
  $('status').textContent = `${title} (after ${(p.solveTime * 1000).toFixed(0)} ms).`;
  $('status').className = 'bad';
}

/** The goal, start or robot changed, so the last answer no longer applies. */
function clearRefusal() {
  if (!refused) return;
  refused = false;
  $('infeasible').hidden = true;
  $('status').className = '';
  if (!plan?.ok) $('status').textContent = 'Set a goal, then move to it.';
}

function makePlan() {
  clearRefusal();
  const speed = Number($<HTMLInputElement>('speed').value);
  const next = planner.plan(
    { start: current, startVelocity: velocity, startAcceleration: acceleration, goal, velocityScale: speed },
    1 / 240,
  );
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
  $<HTMLButtonElement>('play').disabled = time.disabled = !ok;
  time.max = String(plan?.duration || 1);
  time.value = '0';
  $('time-out').textContent = '0.00 s';
  $('peaks').hidden = !ok;
  if (!plan) {
    $('status').textContent = 'Set a goal, then move to it.';
    return;
  }
  const solve = `${(plan.solveTime * 1000).toFixed(0)} ms`;
  const near = plan.closestPair && plan.minDistance < 0.05
    ? ` Closest approach ${(plan.minDistance * 1000).toFixed(0)} mm, between ${plan.closestPair}.`
    : '';
  $('status').textContent = plan.duration === 0 ? 'Already at the goal.' : `${plan.duration.toFixed(2)} s move, planned in ${solve}.${near}`;

  const columns = [
    ['Speed', plan.peaks.velocity],
    ['Accel', plan.peaks.acceleration],
    ['Volts', plan.peaks.voltage],
    ['Stator', plan.peaks.statorCurrent],
    ['Supply', plan.peaks.supplyCurrent],
  ] as const;
  const used = columns.filter(([, v]) => v.some((x) => x > 0));
  $('peaks').replaceChildren(
    el('thead', {}, el('tr', {}, el('th', { textContent: 'Peak, % of limit' }), ...used.map(([n]) => el('th', { textContent: n })))),
    el(
      'tbody',
      {},
      ...joints.map((j, i) =>
        el('tr', {}, el('th', { textContent: j.name }), ...used.map(([, v]) => el('td', { textContent: v[i] > 0 ? String(Math.round(v[i] * 100)) : '–' }))),
      ),
    ),
  );
}

function showTime(t: number) {
  if (!plan?.ok) return;
  const n = joints.length;
  const last = plan.positions.length / n - 1;
  const x = Math.min(t / plan.period, last);
  const i = Math.min(Math.floor(x), Math.max(last - 1, 0));
  const k = Math.min(i + 1, last);
  const at = (samples: Float64Array) =>
    joints.map((_, j) => samples[i * n + j] + (x - i) * (samples[k * n + j] - samples[i * n + j]));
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
  if (playing === null || !plan?.ok) return;
  const t = Math.min((now - playing) / 1000, plan.duration);
  showTime(Math.max(t, 0));
  if (t >= plan.duration) playing = null;
}

function randomGoal() {
  for (let i = 0; i < 1000; i++) {
    goal = joints.map((j) => j.lower + Math.random() * (j.upper - j.lower));
    if (!planner.contacts(goal).length) break;
  }
  clearRefusal();
  buildJoints();
  refresh();
}

// ---------------------------------------------------------------- CAD

function placeParts() {
  const zero = planner.poses(joints.map(() => 0));
  const placed = parts.flatMap((part) => {
    const match = findVisual(config, part.file, part.name);
    return match ? [{ part, ...match }] : [];
  });
  view.setParts(placed, zero);
  buildParts();
  buildShapes();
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
      list.splice(list.indexOf(existing.visual), 1, ...siblings.map((s) => ({ ...structuredClone(existing.visual), part: s.name })));
    }
    const found = findVisual(cfg, part.file, part.name);
    if (found) {
      const list = bodyConfig(cfg, found.body).visual!;
      list.splice(list.indexOf(found.visual), 1);
    }
    if (body === null) return;
    const base: Visual = found?.visual ?? {
      mesh: part.file,
      ...(siblings.length > 1 ? { part: part.name, frame: 'base' as const } : {}),
    };
    (bodyConfig(cfg, body).visual ??= []).push({ ...base, ...change });
  });
}

const partKey = (p: CadPart) => `part\n${p.file}\n${p.name}`;
const shapeKey = (owner: number, name: string) => `shape\n${owner}\n${name}`;

/** Every collision shape in the configuration, obstacles last. */
const allShapes = () =>
  [...config.stages.map((_, i) => i + 1), 0, WORLD]
    .sort((a, b) => (a === WORLD ? 1 : b === WORLD ? -1 : a - b))
    .flatMap((owner) =>
      ((owner === WORLD ? config.obstacles : bodyConfig(config, owner).collision) ?? []).map((shape, index) => ({ owner, shape, index, name: shapeName(shape, index) })),
    );

function select(key: string | null) {
  selected = key;
  const shape = allShapes().find((s) => shapeKey(s.owner, s.name) === key);
  view.select(
    parts.find((p) => partKey(p) === key) ??
      (shape ? { body: Math.max(shape.owner, 0), name: shape.name, obstacle: shape.owner === WORLD } : null),
  );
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
    if (e.target !== name && selected !== key && box.isConnected && !rebuilding) select(key);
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
  if (focused >= 0) controls()[focused]?.focus({ preventScroll: true });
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
        setTimeout(guard(() => {
          if (input.value !== '') change(values.map((v, i) => (i === axis ? Number(input.value) / scale : v)));
        }));
      return input;
    }),
  );
}

const DEGREES = 180 / Math.PI;

function buildShapes() {
  const owners = [...planner.bodies().map((name, i): [number, string] => [i, name]), [WORLD, 'world (obstacle)'] as [number, string]];
  replaceCards(
    $('shapes'),
    allShapes().map(({ owner, shape, index, name }) => {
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
        setTimeout(guard(() => {
          const next = rename.value.trim();
          if (next === name) return;
          if (!next || next.includes('/')) {
            buildShapes();
            throw new Error('A collision shape needs a name without "/".');
          }
          update({ name: next });
        }));
      const body = el('select', { ariaLabel: 'Moves with', title: 'Moves with' }, ...owners.map(([o, text]) => el('option', { value: String(o), textContent: text })));
      body.value = String(owner);
      body.onchange = guard(() => {
        const to = Number(body.value);
        edit({ owner: to, shape: reframeShape({ ...shape, name }, planner.poses(current), Math.max(owner, 0), Math.max(to, 0)) });
      });
      const remove = el('button', { className: 'small remove', textContent: 'Remove', ariaLabel: `Remove ${name}` });
      remove.onclick = guard(() => edit(null));

      const zero = [0, 0, 0];
      const origin = (key: 'xyz' | 'rpy') => (v: number[]) => update({ origin: { ...shape.origin, [key]: v } });
      const radius = (label: string) => numbers(label, [shape.radius ?? 0], 1000, ([v]) => update({ radius: v }));
      const fields =
        shape.type === 'box'
          ? [
              numbers('size mm', shape.size!, 1000, (size) => update({ size })),
              numbers('centre mm', shape.origin?.xyz ?? zero, 1000, origin('xyz')),
              numbers('degrees', shape.origin?.rpy ?? zero, DEGREES, origin('rpy')),
              ...(shape.radius ? [radius('padding mm')] : []),
            ]
          : shape.type === 'capsule'
            ? [
                numbers('from mm', shape.from!, 1000, (from) => update({ from })),
                numbers('to mm', shape.to!, 1000, (to) => update({ to })),
                radius('radius mm'),
              ]
            : [numbers('centre mm', shape.center ?? zero, 1000, (center) => update({ center })), radius('radius mm')];
      return card(
        'shape',
        shapeKey(owner, name),
        `${ownerName(config, owner)}: ${name}`,
        el('div', { className: 'fields' }, el('div', { className: 'row' }, rename, body), ...fields),
        remove,
      );
    }),
  );
}

function buildParts() {
  const bodies = planner.bodies();
  const missing = new Set<string>();
  for (let b = 0; b < bodies.length; b++)
    for (const v of bodyConfig(config, b).visual ?? []) if (!parts.some((p) => p.file === v.mesh)) missing.add(v.mesh);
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
      if (!match) box.append(el('p', { className: 'hint', textContent: 'Not in the 3D view until you choose what it moves with.' }));
      if (!match || !visual) return box;

      const update = (change: Partial<Visual>) => setVisual(part, match.body, change);
      row.append(
        pick('Modelled relative to', [['link', 'from its joint'], ['base', 'in robot position']], visual.frame ?? 'link', (v) => update({ frame: v as Visual['frame'] })),
        pick('Up axis', [['z', 'Z up'], ['y', 'Y up']], visual.up ?? defaultUp(part.file), (v) => update({ up: v as Visual['up'] })),
      );
      if (!hasFixedUnit(part.file))
        row.append(pick('Units', Object.keys(UNITS).map((u) => [u, u]), visual.units ?? defaultUnit(part.file), (v) => update({ units: v as Visual['units'] })));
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
  if (!bounds) return;
  const pair = [0, 1, 2].map((i) => [bounds.min.getComponent(i), bounds.max.getComponent(i)]);
  const name = (part.name || part.file.replace(/\.[^.]+$/, '')).replaceAll('/', '_');
  addBox(body, name, pair.map(([a, b]) => b - a), pair.map(([a, b]) => (a + b) / 2));
}

/** Adds a box, selects it, and leaves its name ready to type over. */
function addBox(owner: number, base: string, size: number[], xyz: number[]) {
  const round = (v: number[]) => v.map((x) => Math.round(x * 1e4) / 1e4 + 0);
  editConfig((cfg) => {
    const name = uniqueShapeName(cfg, owner, base);
    shapeList(cfg, owner).push({ name, type: 'box', size: round(size), origin: { xyz: round(xyz) } });
    selected = shapeKey(owner, name);
  });
  document.querySelector('.card.selected')?.scrollIntoView({ block: 'nearest' });
  document.querySelector<HTMLInputElement>('.card.selected input')?.select();
}

function showPicking(on: boolean) {
  $('fit-piece').setAttribute('aria-pressed', String(on));
  $('fit-hint').hidden = !on;
}

function fitPiece() {
  if ($('fit-piece').getAttribute('aria-pressed') === 'true') return view.cancelPick();
  view.pickPiece((piece) => {
    showPicking(false);
    if (piece) void guard(() => addCollisionBox(piece.part, piece.body, piece.bounds))();
  });
  showPicking(true);
}

/** On the stage of whatever is selected, or the base. */
function blankBox() {
  const shape = allShapes().find((s) => shapeKey(s.owner, s.name) === selected);
  const part = parts.find((p) => partKey(p) === selected);
  addBox(shape?.owner ?? (part && findVisual(config, part.file, part.name)?.body) ?? 0, 'box', [0.1, 0.1, 0.1], [0, 0, 0]);
}

// ---------------------------------------------------------------- files

async function addFiles(files: File[]) {
  clearError();
  const configs = files.filter((f) => /\.json$/i.test(f.name));
  const cad = files.filter((f) => isCad(f.name));
  const other = files.filter((f) => !configs.includes(f) && !cad.includes(f));
  if (configs.length > 1) throw new Error('Open one configuration at a time.');
  const problems: string[] = other.map((f) => `${f.name} is not a supported file type`);
  for (const f of cad) {
    try {
      const loaded = await loadCad(f.name, await f.arrayBuffer());
      parts = [...parts.filter((p) => p.file !== f.name), ...loaded];
    } catch (e) {
      problems.push(`${f.name}: ${e instanceof Error ? e.message : e}`);
    }
  }
  if (configs.length) loadConfig(await configs[0].text());
  else placeParts();
  if (problems.length) throw new Error(problems.join('. '));
}

async function openExample(path: string) {
  selected = null;
  parts = [];
  joints = [];
  loadConfig(await examples[path]());
  const folder = path.replace('/examples/', '/examples/cad/').replace(/\.json$/, '/');
  const files = await Promise.all(
    Object.entries(exampleCad)
      .filter(([p]) => p.startsWith(folder))
      .map(async ([p, url]) => new File([await (await fetch(await url())).arrayBuffer()], p.slice(folder.length))),
  );
  if (files.length) await addFiles(files);
}

const exampleSelect = $<HTMLSelectElement>('example');
exampleSelect.append(
  ...Object.keys(examples).map((p) => el('option', { value: p, textContent: p.split('/').pop()!.replace('.json', '').replaceAll('_', ' ') })),
);
exampleSelect.onchange = guard(() => openExample(exampleSelect.value));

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
  if (!e.relatedTarget) $('view').classList.remove('dragging');
});
addEventListener('drop', (e) => {
  e.preventDefault();
  $('view').classList.remove('dragging');
  const files = [...(e.dataTransfer?.files ?? [])];
  if (files.length) void guard(() => addFiles(files))();
});

// ---------------------------------------------------------------- controls

$('plan').onclick = guard(makePlan);
$('random').onclick = randomGoal;
$('stop').onclick = () => {
  playing = null;
  clearRefusal();
  velocity = joints.map(() => 0);
  acceleration = joints.map(() => 0);
  showVelocity();
};
$('play').onclick = () => (playing = performance.now());
$('time').oninput = () => {
  playing = null;
  showTime(Number($<HTMLInputElement>('time').value));
};
$('speed').oninput = () => ($('speed-out').textContent = `${Math.round(Number($<HTMLInputElement>('speed').value) * 100)}%`);
$('fit-piece').onclick = fitPiece;
$('blank-box').onclick = guard(blankBox);
addEventListener('keydown', (e) => e.key === 'Escape' && view.cancelPick());
$('show-shapes').onchange = () => {
  view.setShowShapes($<HTMLInputElement>('show-shapes').checked);
  refresh();
};
$('apply').onclick = guard(() => loadConfig($<HTMLTextAreaElement>('config').value));
$('download').onclick = () => {
  const url = URL.createObjectURL(new Blob([$<HTMLTextAreaElement>('config').value], { type: 'application/json' }));
  el('a', { href: url, download: `${(config.name ?? 'robot').replace(/[^\w-]+/g, '_')}.json` }).click();
  URL.revokeObjectURL(url);
};

requestAnimationFrame(animate);
await guard(() => openExample(exampleSelect.value))();
document.body.dataset.ready = 'true';
