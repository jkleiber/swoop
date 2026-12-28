import { defaultUnit, defaultUp, hasFixedUnit, isCad, loadCad, UNITS, type CadPart } from './cad';
import { bodyConfig, checkVisuals, findVisual, type RobotConfig, type Visual } from './config';
import { loadCore, type Joint, type Plan, type Planner } from './core';
import { RobotView } from './scene';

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
let current: number[] = [];
let goal: number[] = [];
let plan: Plan | null = null;
let playing: number | null = null; // timestamp of t = 0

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
        out.textContent = format(goal[i], j);
        refresh();
      };
      return el('label', { className: 'slider' }, el('span', { textContent: j.name, title: j.name }), input, out);
    }),
  );
}

function refresh() {
  const contacts = planner.contacts(current);
  const atGoal = current.every((x, i) => Math.abs(x - goal[i]) < 1e-6);
  const goalContacts = atGoal ? [] : planner.contacts(goal);
  view.setPose(planner.poses(current), contacts);
  view.setGoal(atGoal ? null : planner.poses(goal));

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
          const [a, b] = c.name.split(' and ') as [string, string];
          ((cfg.collision ??= {}).ignore ??= []).push([a, b]);
        }),
      );
      return el('div', { className: 'contact' }, el('span', { textContent: `${c.where}${c.name} ${gap}` }), ignore);
    }),
  );
}

// ---------------------------------------------------------------- motion

function makePlan() {
  const speed = Number($<HTMLInputElement>('speed').value);
  plan = planner.plan({ start: current, goal, velocityScale: speed }, 1 / 240);
  showPlan();
  if (plan.ok) playing = performance.now();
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
  if (!ok) {
    $('status').textContent = `No plan: ${plan.message || plan.status} (after ${solve}).`;
    return;
  }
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
  for (let j = 0; j < n; j++) {
    const a = plan.positions[i * n + j];
    current[j] = a + (x - i) * (plan.positions[k * n + j] - a);
  }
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

function buildParts() {
  const bodies = planner.bodies();
  const missing = new Set<string>();
  for (let b = 0; b < bodies.length; b++)
    for (const v of bodyConfig(config, b).visual ?? []) if (!parts.some((p) => p.file === v.mesh)) missing.add(v.mesh);
  $('cad-hint').textContent = missing.size
    ? `This robot expects ${[...missing].join(', ')}. Drop the files anywhere on the page.`
    : 'Drop STEP, STL, OBJ or glTF files anywhere on the page.';

  $('parts').replaceChildren(
    ...parts.map((part) => {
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
      const box = el('div', { className: 'part' }, el('div', { className: 'part-name', textContent: part.name ? `${part.file}: ${part.name}` : part.file }), row);
      if (!match || !visual) return box;

      const update = (change: Partial<Visual>) => setVisual(part, match.body, change);
      row.append(
        pick('Modelled relative to', [['link', 'from its joint'], ['base', 'in robot position']], visual.frame ?? 'link', (v) => update({ frame: v as Visual['frame'] })),
        pick('Up axis', [['z', 'Z up'], ['y', 'Y up']], visual.up ?? defaultUp(part.file), (v) => update({ up: v as Visual['up'] })),
      );
      if (!hasFixedUnit(part.file))
        row.append(pick('Units', Object.keys(UNITS).map((u) => [u, u]), visual.units ?? defaultUnit(part.file), (v) => update({ units: v as Visual['units'] })));
      const fit = el('button', { className: 'small', textContent: 'Add collision box', title: 'Adds a box around this part to the collision shapes' });
      fit.onclick = guard(() => addCollisionBox(part, match.body));
      row.append(fit);

      const numbers = (label: string, key: 'xyz' | 'rpy', scale: number) =>
        el(
          'div',
          { className: 'numbers' },
          label,
          ...[0, 1, 2].map((axis) => {
            const input = el('input', { type: 'number', step: 'any', ariaLabel: `${label} ${'xyz'[axis]}` });
            input.value = String(+((visual.origin?.[key]?.[axis] ?? 0) * scale).toFixed(4));
            input.onchange = guard(() => {
              const next = [...(visual.origin?.[key] ?? [0, 0, 0])];
              next[axis] = Number(input.value) / scale;
              update({ origin: { ...visual.origin, [key]: next } });
            });
            return input;
          }),
        );
      box.append(numbers('mm', 'xyz', 1000), numbers('degrees', 'rpy', 180 / Math.PI));
      return box;
    }),
  );
}

function addCollisionBox(part: CadPart, body: number) {
  const bounds = view.partBounds(part);
  if (!bounds) return;
  const round = (x: number) => Math.round(x * 1e4) / 1e4;
  const size = [bounds.max.x - bounds.min.x, bounds.max.y - bounds.min.y, bounds.max.z - bounds.min.z].map(round);
  const xyz = [bounds.max.x + bounds.min.x, bounds.max.y + bounds.min.y, bounds.max.z + bounds.min.z].map((v) => round(v / 2));
  editConfig((cfg) => {
    const list = (bodyConfig(cfg, body).collision ??= []);
    const base = (part.name || part.file.replace(/\.[^.]+$/, '')).replaceAll('/', '_');
    let name = base;
    for (let i = 2; list.some((s) => s.name === name); i++) name = `${base} ${i}`;
    list.push({ name, type: 'box', size, origin: { xyz } });
  });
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
$('play').onclick = () => (playing = performance.now());
$('time').oninput = () => {
  playing = null;
  showTime(Number($<HTMLInputElement>('time').value));
};
$('speed').oninput = () => ($('speed-out').textContent = `${Math.round(Number($<HTMLInputElement>('speed').value) * 100)}%`);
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
