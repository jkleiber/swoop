// Drives the built app in headless Chrome: planning, CAD assembly and
// collision editing. Usage: npm run build && npm test
// Uses the browser installed by `npm run test:setup`, or the one named by CHROME
// (Puppeteer needs a recent version). Set SCREENSHOTS to a folder to keep images.
import assert from 'node:assert/strict';
import { cpSync, globSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { fileURLToPath } from 'node:url';
import puppeteer from 'puppeteer-core';
import { preview } from 'vite';

const root = fileURLToPath(new URL('..', import.meta.url));
const chrome = process.env.CHROME ?? globSync('../.tools/browser/chrome-headless-shell/*/*/chrome-headless-shell', { cwd: root }).map((p) => root + p)[0];
assert(chrome, 'No browser: run "npm run test:setup" or set CHROME');

// Edits are saved to disk, so work on a copy of the examples.
const folder = mkdtempSync(`${tmpdir()}/trajopt-`);
// The configurations are the tests' own, as the examples are there to be edited.
const robots = new URL('../../core/tests/robots/', import.meta.url);
cpSync(robots, folder, { recursive: true });
cpSync(new URL('../../examples/cad', import.meta.url), `${folder}/cad`, { recursive: true });
process.env.TRAJOPT_ROBOTS = folder;

const server = await preview({ root, preview: { port: 0, host: '127.0.0.1' }, logLevel: 'error' });
const browser = await puppeteer.launch({
  executablePath: chrome,
  headless: true,
  pipe: true, // no port file, which some Chrome setups cannot write
  timeout: 15000,
  args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--no-first-run'],
});

try {
  // Open a page. readConfig() parses JSON with comments.
  const page = await browser.newPage();
  await page.setViewport({ width: 1390, height: 800 });
  page.setDefaultTimeout(15000);
  await page.evaluateOnNewDocument(() => {
    window.readConfig = (text) => JSON.parse(text.replace(/("(?:\\.|[^"\\])*")|\/\/[^\n]*|\/\*[\s\S]*?\*\//g, '$1'));
  });

  // Collect browser errors, which are checked at the end.
  const problems = [];
  page.on('pageerror', (e) => problems.push(String(e)));
  page.on('console', (m) => m.type() === 'error' && problems.push(m.text()));

  const shot = async (name) => process.env.SCREENSHOTS && page.screenshot({ path: `${process.env.SCREENSHOTS}/${name}.png` });
  const text = (selector) => page.$eval(selector, (e) => e.textContent);
  const config = () => page.$eval('#config', (e) => readConfig(e.value));
  const errorText = () => page.$eval('#error', (e) => (e.hidden ? '' : e.textContent));

  const setSlider = (selector, value) =>
    page.$eval(
      selector,
      (e, v) => {
        e.value = v;
        e.dispatchEvent(new Event('input'));
      },
      String(value),
    );
  const goal = async (...q) => {
    for (const [i, v] of q.entries()) {
      await setSlider(`#joints .slider:nth-child(${i + 1}) input`, v);
    }
  };

  const drop = (files) =>
    page.evaluate(
      async (list) => {
        const data = new DataTransfer();
        for (const f of list) {
          data.items.add(new File([Uint8Array.from(atob(f.data), (c) => c.charCodeAt(0))], f.name));
        }
        dispatchEvent(new DragEvent('drop', { dataTransfer: data, bubbles: true, cancelable: true }));
      },
      files.map((f) => ({ name: f.name, data: Buffer.from(f.data).toString('base64') })),
    );
  const partRow = (name) => `xpath/.//div[contains(concat(" ", @class, " "), " part ")][button[@class="card-name" and text()="${name}"]]`;
  const choose = async (part, label, value) => {
    const row = await page.waitForSelector(partRow(part));
    await (await row.$(`select[aria-label="${label}"]`)).select(value);
  };
  const near = (actual, expected, what) => actual.forEach((x, i) => assert(Math.abs(x - expected[i]) < 2e-4, `${what}: got ${actual}, expected ${expected}`));

  await page.goto(server.resolvedUrls.local[0]);
  await page.waitForSelector('body[data-ready]', { timeout: 20000 });
  assert.equal(await errorText(), '');
  assert.equal((await page.$$('.part')).length, 5, 'example CAD is loaded');
  await shot('1-loaded');

  // Selecting a part in the panel lights it up in the 3D view.
  const highlighted = async () => {
    await page.evaluate(() => new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(r))));

    const png = await page.screenshot({ encoding: 'base64', clip: { x: 460, y: 0, width: 930, height: 800 } });
    return page.evaluate(async (data) => {
      const image = await createImageBitmap(await (await fetch(`data:image/png;base64,${data}`)).blob());
      const context = new OffscreenCanvas(image.width, image.height).getContext('2d');
      context.drawImage(image, 0, 0);
      const { data: p } = context.getImageData(0, 0, image.width, image.height);

      // Count pixels in the cyan highlight colour, and average their positions.
      let count = 0;
      let x = 0;
      let y = 0;
      for (let i = 0; i < p.length; i += 4) {
        if (p[i + 1] - p[i] > 90 && p[i + 2] - p[i] > 90) {
          count++;
          x += (i / 4) % image.width;
          y += Math.floor(i / 4 / image.width);
        }
      }
      return { count, x: x / count, y: y / count };
    }, png);
  };

  // Click each part: it must be highlighted, at a different place each time.
  const names = await page.$$('.part .card-name');
  assert((await highlighted()).count < 50, 'nothing highlighted at first');
  const spots = [];
  for (const [i, name] of names.entries()) {
    await name.click();
    spots.push(await highlighted());
    assert(spots[i].count > 300, `part ${i} is highlighted: ${JSON.stringify(spots[i])}`);
    assert.equal((await page.$$('.part.selected')).length, 1);
    await shot(`1-selected-${i}`);
  }
  assert(new Set(spots.map((s) => `${Math.round(s.x)},${Math.round(s.y)}`)).size === names.length, 'each part lights up its own place');
  await names.at(-1).click();
  assert((await highlighted()).count < 50, 'clicking again clears it');

  // Editing a part selects it, and the selection outlives the rebuilt panel.
  await page.$eval('.part input', (e) => {
    e.focus();
    e.value = '5';
    e.dispatchEvent(new Event('change'));
  });
  assert.equal(await page.$$eval('.part', (l) => l.findIndex((e) => e.classList.contains('selected'))), 0);
  assert((await highlighted()).count > 300, 'still highlighted after an edit');
  await page.$eval('.part input', (e) => {
    e.value = '0';
    e.dispatchEvent(new Event('change'));
  });
  await page.click('.part .card-name');

  // Edits are saved to the robot's own file, changing nothing else in it.
  const path = `${folder}/elevator_arm.json`;
  const disk = () => readFileSync(path, 'utf8');
  const original = readFileSync(new URL('elevator_arm.json', robots), 'utf8');
  const status = (pattern) => page.waitForFunction((p) => new RegExp(p).test(document.getElementById('save').textContent), {}, pattern);
  const button = async (label) => page.$$eval('#save button', (l, t) => l.find((b) => b.textContent === t).click(), label);

  await status('^Saved to .*/elevator_arm\\.json');
  writeFileSync(path, original);
  await page.reload();
  await page.waitForSelector('body[data-ready]');
  await page.click('#blank-box');
  await status('^Saved to');

  // Only two lines may differ: the box and the comma before it.
  const lines = original.split('\n');
  assert.deepEqual(
    disk()
      .split('\n')
      .filter((l) => !lines.includes(l)).length,
    2,
    'the new box, and a comma on the line before',
  );
  assert.match(disk(), /\/\/ Two-stage cascade elevator/, 'comments are kept');

  // The box must still be there after a reload.
  await page.reload();
  await page.waitForSelector('body[data-ready]');
  assert(await page.$('[aria-label="Remove box"]'), 'the box is still there after a reload');

  // A file changed by something else is not overwritten without asking.
  const outside = disk().replace('"Elevator arm"', '"Edited elsewhere"');
  writeFileSync(path, outside);

  // "Overwrite it" must write this page's version.
  await page.click('[aria-label="Remove box"]');
  await status('changed outside this page');
  assert.equal(disk(), outside);
  await button('Overwrite it');
  await status('^Saved to');
  assert.equal(disk(), original, 'removing the box restores the file exactly');

  // "Load the file" must load the version on disk.
  writeFileSync(path, outside);
  await page.click('#blank-box');
  await status('changed outside this page');
  await shot('1-conflict');
  await button('Load the file');
  await status('^Saved to');
  assert.equal((await config()).name, 'Edited elsewhere');
  await page.click('[aria-label="Remove box"]');
  await status('^Saved to');
  await page.waitForFunction(() => document.getElementById('save').textContent.startsWith('Saved to'));

  // Every section collapses, and stays that way after a reload.
  const sections = () => page.$$eval('.section', (l) => l.map((e) => e.open));
  assert.deepEqual(await sections(), [true, true, true, true, true, true, false]);
  for (const s of await page.$$('.section[open] > summary')) {
    await s.click();
  }
  assert.deepEqual(await sections(), Array(7).fill(false));
  await shot('1-collapsed');

  // Browsers report the change a moment later.
  await page.waitForFunction(() => Object.entries(localStorage).filter(([k, v]) => k.startsWith('section:') && v === 'closed').length >= 6);
  await page.reload();
  await page.waitForSelector('body[data-ready]');
  assert.deepEqual(await sections(), Array(7).fill(false));

  // Adding a box opens its section to show it.
  await page.$eval('#blank-box', (e) => e.click());
  assert.deepEqual(await sections(), [false, false, false, false, true, false, false]);
  await page.click('.shape.selected .remove');
  await status('^Saved to');

  for (const [i, s] of (await page.$$('.section > summary')).entries()) {
    if (i !== 4 && i !== 6) {
      await s.click();
    }
  }
  assert.deepEqual(await sections(), [true, true, true, true, true, true, false]);

  // Joint limits are edited in degrees and stored in radians.
  const enter = async (label, value, key = 'Tab') => {
    await page.click(`[aria-label="${label}"]`);
    await page.$eval(`[aria-label="${label}"]`, (e) => e.select());
    await page.keyboard.type(String(value));
    await page.keyboard.press(key);
  };
  const shown = (label) => page.$eval(`[aria-label="${label}"]`, (e) => Number(e.value));
  const stored = async () => (await config()).stages.find((s) => s.name === 'shoulder').limits;

  // Change the minimum position. The goal slider's range must change too.
  assert.equal((await page.$$('#limits input')).length, 12, 'three driven joints; the carriage follows');
  assert.equal(await shown('shoulder max'), 257.831);
  const unlimited = disk();
  await enter('shoulder min', -126);
  await page.waitForFunction(() => document.querySelector('#joints .slider:nth-child(2) input').min < -2.19);
  assert.deepEqual((await stored()).position, [-2.199115, 4.5]);
  assert.equal(await page.evaluate(() => document.activeElement.ariaLabel), 'shoulder max', 'Tab carries on');
  await status('^Saved to');
  assert.match(disk(), /"position": \[-2\.199115, 4\.5\], "velocity": 6\.0/);

  // Change a speed limit, and a limit in metres.
  await enter('shoulder speed', 180);
  await page.waitForFunction(() => readConfig(document.getElementById('config').value).stages[2].limits.velocity === 3.141593);
  await enter('elevator max', 0.5);
  await page.waitForFunction(() => readConfig(document.getElementById('config').value).stages[0].limits.position[1] === 0.5);

  // Goals can be typed as well as dragged.
  await enter('elevator goal', 0.45, 'Enter');
  await enter('shoulder goal', -102);
  const sliders = () => page.$$eval('#joints input[type=range]', (l) => l.map((e) => Number(e.value)));
  near(await sliders(), [0.45, (-102 * Math.PI) / 180, 0], 'sliders follow typed goals');
  assert.equal(await shown('shoulder goal'), -102);
  await shot('1-limits');

  await page.click('#plan');
  assert.match(await text('#status'), /s move, planned in/);

  // Refuse 300°, but accept 257.83°, the limit as displayed.
  await enter('shoulder goal', 300);
  assert.match(await errorText(), /shoulder goes from -126\.0° to 257\.8°/);
  assert.equal(await shown('shoulder goal'), -102, 'a goal out of range is refused');
  await enter('shoulder goal', 257.83);
  assert.equal(await errorText(), '');

  // Moving the slider must update the number box.
  await setSlider('[aria-label="shoulder goal slider"]', 1);
  assert.equal(await shown('shoulder goal'), 57.296, 'the box follows the slider');

  // No box is too narrow for its number, even three decimals of a large one.
  await setSlider('[aria-label="shoulder goal slider"]', -2.0943951);
  const clipped = await page.$$eval('#limits input, #joints input[type=number], .shape.selected input', (l) =>
    l.filter((e) => e.scrollWidth > e.clientWidth).map((e) => `${e.ariaLabel} ${e.value}`),
  );
  assert.deepEqual(clipped, []);

  // An impossible range is refused and the old value comes back.
  await enter('shoulder min', 300);
  await page.waitForFunction(() => !document.getElementById('error').hidden);
  assert.equal(await shown('shoulder min'), -126);
  assert.equal((await stored()).position[0], -2.199115);

  await page.$eval(
    '#config',
    (e, v) => {
      e.value = v;
      document.getElementById('apply').click();
    },
    unlimited,
  );
  await status('^Saved to');
  await page.reload(); // back to the starting pose
  await page.waitForSelector('body[data-ready]');

  // A mistake is never saved, and other web sites cannot write.
  const beforeMistake = disk();
  const valid = await page.$eval('#config', (e) => e.value);
  await page.$eval('#config', (e) => {
    e.value = e.value.replace('"axis"', '"axes"');
    document.getElementById('apply').click();
  });
  assert.match(await errorText(), /axes: unknown field/);
  assert.equal(disk(), beforeMistake);

  await page.$eval(
    '#config',
    (e, v) => {
      e.value = v;
      document.getElementById('apply').click();
    },
    valid,
  );

  // PUT requests with a wrong origin, bad JSON or an unknown file must be refused.
  const url = `${server.resolvedUrls.local[0]}robots/`;
  const put = (name, origin, text) =>
    fetch(url + name, {
      method: 'PUT',
      headers: { 'content-type': 'application/json', ...(origin && { origin }) },
      body: JSON.stringify({ base: beforeMistake, text }),
    }).then((r) => r.status);
  assert.equal(await put('elevator_arm.json', 'http://elsewhere.example', beforeMistake), 403);
  assert.equal(await put('elevator_arm.json', null, beforeMistake), 403);
  assert.equal(await put('elevator_arm.json', new URL(url).origin, '{ nope'), 400);
  assert.equal(await put('new.json', new URL(url).origin, beforeMistake), 404);
  assert.equal(await put('..%2Fpackage.json', new URL(url).origin, beforeMistake), 404);
  assert.equal(disk(), beforeMistake);

  // A file that is already broken can be corrected, but not edited around.
  writeFileSync(`${folder}/six_axis.json`, readFileSync(`${folder}/six_axis.json`, 'utf8').replace('"stages"', '"stagez"'));
  const broken = readFileSync(`${folder}/six_axis.json`, 'utf8');
  await page.select('#example', 'six_axis.json');
  await page.waitForFunction(() => /stagez/.test(document.getElementById('error').textContent));
  await page.click('#blank-box');
  assert.match(await errorText(), /Correct the configuration first/);
  assert.equal(readFileSync(`${folder}/six_axis.json`, 'utf8'), broken);

  // Fix the mistake in the editor. It must save.
  await page.$eval('#config', (e) => {
    e.value = e.value.replace('"stagez"', '"stages"');
    document.getElementById('apply').click();
  });
  await status('^Saved to .*/six_axis\\.json');
  assert.match(readFileSync(`${folder}/six_axis.json`, 'utf8'), /"stages"/);

  await page.select('#example', 'elevator_arm.json');
  await page.waitForFunction(() => document.querySelectorAll('.part').length === 5);

  // Plan a move and play it to the end.
  await goal(0.6, 1.2, -0.8);
  await page.click('#plan');
  assert.match(await text('#status'), /s move, planned in \d+ ms/);
  await page.waitForFunction(() => {
    const t = document.getElementById('time');
    return Number(t.value) >= Number(t.max) - 1e-9;
  });
  assert.match(await text('#contacts'), /Clear/);
  await shot('2-moved');

  // Retargeting mid-move carries the speed over, and a refused goal does not
  // interrupt the move. One evaluate each, so the animation cannot run between.
  const retarget = (time, ...q) =>
    page.evaluate(
      (time, q) => {
        const byId = (id) => document.getElementById(id);
        const set = (e, v) => {
          e.value = v;
          e.dispatchEvent(new Event('input'));
        };
        const read = () => [...document.querySelectorAll('#velocities input')].map((e) => Number(e.value));
        if (time !== null) {
          set(byId('time'), time * Number(byId('time').max));
        }
        const before = read();
        document.querySelectorAll('#joints input[type=range]').forEach((e, i) => set(e, q[i]));
        byId('plan').click();
        const status = byId('status').textContent;
        if (time !== null) {
          set(byId('time'), 0);
        }
        return { before, after: read(), status };
      },
      time,
      q,
    );

  // Replan at 40% of a move. The velocity must not change.
  const moved = await retarget(0.4, 0.2, 0.3, 0.5);
  assert.match(moved.status, /s move, planned in/);
  assert(
    moved.before.some((v) => Math.abs(v) > 0.1),
    'arm is moving when retargeted',
  );
  near(moved.after, moved.before, 'velocity across a replan');

  // Refuse a colliding goal during playback. The motion must continue.
  await page.click('#play');
  assert.match((await retarget(null, 0, -1.4, 0)).status, /No feasible trajectory/);
  assert.match(await text('#infeasible'), /collide at the goal\. Finishing the previous move/);
  await page.waitForFunction(() => {
    const t = document.getElementById('time');
    return Number(t.value) >= Number(t.max) - 1e-9;
  });

  // A start velocity set by hand is used too.
  await page.$eval('#start', (e) => {
    e.open = true;
  });
  await setSlider('#velocities .slider:nth-child(2) input', -0.5);
  await goal(0.6, 1.2, -0.8);
  await page.click('#plan');
  assert.match(await text('#status'), /s move, planned in/);
  await setSlider('#time', 0);
  near(await page.$$eval('#velocities input', (l) => l.map((e) => Number(e.value))), [0, -0.5, 0], 'hand-set start velocity');
  await shot('2-start-velocity');

  // A clear goal can still be out of reach: here, no room left to stop.
  await setSlider('#time', 1e9);
  await setSlider('#velocities .slider:nth-child(1) input', 2);
  await goal(0.2, 1.2, -0.8);
  await page.click('#plan');
  assert.match(await text('#infeasible'), /elevator is moving too fast at the start to stop within its range/);
  await shot('3-infeasible');
  await page.click('#stop');
  assert(await page.$eval('#infeasible', (e) => e.hidden));

  // A colliding goal is refused, and the pair can be ignored from the UI.
  await goal(0.0, -1.4, 0);
  assert.match(await text('#contacts'), /At the goal: .*shoulder\/tube/);
  await page.click('#plan');
  assert.match(await text('#status'), /No feasible trajectory/);
  assert(
    await page.$eval('#infeasible', (e) => {
      const r = e.getBoundingClientRect();
      return e.contains(document.elementFromPoint(r.x + r.width / 2, r.y + r.height / 2));
    }),
    'the refusal is on screen',
  );
  assert.match(await text('#infeasible'), /collide at the goal\. The arm has not moved/);
  await shot('3-collision');

  // Setting a new goal must hide the failure message.
  await goal(0.1, 1, 0);
  assert(await page.$eval('#infeasible', (e) => e.hidden), 'a new goal clears it');

  // Click "Ignore pair". It must add one ignore rule.
  await goal(0.0, -1.4, 0);
  const ignoredBefore = (await config().catch(() => null))?.collision.ignore.length ?? 1;
  await page.click('#contacts button');
  assert.equal((await config()).collision.ignore.length, ignoredBefore + 1);

  // Ignored pairs are listed, highlight their shapes, and can be checked again.
  const ignored = () => page.$$eval('#ignored .card-name', (l) => l.map((e) => e.textContent));
  assert.deepEqual(await ignored(), ['base and elevator', 'base/chassis and shoulder/tube']);

  // Selecting a rule must highlight both shapes.
  await page.click('#ignored .card:nth-child(2) .card-name');
  assert((await highlighted()).count > 300, 'both shapes light up');
  await shot('3-ignored');
  assert(!(await text('#contacts')).includes('base/chassis'));

  // After removing a rule, the pair must be reported again.
  assert.equal(await text('#ignored .card:nth-child(2) .small'), 'Remove');
  await page.click('#ignored .card:nth-child(2) .small');
  assert.deepEqual(await ignored(), ['base and elevator']);
  assert.match(await text('#contacts'), /base\/chassis and shoulder\/tube/, 'checked again');
  await page.click('#ignored .card:nth-child(1) .small');
  assert.match(await text('#ignored'), /None/, 'joined stages are not ignored by themselves');
  assert.deepEqual((await config()).collision.ignore, []);

  // Folding the wrist back onto the arm is a collision, though a joint connects them.
  await goal(0.6, 1.2, 2.4);
  assert.match(await text('#contacts'), /At the goal: shoulder\/tube and wrist\/gripper overlap/);
  await goal(0, -1.4, 0);

  // With "default": "none", whatever is not listed is shown as unchecked.
  await page.$eval('#config', (e) => {
    const c = readConfig(e.value);
    c.collision.default = 'none';
    e.value = JSON.stringify(c);
    document.getElementById('apply').click();
  });
  assert((await ignored()).includes('base and shoulder'));
  assert(!(await ignored()).includes('shoulder and wrist'), 'listed under "pairs"');

  await page.$eval('#config', (e) => {
    const c = readConfig(e.value);
    c.collision.default = 'all';
    c.collision.ignore = [
      ['base', 'elevator'],
      ['base/chassis', 'shoulder/tube'],
    ];
    e.value = JSON.stringify(c);
    document.getElementById('apply').click();
  });

  // Added collision boxes can be edited, moved to another stage and removed,
  // and rules that mention them stay valid.
  const field = (label) => `.shape.selected [aria-label="${label}"]`;
  const edited = (check) => page.waitForFunction((f) => new Function('c', `return ${f}`)(readConfig(document.getElementById('config').value)), {}, check);
  const type = async (label, value) => {
    await page.click(field(label), { count: 3 });
    await page.keyboard.type(String(value));
    await page.keyboard.press('Tab');
  };

  const shapesBefore = (await page.$$('.shape')).length;
  await (await (await page.waitForSelector(partRow('arm.stl'))).$('button.small')).click();
  assert.equal((await page.$$('.shape')).length, shapesBefore + 1);
  assert.equal(await text('.shape.selected .card-name'), 'shoulder: arm', 'a new box is selected');
  assert((await highlighted()).count > 300, 'and highlighted');

  await type('size mm x', 300);
  await edited('c.stages[2].collision[1].size[0] === 0.3');
  assert.equal(await page.evaluate(() => document.activeElement.ariaLabel), 'size mm y', 'Tab carries on to the next box');
  await type('degrees z', 90);
  await edited('Math.abs(c.stages[2].collision[1].origin.rpy?.[2] - Math.PI / 2) < 1e-9');
  await shot('3-shape');

  // Point both kinds of rule at it, then rename it.
  await page.$eval('#config', (e) => {
    const c = readConfig(e.value);
    c.collision.ignore.push(['shoulder/arm', 'world/floor']);
    c.collision.pairs.push({ a: 'shoulder/arm', b: 'base', margin: 0.04 });
    e.value = JSON.stringify(c);
    document.getElementById('apply').click();
  });

  // Renaming the shape must rename it in both rules.
  const rulesBefore = (await config()).collision;
  await type('Name', 'cover');
  await edited('c.stages[2].collision[1].name === "cover"');
  let rules = (await config()).collision;
  assert.deepEqual(rules.ignore.at(-1), ['shoulder/cover', 'world/floor']);
  assert.deepEqual(rules.pairs.at(-1), { a: 'shoulder/cover', b: 'base', margin: 0.04 });

  // Moving to another stage leaves the box where it is.
  const placed = (await config()).stages[2].collision[1];
  await page.select(field('Moves with'), '4');
  assert.equal(await text('.shape.selected .card-name'), 'wrist: cover');

  // The wrist joint is 0.55 m along the shoulder link and turned -0.8 rad about -Y.
  const [x, y, z] = placed.origin.xyz;
  const fromWrist = x - 0.55;
  const cos = Math.cos(-0.8);
  const sin = Math.sin(-0.8);
  const expected = [cos * fromWrist + sin * z, y, -sin * fromWrist + cos * z];
  near((await config()).stages[3].collision.at(-1).origin.xyz, expected, 'position on the wrist');
  assert.deepEqual((await config()).collision.ignore.at(-1), ['wrist/cover', 'world/floor']);

  // Moving it back must restore its position and rotation.
  await page.select(field('Moves with'), '3');
  const back = (await config()).stages[2].collision[1];
  near(back.origin.xyz, placed.origin.xyz, 'position after moving there and back');
  near(back.origin.rpy, placed.origin.rpy, 'rotation after moving there and back');
  await page.select(field('Moves with'), '4');

  // Mistakes are refused and the old value comes back.
  await type('Name', 'gripper');
  await page.waitForFunction(() => /duplicate shape name/.test(document.getElementById('error').textContent));
  assert.equal(await page.$eval(field('Name'), (e) => e.value), 'cover');

  // Removing the shape must remove its two rules.
  await page.click('.shape.selected .remove');
  assert.equal((await page.$$('.shape')).length, shapesBefore);
  rules = (await config()).collision;
  assert.equal(rules.ignore.length, rulesBefore.ignore.length - 1);
  assert.equal(rules.pairs.length, rulesBefore.pairs.length - 1);
  assert.equal(await errorText(), '');

  // The last shape on a stage takes the rules for the whole stage with it.
  await page.click('[aria-label="Remove top_bar"]');
  assert.equal(await errorText(), '');
  assert(!(await config()).collision.ignore.flat().includes('elevator'));

  // A box can be fitted to one piece of a part: here the bar joining the tops of
  // the uprights in base.stl. The elevator is raised, so nothing else is there.
  await page.click('#fit-piece');
  await page.mouse.move(878, 368);
  assert((await highlighted()).count > 300, 'the piece is previewed');
  await shot('3-pick');

  // Dragging must not add a box.
  await page.mouse.down();
  await page.mouse.move(960, 400);
  await page.mouse.up();
  await page.mouse.move(960, 400);
  await page.mouse.down();
  await page.mouse.move(878, 368);
  await page.mouse.up();
  assert.equal((await page.$$('.shape')).length, shapesBefore - 1, 'orbiting does not add a box');

  // Clicking must add a box that matches the bar.
  await new Promise((r) => setTimeout(r, 300)); // orbit settles
  await page.mouse.click(878, 368);
  assert.equal(await text('.shape.selected .card-name'), 'base: base');
  const bar = (await config()).base.collision.at(-1);
  near(bar.size, [0.025, 0.44, 0.025], 'bar size');
  near(bar.origin.xyz, [-0.2, 0, 0.945], 'bar position');

  // Type a name. The name box must already have the focus.
  await page.keyboard.type('top_bar'); // the name is ready to type over
  await page.keyboard.press('Tab');
  await edited('c.base.collision.at(-1).name === "top_bar"');
  await shot('3-picked');

  // Escape must cancel picking.
  await page.click('#fit-piece');
  await page.keyboard.press('Escape');
  assert(await page.$eval('#fit-hint', (e) => e.hidden), 'Escape cancels');

  // A blank box is 0.1 m wide, at the origin of the selected stage.
  await page.click('#blank-box'); // joins the selected shape's stage
  assert.deepEqual((await config()).base.collision.at(-1), { name: 'box', type: 'box', size: [0.1, 0.1, 0.1], origin: { xyz: [0, 0, 0] } });
  await page.click('.shape.selected .remove');
  assert.equal(await errorText(), '');

  // Configuration mistakes are reported and leave the robot loaded.
  const good = await page.$eval('#config', (e) => e.value);
  await page.$eval('#config', (e) => {
    e.value = e.value.replace('"velocity"', '"velocty"');
  });
  await page.$eval('#apply', (e) => e.click());
  assert.match(await errorText(), /velocty: unknown field/);

  await page.$eval(
    '#config',
    (e, v) => {
      e.value = v;
    },
    good,
  );
  await page.$eval('#apply', (e) => e.click());
  assert.equal(await errorText(), '');

  // A Y-up glTF holding two parts drawn in robot position. At zero the shoulder
  // joint sits at (-0.1, 0, 0.3), so a part centred at robot (0.15, 0, 0.3) is
  // centred 0.25 m along the shoulder link.
  await drop([
    {
      name: 'studio.gltf',
      data: gltf([
        { name: 'Forearm', center: [0.15, 0, 0.3], size: [0.4, 0.06, 0.04] },
        { name: 'Hand', center: [0.55, 0, 0.3], size: [0.1, 0.2, 0.05] },
      ]),
    },
  ]);

  await choose('studio.gltf: Forearm', 'Moves with', '3');
  let visual = (await config()).stages[2].visual.at(-1);
  assert.deepEqual(visual, { mesh: 'studio.gltf', part: 'Forearm', frame: 'base' });
  await (await (await page.waitForSelector(partRow('studio.gltf: Forearm'))).$('button.small')).click();
  let box = (await config()).stages[2].collision.at(-1);
  near(box.size, [0.4, 0.06, 0.04], 'glTF part size');
  near(box.origin.xyz, [0.25, 0, 0], 'glTF part position in link frame');

  // The second part of the same file goes on another stage.
  await choose('studio.gltf: Hand', 'Moves with', '4');
  await (await (await page.waitForSelector(partRow('studio.gltf: Hand'))).$('button.small')).click();
  near((await config()).stages[3].collision.at(-1).origin.xyz, [0.1, 0, 0], 'second part, wrist at (0.45, 0, 0.3)');

  // STEP files declare their units: this 1 m cube is written in inches.
  const step = new URL('../node_modules/occt-import-js/test/testfiles/cube-units/cube-in.step', import.meta.url);
  await drop([{ name: 'cube.step', data: readFileSync(step) }]);
  await page.waitForFunction(() => [...document.querySelectorAll('.part .card-name')].some((e) => e.textContent.startsWith('cube.step')), { timeout: 20000 });

  const cube = await page.$$eval('.part .card-name', (l) => l.map((e) => e.textContent).find((t) => t.startsWith('cube.step')));
  await choose(cube, 'Moves with', '4');
  await (await (await page.waitForSelector(partRow(cube))).$('button.small')).click();
  box = (await config()).stages[3].collision.at(-1);
  near(box.size, [1, 1, 1], 'STEP cube size');
  await shot('4-cad');

  // Unreadable CAD is reported by name.
  await drop([{ name: 'broken.step', data: 'not a step file' }]);
  await page.waitForFunction(() => /broken\.step/.test(document.getElementById('error').textContent));

  // Load the six-axis robot, plan a random move, and test a 390 px wide window.
  await page.select('#example', await page.$eval('#example option:nth-child(2)', (e) => e.value));
  await page.waitForFunction(() => document.querySelectorAll('#joints .slider').length === 6);
  await page.click('#random');
  await page.click('#plan');
  assert.match(await text('#status'), /planned in|No feasible|No trajectory/);
  await shot('5-six-axis');
  await page.setViewport({ width: 390, height: 800 });
  await shot('6-narrow');

  // The browser logs the two save conflicts made on purpose above.
  assert.equal(problems.filter((p) => p.includes('409 (Conflict)')).length, 2);
  assert.deepEqual(
    problems.filter((p) => !p.includes('409 (Conflict)')),
    [],
  );
  console.log('visualizer smoke test passed');
} finally {
  await browser.close();
  await new Promise((r) => server.httpServer.close(r));
  rmSync(folder, { recursive: true });
}

/** Boxes given in Z-up robot coordinates, written as Y-up glTF. */
function gltf(parts) {
  const buffers = parts.map(({ size: [x, y, z] }) => {
    // Bits 0, 1 and 2 of a corner's number choose its side in x, y and z.
    const corners = [...Array(8).keys()].map((k) => {
      const cx = k & 1 ? x / 2 : -x / 2;
      const cy = k & 2 ? y / 2 : -y / 2;
      const cz = k & 4 ? z / 2 : -z / 2;
      return [cx, cy, cz];
    });

    // Vertices, then two triangles per face.
    const position = Buffer.from(new Float32Array(corners.flatMap(([a, b, d]) => [a, d, -b])).buffer);
    const faces = [
      [0, 2, 3, 1],
      [4, 5, 7, 6],
      [0, 1, 5, 4],
      [2, 6, 7, 3],
      [0, 4, 6, 2],
      [1, 3, 7, 5],
    ];
    const index = Buffer.from(new Uint16Array(faces.flatMap(([a, b, d, e]) => [a, b, d, a, d, e])).buffer);
    return { bytes: Buffer.concat([position, index]), max: [x / 2, z / 2, y / 2] };
  });
  return JSON.stringify({
    asset: { version: '2.0' },
    scene: 0,
    scenes: [{ nodes: parts.map((_, i) => i) }],
    nodes: parts.map(({ name, center: [x, y, z] }, i) => ({ name, mesh: i, translation: [x, z, -y] })),
    meshes: parts.map((_, i) => ({ primitives: [{ attributes: { POSITION: 2 * i }, indices: 2 * i + 1 }] })),
    accessors: buffers.flatMap(({ max }, i) => [
      { bufferView: 2 * i, componentType: 5126, count: 8, type: 'VEC3', max, min: max.map((v) => -v) },
      { bufferView: 2 * i + 1, componentType: 5123, count: 36, type: 'SCALAR' },
    ]),
    bufferViews: buffers.flatMap((_, i) => [
      { buffer: i, byteOffset: 0, byteLength: 96 },
      { buffer: i, byteOffset: 96, byteLength: 72 },
    ]),
    buffers: buffers.map(({ bytes }) => ({
      byteLength: bytes.length,
      uri: `data:application/octet-stream;base64,${bytes.toString('base64')}`,
    })),
  });
}
