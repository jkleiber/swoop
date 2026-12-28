// Drives the built app in headless Chrome: planning, CAD assembly and
// collision editing. Usage: npm run build && npm test
// Uses the browser installed by `npm run test:setup`, or the one named by CHROME
// (Puppeteer needs a recent version). Set SCREENSHOTS to a folder to keep images.
import assert from 'node:assert/strict';
import { globSync, readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import puppeteer from 'puppeteer-core';
import { preview } from 'vite';

const root = fileURLToPath(new URL('..', import.meta.url));
const chrome =
  process.env.CHROME ?? globSync('../.tools/browser/chrome-headless-shell/*/*/chrome-headless-shell', { cwd: root }).map((p) => root + p)[0];
assert(chrome, 'No browser: run "npm run test:setup" or set CHROME');

const server = await preview({ root, preview: { port: 0, host: '127.0.0.1' }, logLevel: 'error' });
const browser = await puppeteer.launch({
  executablePath: chrome,
  headless: true,
  pipe: true, // no port file, which some Chrome setups cannot write
  timeout: 15000,
  args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--no-first-run'],
});

try {
  const page = await browser.newPage();
  await page.setViewport({ width: 1280, height: 800 });
  page.setDefaultTimeout(15000);
  const problems = [];
  page.on('pageerror', (e) => problems.push(String(e)));
  page.on('console', (m) => m.type() === 'error' && problems.push(m.text()));

  const shot = async (name) => process.env.SCREENSHOTS && page.screenshot({ path: `${process.env.SCREENSHOTS}/${name}.png` });
  const text = (selector) => page.$eval(selector, (e) => e.textContent);
  const config = () => page.$eval('#config', (e) => JSON.parse(e.value));
  const errorText = () => page.$eval('#error', (e) => (e.hidden ? '' : e.textContent));
  const setSlider = (selector, value) =>
    page.$eval(selector, (e, v) => { e.value = v; e.dispatchEvent(new Event('input')); }, String(value));
  const goal = async (...q) => {
    for (const [i, v] of q.entries()) await setSlider(`#joints .slider:nth-child(${i + 1}) input`, v);
  };
  const drop = (files) =>
    page.evaluate(async (list) => {
      const data = new DataTransfer();
      for (const f of list) data.items.add(new File([Uint8Array.from(atob(f.data), (c) => c.charCodeAt(0))], f.name));
      dispatchEvent(new DragEvent('drop', { dataTransfer: data, bubbles: true, cancelable: true }));
    }, files.map((f) => ({ name: f.name, data: Buffer.from(f.data).toString('base64') })));
  const partRow = (name) => `xpath/.//div[@class="part"][div[@class="part-name" and text()="${name}"]]`;
  const choose = async (part, label, value) => {
    const row = await page.waitForSelector(partRow(part));
    await (await row.$(`select[aria-label="${label}"]`)).select(value);
  };
  const near = (actual, expected, what) =>
    actual.forEach((x, i) => assert(Math.abs(x - expected[i]) < 2e-4, `${what}: got ${actual}, expected ${expected}`));

  await page.goto(server.resolvedUrls.local[0]);
  await page.waitForSelector('body[data-ready]', { timeout: 20000 });
  assert.equal(await errorText(), '');
  assert.equal((await page.$$('.part')).length, 5, 'example CAD is loaded');
  await shot('1-loaded');

  // Plan a move and play it to the end.
  await goal(0.6, 1.2, -0.8);
  await page.click('#plan');
  assert.match(await text('#status'), /s move, planned in \d+ ms/);
  await page.waitForFunction(() => { const t = document.getElementById('time'); return Number(t.value) >= Number(t.max) - 1e-9; });
  assert.match(await text('#contacts'), /Clear/);
  await shot('2-moved');

  // A colliding goal is refused, and the pair can be ignored from the UI.
  await goal(0.0, -1.4, 0);
  assert.match(await text('#contacts'), /At the goal: .*shoulder\/tube/);
  await page.click('#plan');
  assert.match(await text('#status'), /No plan: .*collide at the goal/);
  await shot('3-collision');
  const ignoredBefore = (await config().catch(() => null))?.collision.ignore.length ?? 1;
  await page.click('#contacts button');
  assert.equal((await config()).collision.ignore.length, ignoredBefore + 1);

  // Configuration mistakes are reported and leave the robot loaded.
  const good = await page.$eval('#config', (e) => e.value);
  await page.$eval('#config', (e) => { e.value = e.value.replace('"velocity"', '"velocty"'); });
  await page.$eval('#apply', (e) => e.click());
  assert.match(await errorText(), /velocty: unknown field/);
  await page.$eval('#config', (e, v) => { e.value = v; }, good);
  await page.$eval('#apply', (e) => e.click());
  assert.equal(await errorText(), '');

  // A Y-up glTF holding two parts drawn in robot position. At zero the shoulder
  // joint sits at (-0.1, 0, 0.3), so a part centred at robot (0.15, 0, 0.3) is
  // centred 0.25 m along the shoulder link.
  await drop([{ name: 'studio.gltf', data: gltf([
    { name: 'Forearm', center: [0.15, 0, 0.3], size: [0.4, 0.06, 0.04] },
    { name: 'Hand', center: [0.55, 0, 0.3], size: [0.1, 0.2, 0.05] },
  ]) }]);
  await choose('studio.gltf: Forearm', 'Moves with', '3');
  let visual = (await config()).stages[2].visual.at(-1);
  assert.deepEqual(visual, { mesh: 'studio.gltf', part: 'Forearm', frame: 'base' });
  await (await (await page.waitForSelector(partRow('studio.gltf: Forearm'))).$('button')).click();
  let box = (await config()).stages[2].collision.at(-1);
  near(box.size, [0.4, 0.06, 0.04], 'glTF part size');
  near(box.origin.xyz, [0.25, 0, 0], 'glTF part position in link frame');
  await choose('studio.gltf: Hand', 'Moves with', '4');
  await (await (await page.waitForSelector(partRow('studio.gltf: Hand'))).$('button')).click();
  near((await config()).stages[3].collision.at(-1).origin.xyz, [0.1, 0, 0], 'second part, wrist at (0.45, 0, 0.3)');

  // STEP files declare their units: this 1 m cube is written in inches.
  const step = new URL('../node_modules/occt-import-js/test/testfiles/cube-units/cube-in.step', import.meta.url);
  await drop([{ name: 'cube.step', data: readFileSync(step) }]);
  await page.waitForFunction(() => [...document.querySelectorAll('.part-name')].some((e) => e.textContent.startsWith('cube.step')), { timeout: 20000 });
  const cube = await page.$$eval('.part-name', (l) => l.map((e) => e.textContent).find((t) => t.startsWith('cube.step')));
  await choose(cube, 'Moves with', '4');
  await (await (await page.waitForSelector(partRow(cube))).$('button')).click();
  box = (await config()).stages[3].collision.at(-1);
  near(box.size, [1, 1, 1], 'STEP cube size');
  await shot('4-cad');

  // Unreadable CAD is reported by name.
  await drop([{ name: 'broken.step', data: 'not a step file' }]);
  await page.waitForFunction(() => /broken\.step/.test(document.getElementById('error').textContent));

  await page.select('#example', await page.$eval('#example option:nth-child(2)', (e) => e.value));
  await page.waitForFunction(() => document.querySelectorAll('#joints .slider').length === 6);
  await page.click('#random');
  await page.click('#plan');
  assert.match(await text('#status'), /planned in|No plan/);
  await shot('5-six-axis');
  await page.setViewport({ width: 390, height: 800 });
  await shot('6-narrow');

  assert.deepEqual(problems, []);
  console.log('visualizer smoke test passed');
} finally {
  await browser.close();
  await new Promise((r) => server.httpServer.close(r));
}

/** Boxes given in Z-up robot coordinates, written as Y-up glTF. */
function gltf(parts) {
  const buffers = parts.map(({ size: [x, y, z] }) => {
    const c = [...Array(8).keys()].map((k) => [k & 1 ? x / 2 : -x / 2, k & 2 ? y / 2 : -y / 2, k & 4 ? z / 2 : -z / 2]);
    const position = Buffer.from(new Float32Array(c.flatMap(([a, b, d]) => [a, d, -b])).buffer);
    const faces = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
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
