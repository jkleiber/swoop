// Opens the built app in headless Chrome, for the tests that drive it.
// Uses the browser installed by `npm run test:setup`, or the one named by CHROME
// (Puppeteer needs a recent version).
import assert from 'node:assert/strict';
import { cpSync, globSync, mkdtempSync, readFileSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { fileURLToPath } from 'node:url';
import puppeteer from 'puppeteer-core';
import { preview } from 'vite';

const root = fileURLToPath(new URL('..', import.meta.url));

/** The tests' own configurations, as the examples are there to be edited. */
export const robots = new URL('../../core/tests/robots/', import.meta.url);

/** Edits are saved to disk, so every caller works on its own copy of the robots, which is gone when the process ends. */
function copyRobots() {
  const folder = mkdtempSync(`${tmpdir()}/swoop-`);
  process.once('exit', () => rmSync(folder, { recursive: true, force: true })); // also after Ctrl+C or a crash
  cpSync(robots, folder, { recursive: true });
  cpSync(new URL('../../examples/cad', import.meta.url), `${folder}/cad`, { recursive: true });
  return folder;
}

function launchChrome() {
  const [installed] = globSync('../.tools/browser/chrome-headless-shell/*/*/chrome-headless-shell', { cwd: root });
  const executablePath = process.env.CHROME ?? (installed && root + installed);
  assert(executablePath, 'No browser: run "npm run test:setup" or set CHROME');
  return puppeteer.launch({
    executablePath,
    headless: true,
    pipe: true, // no port file, which some Chrome setups cannot write
    timeout: 15000,
    args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--no-first-run'],
  });
}

/** Starts a server and a browser with one page. Call close() when done, whether or not the tests passed. */
export async function startApp() {
  const folder = copyRobots();
  process.env.SWOOP_ROBOTS = folder;
  const server = await preview({ root, preview: { port: 0, host: '127.0.0.1' }, logLevel: 'error' });
  const closeServer = async () => {
    server.httpServer.closeAllConnections(); // or closing waits for those that are kept alive
    await server.close();
  };

  let browser;
  const close = async () => {
    try {
      await browser?.close();
    } finally {
      await closeServer();
    }
  };
  try {
    browser = await launchChrome();
    const page = await browser.newPage();
    page.setDefaultTimeout(15000);

    // Parses JSON with comments.
    await page.evaluateOnNewDocument(() => {
      window.readConfig = (text) => JSON.parse(text.replace(/("(?:\\.|[^"\\])*")|\/\/[^\n]*|\/\*[\s\S]*?\*\//g, '$1'));
    });

    // Browser errors, for the tests to check.
    const problems = [];
    page.on('pageerror', (error) => problems.push(String(error)));
    page.on('console', (message) => {
      // Chrome drops requests when a network interface of this computer changes, such as a VPN or Docker starting.
      if (message.type() === 'error' && !message.text().includes('ERR_NETWORK_CHANGED')) {
        problems.push(message.text());
      }
    });

    return { page, folder, close, problems, url: server.resolvedUrls.local[0], ...helpers(page, folder, server.resolvedUrls.local[0]) };
  } catch (error) {
    await close();
    throw error;
  }
}

function helpers(page, folder, url) {
  const open = async (viewport = {}) => {
    await page.setViewport({ width: 1420, height: 800, ...viewport });
    await page.goto(url);
    await page.waitForSelector('body[data-ready]', { timeout: 20000 });
  };

  const text = (selector) => page.$eval(selector, (element) => element.textContent);
  const config = () => page.$eval('#config', (element) => readConfig(element.value));
  const errorText = () => page.$eval('#error', (element) => (element.hidden ? '' : element.textContent));

  const setSlider = (selector, value) =>
    page.$eval(
      selector,
      (element, value) => {
        element.value = value;
        element.dispatchEvent(new Event('input'));
      },
      String(value),
    );
  const goal = async (...positions) => {
    for (const [i, value] of positions.entries()) {
      await setSlider(`#joints .slider:nth-child(${i + 1}) input`, value);
    }
  };

  const drop = (files) =>
    page.evaluate(
      async (list) => {
        const data = new DataTransfer();
        for (const file of list) {
          data.items.add(new File([Uint8Array.from(atob(file.data), (character) => character.charCodeAt(0))], file.name));
        }
        dispatchEvent(new DragEvent('drop', { dataTransfer: data, bubbles: true, cancelable: true }));
      },
      files.map((file) => ({ name: file.name, data: Buffer.from(file.data).toString('base64') })),
    );
  const partRow = (name) => `xpath/.//div[contains(concat(" ", @class, " "), " part ")][button[@class="card-name" and text()="${name}"]]`;
  const choose = async (part, label, value) => {
    const row = await page.waitForSelector(partRow(part));
    await (await row.$(`select[aria-label="${label}"]`)).select(value);
  };
  const near = (actual, expected, what) =>
    actual.forEach((value, i) => assert(Math.abs(value - expected[i]) < 2e-4, `${what}: got ${actual}, expected ${expected}`));

  /** Counts the pixels in the 3D view that have the highlight colour, and averages their positions. */
  const highlighted = async () => {
    await page.evaluate(() => new Promise((resolve) => requestAnimationFrame(() => requestAnimationFrame(resolve))));

    const png = await page.screenshot({ encoding: 'base64', clip: { x: 490, y: 0, width: 930, height: 800 } });
    return page.evaluate(async (data) => {
      const image = await createImageBitmap(await (await fetch(`data:image/png;base64,${data}`)).blob());
      const context = new OffscreenCanvas(image.width, image.height).getContext('2d');
      context.drawImage(image, 0, 0);
      const { data: pixels } = context.getImageData(0, 0, image.width, image.height);

      // The highlight is cyan: much more green and blue than red.
      let count = 0;
      let x = 0;
      let y = 0;
      for (let i = 0; i < pixels.length; i += 4) {
        if (pixels[i + 1] - pixels[i] > 90 && pixels[i + 2] - pixels[i] > 90) {
          count++;
          x += (i / 4) % image.width;
          y += Math.floor(i / 4 / image.width);
        }
      }
      return { count, x: x / count, y: y / count };
    }, png);
  };

  // The arm's file on disk, and what the page says about saving it.
  const path = `${folder}/elevator_arm.json`;
  const disk = () => readFileSync(path, 'utf8');
  const original = readFileSync(new URL('elevator_arm.json', robots), 'utf8');
  const status = (pattern) => page.waitForFunction((source) => new RegExp(source).test(document.getElementById('save').textContent), {}, pattern);
  const button = async (label) =>
    page.$$eval('#save button', (buttons, wanted) => buttons.find((candidate) => candidate.textContent === wanted).click(), label);

  return { open, text, config, errorText, setSlider, goal, drop, partRow, choose, near, highlighted, path, disk, original, status, button };
}
