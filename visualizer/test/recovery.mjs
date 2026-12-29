// Checks in headless Chrome that no edit is lost or misplaced when things go wrong or arrive out of order: slow and
// failed requests, broken files, and clicks that follow typing at once.
import assert from 'node:assert/strict';
import { readFileSync, writeFileSync } from 'node:fs';
import test, { after } from 'node:test';
import { isDeepStrictEqual } from 'node:util';
import { robots, startApp } from './browser.mjs';

const app = await startApp();
after(app.close);

const { page, folder, problems, url } = app;
const { open, text, config, errorText, goal, drop, choose, highlighted } = app;
const { path, disk, original, status, button } = app;

// Leaving the page is always allowed. Tests choose the answer to "Discard them?".
let confirmAnswer = true;
page.on('dialog', (dialog) => (confirmAnswer || dialog.type() === 'beforeunload' ? dialog.accept() : dialog.dismiss()));

await page.evaluateOnNewDocument(() => {
  // Requests are named "GET file", "PUT file" or, for files dropped on the page, "read file". A test can hold one
  // until it calls release(), or make it fail.
  const gates = new Map();
  window.failing = null;
  window.hold = (request) => gates.set(request, Promise.withResolvers());
  window.release = (request) => gates.get(request).resolve();
  const pass = async (request) => {
    await gates.get(request)?.promise;
    if (window.failing === request) {
      throw new Error(`${request} failed on purpose`);
    }
  };

  window.requestCount = 0; // under way, without those that a test holds
  const realFetch = window.fetch;
  window.fetch = async (resource, options) => {
    await pass(`${options?.method ?? 'GET'} ${String(resource).split('/').pop()}`);
    window.requestCount++;
    try {
      return await realFetch(resource, options);
    } finally {
      window.requestCount--;
    }
  };
  const realRead = Blob.prototype.arrayBuffer;
  File.prototype.arrayBuffer = async function () {
    await pass(`read ${this.name}`);
    return realRead.call(this);
  };

  // The graphics memory in use, as a number of buffers.
  window.bufferCount = 0;
  const { createBuffer, deleteBuffer } = WebGL2RenderingContext.prototype;
  WebGL2RenderingContext.prototype.createBuffer = function () {
    window.bufferCount++;
    return createBuffer.call(this);
  };
  WebGL2RenderingContext.prototype.deleteBuffer = function (buffer) {
    window.bufferCount--;
    return deleteBuffer.call(this, buffer);
  };
});

const TRIANGLE = 'solid a\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid a\n';
const sixAxisPath = `${folder}/six_axis.json`;
const sixAxis = readFileSync(new URL('six_axis.json', robots), 'utf8');
const pause = (milliseconds) => new Promise((resolve) => setTimeout(resolve, milliseconds));
const menu = () => page.$eval('#example', (element) => element.value);
const partNames = () => page.$$eval('.part .card-name', (elements) => elements.map((element) => element.textContent));
const baseShapes = async () => (await config()).base.collision.map((shape) => shape.name);
const hold = (request) => page.evaluate((key) => window.hold(key), request);
const release = (request) => page.evaluate((key) => window.release(key), request);
const waitForRobot = (name) => page.waitForFunction((wanted) => readConfig(document.getElementById('config').value).name === wanted, {}, name);
const replaceText = (oldText, newText) =>
  page.$eval(
    '#config',
    (element, before, after) => {
      element.value = element.value.replace(before, after);
    },
    oldText,
    newText,
  );
const apply = () => page.$eval('#apply', (element) => element.click());

/** Opens the card of a collision shape. */
const openShape = (name) => page.click(`.shape:has([aria-label="Remove ${name}"]) .card-name`);

/** Types over a box, and leaves the focus in it: the edit is not applied yet. */
const typeInto = async (selector, value) => {
  await page.click(selector, { count: 3 });
  await page.keyboard.type(value);
};
const typeRadius = async (millimetres) => {
  await openShape('left_upright');
  await typeInto('.shape.selected [aria-label="radius mm"]', String(millimetres));
};
const middleOf = async (selector) => {
  const bounds = await (await page.$(selector)).boundingBox();
  return [bounds.x + bounds.width / 2, bounds.y + bounds.height / 2];
};
/** A click as slow as a person's, so that timers run while the button is down. */
const slowClick = async (selector) => {
  await page.mouse.move(...(await middleOf(selector)));
  await page.mouse.down();
  await pause(80);
  await page.mouse.up();
};

/** Waits up to 5 s for `read` to give the expected value. */
const eventually = async (read, expected) => {
  const deadline = performance.now() + 5000;
  while (!isDeepStrictEqual(await read(), expected) && performance.now() < deadline) {
    await pause(20);
  }
  assert.deepEqual(await read(), expected);
};
const chassisSize = async () => (await config()).base.collision[0].size;
const valueOf = (selector) => page.$eval(selector, (element) => Number(element.value));

/** A test that starts from the original files and a newly opened page, and causes no errors in the browser. */
function scenario(name, run) {
  test(name, async () => {
    writeFileSync(path, original);
    writeFileSync(sixAxisPath, sixAxis);
    confirmAnswer = true;
    problems.length = 0;
    await open();
    await run();

    // A save that is still under way would meet the files of the next test.
    await page.waitForFunction(() => window.requestCount === 0 && document.getElementById('save').textContent !== 'Saving…');
    assert.deepEqual(problems, []);
  });
}

scenario('pressing Remove right after typing removes that shape', async () => {
  await typeRadius(30);
  await slowClick('[aria-label="Remove left_upright"]');
  await status('^Saved to');
  assert.deepEqual(await baseShapes(), ['chassis', 'right_upright']);
});

scenario('tapping Remove right after typing removes that shape', async () => {
  await open({ hasTouch: true });
  await typeRadius(30);
  await page.touchscreen.tap(...(await middleOf('[aria-label="Remove left_upright"]')));
  await status('^Saved to');
  assert.deepEqual(await baseShapes(), ['chassis', 'right_upright']);
});

scenario('a typed value counts for the button pressed next', async () => {
  await goal(0.3, 0.5, 0);
  await page.click('[aria-label="elevator speed"]', { count: 3 });
  await page.keyboard.type('0.1');
  await slowClick('#plan');
  assert.match(await text('#status'), /^[3-9]\.\d+ s move/, '0.3 m at 0.1 m/s takes at least 3 s');
});

scenario('typing after Tab replaces the value of the next box', async () => {
  await openShape('chassis');
  await typeInto('.shape.selected [aria-label="size mm x"]', '300');
  await page.keyboard.press('Tab');
  await eventually(chassisSize, [0.3, 0.7, 0.12]);
  await page.keyboard.type('250');
  await page.keyboard.press('Tab');
  await eventually(chassisSize, [0.3, 0.25, 0.12]);

  const shoulderRange = async () => (await config()).stages[2].limits.position;
  await typeInto('[aria-label="shoulder min"]', '-90');
  await page.keyboard.press('Tab');
  await eventually(shoulderRange, [-1.570796, 4.5]);
  await page.keyboard.type('180');
  await page.keyboard.press('Tab');
  await eventually(shoulderRange, [-1.570796, 3.141593]);
});

scenario('a goal can be set right after typing a limit', async () => {
  const elevatorMax = async () => (await config()).stages[0].limits.position[1];
  await typeInto('[aria-label="elevator max"]', '0.5');
  await slowClick('[aria-label="shoulder goal"]');
  await eventually(elevatorMax, 0.5);
  await page.keyboard.type('33');
  await page.keyboard.press('Enter');
  await eventually(() => valueOf('[aria-label="shoulder goal"]'), 33);

  // The slider must keep following the pointer until it is released.
  await typeInto('[aria-label="elevator max"]', '0.6');
  const slider = '[aria-label="shoulder goal slider"]';
  const [middleX, middleY] = await middleOf(slider);
  await page.mouse.move(middleX, middleY);
  await page.mouse.down();
  await pause(80);
  const pressed = await valueOf(slider);
  await page.mouse.move(middleX + 60, middleY, { steps: 4 });
  await page.mouse.up();
  assert((await valueOf(slider)) > pressed + 0.5, 'dragging changes the goal');
  await eventually(elevatorMax, 0.6);
});

scenario('a button works while a card above it is open', async () => {
  await openShape('chassis');
  await slowClick('[aria-label="Remove right_upright"]');
  await eventually(baseShapes, ['chassis', 'left_upright']);
});

scenario('typing on while the page is busy loses nothing', async () => {
  await openShape('chassis');
  await page.click('.shape.selected [aria-label="size mm x"]', { count: 3 });

  // Sent without waiting for the page, so that every key is already there when it is free again.
  const client = await page.createCDPSession();
  const press = (key, code) => [
    client.send('Input.dispatchKeyEvent', { type: 'keyDown', key, windowsVirtualKeyCode: code, text: key.length === 1 ? key : undefined }),
    client.send('Input.dispatchKeyEvent', { type: 'keyUp', key, windowsVirtualKeyCode: code }),
  ];
  const type = (value) => [...value].flatMap((digit) => press(digit, digit.charCodeAt(0)));

  const busy = page.evaluate(() => {
    const end = performance.now() + 700;
    let now = 0;
    while (now < end) {
      now = performance.now();
    }
  });
  await pause(100);
  await Promise.all([busy, ...type('300'), ...press('Tab', 9), ...type('250'), ...press('Tab', 9)]);
  await eventually(chassisSize, [0.3, 0.25, 0.12]);
  await client.detach();
});

scenario('an invalid number is reported, and the value in use comes back', async () => {
  await openShape('chassis');
  await typeInto('.shape.selected [aria-label="size mm x"]', '-');
  await page.keyboard.press('Tab');
  await eventually(errorText, 'size mm x needs a number.');
  assert.equal(await valueOf('.shape.selected [aria-label="size mm x"]'), 700);
  assert.equal(disk(), original);
});

scenario('pressing Remove right after renaming a shape removes it', async () => {
  await openShape('left_upright');
  await typeInto('.shape.selected [aria-label="Name"]', 'mast');
  await slowClick('[aria-label="Remove left_upright"]');
  await eventually(baseShapes, ['chassis', 'right_upright']);
});

scenario('the robot chosen last is the one that opens', async () => {
  await hold('GET six_axis.json');
  await page.select('#example', 'six_axis.json');
  await page.select('#example', 'elevator_arm.json');
  await pause(200);
  await release('GET six_axis.json');
  await pause(200);
  assert.equal((await config()).name, 'Elevator arm');
  assert.equal(await menu(), 'elevator_arm.json');
});

scenario('a robot that does not load leaves the old one open, and named', async () => {
  await page.evaluate(() => {
    window.failing = 'GET six_axis.json';
  });
  await page.select('#example', 'six_axis.json');
  await page.waitForFunction(() => !document.getElementById('error').hidden);
  assert.equal(await menu(), 'elevator_arm.json');
  await page.click('#blank-box');
  await status('^Saved to .*/elevator_arm\\.json');
});

scenario('an edit made while another robot loads is not dropped without asking', async () => {
  await hold('GET six_axis.json');
  await hold('PUT elevator_arm.json');
  await page.select('#example', 'six_axis.json');
  await page.click('#blank-box'); // its save is held
  await page.click('#blank-box'); // waits for that save
  confirmAnswer = false;
  await release('GET six_axis.json');
  await pause(200);
  assert.equal(await menu(), 'elevator_arm.json');
  await release('PUT elevator_arm.json');
  await status('^Saved to');
  assert.equal(disk().match(/"name": "box/g)?.length, 2, 'both boxes are saved');
});

scenario('CAD that is still loading does not end up on the next robot', async () => {
  await hold('read extra.stl');
  await drop([{ name: 'extra.stl', data: TRIANGLE }]);
  await page.select('#example', 'six_axis.json');
  await waitForRobot('Six axis arm');
  await release('read extra.stl');
  await pause(200);
  assert.deepEqual(await partNames(), []);
});

scenario('a configuration dropped while another robot loads still opens', async () => {
  await hold('GET six_axis.json');
  await hold('read extra.stl');
  await page.select('#example', 'six_axis.json');
  await drop([
    { name: 'mine.json', data: original.replace('"Elevator arm"', '"Mine"') },
    { name: 'extra.stl', data: TRIANGLE },
  ]);
  await release('GET six_axis.json');
  await waitForRobot('Six axis arm');
  await release('read extra.stl');
  await waitForRobot('Mine');
  assert.deepEqual(await partNames(), ['extra.stl']);
});

scenario('a broken first robot can be downloaded', async () => {
  writeFileSync(path, original.replace('"stages"', '"stagez"'));
  await open();
  assert.match(await errorText(), /stagez/);
  const fileName = await page.evaluate(() => {
    let name = null;
    HTMLAnchorElement.prototype.click = function () {
      name = this.download;
    };
    document.getElementById('download').click();
    return name;
  });
  assert.equal(fileName, 'elevator_arm.json');
});

scenario('without a robot, every control says what to do', async () => {
  writeFileSync(path, original.replace('"stages"', '"stagez"'));
  await open();
  const clearShownError = () =>
    page.$eval('#error', (element) => {
      element.textContent = '';
    });
  for (const control of ['#plan', '#random', '#show-shapes', '#fit-piece', '#blank-box']) {
    await clearShownError();
    await page.click(control);
    await eventually(errorText, 'Correct the configuration first, then press Apply.');
  }
  await clearShownError();
  await drop([{ name: 'extra.stl', data: TRIANGLE }]);
  await eventually(errorText, 'Correct the configuration first, then press Apply.');
});

scenario('a corrected robot gets its CAD, but another robot does not', async () => {
  const broken = original.replace('"stages"', '"stagez"');
  writeFileSync(path, broken);
  await open();
  await replaceText('"stagez"', '"stages"');
  await apply();
  await eventually(async () => (await partNames()).length, 5);
  assert.equal(await errorText(), '');
  await status('^Saved to');

  // Another robot is already loading when the text is applied, and opens before the CAD arrives.
  writeFileSync(path, broken);
  await open();
  await hold('GET six_axis.json');
  await hold('GET base.stl');
  await page.select('#example', 'six_axis.json');
  await replaceText('"stagez"', '"stages"');
  await apply();
  await status('^Saved to');
  await release('GET six_axis.json');
  await waitForRobot('Six axis arm');
  await release('GET base.stl');
  await pause(200);
  assert.deepEqual(await partNames(), []);
});

scenario('a file changed elsewhere to what this page holds counts as saved', async () => {
  await page.click('#blank-box');
  await status('^Saved to');
  const withBox = disk();
  await page.click('[aria-label="Remove box"]');
  await status('^Saved to');
  writeFileSync(path, withBox);
  await page.click('#blank-box');
  await status('^(Saved to|Not saved)');
  assert.match(await text('#save'), /^Saved to/);

  // The browser logs that the server refused the first attempt.
  await eventually(() => problems.length, 1);
  assert.match(problems.pop(), /409 \(Conflict\)/);
});

scenario('a broken robot stops the motion, and does not hand its pose on', async () => {
  // One joint has the same name as a joint of the arm.
  writeFileSync(sixAxisPath, sixAxis.replace('"stages"', '"stagez"').replaceAll('"j2', '"shoulder'));
  const reported = problems.length;
  await goal(0.6, 1.2, -0.8);
  await page.click('#plan');
  await page.select('#example', 'six_axis.json');
  await page.waitForFunction(() => /stagez/.test(document.getElementById('error').textContent));
  await page.click('#random');
  await pause(200);
  assert.deepEqual(problems.slice(reported), [], 'no errors on any frame');
  assert.deepEqual(await partNames(), []);

  // Once corrected, the robot starts at zero, wherever the arm before it was.
  await replaceText('"stagez"', '"stages"');
  await apply();
  await status('^Saved to .*/six_axis\\.json');
  const goals = await page.$$eval('#joints input[type=range]', (elements) => elements.map((element) => Number(element.value)));
  assert.deepEqual(goals, [0, 0, 0, 0, 0, 0]);
});

scenario('a failed save can be undone or tried again', async () => {
  await page.evaluate(() => {
    window.failing = 'PUT elevator_arm.json';
  });
  await page.click('#blank-box');
  await status('^Not saved: the server is not responding');
  await page.click('[aria-label="Remove box"]');
  await status('^Saved to');

  await page.click('#blank-box');
  await status('^Not saved');
  await page.evaluate(() => {
    window.failing = null;
  });
  await button('Try again');
  await status('^Saved to');
  assert.match(disk(), /"name": "box"/);
});

scenario('comments stay with the CAD they describe', async () => {
  const visuals = '"visual": [\n      { "mesh": "base.stl" }, // the frame\n      { "mesh": "spare.stl" } // a spare\n    ]';
  writeFileSync(path, original.replace('"visual": [{ "mesh": "base.stl" }]', visuals));
  await open();
  await choose('base.stl', 'Up axis', 'y');
  await status('^Saved to');
  assert.match(disk(), /\{ "mesh": "base\.stl", "up": "y" \}, \/\/ the frame\n +\{ "mesh": "spare\.stl" \} \/\/ a spare\n/);
});

scenario('text that was not applied is kept', async () => {
  await replaceText('"Elevator arm"', '"Typed name"');
  await page.click('#blank-box');
  assert.match(await errorText(), /Apply or undo your changes/);
  assert.equal((await config()).name, 'Typed name');

  confirmAnswer = false;
  await page.select('#example', 'six_axis.json');
  await pause(200);
  assert.equal((await config()).name, 'Typed name');
  await apply();
  await status('^Saved to');
  assert.match(disk(), /"Typed name"/);
});

scenario('a drop with a broken configuration changes nothing', async () => {
  const before = await partNames();
  await drop([
    { name: 'extra.stl', data: TRIANGLE },
    { name: 'broken.json', data: '{ "stagez": [] }' },
    { name: 'notes.txt', data: 'notes' },
  ]);
  await page.waitForFunction(() => !document.getElementById('error').hidden);
  assert.match(await errorText(), /stagez.*notes\.txt is not a supported file type/, 'every problem is reported');
  await page.click('#blank-box');
  assert.deepEqual(await partNames(), before);
});

scenario('CAD is freed when another robot opens', async () => {
  const roundTrip = async () => {
    await page.select('#example', 'six_axis.json');
    await waitForRobot('Six axis arm');
    await page.select('#example', 'elevator_arm.json');
    await page.waitForFunction(() => document.querySelectorAll('.part').length === 5);
    await highlighted(); // draws, so that the CAD is sent to the graphics card
    return page.evaluate(() => window.bufferCount);
  };
  const first = await roundTrip();
  assert(first > 0);
  assert.equal(await roundTrip(), first);
});

scenario('the server refuses what it cannot save, and says why', async () => {
  const { origin } = new URL(url);
  const send = (body, sender = origin) =>
    fetch(`${url}robots/elevator_arm.json`, { method: 'PUT', headers: { 'content-type': 'application/json', origin: sender }, body: JSON.stringify(body) });
  assert.equal((await send({ base: original, text: original }, 'null')).status, 403, 'a page without an origin');
  assert.equal((await send({ base: original, text: ' '.repeat(5 << 20) })).status, 413);
  assert.equal(disk(), original);

  // Some Windows editors put a byte order mark first.
  const marked = `\uFEFF${original}`;
  assert.equal((await send({ base: original, text: marked })).status, 200);
  assert.equal(disk(), marked);
});
