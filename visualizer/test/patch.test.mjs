import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { parse } from 'jsonc-parser';
import { patchJson } from '../src/patch.ts';

const read = (name) => readFileSync(new URL(`../../core/tests/robots/${name}.json`, import.meta.url), 'utf8');

/** Lines that differ, as [removed, added]. */
const diff = (before, after) => {
  const oldLines = before.split('\n');
  const newLines = after.split('\n');
  return [oldLines.filter((line) => !newLines.includes(line)), newLines.filter((line) => !oldLines.includes(line))];
};

/** Patches the text with what `change` does to its value, and checks that the content is right. */
const edit = (text, change) => {
  const value = parse(text);
  change(value);
  const patched = patchJson(text, value);
  assert.deepEqual(parse(patched), value);
  return patched;
};

const arm = read('elevator_arm');
const box = { name: 'bar', type: 'box', size: [0.1, 0.2, 0.3], origin: { xyz: [0, 0, 1] } };
const boxText = '{ "name": "bar", "type": "box", "size": [0.1, 0.2, 0.3], "origin": { "xyz": [0, 0, 1] } }';

test('no change leaves the text alone', () => assert.equal(patchJson(arm, parse(arm)), arm));

test('a changed number touches one line', () => {
  const widened = edit(arm, (config) => {
    config.base.collision[0].size[1] = 0.5;
  });
  const [removed, added] = diff(arm, widened);
  assert.equal(removed.length, 1);
  assert.deepEqual(added, [removed[0].replace('[0.70, 0.70,', '[0.70, 0.5,')]);
});

test('adding and then removing a shape restores the file', () => {
  const added = edit(arm, (config) => config.base.collision.push(box));
  assert.deepEqual(diff(arm, added)[1].at(-1), `      ${boxText}`);
  assert.equal(diff(arm, added)[1].length, 2); // and a comma on the line before

  const removed = edit(added, (config) => config.base.collision.pop());
  assert.equal(removed, arm);
});

test('one-line lists stay on one line', () => {
  const added = edit(arm, (config) => config.collision.ignore.push(['a', 'b']));
  assert.match(added, /"ignore": \[\["base", "elevator"\], \["a", "b"\]\],/);

  const withoutLast = edit(added, (config) => config.collision.ignore.pop());
  assert.equal(withoutLast, arm);
  const withoutFirst = edit(added, (config) => config.collision.ignore.shift());
  assert.match(withoutFirst, /"ignore": \[\["a", "b"\]\],/);
  const empty = edit(arm, (config) => config.collision.ignore.pop());
  assert.match(empty, /"ignore": \[\],/);
});

test('comments stay with what they describe', () => {
  const added = edit(arm, (config) => config.collision.pairs.push({ a: 'x', b: 'y' }));
  assert.match(added, /"margin": 0\.003 \},  \/\/ close by design at the joint\n {6}\{ "a": "x", "b": "y" \}\n/);
  const removed = edit(arm, (config) => config.stages[3].collision.shift());
  assert.match(removed, /\/\/ Two boxes/);
});

test('a list that holds only a comment keeps it', () => {
  const add = (text) => edit(text, (config) => config.ignore.push(['a', 'b']));
  const item = '["a", "b"]';

  // On lines of its own, after the bracket, and all on one line.
  const ownLine = '{\n  "ignore": [\n    // pairs that touch by design\n  ]\n}\n';
  assert.equal(add(ownLine), ownLine.replace('design\n', `design\n    ${item}\n`));
  const afterBracket = '{\n  "ignore": [ // none yet\n  ]\n}\n';
  assert.equal(add(afterBracket), afterBracket.replace('yet\n', `yet\n    ${item}\n`));
  assert.equal(add('{ "ignore": [ /* none yet */ ] }'), `{ "ignore": [ /* none yet */ ${item} ] }`);

  // Taking the item out again restores the file, and Windows line breaks are kept.
  const emptied = edit(add(ownLine), (config) => config.ignore.pop());
  assert.equal(emptied, ownLine);
  assert(!/[^\r]\n/.test(add(ownLine.replaceAll('\n', '\r\n'))));
});

test('a byte order mark stays in front, and the comments stay too', () => {
  const marked = `\uFEFF${arm}`;
  const value = parse(arm);
  value.base.collision.push(box);
  assert.equal(patchJson(marked, value), `\uFEFF${patchJson(arm, value)}`);
});

test('empty lists made along the way are not written', () => assert.equal(patchJson(arm, { ...parse(arm), extra: [], more: {} }), arm));

test('random edits always give the right content', () => {
  let seed = 7;
  const random = (limit) => {
    seed = (seed * 48271) % 2147483647;
    return seed % limit;
  };
  for (const source of [arm, read('six_axis'), arm.replaceAll('\n', '\r\n'), JSON.stringify(parse(arm)), JSON.stringify(parse(arm), null, 2)]) {
    // Each edit starts from the text of the one before, so that mistakes in the layout add up.
    let text = source;
    for (let i = 0; i < 300; i++) {
      text = edit(text, (config) => {
        const bodies = [config.base, ...config.stages];
        const body = bodies[random(bodies.length)];
        body.collision ??= [structuredClone(box)];
        const list = body.collision;

        const index = random(list.length + 1);
        const action = random(4);
        if (action === 0 || !list.length) {
          list.push({ ...structuredClone(box), name: `n${i}` });
        } else if (action === 1) {
          list.splice(index, 1);
        } else if (action === 2) {
          Object.assign(list[index % list.length], { name: `m${i}`, radius: i / 8 });
        } else {
          delete list[index % list.length].radius;
        }
        if (random(3) === 0) {
          config.collision.ignore.splice(random(3), random(3), ['p', `q${i}`]);
        }
      });
    }

    // Comments survive only if the layout was never thrown away.
    if (source === arm) {
      assert.match(text, /\/\/ Two-stage cascade elevator/);
    }
    if (source.includes('\r\n')) {
      assert(!/[^\r]\n/.test(text));
    }
  }
});
