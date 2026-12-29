import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { parse } from 'jsonc-parser';
import { patchJson } from '../src/patch.ts';

const read = (name) => readFileSync(new URL(`../../core/tests/robots/${name}.json`, import.meta.url), 'utf8');
/** Lines that differ, as [removed, added]. */
const diff = (a, b) => {
  const x = a.split('\n');
  const y = b.split('\n');
  return [x.filter((l) => !y.includes(l)), y.filter((l) => !x.includes(l))];
};
const edit = (text, f) => {
  const value = parse(text);
  f(value);
  const out = patchJson(text, value);
  assert.deepEqual(parse(out), value);
  return out;
};
const arm = read('elevator_arm');
const box = { name: 'bar', type: 'box', size: [0.1, 0.2, 0.3], origin: { xyz: [0, 0, 1] } };
const boxText = '{ "name": "bar", "type": "box", "size": [0.1, 0.2, 0.3], "origin": { "xyz": [0, 0, 1] } }';

test('no change leaves the text alone', () => assert.equal(patchJson(arm, parse(arm)), arm));

test('a changed number touches one line', () => {
  const [removed, added] = diff(
    arm,
    edit(arm, (c) => (c.base.collision[0].size[1] = 0.5)),
  );
  assert.equal(removed.length, 1);
  assert.deepEqual(added, [removed[0].replace('[0.70, 0.70,', '[0.70, 0.5,')]);
});

test('adding and then removing a shape restores the file', () => {
  const added = edit(arm, (c) => c.base.collision.push(box));
  assert.deepEqual(diff(arm, added)[1].at(-1), `      ${boxText}`);
  assert.equal(diff(arm, added)[1].length, 2); // and a comma on the line before
  assert.equal(
    edit(added, (c) => c.base.collision.pop()),
    arm,
  );
});

test('one-line lists stay on one line', () => {
  const added = edit(arm, (c) => c.collision.ignore.push(['a', 'b']));
  assert.match(added, /"ignore": \[\["base", "elevator"\], \["a", "b"\]\],/);
  assert.equal(
    edit(added, (c) => c.collision.ignore.pop()),
    arm,
  );
  assert.match(
    edit(added, (c) => c.collision.ignore.shift()),
    /"ignore": \[\["a", "b"\]\],/,
  );
  assert.match(
    edit(arm, (c) => c.collision.ignore.pop()),
    /"ignore": \[\],/,
  );
});

test('comments stay with what they describe', () => {
  const added = edit(arm, (c) => c.collision.pairs.push({ a: 'x', b: 'y' }));
  assert.match(added, /"margin": 0\.003 \},  \/\/ close by design at the joint\n {6}\{ "a": "x", "b": "y" \}\n/);
  assert.match(
    edit(arm, (c) => c.stages[3].collision.shift()),
    /\/\/ Two boxes/,
  );
});

test('empty lists made along the way are not written', () => assert.equal(patchJson(arm, { ...parse(arm), extra: [], more: {} }), arm));

test('random edits always give the right content', () => {
  let seed = 7;
  const random = (n) => {
    seed = (seed * 48271) % 2147483647;
    return seed % n;
  };
  for (const source of [arm, read('six_axis'), arm.replaceAll('\n', '\r\n'), JSON.stringify(parse(arm)), JSON.stringify(parse(arm), null, 2)]) {
    // Make many edits in a row, checking the content after each one.
    let text = source;
    for (let i = 0; i < 300; i++) {
      text = edit(text, (c) => {
        const bodies = [c.base, ...c.stages];
        const body = bodies[random(bodies.length)];
        body.collision ??= [structuredClone(box)];
        const list = body.collision;

        // Add, remove, change or move a random shape.
        const k = random(list.length + 1);
        const action = random(4);
        if (action === 0 || !list.length) {
          list.push({ ...structuredClone(box), name: `n${i}` });
        } else if (action === 1) {
          list.splice(k, 1);
        } else if (action === 2) {
          Object.assign(list[k % list.length], { name: `m${i}`, radius: i / 8 });
        } else {
          delete list[k % list.length].radius;
        }
        if (random(3) === 0) {
          c.collision.ignore.splice(random(3), random(3), ['p', `q${i}`]);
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
