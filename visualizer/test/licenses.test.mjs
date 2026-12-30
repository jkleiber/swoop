// Checks that ../licenses/visualizer.txt names the versions in use, and that the built page comes with every license.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';

const read = (path) => readFileSync(new URL(path, import.meta.url), 'utf8');
const { dependencies } = JSON.parse(read('../package.json'));
const version = (name) => JSON.parse(read(`../node_modules/${name}/package.json`)).version;

test('licenses/visualizer.txt names the versions in use', () => {
  const notices = read('../../licenses/visualizer.txt');
  const [, emscripten] = read('../../scripts/setup-emsdk.sh').match(/EMSDK_VERSION:-([\d.]+)/);
  assert(notices.includes(`/emscripten/tree/${emscripten}\n`), `Emscripten ${emscripten}`);
  assert(notices.includes(`/occt-import-js/tree/${version('occt-import-js')}\n`), 'occt-import-js; also check its Open CASCADE version');
});

test('the built page comes with every license', () => {
  const built = read('../dist/licenses.txt');
  for (const name of Object.keys(dependencies)) {
    assert(built.includes(`\n${name} ${version(name)}\n`), name);
  }
  for (const file of ['LICENSE', 'licenses/planner.txt', 'licenses/visualizer.txt']) {
    assert(built.includes(read(`../../${file}`).trim()), file);
  }
  assert(read('../dist/index.html').includes('href="./licenses.txt"'), 'the page links to them');
});
