// Vite plugin that serves licenses.txt, with the licenses of Swoop and of everything built into the page.
import { globSync, readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

const FILE = 'licenses.txt';

const read = (path) => readFileSync(new URL(path, import.meta.url), 'utf8').trim();

/** The license of an npm package, under its name and version. */
function packageLicense(name) {
  const folder = `node_modules/${name}`;
  const [file] = globSync('LICENSE*', { cwd: fileURLToPath(new URL(folder, import.meta.url)) });
  if (!file) {
    throw new Error(`No license file in ${folder}`);
  }
  const { version } = JSON.parse(read(`${folder}/package.json`));
  const rule = '='.repeat(80);
  return `${rule}\n${name} ${version}\n${rule}\n\nhttps://www.npmjs.com/package/${name}/v/${version}\n\n${read(`${folder}/${file}`)}`;
}

function allLicenses() {
  // The packages in `dependencies` are the ones built into the page.
  const packages = Object.keys(JSON.parse(read('package.json')).dependencies);
  const texts = [read('../LICENSE'), read('../licenses/planner.txt'), read('../licenses/visualizer.txt'), ...packages.map(packageLicense)];
  return `Swoop\n\n${texts.join('\n\n')}\n`;
}

export function licenses() {
  return {
    name: 'swoop-licenses',

    // The development server has no build output to serve the file from.
    configureServer(server) {
      server.middlewares.use(`/${FILE}`, (_request, response) => {
        response.setHeader('content-type', 'text/plain; charset=utf-8');
        response.end(allLicenses());
      });
    },

    generateBundle() {
      this.emitFile({ type: 'asset', fileName: FILE, source: allLicenses() });
    },
  };
}
