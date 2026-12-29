// Vite plugin that serves the robot configurations in one folder, with their
// CAD, and saves edits back to them. Set SWOOP_ROBOTS to use another folder;
// the CAD for arm.json is in cad/arm/.
import { readdir, readFile, writeFile } from 'node:fs/promises';
import { basename, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parse } from 'jsonc-parser';

const MAX_SIZE = 4 << 20; // bytes in a request, which holds the configuration twice

const EXAMPLES = fileURLToPath(new URL('../examples', import.meta.url));

/** The JSON in a request, or undefined if it is too large. */
async function readBody(request) {
  let size = 0;
  const chunks = [];
  for await (const chunk of request) {
    // Read on without keeping it, as closing the connection early can lose the reply that says why.
    size += chunk.length;
    if (size <= MAX_SIZE) {
      chunks.push(chunk);
    }
  }
  return size > MAX_SIZE ? undefined : JSON.parse(Buffer.concat(chunks).toString('utf8'));
}

/** Whether a request comes from this page. Other web sites open in the same browser must not be able to write here. */
function isSameOrigin({ headers }) {
  // Browsers send "null" for pages without an origin, such as local files.
  return URL.canParse(headers.origin) && new URL(headers.origin).host === headers.host;
}

function isRobotConfig(text) {
  const errors = [];
  const value = parse(text.replace(/^\uFEFF/, ''), errors); // a byte order mark is not JSON, but the core accepts it
  return errors.length === 0 && Array.isArray(value?.stages);
}

export function robots(location = process.env.SWOOP_ROBOTS ?? EXAMPLES) {
  const folder = resolve(location);
  const cadFolder = (robotName) => `cad/${robotName.slice(0, -'.json'.length)}`;

  /** The robots in the folder, with the names of their CAD files. */
  async function list() {
    const names = (await readdir(folder)).filter((file) => file.endsWith('.json')).sort();
    return Promise.all(
      names.map(async (name) => {
        const entries = await readdir(`${folder}/${cadFolder(name)}`, { withFileTypes: true }).catch(() => []);
        const files = entries.filter((entry) => entry.isFile());
        return { name, cad: files.map((entry) => entry.name) };
      }),
    );
  }

  let writing = Promise.resolve(); // one at a time, so that check and write stay together

  // GET / lists the robots, GET reads a configuration or CAD file, and PUT replaces a configuration.
  async function handle(request, response) {
    const send = (status, value, type = 'application/json') => {
      response.writeHead(status, { 'content-type': type, 'cache-control': 'no-store' });
      response.end(type === 'application/json' ? JSON.stringify(value) : value);
    };

    const path = decodeURIComponent(new URL(request.url, 'http://localhost').pathname).slice(1);
    const all = await list();
    if (request.method === 'GET' && path === '') {
      return send(200, { folder: basename(folder), robots: all });
    }

    // Only names from the listing are ever opened, so paths cannot leave the folder.
    const isRobot = all.some((robot) => robot.name === path);
    if (request.method === 'GET' && isRobot) {
      return send(200, { text: await readFile(`${folder}/${path}`, 'utf8') });
    }
    const cadPaths = all.flatMap((robot) => robot.cad.map((file) => `${cadFolder(robot.name)}/${file}`));
    if (request.method === 'GET' && cadPaths.includes(path)) {
      return send(200, await readFile(`${folder}/${path}`), 'application/octet-stream');
    }

    if (request.method === 'PUT' && isRobot) {
      if (!isSameOrigin(request)) {
        return send(403, { error: 'wrong origin' });
      }
      const body = await readBody(request);
      if (body === undefined) {
        return send(413, { error: 'the configuration is too large' });
      }
      const { base, text } = body ?? {};
      if (typeof base !== 'string' || typeof text !== 'string') {
        return send(400, { error: 'expected base and text' });
      }
      if (!isRobotConfig(text)) {
        return send(400, { error: 'not a robot configuration' });
      }

      // `base` is what the page last read. If the file is no longer that, return its text for the user to decide.
      const write = writing.then(async () => {
        const current = await readFile(`${folder}/${path}`, 'utf8');
        if (current !== base) {
          return send(409, { text: current });
        }
        await writeFile(`${folder}/${path}`, text);
        send(200, {});
      });
      writing = write.catch(() => {});
      return write;
    }
    send(404, { error: 'not found' });
  }

  // Unexpected errors return only their code, as messages can hold local paths.
  const install = (server) => {
    server.middlewares.use('/robots', (request, response) => {
      handle(request, response).catch((error) => {
        if (!response.headersSent) {
          response.writeHead(500, { 'content-type': 'application/json' });
        }
        response.end(JSON.stringify({ error: error.code ?? 'failed' }));
      });
    });
  };
  return { name: 'swoop-robots', configureServer: install, configurePreviewServer: install };
}
