// Vite plugin that serves the robot configurations in one folder, with their
// CAD, and saves edits back to them. Set TRAJOPT_ROBOTS to use another folder;
// the CAD for arm.json is in cad/arm/.
import { readdir, readFile, writeFile } from 'node:fs/promises';
import { basename, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parse } from 'jsonc-parser';

const MAX_SIZE = 4 << 20;

export function robots(dir = process.env.TRAJOPT_ROBOTS ?? fileURLToPath(new URL('../examples', import.meta.url))) {
  dir = resolve(dir);

  // The robots in the folder, with the names of their CAD files.
  async function list() {
    const names = (await readdir(dir)).filter((f) => f.endsWith('.json')).sort();
    return Promise.all(
      names.map(async (name) => {
        const entries = await readdir(`${dir}/cad/${name.slice(0, -5)}`, { withFileTypes: true }).catch(() => []);
        return { name, cad: entries.filter((e) => e.isFile()).map((e) => e.name) };
      }),
    );
  }

  // Reads a request's JSON, or null if it is too large.
  async function body(req) {
    let size = 0;
    const chunks = [];
    for await (const chunk of req) {
      size += chunk.length;
      if (size > MAX_SIZE) {
        return null;
      }
      chunks.push(chunk);
    }
    return JSON.parse(Buffer.concat(chunks).toString('utf8'));
  }

  let writing = Promise.resolve(); // one at a time, so that check and write stay together

  // Handles GET / (list), GET a file, and PUT a configuration.
  async function handle(req, res) {
    const send = (status, value, type = 'application/json') => {
      res.writeHead(status, { 'content-type': type, 'cache-control': 'no-store' });
      res.end(type === 'application/json' ? JSON.stringify(value) : value);
    };

    const path = decodeURIComponent(new URL(req.url, 'http://x').pathname).slice(1);
    const all = await list();
    if (req.method === 'GET' && path === '') {
      return send(200, { folder: basename(dir), robots: all });
    }

    // Only names from the listing are ever opened, so paths cannot leave the folder.
    const robot = all.find((r) => r.name === path);
    if (req.method === 'GET') {
      if (robot) {
        return send(200, { text: await readFile(`${dir}/${path}`, 'utf8') });
      }
      const owner = all.find((r) => r.cad.some((f) => path === `cad/${r.name.slice(0, -5)}/${f}`));
      if (owner) {
        return send(200, await readFile(`${dir}/${path}`), 'application/octet-stream');
      }
    }

    if (req.method === 'PUT' && robot) {
      // Other web sites open in the same browser must not be able to write here.
      if (!req.headers.origin || new URL(req.headers.origin).host !== req.headers.host) {
        return send(403, { error: 'wrong origin' });
      }

      // Reject text that does not parse or has no stages.
      const { base, text } = (await body(req)) ?? {};
      const errors = [];
      if (typeof base !== 'string' || typeof text !== 'string') {
        return send(400, { error: 'expected base and text' });
      }
      const value = parse(text, errors);
      if (errors.length || !Array.isArray(value?.stages)) {
        return send(400, { error: 'not a robot configuration' });
      }

      // Write only if the file still equals `base`. Otherwise return 409 with its current text.
      const write = writing.then(async () => {
        const current = await readFile(`${dir}/${path}`, 'utf8');
        if (current !== base) {
          return send(409, { text: current });
        }
        await writeFile(`${dir}/${path}`, text);
        send(200, {});
      });
      writing = write.catch(() => {});
      return write;
    }
    send(404, { error: 'not found' });
  }

  // Registers the handler. Unexpected errors return only their code, not local paths.
  const install = (server) => {
    server.middlewares.use('/robots', (req, res) => {
      handle(req, res).catch((e) => {
        if (!res.headersSent) {
          res.writeHead(500, { 'content-type': 'application/json' });
        }
        res.end(JSON.stringify({ error: e.code ?? 'failed' }));
      });
    });
  };
  return { name: 'trajopt-robots', configureServer: install, configurePreviewServer: install };
}
