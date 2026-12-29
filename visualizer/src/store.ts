// Loads robots and saves edits to the file each came from. With a server (npm
// run dev or preview) that is the robot's own file; a plain web host has only the
// read-only examples built into the app.
const examples = import.meta.glob<string>('../../examples/*.json', { query: '?raw', import: 'default' });
const exampleCad = import.meta.glob<string>('../../examples/cad/**/*', { query: '?url', import: 'default' });

export interface Robot {
  name: string; // file name
  load(): Promise<string>;
  cad(): Promise<File[]>;

  /** Replaces `base`; returns the file's text instead if it is no longer that. */
  save?(base: string, text: string): Promise<string | null>;
}

const download = async (name: string, url: string) => {
  const r = await fetch(url);
  if (!r.ok) {
    throw new Error(`${name} could not be loaded`);
  }
  return new File([await r.arrayBuffer()], name);
};

async function served(): Promise<{ folder: string; robots: { name: string; cad: string[] }[] } | null> {
  try {
    const r = await fetch('robots/');
    return r.ok && r.headers.get('content-type')?.includes('json') ? await r.json() : null;
  } catch {
    return null;
  }
}

export async function listRobots(): Promise<{ folder: string; robots: Robot[] }> {
  const server = await served();
  if (server) {
    return {
      folder: server.folder,
      robots: server.robots.map(({ name, cad }) => {
        const url = `robots/${encodeURIComponent(name)}`;
        return {
          name,
          load: async () => {
            const r = await fetch(url);
            if (!r.ok) {
              throw new Error(`${name} could not be loaded`);
            }
            return (await r.json()).text;
          },
          cad: () => {
            const cadFolder = `robots/cad/${encodeURIComponent(name.slice(0, -5))}`;
            return Promise.all(cad.map((f) => download(f, `${cadFolder}/${encodeURIComponent(f)}`)));
          },
          save: async (base, text) => {
            const request = { method: 'PUT', headers: { 'content-type': 'application/json' }, body: JSON.stringify({ base, text }) };
            const r = await fetch(url, request).catch(() => {
              throw new Error('the server is not responding');
            });
            const reply = await r.json().catch(() => ({}));
            if (r.status === 409) {
              return reply.text;
            }
            if (!r.ok) {
              throw new Error(reply.error ?? `error ${r.status}`);
            }
            return null;
          },
        };
      }),
    };
  }
  return {
    folder: 'examples',
    robots: Object.entries(examples).map(([path, load]) => {
      const folder = path.replace('/examples/', '/examples/cad/').replace(/\.json$/, '/');
      return {
        name: path.split('/').pop()!,
        load,
        cad: () =>
          Promise.all(
            Object.entries(exampleCad)
              .filter(([p]) => p.startsWith(folder))
              .map(async ([p, url]) => download(p.slice(folder.length), await url())),
          ),
      };
    }),
  };
}
