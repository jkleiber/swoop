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

async function fetchFile(name: string, url: string): Promise<Response> {
  const response = await fetch(url);
  if (!response.ok) {
    throw new Error(`${name} could not be loaded`);
  }
  return response;
}

async function download(name: string, url: string): Promise<File> {
  const response = await fetchFile(name, url);
  return new File([await response.arrayBuffer()], name);
}

async function served(): Promise<{ folder: string; robots: { name: string; cad: string[] }[] } | null> {
  try {
    // A plain web host may answer any path with a page.
    const response = await fetch('robots/');
    const isJson = response.headers.get('content-type')?.includes('json');
    return response.ok && isJson ? await response.json() : null;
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
            const response = await fetchFile(name, url);
            return (await response.json()).text;
          },
          cad: () => {
            const cadFolder = `robots/cad/${encodeURIComponent(name.slice(0, -5))}`;
            return Promise.all(cad.map((file) => download(file, `${cadFolder}/${encodeURIComponent(file)}`)));
          },
          save: async (base, text) => {
            const request = { method: 'PUT', headers: { 'content-type': 'application/json' }, body: JSON.stringify({ base, text }) };
            const response = await fetch(url, request).catch(() => {
              throw new Error('the server is not responding');
            });
            const reply = await response.json().catch(() => ({}));
            if (response.status === 409) {
              return reply.text;
            }
            if (!response.ok) {
              throw new Error(reply.error ?? `error ${response.status}`);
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
              .filter(([file]) => file.startsWith(folder))
              .map(async ([file, url]) => download(file.slice(folder.length), await url())),
          ),
      };
    }),
  };
}
