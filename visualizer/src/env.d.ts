declare module '*/wasm/trajopt.js' {
  const create: (options: { locateFile: () => string }) => Promise<import('./core').Core>;
  export default create;
}

declare module 'occt-import-js' {
  interface Mesh {
    name: string;
    color?: [number, number, number];
    attributes: { position: { array: number[] }; normal?: { array: number[] } };
    index: { array: number[] };
  }
  interface Occt {
    ReadStepFile(
      data: Uint8Array,
      params: { linearUnit: 'meter' } | null,
    ): { success: boolean; meshes: Mesh[] };
  }
  const init: (options: { locateFile: () => string }) => Promise<Occt>;
  export default init;
}
