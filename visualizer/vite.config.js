import { defineConfig } from 'vite';

export default defineConfig({
  base: './',
  // Example robots live beside this package, at the repository root.
  server: { fs: { allow: ['..'] } },
  assetsInclude: ['**/*.stl', '**/*.step', '**/*.glb'],
  build: { target: 'es2022', chunkSizeWarningLimit: 1500 },
});
