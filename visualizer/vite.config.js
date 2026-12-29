import { defineConfig } from 'vite';
import { robots } from './robots.js';

export default defineConfig({
  base: './',
  plugins: [robots()],
  // Example robots live beside this package, at the repository root.
  // Saving one must not reload the page.
  server: { fs: { allow: ['..'] }, watch: { ignored: ['**/examples/**'] } },
  assetsInclude: ['**/*.stl', '**/*.step', '**/*.glb'],
  build: { target: 'es2022', chunkSizeWarningLimit: 1500 },
});
