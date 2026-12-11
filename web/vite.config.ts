import { defineConfig } from 'vite';
import vue from '@vitejs/plugin-vue';

// The dev server proxies the API so `pnpm dev` talks to a running
// `robospace serve` on the same origin, exactly like the embedded build.
export default defineConfig({
  plugins: [vue()],
  server: {
    port: 5173,
    proxy: {
      '/api': {
        target: 'http://127.0.0.1:8770',
        changeOrigin: false,
        ws: true,
      },
    },
  },
  build: {
    outDir: 'dist',
    emptyOutDir: true,
    target: 'es2022',
    // three.js and echarts dominate the bundle. The SPA is served from the
    // binary on localhost, so the 500 kB default is not the right budget here.
    chunkSizeWarningLimit: 1400,
  },
});
