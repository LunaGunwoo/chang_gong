import tailwindcss from '@tailwindcss/vite';
import react from '@vitejs/plugin-react';
import fs from 'fs';
import http from 'node:http';
import path from 'path';
import { defineConfig } from 'vite';

function port(value: string | undefined, fallback: number) {
  if (value === undefined) return fallback;
  if (!/^\d+$/.test(value) || Number(value) < 1 || Number(value) > 65535) {
    throw new Error('VISIONBOAT_WEB_PORT and VISIONBOAT_API_PORT must be valid port numbers');
  }
  return Number(value);
}

export default defineConfig(() => {
  const webPort = port(process.env.VISIONBOAT_WEB_PORT, 3000);
  const apiPort = port(process.env.VISIONBOAT_API_PORT, 8780);
  const cameraPort = port(process.env.VISIONBOAT_CAMERA_PORT, 8795);
  const apiProxyAgent = new http.Agent({ keepAlive: true, maxSockets: 16 });
  const loopback = {
    host: '127.0.0.1',
    port: webPort,
    strictPort: true,
    proxy: {
      '/api': { target: `http://127.0.0.1:${apiPort}`, changeOrigin: true, agent: apiProxyAgent },
      '/camera': { target: `http://127.0.0.1:${cameraPort}`, changeOrigin: true },
    },
  };
  return {
    plugins: [
      react(),
      tailwindcss(),
      // Copies src/assets into dist/ so root-relative URLs like
      // "/src/assets/images/..." (e.g. generate_image output) still resolve
      // in production builds. Do not remove.
      {
        name: 'copy-unbundled-src-assets',
        apply: 'build',
        closeBundle(error?: Error): void {
          if (error) {
            return;
          }
          const distDir = path.resolve(import.meta.dirname, 'dist');
          const srcAssets = path.resolve(import.meta.dirname, 'src/assets');
          const distAssets = path.resolve(distDir, 'src/assets');
          if (fs.existsSync(distDir) && fs.existsSync(srcAssets)) {
            fs.cpSync(srcAssets, distAssets, { recursive: true, force: true });
          }
        },
      },
    ],
    resolve: {
      alias: {
        '@': path.resolve(import.meta.dirname, '.'),
      },
    },
    server: {
      ...loopback,
      // HMR is disabled in AI Studio via DISABLE_HMR env var.
      // Do not modify—file watching is disabled to prevent flickering during agent edits.
      hmr: process.env.DISABLE_HMR !== 'true',
      // Disable file watching when DISABLE_HMR is true to save CPU during agent edits.
      watch: process.env.DISABLE_HMR === 'true' ? null : {},
    },
    preview: loopback,
  };
});
