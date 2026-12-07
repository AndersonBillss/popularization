import { resolve } from 'node:path'
import { fileURLToPath } from 'node:url'
import { defineConfig } from 'vite'
import react from '@vitejs/plugin-react'

const appRoot = fileURLToPath(new URL('.', import.meta.url))

export default defineConfig({
  root: appRoot,
  base: './',
  define: { 'process.env.NODE_ENV': JSON.stringify('production') },
  plugins: [react()],
  build: {
    target: 'esnext',
    outDir: resolve(appRoot, 'static'),
    emptyOutDir: true,
    lib: {
      entry: resolve(appRoot, 'src/cosserat-main.tsx'),
      formats: ['es'],
      fileName: () => 'cosserat-rod-app.js',
      cssFileName: 'cosserat-rod-app',
    },
    rollupOptions: { output: { inlineDynamicImports: true, assetFileNames: 'cosserat-rod-app[extname]' } },
  },
})
