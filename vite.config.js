import { defineConfig } from 'vite'

// The Playwright E2E server (ADR_E2E=1) runs with HMR off: a file-watch event can then never
// hot-update or reload the page in the middle of a test.
const E2E_SERVER = process.env.ADR_E2E === '1'

export default defineConfig({
  server: { port: 5173, open: false, ...(E2E_SERVER ? { hmr: false } : {}) },
  build: { target: 'es2022', chunkSizeWarningLimit: 1200 },
  test: {
    include: ['tests/unit/**/*.test.js', 'tests/integration/**/*.test.js'],
    environment: 'node',
    coverage: {
      provider: 'v8',
      include: ['src/**/*.js'],
      // Browser-only bootstrap/rendering code is covered by the Playwright smoke test instead
      exclude: [
        'src/main.js', 'src/render/SceneRenderer.js', 'src/ui/Dashboard.js', 'src/ui/ParameterPanel.js',
        'src/environment/textures.js',
      ],
      thresholds: { lines: 80, functions: 80, branches: 80, statements: 80 },
    },
  },
})
