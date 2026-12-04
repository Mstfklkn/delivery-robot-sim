import { defineConfig } from 'vite'

export default defineConfig({
  server: { port: 5173, open: false },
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
