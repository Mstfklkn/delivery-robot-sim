import { defineConfig, devices } from '@playwright/test'

// Behavioural waits in the specs are measured in SIMULATED time (tests/e2e/support/sim.js), so
// a slow renderer cannot change what a test proves. The wall-clock limits below only bound how
// long a slow software renderer (headless CI + SwiftShader) may take to draw the next frame and
// refresh the dashboard. No retries: a failure is reported, never masked.
const SLOW_RENDERER = Boolean(process.env.CI)

export default defineConfig({
  testDir: 'tests/e2e',
  timeout: SLOW_RENDERER ? 180_000 : 60_000,
  expect: { timeout: SLOW_RENDERER ? 20_000 : 5_000 },
  retries: 0,
  reporter: SLOW_RENDERER ? [['list'], ['html', { open: 'never' }]] : 'list',
  use: {
    baseURL: 'http://localhost:5174',
    viewport: { width: 1440, height: 900 },
    trace: SLOW_RENDERER ? 'retain-on-failure' : 'off',
    // Headless Chromium needs SwiftShader/ANGLE for WebGL
    launchOptions: { args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] },
  },
  projects: [{ name: 'chromium', use: { ...devices['Desktop Chrome'], viewport: { width: 1440, height: 900 } } }],
  webServer: {
    command: 'npx vite --port 5174 --strictPort',
    env: { ADR_E2E: '1' }, // HMR off: no file-watch reload during a test (vite.config.js)
    url: 'http://localhost:5174',
    reuseExistingServer: false,
    timeout: 30_000,
  },
})
