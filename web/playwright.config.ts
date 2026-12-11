import { defineConfig } from '@playwright/test';

// Browser-level tests for the Vue SPA.
//
// They run against the real `robospace serve` process and the built bundle in
// `web/dist`, not a mock: the shell, the WebSocket stream, the command round
// trip and the static files are all exercised together. Build both first:
//
//   cargo build -p robospace
//   pnpm -C web build
//
// `ROBOSPACE_E2E_PORT` moves the server off the default port and
// `ROBOSPACE_E2E_BIN` points at another build of the binary.

const port = Number(process.env.ROBOSPACE_E2E_PORT ?? 8791);
const binary = process.env.ROBOSPACE_E2E_BIN ?? '../target/debug/robospace';

// The server under test is always on loopback. A shell that exports a proxy
// (this repository's development machines and some CI images do) would send
// Playwright's readiness probe for 127.0.0.1 through it, and the probe never
// succeeds. Drop the proxy for the runner and everything it spawns.
for (const name of [
  'HTTP_PROXY',
  'HTTPS_PROXY',
  'ALL_PROXY',
  'http_proxy',
  'https_proxy',
  'all_proxy',
]) {
  delete process.env[name];
}

export default defineConfig({
  testDir: './e2e',
  // `.e2e.ts`, not `.spec.ts`: vitest collects `*.spec.ts` and would try to run
  // these with the wrong test runner.
  testMatch: '**/*.e2e.ts',
  timeout: 60_000,
  fullyParallel: false,
  workers: 1,
  forbidOnly: Boolean(process.env.CI),
  reporter: process.env.CI ? [['list'], ['html', { open: 'never' }]] : 'list',
  use: {
    baseURL: `http://127.0.0.1:${port}`,
    viewport: { width: 1440, height: 900 },
    trace: 'retain-on-failure',
  },
  webServer: {
    // The server exits when the assets are missing, which fails the run with
    // its own message instead of a silent timeout.
    command: `${binary} serve --host 127.0.0.1 --port ${port} --scenario stand --backend kinematic --rtf 1 --publish-hz 30 --no-ros --web-dir dist`,
    url: `http://127.0.0.1:${port}/api/health`,
    reuseExistingServer: false,
    timeout: 120_000,
    stdout: 'pipe',
    stderr: 'pipe',
  },
});
