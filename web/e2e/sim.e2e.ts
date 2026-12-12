// Browser-level tests for the SPA.
//
// Each test drives Chromium against the real server and the built bundle in
// `dist`: the shell, the 30 Hz WebSocket stream and the command round trip are
// the parts that unit tests with a mocked store cannot see.

import { expect, test, type Page } from '@playwright/test';

const status = (page: Page) => page.locator('.status .mono').first();

async function openLive(page: Page): Promise<void> {
  await page.goto('/');
  await expect(status(page)).toHaveText('live', { timeout: 20_000 });
}

async function latestSnapshot(page: Page): Promise<{
  base: { pose: { position: [number, number, number] } };
  cmd: { vx: number };
  faults: string[];
}> {
  const response = await page.request.get('/api/snapshot');
  return (await response.json()) as {
    base: { pose: { position: [number, number, number] } };
    cmd: { vx: number };
    faults: string[];
  };
}

// The server is shared by every test in the worker. Restore a known stand
// state before each one so a previous scenario, velocity or fault cannot leak
// into the next test's assertions.
test.beforeEach(async ({ page }) => {
  await page.request.post('/api/command', {
    data: { type: 'scenario', action: 'reset' },
  });
  await page.request.post('/api/command', {
    data: { type: 'scenario', action: 'start', name: 'stand' },
  });
});

test('the shell renders and the stream goes live', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (error) => errors.push(error.message));
  page.on('console', (message) => {
    if (message.type() === 'error') {
      errors.push(message.text());
    }
  });

  await page.goto('/');
  await expect(page.locator('.brand-text strong')).toHaveText('robospace');
  await expect(page.locator('.status .mono').first()).toHaveText('live', {
    timeout: 20_000,
  });
  await expect(page.locator('.chips')).toContainText('kinematic');
  await expect(page.locator('.chips')).toContainText('schema 4');
  await expect(page.locator('.viewport canvas')).toBeVisible();
  await expect(page.locator('.viewport .overlay')).toContainText('flat');
  // The policy that actually drives the joints is named in the top bar.
  await expect(page.locator('.badge')).toContainText('STAND CONTROLLER');
  expect(errors).toEqual([]);
});

test('pause and resume round-trip through the command API', async ({ page }) => {
  await page.goto('/');
  const pause = page.getByRole('button', { name: 'pause', exact: true });
  await expect(pause).toBeVisible({ timeout: 20_000 });
  await pause.click();
  const resume = page.getByRole('button', { name: 'resume', exact: true });
  await expect(resume).toBeVisible({ timeout: 20_000 });
  await resume.click();
  await expect(pause).toBeVisible({ timeout: 20_000 });
});

test('switching terrain changes the running preset', async ({ page }) => {
  await page.goto('/');
  const overlay = page.locator('.viewport .overlay');
  await expect(overlay).toContainText('flat', { timeout: 20_000 });

  const terrain = page.locator('.pad select').nth(1);
  await terrain.selectOption('rough');
  await expect(overlay).toContainText('rough', { timeout: 20_000 });

  await terrain.selectOption('flat');
  await expect(overlay).toContainText('flat', { timeout: 20_000 });
});

test('the velocity pad shows the value it will publish', async ({ page }) => {
  await page.goto('/');
  const vx = page.locator('.pad input[type=range]').first();
  await expect(vx).toBeVisible({ timeout: 20_000 });
  await vx.fill('0.5');
  await expect(page.locator('.pad .axis-value').first()).toHaveText('0.50');

  // `stop` returns the pad to zero.
  await page.getByRole('button', { name: 'stop', exact: true }).click();
  await expect(page.locator('.pad .axis-value').first()).toHaveText('0.00');
});

test('the joints tab swaps the side panel', async ({ page }) => {
  await page.goto('/');
  await expect(page.locator('.panel.tabbed .board')).toBeVisible({ timeout: 20_000 });

  await page.getByRole('button', { name: 'joints', exact: true }).click();
  const tree = page.locator('.panel.tabbed .tree');
  await expect(tree).toBeVisible();
  await expect(tree.locator('.row').first()).toBeVisible();

  await page.getByRole('button', { name: 'power & can', exact: true }).click();
  await expect(page.locator('.panel.tabbed .board')).toBeVisible();
  await expect(tree).toHaveCount(0);
});

test('the stairs terrain is published as well as flat and rough', async ({ page }) => {
  await openLive(page);
  const overlay = page.locator('.viewport .overlay');
  const terrain = page.locator('.pad select').nth(1);

  await expect(terrain).toHaveValue('flat');
  for (const value of ['rough', 'stairs', 'flat']) {
    await terrain.selectOption(value);
    await expect(page.locator('.chips')).toContainText(value, { timeout: 20_000 });
    await expect(overlay).toContainText(value, { timeout: 20_000 });
  }
});

test('starting a scenario changes the running preset', async ({ page }) => {
  await openLive(page);
  await page.locator('.pad select').first().selectOption('walk-straight');
  await page.getByRole('button', { name: 'start', exact: true }).click();

  await expect(page.locator('.chips')).toContainText('walk-straight', { timeout: 20_000 });
  await expect(status(page)).toHaveText('live');
  await expect(page.locator('.badge')).toContainText(/POLICY|CONTROLLER|FALLBACK/);
  await expect(page.locator('.failure')).toHaveCount(0);
  await expect(page.locator('.toast')).toHaveCount(0);
});

test('reset clears the current velocity command', async ({ page }) => {
  await openLive(page);
  await page.locator('.pad input[type=range]').first().fill('0.5');
  await expect
    .poll(async () => (await latestSnapshot(page)).cmd.vx, { timeout: 20_000 })
    .toBeGreaterThan(0.4);

  await page.getByRole('button', { name: 'reset', exact: true }).click();
  await expect.poll(async () => (await latestSnapshot(page)).cmd.vx).toBe(0);
  await expect(page.locator('.pad .axis-value').first()).toHaveText('0.00');
  await expect(status(page)).toHaveText('live');
});

test('WASD and QE drive the velocity pad', async ({ page }) => {
  await openLive(page);
  await page.locator('.brand-text strong').click();
  const [vx, vy, yaw] = await Promise.all([
    page.locator('.pad .axis-value').nth(0),
    page.locator('.pad .axis-value').nth(1),
    page.locator('.pad .axis-value').nth(2),
  ]);

  await page.keyboard.down('w');
  await page.keyboard.down('a');
  await page.keyboard.down('q');
  await expect(vx).toHaveText('0.50');
  await expect(vy).toHaveText('0.30');
  await expect(yaw).toHaveText('0.80');

  await page.keyboard.up('q');
  await page.keyboard.up('a');
  await page.keyboard.up('w');
  await expect(vx).toHaveText('0.00');
  await expect(vy).toHaveText('0.00');
  await expect(yaw).toHaveText('0.00');
});

test('fault injection is visible in the pad and in the stream', async ({ page }) => {
  await openLive(page);
  const header = page.locator('.pad .group').nth(2).locator('header');
  const checkbox = page.locator('.pad .fault').filter({ hasText: 'CAN drop' }).locator('input');

  await expect(checkbox).toBeVisible({ timeout: 20_000 });
  await checkbox.check();
  await expect(header).toContainText('1 active');
  await expect(page.locator('.pad .dot.warn')).toBeVisible();
  await expect
    .poll(async () => (await latestSnapshot(page)).faults)
    .toContain('can_drop');

  await checkbox.uncheck();
  await expect(header).not.toContainText('active');
  await expect
    .poll(async () => (await latestSnapshot(page)).faults)
    .not.toContain('can_drop');
});

test('the side panels fill from live snapshots', async ({ page }) => {
  await openLive(page);

  await expect(page.locator('.gait')).toContainText('cadence');
  await expect(page.locator('.gait')).toContainText('distance');
  await expect(page.locator('.gait')).toContainText(/0\.7\d\d\s*m/);
  const snapshot = await latestSnapshot(page);
  expect(snapshot.base.pose.position[2]).toBeGreaterThan(0.7);
  expect(snapshot.base.pose.position[2]).toBeLessThan(0.8);
  await expect(page.locator('.telemetry .panel-title')).toContainText(/[1-9]\d* samples/);
  await expect(page.locator('.telemetry .chart')).toHaveCount(2);
  await expect(page.locator('.panel.tabbed .board')).toContainText('f/s');
  await expect(page.locator('.panel.tabbed .board')).toContainText('err');
});

test('a dropped stream reconnects automatically', async ({ page }) => {
  let connections = 0;
  let dropped = false;
  await page.routeWebSocket(/\/api\/stream/, (route) => {
    const id = (connections += 1);
    const server = route.connectToServer();
    server.onMessage((message) => {
      if (id === 1 && !dropped) {
        dropped = true;
        route.close();
        return;
      }
      route.send(message);
    });
  });

  await openLive(page);
  await expect.poll(() => connections, { timeout: 20_000 }).toBeGreaterThanOrEqual(2);
  await expect(status(page)).toHaveText('live');
});

test('a schema mismatch stops the stream with a clear notice', async ({ page }) => {
  const snapshot = (await (await page.request.get('/api/snapshot')).json()) as {
    schema: number;
  };
  let connections = 0;
  await page.routeWebSocket(/\/api\/stream/, (route) => {
    connections += 1;
    route.send(
      JSON.stringify({
        type: 'snapshot',
        schema: snapshot.schema + 1,
        data: snapshot,
      }),
    );
  });

  await page.goto('/');
  await expect(status(page)).toHaveText('schema mismatch', { timeout: 20_000 });
  await expect(page.locator('.notice')).toContainText(
    `server speaks schema ${snapshot.schema + 1}, this client speaks ${snapshot.schema}`,
  );
  await expect.poll(() => connections).toBe(1);
});
