// Browser-level tests for the SPA.
//
// Each test drives Chromium against the real server and the built bundle in
// `dist`: the shell, the 30 Hz WebSocket stream and the command round trip are
// the parts that unit tests with a mocked store cannot see.

import { expect, test } from '@playwright/test';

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
