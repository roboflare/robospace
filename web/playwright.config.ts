import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { defineConfig, type PlaywrightTestConfig } from "@playwright/test";

const webRoot = path.dirname(fileURLToPath(import.meta.url));
const repoRoot = path.resolve(webRoot, "..");
for (const key of ["NO_PROXY", "no_proxy"] as const) {
  const current = process.env[key] ?? "";
  process.env[key] = [current, "127.0.0.1", "localhost"].filter(Boolean).join(",");
}
const binary = path.join(repoRoot, "target/debug/robospace");
const webDir = path.join(webRoot, "dist");
const emptyPath = "/tmp/robospace-e2e-empty";

function chromiumExecutable(): string | undefined {
  const fromEnv = process.env.PLAYWRIGHT_CHROMIUM;
  if (fromEnv && fs.existsSync(fromEnv)) return fromEnv;
  const cache = path.join(os.homedir(), ".cache/ms-playwright");
  if (!fs.existsSync(cache)) return undefined;
  const revisions = fs
    .readdirSync(cache)
    .flatMap((name) => {
      const match = /^chromium-(\d+)$/.exec(name);
      return match ? [{ name, revision: Number(match[1]) }] : [];
    })
    .sort((left, right) => right.revision - left.revision);
  for (const item of revisions) {
    for (const relative of ["chrome-linux64/chrome", "chrome-linux/chrome"]) {
      const candidate = path.join(cache, item.name, relative);
      if (fs.existsSync(candidate)) return candidate;
    }
  }
  return undefined;
}

function serve(
  port: number,
  can: number,
  imu: number,
  joy: number,
  depth: number,
  config?: string,
): string {
  const configArg = config ? `--config ${config} ` : "";
  return `mkdir -p ${emptyPath} && PATH=${emptyPath} "${binary}" ${configArg}serve --port ${port} --can-port ${can} --imu-port ${imu} --joy-port ${joy} --depth-port ${depth} --web-dir "${webDir}"`;
}

const executablePath = chromiumExecutable();
const launchOptions: NonNullable<PlaywrightTestConfig["use"]>["launchOptions"] = {
  args: ["--no-sandbox", "--disable-dev-shm-usage", "--no-proxy-server"],
};
if (executablePath) launchOptions.executablePath = executablePath;

export default defineConfig({
  testDir: "./e2e",
  timeout: 180_000,
  fullyParallel: false,
  workers: 1,
  reporter: "list",
  use: {
    headless: true,
    viewport: { width: 1280, height: 800 },
    permissions: ["clipboard-read", "clipboard-write"],
    launchOptions,
  },
  webServer: [
    {
      command: serve(8780, 8872, 8873, 8874, 8875),
      url: "http://127.0.0.1:8780",
      cwd: repoRoot,
      timeout: 60_000,
      reuseExistingServer: false,
    },
    {
      command: serve(8781, 8882, 8883, 8884, 8885, "configs/examples/rdk_x5_tri_one.yaml"),
      url: "http://127.0.0.1:8781",
      cwd: repoRoot,
      timeout: 60_000,
      reuseExistingServer: false,
    },
    {
      command: serve(8782, 8892, 8893, 8894, 8895, "configs/examples/tri_one_switch_open.yaml"),
      url: "http://127.0.0.1:8782",
      cwd: repoRoot,
      timeout: 60_000,
      reuseExistingServer: false,
    },
    {
      command: serve(8783, 8902, 8903, 8904, 8905, "configs/examples/rdk_x5_only.yaml"),
      url: "http://127.0.0.1:8783",
      cwd: repoRoot,
      timeout: 60_000,
      reuseExistingServer: false,
    },
  ],
});
