import { expect, type Locator, type Page, test } from "@playwright/test";

const DEFAULT_URL = "http://127.0.0.1:8780";
const EXAMPLE_URL = "http://127.0.0.1:8781";

function panel(page: Page, title: "Circuit" | "Motion"): Locator {
  return page.locator("section").filter({
    has: page.locator("strong", { hasText: title }),
  });
}

test("default board shows the live plant, both views, and a refused power-on", async ({ page }) => {
  test.setTimeout(120_000);
  const errors: string[] = [];
  page.on("pageerror", (error) => errors.push(error.message));
  await page.goto(DEFAULT_URL);

  const health = await page.request.get(`${DEFAULT_URL}/api/health`);
  expect(health.ok()).toBeTruthy();
  const body = (await health.json()) as {
    plant: string;
    circuit_backend: string;
    guest: string;
  };
  const scene = await (await page.request.get(`${DEFAULT_URL}/api/scene`)).json();

  const header = page.locator("header");
  await expect(header.getByRole("heading", { name: "RoboSpace" })).toBeVisible();
  await expect(header.locator("img")).toHaveAttribute("src", "/roboflare-mark.svg");
  await expect(header).not.toContainText("ROBOTO ORIGIN");
  await expect(header).not.toContainText("CAN tri_one");
  await expect(header).not.toContainText("t=");
  await expect(header.getByText("Language")).toHaveCount(0);
  expect(body.guest).toBe("off");
  expect(scene.can_path).toBe("tri_one");
  expect(scene.modules.map((item: { id: string }) => item.id)).toEqual([
    "battery",
    "tri_one",
    "rdk_x5",
  ]);

  const started = (await (await page.request.get(`${DEFAULT_URL}/api/snapshot`)).json()) as { t: number };
  await expect
    .poll(async () => {
      const snap = (await (await page.request.get(`${DEFAULT_URL}/api/snapshot`)).json()) as { t: number };
      return snap.t;
    })
    .toBeGreaterThan(started.t);

  const circuit = panel(page, "Circuit");
  await expect(circuit.locator("svg")).toContainText("D-Robotics RDK X5 main controller");
  await expect(circuit.locator("svg")).toContainText("RoboParty tri-in-one power and CAN board");
  await expect(circuit.locator("svg")).toContainText("ROBOTO ORIGIN 48 V pack");
  await expect(circuit.locator("svg")).toContainText("Power Type-C");
  await expect(circuit.locator("svg")).toContainText("Micro USB");
  await expect(circuit.locator("svg")).toContainText("HDMI");
  await expect(circuit.locator("svg")).toContainText("XT30 CAN0 left leg");
  await expect(circuit.locator("svg")).toContainText("XT30 CAN1 right leg waist");
  expect(scene.motors).toHaveLength(23);
  expect(scene.motors[0]).toMatchObject({ name: "left_thigh_yaw_joint", can: "can0", can_id: 1, master_id: 17 });
  expect(scene.motors[9]).toMatchObject({ name: "right_knee_joint", can: "can1", can_id: 10, master_id: 26 });
  await expect(circuit.locator("svg")).toContainText("Rear switch");
  await expect(circuit.locator("svg")).toContainText("USB3 1");
  await expect(circuit.locator("svg")).toContainText("TF card");
  await expect(circuit.locator("svg")).not.toContainText("typec_5v");
  await expect(circuit.locator("svg")).not.toContainText("usb_can");
  await expect(circuit.locator("svg")).not.toContainText("battery_xt60");
  await expect(circuit.locator("svg")).not.toContainText("rear_switch");
  const circuitStatus = circuit.locator(".circuit-status");
  await expect(circuitStatus).toContainText("vin5v");
  await expect(circuitStatus).toContainText("rail5v");
  await expect(circuitStatus).toContainText("bat48");
  await expect(circuitStatus).toContainText("typec_5v");
  await expect(circuitStatus).toContainText("usb_can");
  await expect(circuitStatus).toContainText("battery_xt60");
  await expect(circuitStatus).toContainText("rear_switch");
  if (body.circuit_backend === "ngspice") {
    await expect(circuitStatus).toContainText("V");
    await expect(circuitStatus).toContainText("A");
    await expect(circuit.locator("svg")).toContainText("Power Type-C");
    await expect(circuit.locator("svg")).toContainText(" V");
  }
  const pageSize = () =>
    page.evaluate(() => ({
      w: document.documentElement.scrollWidth,
      h: document.documentElement.scrollHeight,
      scale: window.visualViewport?.scale ?? 1,
    }));
  const before = await pageSize();
  await page.waitForTimeout(1000);
  const after = await pageSize();
  expect(after.w).toBeLessThanOrEqual(before.w + 1);
  expect(after.h).toBeLessThanOrEqual(before.h + 1);
  expect(after.scale).toBeLessThan(1.05);
  if (scene.board_models === "loaded") {
    await expect(circuit.getByText("Outline only")).toHaveCount(0);
  } else {
    await expect(circuit.getByText("Outline only")).toBeVisible();
  }

  const motion = panel(page, "Motion");
  await expect(motion.locator("canvas")).toBeVisible();
  await expect(motion.locator("table")).toContainText("left_thigh_yaw_joint");
  await expect(motion.locator("table")).toContainText("right_knee_joint");
  await expect(motion.locator("table")).toContainText("can1");
  await expect(motion.locator("table")).toContainText("hold");
  await expect(motion.locator("table thead")).toContainText("Position");
  expect(await motion.locator("table tbody tr").count()).toBe(23);
  await motion.getByRole("button", { name: "2D" }).click({ force: true });
  await expect(motion.locator("svg line")).toHaveCount(await linkCount(page, DEFAULT_URL));
  if (scene.mesh_status === "loaded") {
    await expect(motion.getByText("Approximate skeleton")).toHaveCount(0);
  } else {
    await expect(motion.getByText("Approximate skeleton")).toBeVisible();
  }

  await circuit.getByRole("button", { name: "3D" }).click({ force: true });
  const circuitCanvas = circuit.locator("canvas");
  await expect(circuitCanvas).toBeVisible();
  await expect(circuit.locator("svg")).toHaveCount(0);
  const circuitSize = await circuitCanvas.boundingBox();
  expect(circuitSize && circuitSize.width).toBeGreaterThan(200);

  await expect(page.locator("pre.serial")).toContainText("No serial output yet");

  await page.setViewportSize({ width: 390, height: 844 });
  await expect(header.getByRole("button", { name: "Start guest board" })).toBeVisible();
  await expect(header.getByRole("button", { name: "Stop" })).toHaveCount(0);

  await header.getByRole("button", { name: "Start guest board" }).click({ force: true });
  await expect(page.locator("pre.serial")).toContainText("simulation board is missing");
  await expect(header.getByRole("button", { name: "Start guest board" })).toBeVisible();
  expect(errors).toEqual([]);
});

test("tri-one example draws the power and USB-CAN links", async ({ page }) => {
  await page.goto(EXAMPLE_URL);
  const header = page.locator("header");
  await expect(header.getByRole("heading", { name: "RoboSpace" })).toBeVisible();
  const scene = await (await page.request.get(`${EXAMPLE_URL}/api/scene`)).json();
  expect(scene.can_path).toBe("tri_one");

  const circuit = panel(page, "Circuit");
  const diagram = circuit.locator("svg");
  await expect(diagram).toContainText("ROBOTO ORIGIN 48 V pack");
  await expect(diagram).toContainText("RoboParty tri-in-one power and CAN board");
  await expect(diagram).toContainText("D-Robotics RDK X5 main controller");
  await expect(wire(diagram, "battery_xt60")).toHaveAttribute("stroke", "#f0c14a");
  await expect(wire(diagram, "typec_5v")).toHaveAttribute("stroke", "#f0c14a");
  await expect(wire(diagram, "usb_can")).toHaveAttribute("stroke", "#7eb6ff");
  await expect(wire(diagram, "rear_switch")).toHaveAttribute("stroke", "#f0c14a");
  await expect(diagram).toContainText("USB3 1");

  await circuit.getByRole("button", { name: "3D" }).click({ force: true });
  await expect(circuit.locator("canvas")).toBeVisible();
  const motion = panel(page, "Motion");
  await motion.getByRole("button", { name: "2D" }).click({ force: true });
  expect(await motion.locator("svg line").count()).toBeGreaterThan(10);
});

test("the header switches between English and Chinese", async ({ page }) => {
  await page.goto(DEFAULT_URL);
  const header = page.locator("header");
  await expect(panel(page, "Circuit").locator(".toolbar strong")).toHaveText("Circuit");
  await expect(header.getByRole("button", { name: "Start guest board" })).toBeVisible();
  await expect(header.getByText("Language")).toHaveCount(0);
  await expect(panel(page, "Motion").locator(".toolbar strong")).toHaveText("Motion");

  await page.getByLabel("Language").selectOption("zh");
  await expect(page.locator("section").nth(0).locator(".toolbar strong")).toHaveText("电路");
  await expect(header.getByRole("button", { name: "启动仿真板" })).toBeVisible();
  await expect(header.getByText("语言")).toHaveCount(0);
  await expect(page.locator("section").nth(1).locator(".toolbar strong")).toHaveText("运动");
  await expect(page.locator("pre.serial")).toContainText("串口尚无输出");
  await expect(page.locator(".circuit-status")).toContainText("轨与连线");
  await expect(page.locator(".motors thead")).toContainText("位置");

  await page.reload();
  await expect(page.locator("section").nth(0).locator(".toolbar strong")).toHaveText("电路");
  await expect(page.locator("html")).toHaveAttribute("lang", "zh-CN");

  await page.getByLabel("语言").selectOption("en");
  await expect(page.locator("section").nth(0).locator(".toolbar strong")).toHaveText("Circuit");
  await expect(page.locator("html")).toHaveAttribute("lang", "en");
});

function wire(diagram: Locator, id: string): Locator {
  return diagram.locator(`polyline[data-wire="${id}"]`);
}

async function linkCount(page: Page, url: string): Promise<number> {
  const snap = await (await page.request.get(`${url}/api/snapshot`)).json();
  return (snap.links as unknown[]).length;
}
