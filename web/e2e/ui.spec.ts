import { expect, type Locator, type Page, test } from "@playwright/test";

const DEFAULT_URL = "http://127.0.0.1:8780";
const EXAMPLE_URL = "http://127.0.0.1:8781";

function panel(page: Page, title: "电路" | "运动"): Locator {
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
  await expect(header.getByRole("heading", { name: "robospace" })).toBeVisible();
  await expect(header).toContainText("ROBOTO ORIGIN");
  await expect(header).toContainText(body.plant);
  await expect(header).toContainText(body.circuit_backend);
  await expect(header).toContainText("CAN tri_one");
  await expect(header).toContainText("关机");
  expect(body.guest).toBe("off");
  expect(scene.can_path).toBe("tri_one");
  expect(scene.modules.map((item: { id: string }) => item.id)).toEqual([
    "battery",
    "tri_one",
    "rdk_x5",
  ]);

  const clock = header.locator(".meta", { hasText: "t=" });
  await expect(clock).toContainText("已连接");
  const started = await clock.innerText();
  await expect(clock).not.toHaveText(started);

  const circuit = panel(page, "电路");
  await expect(circuit.locator("svg")).toContainText("D-Robotics RDK X5 main controller");
  await expect(circuit.locator("svg")).toContainText("RoboParty tri-in-one power and CAN board");
  await expect(circuit.locator("svg")).toContainText("ROBOTO ORIGIN 48 V pack");
  await expect(circuit.locator("svg")).toContainText("Power Type-C");
  await expect(circuit.locator("svg")).toContainText("typec_5v");
  await expect(circuit.locator("svg")).toContainText("usb_can");

  const motion = panel(page, "运动");
  await expect(motion.locator("canvas")).toBeVisible();
  await motion.getByRole("button", { name: "2D" }).click({ force: true });
  await expect(motion.locator("svg line")).toHaveCount(await linkCount(page, DEFAULT_URL));
  if (scene.mesh_status === "loaded") {
    await expect(motion.getByText("近似骨架")).toHaveCount(0);
  } else {
    await expect(motion.getByText("近似骨架")).toBeVisible();
  }

  await circuit.getByRole("button", { name: "3D" }).click({ force: true });
  const circuitCanvas = circuit.locator("canvas");
  await expect(circuitCanvas).toBeVisible();
  await expect(circuit.locator("svg")).toHaveCount(0);
  const circuitSize = await circuitCanvas.boundingBox();
  expect(circuitSize && circuitSize.width).toBeGreaterThan(200);

  await expect(page.locator("pre.serial")).toContainText("串口尚无输出");

  await page.setViewportSize({ width: 390, height: 844 });
  await expect(header.getByRole("button", { name: "启动仿真板" })).toBeVisible();
  await expect(header.getByRole("button", { name: "关闭" })).toBeVisible();

  await header.getByRole("button", { name: "启动仿真板" }).click({ force: true });
  await expect(page.locator("pre.serial")).toContainText("simulation board is missing");
  await expect(header).toContainText("关机");
  await header.getByRole("button", { name: "关闭" }).click({ force: true });
  await expect(page.locator("pre.serial")).toContainText("串口尚无输出");
  await expect(header).toContainText("关机");
  expect(errors).toEqual([]);
});

test("tri-one example draws the power and USB-CAN links", async ({ page }) => {
  await page.goto(EXAMPLE_URL);
  const header = page.locator("header");
  await expect(header).toContainText("已连接");
  await expect(header).toContainText("CAN tri_one");

  const circuit = panel(page, "电路");
  const diagram = circuit.locator("svg");
  await expect(diagram).toContainText("ROBOTO ORIGIN 48 V pack");
  await expect(diagram).toContainText("RoboParty tri-in-one power and CAN board");
  await expect(diagram).toContainText("D-Robotics RDK X5 main controller");
  await expect(wire(diagram, "battery_xt60")).toHaveAttribute("stroke", "#f0c14a");
  await expect(wire(diagram, "typec_5v")).toHaveAttribute("stroke", "#f0c14a");
  await expect(wire(diagram, "usb_can")).toHaveAttribute("stroke", "#7eb6ff");

  await circuit.getByRole("button", { name: "3D" }).click({ force: true });
  await expect(circuit.locator("canvas")).toBeVisible();
  const motion = panel(page, "运动");
  await motion.getByRole("button", { name: "2D" }).click({ force: true });
  expect(await motion.locator("svg line").count()).toBeGreaterThan(10);
});

function wire(diagram: Locator, id: string): Locator {
  return diagram.locator("g", { hasText: id }).locator("line");
}

async function linkCount(page: Page, url: string): Promise<number> {
  const snap = await (await page.request.get(`${url}/api/snapshot`)).json();
  return (snap.links as unknown[]).length;
}
