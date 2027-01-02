import net from "node:net";
import { expect, type Locator, type Page, test } from "@playwright/test";

const DEFAULT_URL = "http://127.0.0.1:8780";
const EXAMPLE_URL = "http://127.0.0.1:8781";
const OPEN_URL = "http://127.0.0.1:8782";
const LONE_URL = "http://127.0.0.1:8783";

function panel(page: Page, title: "Circuit" | "Motion"): Locator {
  return page.locator("section").filter({
    has: page.locator("strong", { hasText: title }),
  });
}

async function apiJson<T>(page: Page, url: string): Promise<T> {
  return page.evaluate(async (target) => {
    const response = await fetch(target);
    return (await response.json()) as T;
  }, url);
}

async function apiText(page: Page, url: string): Promise<string> {
  return page.evaluate(async (target) => {
    const response = await fetch(target);
    return response.text();
  }, url);
}

async function sessionHeaders(
  request: { get: (url: string) => Promise<{ json: () => Promise<{ token: string }> }> },
  base: string,
): Promise<{ "x-robospace-token": string }> {
  const session = await request.get(`${base}/api/session`);
  const body = await session.json();
  return { "x-robospace-token": body.token };
}

test("default board shows the live plant, both views, and a refused power-on", async ({ page }) => {
  test.setTimeout(180_000);
  const errors: string[] = [];
  page.on("pageerror", (error) => errors.push(error.message));
  await page.goto(DEFAULT_URL);

  const body = await apiJson<{
    ok: boolean;
    plant: string;
    circuit_backend: string;
    guest: string;
  }>(page, `${DEFAULT_URL}/api/health`);
  expect(body.ok).toBeTruthy();
  const scene = await apiJson<{
    can_path: string;
    modules: { id: string }[];
    motors: { name: string; can: string; can_id: number; master_id: number }[];
    board_models?: string;
    mesh_status: string;
  }>(page, `${DEFAULT_URL}/api/scene`);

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

  const started = await apiJson<{ t: number }>(page, `${DEFAULT_URL}/api/snapshot`);
  await expect
    .poll(async () => (await apiJson<{ t: number }>(page, `${DEFAULT_URL}/api/snapshot`)).t)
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
  await expect(circuit.locator("svg")).toContainText("USB3 2");
  await expect(circuit.locator("svg")).toContainText("IMU");
  await expect(circuit.locator("svg")).toContainText("USB3 3");
  await expect(circuit.locator("svg")).toContainText("D435i");
  expect(scene.modules.map((item) => item.id)).toEqual(["battery", "tri_one", "rdk_x5"]);
  await expect(circuit.locator("svg")).not.toContainText("usb_imu");
  await expect(circuit.locator("svg")).toContainText("TF card");
  await expect(wire(circuit.locator("svg"), "battery_xt60")).toHaveAttribute("stroke", "#f0c14a");
  await expect(wire(circuit.locator("svg"), "typec_5v")).toHaveAttribute("stroke", "#f0c14a");
  await expect(wire(circuit.locator("svg"), "usb_can")).toHaveAttribute("stroke", "#7eb6ff");
  await expect(wire(circuit.locator("svg"), "rear_switch")).toHaveAttribute("stroke", "#f0c14a");
  await expect(circuit.locator("svg")).not.toContainText("typec_5v");
  await expect(circuit.locator("svg")).not.toContainText("usb_can");
  await expect(circuit.locator("svg")).not.toContainText("battery_xt60");
  await expect(circuit.locator("svg")).not.toContainText("rear_switch");
  await expect(circuit.getByText("Rails and links")).toHaveCount(0);
  await expect(circuit.locator("[data-ssh]")).toContainText("ubuntu@127.0.0.1:2222");
  const live = await apiJson<{
    nodes: { rail: string }[];
    wires: { id: string }[];
  }>(page, `${DEFAULT_URL}/api/snapshot`);
  expect(live.nodes.map((node) => node.rail)).toEqual(
    expect.arrayContaining(["vin5v", "rail5v", "bat48"]),
  );
  expect(live.wires.map((wire) => wire.id)).toEqual(
    expect.arrayContaining(["typec_5v", "usb_can", "battery_xt60", "rear_switch"]),
  );
  if (body.circuit_backend === "ngspice") {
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
  await expect(motion.getByText("X enable/disable")).toBeVisible();
  await expect(motion.locator(".gamepad")).toContainText("Gamepad");
  await expect(motion.locator("canvas:not([data-depth])")).toBeVisible();
  await expect
    .poll(async () => motion.locator("canvas:not([data-depth])").getAttribute("data-motor-leds"))
    .toBe(Array.from({ length: 23 }, () => "red").join(","));
  await expect(motion.locator("table")).toContainText("left_thigh_yaw_joint");
  await expect(motion.locator("table")).toContainText("right_knee_joint");
  await expect(motion.locator("table")).toContainText("can1");
  await expect(motion.locator("table")).toContainText("hold");
  await expect(motion.locator("table thead")).toContainText("Position");
  await expect(motion.locator("table thead")).toContainText("Winding current (A)");
  await expect(motion.locator("table thead")).toContainText("CAN ID");
  await expect(motion.locator("table thead")).toContainText("Master ID");
  await expect(motion.locator("table thead")).toContainText("Velocity");
  await expect(motion.locator("table thead")).toContainText("Torque");
  expect(await motion.locator("table tbody tr").count()).toBe(23);
  await motion.getByRole("button", { name: "2D" }).click({ force: true });
  await expect(motion.locator("svg line")).toHaveCount(await linkCount(page, DEFAULT_URL));
  await expect(motion.locator("[data-imu]")).toContainText("IMU");
  await expect(motion.locator("[data-imu-panel]")).toContainText("Gyro");
  await expect(motion.locator("[data-imu-panel]")).toContainText("Accel");
  await expect(motion.locator("[data-imu-panel]")).toContainText("Quat");
  await expect(motion.locator("[data-head]")).toHaveCount(1);
  await expect(motion.locator("[data-camera]")).toContainText("D435i");
  await expect(motion.locator("[data-depth-panel]")).toContainText("Depth");
  await expect(motion.locator("[data-depth]")).toBeVisible();
  await motion.getByRole("button", { name: "3D" }).click({ force: true });
  await expect(motion.locator("canvas:not([data-depth])")).toHaveAttribute("data-imu-mark", "1");
  await expect(motion.locator("canvas:not([data-depth])")).toHaveAttribute("data-camera-mark", "1");
  await expect(motion.locator("canvas:not([data-depth])")).toHaveAttribute("data-head", "1");
  const depth = await apiJson<{ status: string; millimetres?: number[] }>(
    page,
    `${DEFAULT_URL}/api/depth`,
  );
  expect(depth.status.length).toBeGreaterThan(0);
  const liveCamera = await apiJson<{ camera: { usb: string; status: string }; joints: unknown[] }>(
    page,
    `${DEFAULT_URL}/api/snapshot`,
  );
  expect(liveCamera.camera.usb).toBe("usb3_3");
  expect(liveCamera.joints).toHaveLength(23);
  if (scene.mesh_status === "loaded") {
    await expect(motion.getByText("Approximate skeleton")).toHaveCount(0);
  } else {
    await expect(motion.getByText("Approximate skeleton")).toBeVisible();
  }

  await circuit.getByRole("button", { name: "3D" }).click({ force: true });
  const circuitCanvas = circuit.locator("canvas");
  await expect(circuitCanvas).toBeVisible();
  await expect(circuitCanvas).toHaveAttribute("data-imu-usb", "connected");
  await expect(circuit.locator("svg")).toHaveCount(0);
  const circuitSize = await circuitCanvas.boundingBox();
  expect(circuitSize && circuitSize.width).toBeGreaterThan(200);

  await expect(page.locator(".serial")).toContainText("No serial output yet");

  await page.setViewportSize({ width: 390, height: 844 });
  await expect(header.getByRole("button", { name: "Start" })).toBeVisible();
  await expect(header.getByRole("button", { name: "Pause" })).toBeVisible();
  await expect(header.getByRole("button", { name: "Stop" })).toHaveCount(0);

  await header.getByRole("button", { name: "Start" }).click({ force: true });
  await expect(page.locator(".serial")).toContainText("simulation board is missing");
  await expect(header.getByRole("button", { name: "Start" })).toBeVisible();

  await header.getByRole("button", { name: "Pause" }).click({ force: true });
  await expect(header.getByRole("button", { name: "Resume" })).toBeVisible({ timeout: 15_000 });
  await expect
    .poll(async () => (await apiJson<{ paused: boolean }>(page, `${DEFAULT_URL}/api/snapshot`)).paused)
    .toBe(true);
  const pausedAt = (await apiJson<{ t: number }>(page, `${DEFAULT_URL}/api/snapshot`)).t;
  await page.waitForTimeout(200);
  expect((await apiJson<{ t: number }>(page, `${DEFAULT_URL}/api/snapshot`)).t).toBe(pausedAt);

  await header.getByRole("button", { name: "Resume" }).click({ force: true });
  await expect(header.getByRole("button", { name: "Pause" })).toBeVisible({ timeout: 15_000 });
  await expect
    .poll(async () => (await apiJson<{ paused: boolean }>(page, `${DEFAULT_URL}/api/snapshot`)).paused)
    .toBe(false);
  await expect
    .poll(async () => (await apiJson<{ t: number }>(page, `${DEFAULT_URL}/api/snapshot`)).t, {
      timeout: 20_000,
    })
    .toBeGreaterThan(pausedAt);
  expect(errors).toEqual([]);
});

test("tri-one example draws the power and USB-CAN links", async ({ page }) => {
  await page.goto(EXAMPLE_URL);
  const header = page.locator("header");
  await expect(header.getByRole("heading", { name: "RoboSpace" })).toBeVisible();
  const scene = await apiJson<{ can_path: string }>(page, `${EXAMPLE_URL}/api/scene`);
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

  const motion = panel(page, "Motion");
  await motion.getByRole("button", { name: "2D" }).evaluate((button: HTMLButtonElement) => button.click());
  await expect(motion.locator("svg line")).not.toHaveCount(0);
  expect(await motion.locator("svg line").count()).toBeGreaterThan(10);
  await circuit.getByRole("button", { name: "3D" }).evaluate((button: HTMLButtonElement) => button.click());
  await expect(circuit.locator("canvas")).toBeVisible();
});

test("the header switches between English and Chinese", async ({ page }) => {
  await page.goto(DEFAULT_URL);
  const header = page.locator("header");
  await expect(panel(page, "Circuit").locator(".toolbar strong")).toHaveText("Circuit");
  await expect(header.getByRole("button", { name: "Start" })).toBeVisible();
  await expect(header.getByRole("button", { name: "Pause" })).toBeVisible();
  await expect(header.getByText("Language")).toHaveCount(0);
  await expect(panel(page, "Motion").locator(".toolbar strong")).toHaveText("Motion");

  await expect(page.getByLabel("English / 中文")).toHaveAttribute("aria-label", "English / 中文");
  await page.getByLabel("English / 中文").selectOption("zh");
  await expect(page.getByLabel("English / 中文")).toHaveAttribute("aria-label", "English / 中文");
  await expect(page.getByLabel("语言")).toHaveCount(0);
  await expect(page.locator("section").nth(0).locator(".toolbar strong")).toHaveText("电路");
  await expect(header.getByRole("button", { name: "启动" })).toBeVisible();
  await expect(header.getByRole("button", { name: "暂停" })).toBeVisible();
  await expect(header.getByText("语言")).toHaveCount(0);
  await expect(page.locator("section").nth(1).locator(".toolbar strong")).toHaveText("运动");
  await expect(page.locator(".serial")).toContainText("串口尚无输出");
  await expect(page.getByText("轨与连线")).toHaveCount(0);
  await expect(page.getByText("Rails and links")).toHaveCount(0);
  await expect(page.locator(".motors thead")).toContainText("位置");
  await expect(page.locator(".motors thead")).toContainText("绕组电流 (A)");
  await expect(page.locator("[data-ssh]")).toContainText("SSH");
  await expect(page.locator(".gamepad")).toContainText("手柄");
  await expect(page.locator(".gamepad")).toContainText("X 使能/失能");

  await page.reload();
  await expect(page.locator("section").nth(0).locator(".toolbar strong")).toHaveText("电路");
  await expect(page.locator("html")).toHaveAttribute("lang", "zh-CN");

  await page.getByLabel("English / 中文").selectOption("en");
  await expect(page.locator("section").nth(0).locator(".toolbar strong")).toHaveText("Circuit");
  await expect(page.locator("html")).toHaveAttribute("lang", "en");
});

test("open rear switch drops the 5 V and XT30 rails", async ({ page }) => {
  await page.goto(OPEN_URL);
  const deck = await apiText(page, `${OPEN_URL}/api/deck`);
  expect(deck).toContain("vreg_tri_one_rail5v tri_one_rail5v 0 DC 0.000000");
  expect(deck).toContain("voff_tri_one_switched48");
  const health = await apiJson<{ ok: boolean; circuit_backend: string }>(
    page,
    `${OPEN_URL}/api/health`,
  );
  expect(health.ok).toBeTruthy();
  const circuit = panel(page, "Circuit");
  await expect(circuit.getByText("Rails and links")).toHaveCount(0);
  await expect(circuit.locator("svg")).toContainText("RoboParty tri-in-one power and CAN board");
  const openLive = await apiJson<{ nodes: { rail: string }[] }>(page, `${OPEN_URL}/api/snapshot`);
  expect(openLive.nodes.map((node) => node.rail)).toEqual(
    expect.arrayContaining(["rail5v", "bat48"]),
  );
  if (health.circuit_backend === "ngspice") {
    await expect
      .poll(async () =>
        apiJson<{ nodes: { rail: string; voltage_v: number | null }[] }>(
          page,
          `${OPEN_URL}/api/snapshot`,
        ),
      )
      .toMatchObject({
        nodes: expect.arrayContaining([
          expect.objectContaining({ rail: "rail5v", voltage_v: 0 }),
        ]),
      });
    const openImu = await apiJson<{
      imu: { usb: string; status: string };
      nodes: { module: string; rail: string; voltage_v: number | null }[];
    }>(page, `${OPEN_URL}/api/snapshot`);
    const vin = openImu.nodes.find((node) => node.module === "rdk_x5" && node.rail === "vin5v");
    if (vin?.voltage_v != null && Math.abs(vin.voltage_v) < 0.5) {
      expect(openImu.imu.status).toBe("unpowered");
      await expect(circuit.locator("svg")).toContainText("IMU off");
      await expect(circuit.locator("svg")).toContainText("D435i off");
      await circuit.getByRole("button", { name: "3D" }).click({ force: true });
      await expect(circuit.locator("canvas")).toHaveAttribute("data-imu-usb", "unpowered");
      await expect(circuit.locator("canvas")).toHaveAttribute("data-camera-usb", "unpowered");
    }
  }
});

test("lone RDK keeps one module and the ideal 5 V feed", async ({ page }) => {
  await page.goto(LONE_URL);
  const scene = await apiJson<{ can_path: string; modules: { id: string }[] }>(
    page,
    `${LONE_URL}/api/scene`,
  );
  expect(scene.can_path).toBe("rdk_x5");
  expect(scene.modules.map((item) => item.id)).toEqual(["rdk_x5"]);
  const deck = await apiText(page, `${LONE_URL}/api/deck`);
  expect(deck).toContain("vfeed_rdk_x5_usbc_power");
  const circuit = panel(page, "Circuit");
  await expect(circuit.locator("svg")).toContainText("D-Robotics RDK X5 main controller");
  await expect(circuit.locator("svg")).not.toContainText("RoboParty tri-in-one power and CAN board");
  await expect(circuit.locator("svg")).toContainText("D435i");
  await expect(circuit.getByText("Rails and links")).toHaveCount(0);
  const loneLive = await apiJson<{ nodes: { rail: string }[] }>(page, `${LONE_URL}/api/snapshot`);
  expect(loneLive.nodes.map((node) => node.rail)).toEqual(expect.arrayContaining(["vin5v"]));
  const health = await apiJson<{ guest: string }>(page, `${LONE_URL}/api/health`);
  expect(health.guest).toBe("off");
});

test("circuit pan, zoom, and the live snapshot stream", async ({ page }) => {
  await page.goto(DEFAULT_URL);
  const circuit = panel(page, "Circuit");
  const diagram = circuit.locator("svg.board");
  await expect(diagram).toBeVisible();
  const before = await diagram.getAttribute("viewBox");
  expect(before).toBeTruthy();
  const box = await diagram.boundingBox();
  expect(box).toBeTruthy();
  await diagram.hover();
  await page.mouse.wheel(0, -240);
  await expect.poll(async () => diagram.getAttribute("viewBox")).not.toBe(before);
  const zoomed = await diagram.getAttribute("viewBox");
  await page.mouse.move(box!.x + box!.width / 2, box!.y + box!.height / 2);
  await page.mouse.down();
  await page.mouse.move(box!.x + box!.width / 2 + 40, box!.y + box!.height / 2 + 20);
  await page.mouse.up();
  await expect.poll(async () => diagram.getAttribute("viewBox")).not.toBe(zoomed);
  await diagram.dblclick();
  await expect.poll(async () => diagram.getAttribute("viewBox")).toBe(before);

  const streamed = await page.evaluate(async () => {
    const socket = new WebSocket(`ws://${location.host}/api/stream`);
    const text = await new Promise<string>((resolve, reject) => {
      const timer = window.setTimeout(() => reject(new Error("stream timeout")), 5000);
      socket.onmessage = (event) => {
        window.clearTimeout(timer);
        resolve(String(event.data));
      };
      socket.onerror = () => {
        window.clearTimeout(timer);
        reject(new Error("stream error"));
      };
    });
    socket.close();
    return JSON.parse(text) as { t: number; joints: unknown[] };
  });
  expect(streamed.t).toBeGreaterThanOrEqual(0);
  expect(streamed.joints).toHaveLength(23);

  const serial = page.locator(".serial");
  await serial.click();
  await page.keyboard.press("a");
  await page.keyboard.press("Enter");
  await page.keyboard.press("Backspace");
  await page.keyboard.press("Tab");
  await page.keyboard.press("ArrowUp");
  await page.keyboard.press("Control+c");
  await page.keyboard.press("Control+Shift+C");
  await page.keyboard.press("Control+v");
  await expect(serial).toContainText("No serial output yet");
  await serial.locator(".serial-term").evaluate((node) => {
    const data = new DataTransfer();
    data.setData("text", "help\n");
    node.dispatchEvent(new ClipboardEvent("paste", { clipboardData: data, bubbles: true }));
  });
  await expect(serial).toContainText("No serial output yet");
  await expect(serial.locator(".xterm")).toBeVisible();

  await diagram.hover();
  await page.mouse.wheel(0, 240);
  await circuit.getByRole("button", { name: "2D" }).click({ force: true });
  await expect(circuit.locator("svg.board")).toBeVisible();
  const motion = panel(page, "Motion");
  await motion.getByRole("button", { name: "3D" }).click({ force: true });
  await expect(motion.locator("canvas:not([data-depth])")).toBeVisible();
});

test("the serial console is an xterm TTY with copy and paste chords", async ({ page }) => {
  await page.goto(DEFAULT_URL);
  const serial = page.locator(".serial");
  await expect(serial).toHaveAttribute(
    "aria-label",
    "Ubuntu console. Select text to copy; Ctrl+Shift+V or Ctrl+V pastes.",
  );
  await expect(serial.locator(".xterm")).toBeVisible();
  await expect(serial).not.toHaveClass(/live/);
  await expect(serial).toContainText("No serial output yet");

  await serial.click();
  await page.keyboard.press("l");
  await page.keyboard.press("s");
  await page.keyboard.press("Enter");
  await page.keyboard.press("Tab");
  await page.keyboard.press("ArrowUp");
  await page.keyboard.press("Control+c");
  await page.keyboard.press("Control+Shift+C");
  await page.keyboard.press("Control+v");
  await page.keyboard.press("Control+Shift+V");
  await serial.locator(".serial-term").evaluate((node) => {
    const data = new DataTransfer();
    data.setData("text", "pwd\n");
    node.dispatchEvent(new ClipboardEvent("paste", { clipboardData: data, bubbles: true }));
  });
  await expect(serial).toContainText("No serial output yet");
  await expect(serial.locator(".xterm")).toBeVisible();

  await page.evaluate(async () => {
    await navigator.clipboard.writeText("echo paste-ok");
  });
  await serial.click();
  await page.keyboard.press("Control+Shift+V");
  await expect(serial).toContainText("No serial output yet");

  const snap = await apiJson<{ serial_tail: string; guest: string }>(
    page,
    `${DEFAULT_URL}/api/snapshot`,
  );
  expect(snap.guest).toBe("off");
  expect(snap.serial_tail).toBe("");

  await page.getByLabel("English / 中文").selectOption("zh");
  await expect(serial).toHaveAttribute(
    "aria-label",
    "Ubuntu 控制台。选中文字即可复制；Ctrl+Shift+V 或 Ctrl+V 粘贴。",
  );
  await expect(serial).toContainText("串口尚无输出");
});

test("HTTP APIs expose the deck, snapshot, scene, and refused board commands", async ({ request }) => {
  const health = await request.get(`${DEFAULT_URL}/api/health`);
  expect(health.ok()).toBeTruthy();
  const body = (await health.json()) as {
    ok: boolean;
    plant: string;
    circuit_backend: string;
    guest: string;
    ngspice: boolean;
  };
  expect(body.ok).toBeTruthy();
  expect(body.plant.length).toBeGreaterThan(0);
  expect(body.guest).toBe("off");
  expect(typeof body.ngspice).toBe("boolean");

  const snapshot = (await (await request.get(`${DEFAULT_URL}/api/snapshot`)).json()) as {
    t: number;
    joints: { name: string; owner: string; err: number }[];
    serial_tail: string;
    nodes: { rail: string }[];
    wires: { id: string }[];
    links: { name: string }[];
  };
  expect(snapshot.joints).toHaveLength(23);
  expect(snapshot.joints.every((joint) => joint.owner === "hold")).toBeTruthy();
  expect(snapshot.joints.every((joint) => joint.err === 0)).toBeTruthy();
  expect(snapshot.joints[0].name).toBe("left_thigh_yaw_joint");
  expect(snapshot.joints[9].name).toBe("right_knee_joint");
  expect(snapshot.nodes.map((node) => node.rail)).toEqual(
    expect.arrayContaining(["vin5v", "rail5v", "bat48"]),
  );
  expect(snapshot.wires.map((wire) => wire.id)).toEqual(
    expect.arrayContaining(["typec_5v", "usb_can", "battery_xt60", "rear_switch"]),
  );
  expect(snapshot.links.length).toBeGreaterThan(10);
  expect(snapshot.serial_tail).toBe("");

  const scene = (await (await request.get(`${DEFAULT_URL}/api/scene`)).json()) as {
    can_path: string;
    modules: { id: string }[];
    motors: { name: string; can: string; can_id: number; master_id: number }[];
    wires: { id: string }[];
  };
  expect(scene.can_path).toBe("tri_one");
  expect(scene.modules.map((item) => item.id)).toEqual(["battery", "tri_one", "rdk_x5"]);
  expect(scene.motors).toHaveLength(23);
  expect(scene.motors[0]).toMatchObject({
    name: "left_thigh_yaw_joint",
    can: "can0",
    can_id: 1,
    master_id: 17,
  });
  expect(scene.wires.map((wire) => wire.id)).toEqual(
    expect.arrayContaining(["typec_5v", "usb_can", "battery_xt60", "rear_switch"]),
  );

  const deck = await request.get(`${DEFAULT_URL}/api/deck`);
  expect(deck.ok()).toBeTruthy();
  const deckText = await deck.text();
  expect(deckText).toContain("tri_one");
  expect(deckText).toContain("typec_5v");
  expect(deckText).not.toContain("vfeed_rdk_x5");

  const denied = await request.post(`${DEFAULT_URL}/api/board`, {
    data: { action: "nope" },
  });
  expect(denied.status()).toBe(401);
  const headers = await sessionHeaders(request, DEFAULT_URL);

  const unknown = await request.post(`${DEFAULT_URL}/api/board`, {
    headers,
    data: { action: "nope" },
  });
  expect(unknown.status()).toBe(400);
  expect(await unknown.text()).toContain("unknown");

  const serial = await request.post(`${DEFAULT_URL}/api/board`, {
    headers,
    data: { action: "serial", command: "id\n" },
  });
  expect(serial.status()).toBe(400);

  const resize = await request.post(`${DEFAULT_URL}/api/board`, {
    headers,
    data: { action: "resize", rows: 17, cols: 77 },
  });
  expect(resize.status()).toBe(400);

  const exec = await request.post(`${DEFAULT_URL}/api/board`, {
    headers,
    data: { action: "exec", command: "true" },
  });
  expect(exec.status()).toBe(400);

  const up = await request.post(`${DEFAULT_URL}/api/board`, {
    headers,
    data: { action: "up" },
  });
  expect(up.status()).toBe(400);
  expect(await up.text()).toContain("simulation board is missing");

  const down = await request.post(`${DEFAULT_URL}/api/board`, {
    headers,
    data: { action: "down" },
  });
  expect(down.ok()).toBeTruthy();

  const pause = await request.post(`${DEFAULT_URL}/api/board`, {
    headers,
    data: { action: "pause" },
  });
  expect(pause.ok()).toBeTruthy();
  await expect
    .poll(async () => {
      const snap = (await (await request.get(`${DEFAULT_URL}/api/snapshot`)).json()) as {
        paused: boolean;
        t: number;
      };
      return snap.paused;
    })
    .toBe(true);
  const pausedSnap = (await (await request.get(`${DEFAULT_URL}/api/snapshot`)).json()) as {
    t: number;
  };
  await new Promise((resolve) => setTimeout(resolve, 150));
  const stillPaused = (await (await request.get(`${DEFAULT_URL}/api/snapshot`)).json()) as {
    t: number;
    paused: boolean;
  };
  expect(stillPaused.paused).toBeTruthy();
  expect(stillPaused.t).toBe(pausedSnap.t);

  const resume = await request.post(`${DEFAULT_URL}/api/board`, {
    headers,
    data: { action: "resume" },
  });
  expect(resume.ok()).toBeTruthy();
  await expect
    .poll(async () => {
      const snap = (await (await request.get(`${DEFAULT_URL}/api/snapshot`)).json()) as {
        paused: boolean;
        t: number;
      };
      return !snap.paused && snap.t > pausedSnap.t;
    })
    .toBe(true);

  const joy = await request.post(`${DEFAULT_URL}/api/joy`, {
    headers,
    data: {
      buttons: [0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0],
      axes: [0, 0, -32767, 1200, 0, -32767],
    },
  });
  expect(joy.ok()).toBeTruthy();
  await expect
    .poll(async () => {
      const snap = (await (await request.get(`${DEFAULT_URL}/api/snapshot`)).json()) as {
        joy: { connected: boolean; source: string; buttons: number[]; axes: number[] };
      };
      return snap.joy;
    })
    .toMatchObject({ connected: true, source: "page" });
  const joySnap = (await (await request.get(`${DEFAULT_URL}/api/snapshot`)).json()) as {
    joy: { buttons: number[]; axes: number[] };
  };
  expect(joySnap.joy.buttons[2]).toBe(1);
  expect(joySnap.joy.axes[3]).toBe(1200);

  const badJoy = await request.post(`${DEFAULT_URL}/api/joy`, {
    headers,
    data: { buttons: [1], axes: [0] },
  });
  expect(badJoy.status()).toBe(400);

  const missing = await request.get(`${DEFAULT_URL}/api/assets/nope.txt`);
  expect(missing.status()).toBe(404);
});

test("example, open-switch, and lone RDK decks stay on their own ports", async ({ request }) => {
  const exampleDeck = await (await request.get(`${EXAMPLE_URL}/api/deck`)).text();
  expect(exampleDeck).toContain("typec_5v");
  expect(exampleDeck).not.toContain("vfeed_rdk_x5");
  const exampleScene = await (await request.get(`${EXAMPLE_URL}/api/scene`)).json();
  expect(exampleScene.can_path).toBe("tri_one");
  expect(exampleScene.motors).toHaveLength(23);

  const openHealth = await (await request.get(`${OPEN_URL}/api/health`)).json();
  expect(openHealth.ok).toBeTruthy();
  const openScene = await (await request.get(`${OPEN_URL}/api/scene`)).json();
  expect(openScene.modules.map((item: { id: string }) => item.id)).toEqual([
    "battery",
    "tri_one",
    "rdk_x5",
  ]);

  const loneDeck = await (await request.get(`${LONE_URL}/api/deck`)).text();
  expect(loneDeck).toContain("vfeed_rdk_x5_usbc_power");
  expect(loneDeck).not.toContain("tri_one");
  const loneSnap = await (await request.get(`${LONE_URL}/api/snapshot`)).json();
  expect(loneSnap.joints).toHaveLength(23);
  expect(loneSnap.joints.every((joint: { err: number }) => joint.err === 0)).toBeTruthy();

  const openSnap = (await (await request.get(`${OPEN_URL}/api/snapshot`)).json()) as {
    joints: { err: number }[];
    nodes: { module: string; rail: string; voltage_v: number | null }[];
    circuit_backend: string;
  };
  const openRail = openSnap.nodes.find((node) => node.module === "tri_one" && node.rail === "switched48");
  if (openRail?.voltage_v != null && openRail.voltage_v < 1) {
    expect(openSnap.joints.every((joint) => joint.err === 9)).toBeTruthy();
  } else {
    expect(openSnap.joints.every((joint) => joint.err === 0)).toBeTruthy();
  }
});

test("open switch and lone RDK pages keep the motion table", async ({ page }) => {
  await page.goto(OPEN_URL);
  const circuit = panel(page, "Circuit");
  await expect(circuit.locator("svg")).toContainText("Rear switch");
  await expect(panel(page, "Motion").locator("table tbody tr")).toHaveCount(23);
  const openMotion = panel(page, "Motion");
  await expect(openMotion.locator("canvas:not([data-depth])")).toBeVisible();
  const openSnap = await apiJson<{
    joints: { err: number }[];
    nodes: { rail: string; voltage_v: number | null }[];
  }>(page, `${OPEN_URL}/api/snapshot`);
  const openRail = openSnap.nodes.find((node) => node.rail === "switched48");
  const openLed = openRail?.voltage_v != null && openRail.voltage_v < 1 ? "red-blink" : "red";
  await expect
    .poll(async () => openMotion.locator("canvas:not([data-depth])").getAttribute("data-motor-leds"))
    .toBe(Array.from({ length: 23 }, () => openLed).join(","));

  await page.goto(LONE_URL);
  await expect(panel(page, "Circuit").locator("svg")).toContainText("Power Type-C");
  const motion = panel(page, "Motion");
  await expect(motion.locator("table")).toContainText("left_thigh_yaw_joint");
  await expect(motion.locator("table tbody tr")).toHaveCount(23);
  await motion.getByRole("button", { name: "2D" }).click({ force: true });
  expect(await motion.locator("svg line").count()).toBeGreaterThan(10);
});

function wire(diagram: Locator, id: string): Locator {
  return diagram.locator(`polyline[data-wire="${id}"]`);
}

async function linkCount(page: Page, url: string): Promise<number> {
  const snap = await page.evaluate(async (target) => {
    const response = await fetch(`${target}/api/snapshot`);
    return (await response.json()) as { links: unknown[] };
  }, url);
  return snap.links.length;
}

test("page gamepad, motor enable LEDs, STEP models, and wire geometry", async ({ page }) => {
  test.setTimeout(180_000);
  const stubPad = () => {
    const buttons = Array.from({ length: 17 }, (_, index) => ({
      pressed: index === 2,
      touched: index === 2,
      value: index === 2 ? 1 : 0,
    }));
    const pad = {
      id: "Xbox 360 Controller",
      index: 0,
      connected: true,
      mapping: "standard" as const,
      timestamp: 1,
      axes: [0, 0, -1, 0.1, 0, -1],
      buttons,
      vibrationActuator: null,
      hapticActuators: [],
    };
    const getGamepads = () => [pad as unknown as Gamepad];
    Object.defineProperty(navigator, "getGamepads", {
      configurable: true,
      writable: true,
      value: getGamepads,
    });
    Object.defineProperty(Navigator.prototype, "getGamepads", {
      configurable: true,
      writable: true,
      value: getGamepads,
    });
  };
  await page.addInitScript(stubPad);
  await page.goto(DEFAULT_URL);
  await page.evaluate(stubPad);
  await expect(panel(page, "Motion")).toBeVisible();
  await expect
    .poll(
      async () => {
        const snap = await apiJson<{ joy?: { source: string; buttons: number[] } }>(
          page,
          `${DEFAULT_URL}/api/snapshot`,
        );
        return snap.joy?.source === "page" && snap.joy.buttons[2] === 1;
      },
      { timeout: 15_000 },
    )
    .toBe(true);
  await expect(panel(page, "Motion").locator(".gamepad")).toContainText("Page is sending the pad.");

  const scene = await apiJson<{ board_models?: string }>(page, `${DEFAULT_URL}/api/scene`);
  const circuit = panel(page, "Circuit");
  await circuit.getByRole("button", { name: "3D" }).click({ force: true });
  const canvas = circuit.locator("canvas");
  await expect(canvas).toBeVisible();
  if (scene.board_models === "loaded") {
    await expect
      .poll(async () => canvas.getAttribute("data-board-models"), { timeout: 90_000 })
      .toMatch(/rdk_x5|tri_one/);
  } else {
    await expect(circuit.getByText("Outline only")).toBeVisible();
  }

  await circuit.getByRole("button", { name: "2D" }).click({ force: true });
  const diagram = circuit.locator("svg");
  const geometry = await diagram.evaluate((svg) => {
    const boards = [...svg.querySelectorAll("rect")].map((rect) => {
      const box = rect.getBBox();
      return { x: box.x, y: box.y, w: box.width, h: box.height };
    });
    const wires = [...svg.querySelectorAll("polyline[data-wire]")].map((line) => {
      const points = (line.getAttribute("points") ?? "")
        .trim()
        .split(/\s+/)
        .map((pair) => pair.split(",").map(Number));
      return points;
    });
    const labels = [...svg.querySelectorAll("text")].map((node) => {
      const box = (node as SVGGraphicsElement).getBBox();
      return { x: box.x, y: box.y, w: box.width, h: box.height, text: node.textContent ?? "" };
    });
    const inside = (x: number, y: number, box: { x: number; y: number; w: number; h: number }) =>
      x > box.x + 1 && x < box.x + box.w - 1 && y > box.y + 1 && y < box.y + box.h - 1;
    let crossings = 0;
    for (const points of wires) {
      for (let index = 1; index < points.length - 1; index += 1) {
        const [x, y] = points[index];
        if (boards.some((board) => board.w > 20 && inside(x, y, board))) crossings += 1;
      }
    }
    let overlaps = 0;
    for (let i = 0; i < labels.length; i += 1) {
      for (let j = i + 1; j < labels.length; j += 1) {
        const a = labels[i];
        const b = labels[j];
        if (a.w < 1 || b.w < 1) continue;
        const hit = a.x < b.x + b.w && a.x + a.w > b.x && a.y < b.y + b.h && a.y + a.h > b.y;
        if (hit) overlaps += 1;
      }
    }
    const ids = [...svg.querySelectorAll("polyline[data-wire]")].map(
      (line) => line.getAttribute("data-wire") ?? "",
    );
    return { crossings, overlaps, wires: wires.length, unique: new Set(ids).size };
  });
  expect(geometry.wires).toBeGreaterThan(0);
  expect(geometry.unique).toBe(geometry.wires);
  expect(geometry.crossings).toBe(0);
  const sceneWires = await apiJson<{ wires: { id: string }[] }>(page, `${DEFAULT_URL}/api/scene`);
  expect(geometry.wires).toBe(sceneWires.wires.length);

  const enable = Buffer.alloc(12);
  enable[0] = 0;
  enable[1] = 0;
  enable.writeUInt16LE(1, 2);
  enable.fill(0xff, 4, 11);
  enable[11] = 0xfc;
  await new Promise<void>((resolve, reject) => {
    const socket = net.connect(8872, "127.0.0.1", () => {
      socket.write(enable);
      socket.end();
      resolve();
    });
    socket.on("error", reject);
  });
  await expect
    .poll(async () => {
      const snap = await apiJson<{ joints: { err: number }[] }>(page, `${DEFAULT_URL}/api/snapshot`);
      return snap.joints[0]?.err ?? 0;
    })
    .toBe(1);
  const motion = panel(page, "Motion");
  await expect
    .poll(async () => motion.locator("canvas:not([data-depth])").getAttribute("data-motor-leds"), { timeout: 45_000 })
    .toContain("green");
});
