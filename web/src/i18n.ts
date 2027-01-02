import { ref } from "vue";
import type { Snapshot } from "./types";

export const localeNames = [
  { id: "en", label: "English" },
  { id: "zh", label: "中文" },
] as const;

export type Locale = (typeof localeNames)[number]["id"];

const en = {
  language: "English / 中文",
  circuit: "Circuit",
  motion: "Motion",
  guestBoard: "Guest board",
  startBoard: "Start",
  stopBoard: "Stop",
  pauseBoard: "Pause",
  resumeBoard: "Resume",
  connecting: "Connecting",
  connected: "Connected",
  reconnecting: "Reconnecting",
  guestOff: "Off",
  guestBooting: "Ubuntu starting",
  guestUbuntu: "Ubuntu running",
  guestMotion: "Motion program connected",
  serialEmpty: "No serial output yet. Start the guest board to see the Ubuntu console.",
  serialConsole: "Ubuntu console. Select text to copy; Ctrl+Shift+V or Ctrl+V pastes.",
  skeleton: "Approximate skeleton. Meshes need robospace assets fetch roboto-origin.",
  boardModels: "Outline only. Board models need robospace assets fetch boards.",
  motors: "Motors",
  joint: "Joint",
  canBus: "CAN",
  canId: "CAN ID",
  masterId: "Master ID",
  position: "Position",
  velocity: "Velocity",
  torque: "Torque",
  owner: "Owner",
  winding: "Winding current (A)",
  ssh: "SSH",
  emptyValue: "—",
  gamepad: "Gamepad",
  gamepadMissing:
    "No XInput pad detected. Plug an Xbox-style pad into this computer, then move a stick and press LT/RT to clear the dead zone.",
  gamepadPage: "Page is sending the pad.",
  gamepadHost: "Host is reading /dev/input/js*.",
  gamepadHelp:
    "X enable/disable, A reset, B inference, Y cmd_vel, LB policy, RB motion, right stick move, LT/RT turn.",
  imu: "IMU",
  imuConnected: "IMU",
  imuUnpowered: "IMU off",
  imuGyro: "Gyro (rad/s)",
  imuAccel: "Accel (m/s²)",
  imuQuat: "Quat WXYZ",
  camera: "D435i",
  cameraOnline: "D435i",
  cameraUnpowered: "D435i off",
  cameraUnavailable: "D435i no model",
  cameraDisconnected: "D435i off",
  depth: "Depth",
  depthEmpty: "No depth frame.",
} as const;

const zh: { [K in keyof typeof en]: string } = {
  language: "English / 中文",
  circuit: "电路",
  motion: "运动",
  guestBoard: "仿真板",
  startBoard: "启动",
  stopBoard: "关闭",
  pauseBoard: "暂停",
  resumeBoard: "继续",
  connecting: "连接中",
  connected: "已连接",
  reconnecting: "重连中",
  guestOff: "关机",
  guestBooting: "Ubuntu 启动中",
  guestUbuntu: "Ubuntu 运行中",
  guestMotion: "运动程序已连接",
  serialEmpty: "串口尚无输出。启动仿真板后，这里显示 Ubuntu 控制台。",
  serialConsole: "Ubuntu 控制台。选中文字即可复制；Ctrl+Shift+V 或 Ctrl+V 粘贴。",
  skeleton: "近似骨架。网格需要 robospace assets fetch roboto-origin。",
  boardModels: "示意外形。电路模型需要 robospace assets fetch boards。",
  motors: "电机",
  joint: "关节",
  canBus: "CAN",
  canId: "CAN ID",
  masterId: "Master ID",
  position: "位置",
  velocity: "速度",
  torque: "力矩",
  owner: "所有者",
  winding: "绕组电流 (A)",
  ssh: "SSH",
  emptyValue: "—",
  gamepad: "手柄",
  gamepadMissing:
    "未检测到 XInput 手柄。请把 Xbox 布局手柄接到这台电脑，先拨动摇杆并按下 LT/RT 清死区。",
  gamepadPage: "页面正在上报手柄。",
  gamepadHost: "主机正在读取 /dev/input/js*。",
  gamepadHelp:
    "X 使能/失能，A 复位，B 推理，Y 切换 cmd_vel，LB 切策略，RB 切动作，右摇杆平移，LT/RT 转向。",
  imu: "IMU",
  imuConnected: "IMU",
  imuUnpowered: "IMU 断电",
  imuGyro: "角速度 (rad/s)",
  imuAccel: "加速度 (m/s²)",
  imuQuat: "四元数 WXYZ",
  camera: "D435i",
  cameraOnline: "D435i",
  cameraUnpowered: "D435i 断电",
  cameraUnavailable: "D435i 无模型",
  cameraDisconnected: "D435i 未接",
  depth: "深度",
  depthEmpty: "尚无深度帧。",
};

const catalogs: Record<Locale, { [K in keyof typeof en]: string }> = { en, zh };

export type MessageKey = keyof typeof en;
export type StatusKey = "connecting" | "connected" | "reconnecting";

const storageKey = "robospace.locale";

function storedLocale(): Locale {
  try {
    const stored = localStorage.getItem(storageKey);
    if (stored === "en" || stored === "zh") return stored;
  } catch {
    // A private window can refuse storage. English remains the default.
  }
  return "en";
}

export const locale = ref<Locale>(storedLocale());

export function applyLocale(next: Locale) {
  locale.value = next;
  document.documentElement.lang = next === "zh" ? "zh-CN" : "en";
  try {
    localStorage.setItem(storageKey, next);
  } catch {
    // The choice still applies for this page load.
  }
}

applyLocale(locale.value);

export function t(key: MessageKey): string {
  return catalogs[locale.value][key];
}

export function guestKey(phase: Snapshot["guest"]): MessageKey {
  switch (phase) {
    case "booting":
      return "guestBooting";
    case "ubuntu":
      return "guestUbuntu";
    case "motion":
      return "guestMotion";
    case "off":
      return "guestOff";
  }
}
