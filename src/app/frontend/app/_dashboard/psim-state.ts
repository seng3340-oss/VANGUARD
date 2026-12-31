export const cameras = ["cctv1", "cctv2"] as const;
export const robots = ["robot2", "robot8"] as const;
export const channels = [...cameras, ...robots];
export type CameraId = (typeof cameras)[number];
export type RobotId = (typeof robots)[number];
export type ChannelId = (typeof channels)[number];

export const devices = {
  cctv1: { name: "CCTV 01", channel: "CH01", zone: "고정 CCTV", color: "#0284c7" },
  cctv2: { name: "CCTV 02", channel: "CH02", zone: "고정 CCTV", color: "#0284c7" },
  robot2: { name: "AMR 02", channel: "CH03", zone: "이동 장비", color: "#16a34a" },
  robot8: { name: "AMR 08", channel: "CH04", zone: "이동 장비", color: "#0284c7" },
} satisfies Record<ChannelId, { name: string; channel: string; zone: string; color: string }>;

export type VideoState = { connected: boolean; receivedAt: number | null; url?: string };
export type Pose = { x: number; y: number; yaw: number; frame: string };
export type FloorMap = {
  width: number;
  height: number;
  resolution: number;
  originX: number;
  originY: number;
  originYaw: number;
  frame: string;
  image: string;
};
export type RobotState = {
  connected: boolean;
  task: string | null;
  ready: boolean | null;
  battery: number | null;
  updatedAt: number | null;
  videoConnected: boolean | null;
  pose: Pose | null;
  motion: { speed: number; angularSpeed: number } | null;
};
export type CctvDetection = {
  receivedAt: number;
  trackCount: number;
  situationIds: number[];
  tracking: number;
  occluded: number;
  lost: number;
  stale: boolean;
};
export type PsimState = {
  videos: Record<ChannelId, VideoState>;
  robots: Record<RobotId, RobotState>;
  map: FloorMap | null;
  cctvDetection: CctvDetection | null;
  archive: { retrying: boolean; dropped: number };
};

const timeFormat = new Intl.DateTimeFormat("ko-KR", {
  timeZone: "Asia/Seoul",
  hour: "2-digit",
  minute: "2-digit",
  second: "2-digit",
  hourCycle: "h23",
});
const dateFormat = new Intl.DateTimeFormat("ko-KR", {
  timeZone: "Asia/Seoul",
  year: "numeric",
  month: "2-digit",
  day: "2-digit",
});

export function formatTime(timestamp: number) {
  return timeFormat.format(timestamp);
}

export function formatDateTime(timestamp: number) {
  return `${dateFormat.format(timestamp)} ${formatTime(timestamp)}`;
}

export function isRobot(id: ChannelId): id is RobotId {
  return id === "robot2" || id === "robot8";
}

export function isCritical(task: string | null) {
  return task === "용의자 발견" || task === "인질 발견" || task === "폭탄 발견";
}

export function hasDeviceIssue(state: PsimState, id: ChannelId) {
  return isRobot(id)
    ? !state.robots[id].connected || isCritical(state.robots[id].task)
    : !state.videos[id].connected;
}
