export const robots = ["robot2", "robot8"] as const;
export type CameraId = `cctv${number}`;
export type RobotId = (typeof robots)[number];
export type ChannelId = CameraId | RobotId;

export const devices = {
  robot2: { name: "AMR 02", zone: "이동 장비", color: "#16a34a" },
  robot8: { name: "AMR 08", zone: "이동 장비", color: "#0284c7" },
} satisfies Record<RobotId, { name: string; zone: string; color: string }>;

export function deviceInfo(id: ChannelId) {
  if (isRobot(id)) return devices[id];
  const number = id.slice(4).padStart(2, "0");
  return { name: `CCTV ${number}`, zone: "고정 CCTV", color: "#0284c7" };
}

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
// 서비스 응답과 WebSocket이 같은 계측 결과를 보낸다. 관측 시각은 ROS 정밀도를
// 유지하기 위해 sec와 nanosec을 합치지 않고 그대로 받는다.
export type SituationReport = {
  situation_id: number;
  position: {
    frame_id: string;
    stamp: { sec: number; nanosec: number };
    x: number; y: number; z: number;
  };
};

export type CctvDetection = {
  reported?: SituationReport;
  receivedAt: number;
  trackCount: number;
  situationIds: number[];
  tracking: number;
  occluded: number;
  lost: number;
  stale: boolean;
};
export type PsimState = {
  channels: readonly ChannelId[];
  cameras: CameraId[];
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
