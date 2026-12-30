export const cameras = ["cctv1", "cctv2"] as const;
export const robots = ["robot2", "robot8"] as const;
export const channels = [...cameras, ...robots];
export type CameraId = (typeof cameras)[number];
export type RobotId = (typeof robots)[number];
export type ChannelId = (typeof channels)[number];

export const devices = {
  cctv1: { name: "CCTV 01", channel: "CH01", zone: "방 2", x: 62, y: 34, color: "#0284c7" },
  cctv2: { name: "CCTV 02", channel: "CH02", zone: "복도", x: 467, y: 54, color: "#0284c7" },
  robot2: { name: "AMR 02", channel: "CH03", zone: "방 1", x: 184, y: 166, color: "#16a34a" },
  robot8: { name: "AMR 08", channel: "CH04", zone: "복도", x: 462, y: 184, color: "#0284c7" },
} satisfies Record<ChannelId, {
  name: string;
  channel: string;
  zone: string;
  x: number;
  y: number;
  color: string;
}>;

export const doors = ["복도 출입문", "방 2 출입구", "방 1 출입구"] as const;
export type Door = (typeof doors)[number];
type Timestamp = number | string;
const criticalTasks = ["용의자 발견", "인질 발견", "폭탄 발견"] as const;
const tasks = ["순찰 중", "수색 중", "충전 중", ...criticalTasks] as const;

type VideoUpdate = { channel: ChannelId; connected: boolean; receivedAt?: Timestamp; occurredAt?: Timestamp };
type RobotUpdate = { robot: RobotId; connected?: boolean; task?: string; battery?: number; updatedAt?: Timestamp; cameraHeadingDeg?: number };
type CameraAlert = { camera: CameraId; kind: "dangerous_object_detected" | "camera_destroyed"; occurredAt?: Timestamp };

export type VideoState = { connected: boolean; receivedAt: number };
export type RobotState = { connected: boolean; task: string; battery: number; updatedAt: number; heading: number };
export type AuditEvent = { id: number; source: ChannelId; message: string; timestamp: number; warning: boolean };
export type PsimState = {
  videos: Record<ChannelId, VideoState>;
  robots: Record<RobotId, RobotState>;
  cameraAlerts: Record<CameraId, boolean>;
  doors: Record<Door, "정상" | "봉쇄" | "개방">;
  events: AuditEvent[];
  nextId: number;
  alarm: (AuditEvent & { acknowledged: boolean }) | null;
};

export type Action =
  | { type: "video"; detail: VideoUpdate; now: number }
  | { type: "amr"; detail: RobotUpdate; now: number }
  | { type: "cctv"; detail: CameraAlert; now: number }
  | { type: "door"; door: Door; now: number }
  | { type: "ack" | "reset"; now: number };

export const amrSearchUpdate = { robot: "robot8", task: "수색 중", battery: 71 } as const satisfies RobotUpdate;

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

function timestamp(value: Timestamp | undefined, now: number) {
  if (typeof value !== "string" && typeof value !== "number") return now;
  const time = new Date(value).getTime();
  return Number.isFinite(time) ? time : now;
}

export function isRobot(id: ChannelId): id is RobotId {
  return id === "robot2" || id === "robot8";
}

export function isCritical(task: string) {
  return criticalTasks.some((criticalTask) => criticalTask === task);
}

export function hasDeviceIssue(state: PsimState, id: ChannelId) {
  return !state.videos[id].connected ||
    (isRobot(id) ? !state.robots[id].connected || isCritical(state.robots[id].task) : state.cameraAlerts[id]);
}

function addEvent(state: PsimState, source: ChannelId, message: string, time: number, warning = false, siteAlarm = false): PsimState {
  const entry = { id: state.nextId, source, message, timestamp: time, warning };
  return {
    ...state,
    nextId: state.nextId + 1,
    events: [entry, ...state.events].sort((a, b) => b.timestamp - a.timestamp).slice(0, 5),
    alarm: siteAlarm ? { ...entry, acknowledged: false } : state.alarm,
  };
}

const sampleTime = (seconds: number) => Date.parse("2026-12-29T14:32:00+09:00") + seconds * 1000;

const sampleState: PsimState = {
  videos: {
    cctv1: { connected: true, receivedAt: sampleTime(0) },
    cctv2: { connected: true, receivedAt: sampleTime(1) },
    robot2: { connected: true, receivedAt: sampleTime(2) },
    robot8: { connected: true, receivedAt: sampleTime(3) },
  },
  robots: {
    robot2: { connected: true, task: "순찰 중", battery: 86, updatedAt: sampleTime(7), heading: 75 },
    robot8: { connected: true, task: "충전 중", battery: 72, updatedAt: sampleTime(6), heading: -48 },
  },
  cameraAlerts: { cctv1: false, cctv2: false },
  doors: { "복도 출입문": "봉쇄", "방 2 출입구": "정상", "방 1 출입구": "개방" },
  events: [],
  nextId: 1,
  alarm: null,
};

export const initialState = robots.reduce(
  (state, id) => addEvent(state, id, `작업 상태 · ${state.robots[id].task}`, state.robots[id].updatedAt),
  channels.reduce(
    (state, id) => addEvent(state, id, "영상 수신 시작", state.videos[id].receivedAt),
    sampleState,
  ),
);

export function psimReducer(state: PsimState, action: Action): PsimState {
  switch (action.type) {
    case "video": {
      const { channel, connected, receivedAt, occurredAt } = action.detail;
      const previous = state.videos[channel];
      const video = {
        connected,
        receivedAt: connected ? timestamp(receivedAt, action.now) : previous.receivedAt,
      };
      const next = { ...state, videos: { ...state.videos, [channel]: video } };

      if (previous.connected === connected) return next;
      const message = connected ? "영상 수신 재개" : "영상 수신 중단";
      return addEvent(next, channel, message, timestamp(occurredAt ?? receivedAt, action.now), !connected);
    }
    case "amr": {
      const { robot, connected, task, battery, updatedAt, cameraHeadingDeg } = action.detail;
      const previous = state.robots[robot];
      const next = { ...previous, connected: connected !== false };
      if (typeof cameraHeadingDeg === "number" && Number.isFinite(cameraHeadingDeg)) {
        next.heading = cameraHeadingDeg;
      }
      if (next.connected) {
        if (tasks.some((status) => status === task) && task !== undefined) next.task = task;
        if (typeof battery === "number" && battery >= 0 && battery <= 100) next.battery = Math.round(battery);
        next.updatedAt = timestamp(updatedAt, action.now);
      }
      const update = { ...state, robots: { ...state.robots, [robot]: next } };
      if (next.connected && next.task !== previous.task) {
        const critical = isCritical(next.task);
        return addEvent(update, robot, `작업 상태 · ${next.task}`, next.updatedAt, critical, critical);
      }
      return update;
    }
    case "cctv": {
      const { camera, kind, occurredAt } = action.detail;
      const offline = kind === "camera_destroyed";
      const next = {
        ...state,
        cameraAlerts: { ...state.cameraAlerts, [camera]: true },
        videos: offline
          ? { ...state.videos, [camera]: { ...state.videos[camera], connected: false } }
          : state.videos,
      };
      return addEvent(next, camera, offline ? "CCTV 파괴" : "위험 물체 인식", timestamp(occurredAt, action.now), true, true);
    }
    case "door": {
      const locked = state.doors[action.door] !== "봉쇄";
      const next = { ...state, doors: { ...state.doors, [action.door]: locked ? "봉쇄" as const : "개방" as const } };
      return addEvent(next, locked ? "cctv2" : "cctv1", `ACS · ${action.door} ${locked ? "긴급 봉쇄" : "원격 개방"}`, action.now, locked);
    }
    case "ack": {
      if (!state.alarm || state.alarm.acknowledged) return state;
      const next = { ...state, alarm: { ...state.alarm, acknowledged: true } };
      return addEvent(next, state.alarm.source, "근무자 OP-01 경보 인지(ACK)", action.now);
    }
    case "reset": {
      const next: PsimState = {
        ...sampleState,
        doors: state.doors,
        events: state.events,
        nextId: state.nextId,
        videos: {
          cctv1: { connected: true, receivedAt: action.now },
          cctv2: { connected: true, receivedAt: action.now },
          robot2: { connected: true, receivedAt: action.now },
          robot8: { connected: true, receivedAt: action.now },
        },
        robots: {
          robot2: { ...sampleState.robots.robot2, updatedAt: action.now },
          robot8: { ...sampleState.robots.robot8, updatedAt: action.now },
        },
      };
      return addEvent(next, "cctv1", "전 구역 보안 상황 정상 복구", action.now);
    }
  }
}

export function readBridgeEvent(event: Event): Action | undefined {
  if (!(event instanceof CustomEvent) || !event.detail || typeof event.detail !== "object") return;
  const detail = event.detail;
  const now = Date.now();

  if (event.type === "swat:video" && channels.includes(detail.channel) && typeof detail.connected === "boolean") {
    return { type: "video", detail, now };
  }
  if (event.type === "swat:amr" && robots.includes(detail.robot)) {
    return { type: "amr", detail, now };
  }
  if (event.type === "swat:cctv" && cameras.includes(detail.camera) &&
      (detail.kind === "dangerous_object_detected" || detail.kind === "camera_destroyed")) {
    return { type: "cctv", detail, now };
  }
}
