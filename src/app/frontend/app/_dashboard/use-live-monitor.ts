import { useEffect, useState } from "react";
import {
  channels, robots, type AuditEvent, type ChannelId, type FloorMap,
  type PsimState, type RobotId, type RobotState, type VideoState,
} from "./psim-state";

export const apiBase = (process.env.NEXT_PUBLIC_API_BASE_URL || "http://127.0.0.1:8000").replace(/\/$/, "");

type RobotMessage = Pick<RobotState, "connected" | "task" | "videoConnected" | "motion" | "pose"> & {
  robot: RobotId;
  batteryPct: number | null;
  updatedAt: string | null;
};
type Detection = { receivedAt: string; tracks: { situation_id: number; global_id: number }[] };
type StatusMessage = {
  type: "status";
  robots: RobotMessage[];
  videos: Partial<Record<ChannelId, { connected: boolean; receivedAt: string }>>;
  detection: Detection | null;
  archive: PsimState["archive"];
};
type MonitorMessage = StatusMessage | { type: "map"; map: FloorMap | null } | { type: "unavailable" };
type Phase = "connecting" | "ready" | "error";

const missingRobot: RobotState = {
  connected: false, task: null, battery: null, updatedAt: null, videoConnected: null, motion: null, pose: null,
};

export function useLiveMonitor(acknowledged: string | null) {
  const [status, setStatus] = useState<StatusMessage | null>(null);
  const [map, setMap] = useState<FloorMap | null>(null);
  const [phase, setPhase] = useState<Phase>("connecting");
  const [urls, setUrls] = useState<Partial<Record<ChannelId, string>>>({});
  const [events, setEvents] = useState<AuditEvent[]>([]);

  useEffect(() => {
    let socket: WebSocket;
    let retry: number | undefined;
    let initialFrameTimer: number | undefined;
    let animationFrame: number | undefined;
    let stopped = false;
    let activeDetection: string | null = null;
    const frames: Partial<Record<ChannelId, { url: string; previous?: string }>> = {};

    function clearFrames() {
      window.cancelAnimationFrame(animationFrame ?? 0);
      animationFrame = undefined;
      for (const id of channels) {
        const frame = frames[id];
        if (!frame) continue;
        URL.revokeObjectURL(frame.url);
        if (frame.previous) URL.revokeObjectURL(frame.previous);
        delete frames[id];
      }
    }

    function connect() {
      const endpoint = new URL(`${apiBase}/api/monitor/live`, window.location.href);
      endpoint.protocol = endpoint.protocol === "https:" ? "wss:" : "ws:";
      socket = new WebSocket(endpoint);
      socket.binaryType = "arraybuffer";
      initialFrameTimer = window.setTimeout(() => socket.close(), 5000);
      socket.onmessage = ({ data }) => {
        if (stopped) return;
        if (typeof data === "string") {
          const message = JSON.parse(data) as MonitorMessage;
          if (message.type === "status") {
            window.clearTimeout(initialFrameTimer);
            setPhase("ready");
            setStatus(message);

            const detection = message.detection;
            const track = detection?.tracks[0];
            const id = track ? `cctv1-${track.situation_id}-${track.global_id}` : null;
            if (detection && id && activeDetection !== id) {
              const entry: AuditEvent = {
                id, source: "cctv1", message: "CCTV 탐지 수신",
                timestamp: Date.parse(detection.receivedAt), warning: true,
              };
              setEvents((previous) => [entry, ...previous.filter((event) => event.id !== id)].slice(0, 5));
            }
            activeDetection = id;
          } else if (message.type === "map") {
            setMap(message.map);
          } else {
            socket.close();
          }
          return;
        }
        if (!(data instanceof ArrayBuffer) || data.byteLength < 2) return;
        // 첫 바이트는 카메라 번호이고 이후에는 ROS에서 받은 원본 JPEG 또는 PNG가 이어진다.
        const [index, firstByte] = new Uint8Array(data, 0, 2);
        const id = channels[index];
        if (!id) return;
        const type = firstByte === 0xff ? "image/jpeg" : "image/png";
        const url = URL.createObjectURL(new Blob([data.slice(1)], { type }));
        const previous = frames[id];
        if (previous?.previous) URL.revokeObjectURL(previous.previous);
        frames[id] = { url, previous: previous?.url };
        if (animationFrame === undefined) {
          animationFrame = window.requestAnimationFrame(() => {
            animationFrame = undefined;
            setUrls(Object.fromEntries(Object.entries(frames).map(([channel, frame]) => [channel, frame.url])));
          });
        }
      };
      socket.onerror = () => socket.close();
      socket.onclose = () => {
        window.clearTimeout(initialFrameTimer);
        if (stopped) return;
        clearFrames();
        setUrls({});
        setMap(null);
        setStatus(null);
        setPhase("error");
        activeDetection = null;
        retry = window.setTimeout(connect, 1500);
      };
    }

    connect();
    return () => {
      stopped = true;
      window.clearTimeout(retry);
      window.clearTimeout(initialFrameTimer);
      socket?.close();
      clearFrames();
    };
  }, []);

  const statuses = Object.fromEntries(robots.map((robot) => {
    const live = status?.robots.find((item) => item.robot === robot);
    if (!live) return [robot, missingRobot];
    return [robot, {
      connected: live.connected, task: live.task, battery: live.batteryPct, videoConnected: live.videoConnected,
      updatedAt: live.updatedAt ? Date.parse(live.updatedAt) : null, pose: live.pose, motion: live.motion,
    }];
  })) as Record<RobotId, RobotState>;

  const videos = Object.fromEntries(channels.map((id) => {
    const incoming = status?.videos[id];
    return [id, {
      connected: incoming?.connected === true,
      receivedAt: incoming ? Date.parse(incoming.receivedAt) : null,
      url: incoming?.connected ? urls[id] : undefined,
    }];
  })) as Record<ChannelId, VideoState>;

  const track = status?.detection?.tracks[0];
  const alarmId = track ? `cctv1-${track.situation_id}-${track.global_id}` : null;
  const event = alarmId ? events.find(({ id }) => id === alarmId) : undefined;
  const state: PsimState = {
    robots: statuses, videos, map, events,
    alarm: event ? { ...event, acknowledged: acknowledged === event.id } : null,
    archive: status?.archive ?? { retrying: false, dropped: 0 },
  };
  return { state, phase };
}
