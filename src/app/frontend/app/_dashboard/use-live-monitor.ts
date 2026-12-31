import { useEffect, useState } from "react";
import {
  isRobot, robots, type CctvDetection, type ChannelId, type FloorMap,
  type PsimState, type RobotId, type RobotState, type VideoState,
} from "./psim-state";

export const apiBase = (process.env.NEXT_PUBLIC_API_BASE_URL || "http://127.0.0.1:8000").replace(/\/$/, "");

type RobotMessage = Pick<RobotState, "connected" | "task" | "ready" | "videoConnected" | "motion" | "pose"> & {
  robot: RobotId;
  batteryPct: number | null;
  updatedAt: string | null;
};
type StatusMessage = {
  type: "status";
  videoIds: ChannelId[];
  robots: RobotMessage[];
  videos: Partial<Record<ChannelId, { connected: boolean; receivedAt: string }>>;
  cctvDetection?: (Omit<CctvDetection, "receivedAt"> & { receivedAt: string }) | null;
  archive: PsimState["archive"];
};
type MonitorMessage = StatusMessage | { type: "map"; map: FloorMap | null } | { type: "unavailable" };
type Phase = "connecting" | "ready" | "error";

const missingRobot: RobotState = {
  connected: false, task: null, ready: null, battery: null, updatedAt: null, videoConnected: null,
  motion: null, pose: null,
};

export function useLiveMonitor() {
  const [status, setStatus] = useState<StatusMessage | null>(null);
  const [map, setMap] = useState<FloorMap | null>(null);
  const [phase, setPhase] = useState<Phase>("connecting");
  const [urls, setUrls] = useState<Partial<Record<ChannelId, string>>>({});

  useEffect(() => {
    let socket: WebSocket;
    let channels: readonly ChannelId[] = [];
    let retry: number | undefined;
    let initialFrameTimer: number | undefined;
    let animationFrame: number | undefined;
    let stopped = false;
    const frames: Record<string, { url: string; previous?: string }> = {};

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
            // 영상 패킷 첫 바이트는 이 연결에서 서버가 보낸 채널 목록의 인덱스다.
            channels = message.videoIds;
            setStatus(message);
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
      connected: live.connected, task: live.task, ready: live.ready ?? null,
      battery: live.batteryPct, videoConnected: live.videoConnected,
      updatedAt: live.updatedAt ? Date.parse(live.updatedAt) : null, pose: live.pose, motion: live.motion,
    }];
  })) as Record<RobotId, RobotState>;

  const channels = status?.videoIds ?? robots;
  const videos = Object.fromEntries(channels.map((id) => {
    const incoming = status?.videos[id];
    return [id, {
      connected: incoming?.connected === true,
      receivedAt: incoming ? Date.parse(incoming.receivedAt) : null,
      url: incoming?.connected ? urls[id] : undefined,
    }];
  })) as Record<ChannelId, VideoState>;

  const detection = status?.cctvDetection;
  const state: PsimState = {
    channels, cameras: channels.filter((id) => !isRobot(id)),
    robots: statuses, videos, map,
    cctvDetection: detection ? { ...detection, receivedAt: Date.parse(detection.receivedAt) } : null,
    archive: status?.archive ?? { retrying: false, dropped: 0 },
  };
  return { state, phase };
}
