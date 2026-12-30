import { useEffect, useState } from "react";
import { robots, type RobotId } from "../psim-state";
import { Panel, PanelHeading } from "../ui";
import { RobotCard } from "./robot-card";

type RobotStatus = {
  robot: RobotId;
  task: string | null;
  batteryPct: number | null;
  updatedAt: string | null;
  videoConnected: boolean | null;
};

const apiBase = (process.env.NEXT_PUBLIC_API_BASE_URL || "http://127.0.0.1:8000").replace(/\/$/, "");

export function RobotPanel({ onSelect }: { onSelect: (id: RobotId) => void }) {
  const [statuses, setStatuses] = useState<RobotStatus[]>([]);
  const [phase, setPhase] = useState<"loading" | "ready" | "error">("loading");

  useEffect(() => {
    const controller = new AbortController();
    let timer: number | undefined;

    async function refresh() {
      try {
        const response = await fetch(`${apiBase}/api/robots/status`, {
          cache: "no-store",
          signal: AbortSignal.any([controller.signal, AbortSignal.timeout(5000)]),
        });
        if (!response.ok) throw new Error("Robot status request failed");
        const data: RobotStatus[] = await response.json();
        if (controller.signal.aborted) return;
        setStatuses(data);
        setPhase("ready");
      } catch {
        if (controller.signal.aborted) return;
        setStatuses([]);
        setPhase("error");
      } finally {
        if (!controller.signal.aborted) timer = window.setTimeout(refresh, 3000);
      }
    }

    void refresh();
    return () => {
      controller.abort();
      window.clearTimeout(timer);
    };
  }, []);

  return (
    <Panel>
      <PanelHeading title="AMR 상태" icon="robot" iconColor="text-emerald-700" className="justify-between">
        <small className="font-mono text-[10px] text-slate-600">ROS 2</small>
      </PanelHeading>
      <div role="group" aria-label="AMR 장비" className="grid gap-1.5 p-2">
        {phase !== "ready" && <p role="status" className="text-xs text-slate-600">
          {phase === "loading" ? "로봇 상태 불러오는 중" : "로봇 상태를 불러오지 못했습니다."}
        </p>}
        {robots.map((id) => {
          const status = statuses.find((entry) => entry.robot === id);
          return <RobotCard key={id} id={id} robot={{
            connected: status?.videoConnected ?? null,
            task: status?.task ?? null,
            battery: status?.batteryPct ?? null,
            updatedAt: status?.updatedAt ? Date.parse(status.updatedAt) : null,
          }} showVideoStatus onSelect={() => onSelect(id)} />;
        })}
      </div>
    </Panel>
  );
}
