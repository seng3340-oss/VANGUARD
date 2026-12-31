"use client";

import { useEffect, useState } from "react";
import { formatDateTime, robots } from "../_dashboard/psim-state";

type TaskEvent = {
  id: string;
  time: string;
  kind: "task_status" | "task_command" | "task_result";
  robot: string | null;
  state: string | null;
  action: string | null;
  result: string | null;
  detail: string | null;
  warning: boolean;
};
type Cycle = { cycleId: string | null; events: TaskEvent[] };

const stages: Record<string, string> = {
  undock: "언도킹 중", holding: "두 대 언도킹 완료 · 15초 대기",
  dock: "도킹 중", both_docked: "두 대 도킹 완료", fault: "작업 실패",
};

function describe(event?: TaskEvent) {
  if (!event) return "기록 대기";
  if (event.kind === "task_status") return [stages[event.state ?? ""] || event.state, event.detail].filter(Boolean).join(" · ");
  const action = event.action === "undock" ? "언도킹" : event.action === "dock" ? "도킹" : event.action;
  if (event.kind === "task_command") return `${action} 명령`;
  const result = event.result === "done" ? "완료" : event.result === "failed" ? "실패" : event.result;
  return `${action} ${result}`;
}

export function TaskMonitor() {
  const [cycle, setCycle] = useState<Cycle | null>(null);
  const [offline, setOffline] = useState(false);

  useEffect(() => {
    const controller = new AbortController();
    let timer: number;
    async function refresh() {
      try {
        const res = await fetch("/api/tasks/latest", { cache: "no-store",
          signal: AbortSignal.any([controller.signal, AbortSignal.timeout(9000)]) });
        if (!res.ok) throw new Error("Task cycle unavailable");
        const data: Cycle = await res.json();
        if (!controller.signal.aborted) {
          setCycle(data);
          setOffline(false);
        }
      } catch {
        if (!controller.signal.aborted) setOffline(true);
      } finally {
        if (!controller.signal.aborted) timer = window.setTimeout(refresh, 2000);
      }
    }
    void refresh();
    return () => { controller.abort(); window.clearTimeout(timer); };
  }, []);

  const events = cycle?.events ?? [];
  const status = events.find(e => e.kind === "task_status");
  const phase = cycle?.cycleId ? describe(status) : cycle ? "저장된 작업 없음" : offline ? "" : "조회 중";
  return (
    <details className="shrink-0 border-b border-slate-600 bg-[#162638] text-slate-100">
      <summary className="cursor-pointer px-4 py-2 text-xs focus-visible:outline-sky-400">
        <strong>AMR 도킹 작업</strong>
        <span className={status?.warning ? "ml-4 text-rose-300" : "ml-4 text-sky-200"}>{phase}</span>
        {offline && <span role="status" className="ml-3 text-amber-300">{cycle ? "갱신 중단 · 마지막 조회 기록" : "도킹 기록 연결 실패"}</span>}
      </summary>
      {cycle?.cycleId && <section aria-label="최근 도킹 작업 상세" className="max-h-[38dvh] overflow-auto border-t border-slate-600 bg-slate-50 px-4 py-2 text-slate-800">
        <div className="flex flex-wrap items-center gap-x-5 gap-y-1 pb-2">
          {robots.map(robot => <span key={robot}><b>{robot}</b> · {describe(events.find(e => e.robot === robot))}</span>)}
          <span className="break-all text-slate-600">작업 ID <code>{cycle.cycleId}</code></span>
        </div>
        <table aria-label="도킹 작업 이력" className="w-full border-collapse text-left text-xs">
          <thead className="border-y border-slate-300 bg-slate-200"><tr>
            <th className="p-1">수신 시각 (KST)</th><th>장비</th><th>작업 기록</th>
          </tr></thead>
          <tbody>{events.map(e => <tr key={e.id} className={e.warning ? "border-b border-rose-200 bg-rose-50 text-rose-800" : "border-b border-slate-200"}>
            <td className="p-1 font-mono">{formatDateTime(Date.parse(e.time))}</td>
            <td>{e.robot || "Task Manager"}</td><td>{describe(e)}</td>
          </tr>)}</tbody>
        </table>
      </section>}
    </details>
  );
}
