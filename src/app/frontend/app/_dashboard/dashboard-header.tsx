import Link from "next/link";
import { useEffect, useState } from "react";
import { formatTime, robots, type PsimState } from "./psim-state";
import { StatusDot } from "./ui";

const layouts = [
  ["split", "통합관제"], ["map", "지도확대"], ["video", "전체 영상"],
] as const;
export type DashboardLayout = (typeof layouts)[number][0];

const headerButton = "whitespace-nowrap rounded-xs border border-slate-500 bg-[#253248] px-2 py-1 text-[11px] text-slate-200 hover:bg-slate-700";

function Clock() {
  const [time, setTime] = useState("--:--:--");
  useEffect(() => {
    const tick = () => setTime(formatTime(Date.now()));
    const initial = window.requestAnimationFrame(tick);
    const interval = window.setInterval(tick, 1000);
    return () => {
      window.cancelAnimationFrame(initial);
      window.clearInterval(interval);
    };
  }, []);
  return <time className="font-mono text-[11px] text-slate-300 max-sm:hidden">{time} KST</time>;
}

export function DashboardHeader({ state, phase, layout, onLayoutChange }: {
  state: PsimState;
  phase: "connecting" | "ready" | "error";
  layout: DashboardLayout;
  onLayoutChange: (layout: DashboardLayout) => void;
}) {
  const [logoutError, setLogoutError] = useState(false);
  async function logout() {
    try {
      const response = await fetch("/api/auth/logout", { method: "POST" });
      if (response.ok) {
        window.location.replace("/login");
        return;
      }
    } catch {
      // 연결이 끊기면 화면에서 다시 시도할 수 있게 한다.
    }
    setLogoutError(true);
  }
  const { archive, cameras } = state;
  const cameraCount = cameras.filter((id) => state.videos[id].connected).length;
  const robotCount = robots.filter((id) => state.robots[id].connected).length;
  const connectionLabel = phase === "connecting" ? "ROS 2 연결 중" : phase === "error" ? "관제 연결 끊김 · 재연결 중" : "관제 연결됨";

  return (
    <>
      <header className="relative z-30 flex min-h-[54px] flex-wrap items-center gap-x-3 gap-y-2 border-b border-slate-700 bg-steel px-4 py-2 text-slate-100 max-sm:px-2 lg:flex-nowrap">
        <div className="flex shrink-0 items-center gap-2">
          <span className="rounded-xs bg-sky-500 px-2 py-0.5 font-mono font-extrabold text-[#082034]" aria-hidden="true">V/</span>
          <h1 className="font-bold tracking-[.075em] text-white">VANGUARD 관제</h1>
        </div>
        <nav aria-label="관제 화면 배치" className="flex gap-1 border-l border-slate-600 pl-2.5">
          {layouts.map(([value, label]) => (
            <button key={value} type="button" aria-pressed={layout === value} onClick={() => onLayoutChange(value)}
              className={`${headerButton} aria-pressed:border-sky-400 aria-pressed:bg-[#16425c] aria-pressed:text-sky-100`}>
              {label}
            </button>
          ))}
        </nav>
        <div role="status" className="flex min-w-0 items-center gap-2 text-[11px] text-slate-200">
          <StatusDot tone={phase === "ready" ? "online" : "idle"} />
          <span>{connectionLabel}</span>
        </div>
        <div className="ml-auto flex items-center gap-2">
          <Link href="/history" className={headerButton}>저장 이력</Link>
          <button type="button" className={headerButton} onClick={logout}>로그아웃</button>
          {logoutError && <span role="alert">로그아웃을 다시 시도하세요.</span>}
          <Clock />
        </div>
      </header>
      <section aria-label="장비 수신 현황" className="flex flex-wrap items-center gap-4 border-b-2 border-[#547c98] bg-[#26394c] px-4 py-2 text-xs text-[#c7d4df]">
        <span>CCTV 연결 <strong className="font-mono text-white">{cameraCount}/{cameras.length}</strong></span>
        <span>AMR 연결 <strong className="font-mono text-white">{robotCount}/{robots.length}</strong></span>
        {(archive.retrying || archive.dropped > 0) && (
          <strong className="text-amber-200" role="status">
            {archive.retrying ? "DB 저장 재시도 중" : "저장 누락 감지"}{archive.dropped > 0 && ` · 누락 ${archive.dropped}건`}
          </strong>
        )}
      </section>
    </>
  );
}
