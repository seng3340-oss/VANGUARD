import { useEffect, useRef, useState } from "react";
import {
  amrSearchUpdate, cameras, channels, devices, formatTime, hasDeviceIssue, robots,
  type Action, type PsimState,
} from "./psim-state";
import { Icon, StatusDot, type IconName } from "./ui";

const layouts = [
  ["split", "통합관제"], ["map", "지도확대"], ["video", "영상 2×2"],
] as const;
export type DashboardLayout = (typeof layouts)[number][0];

type SimulationAction =
  | Omit<Extract<Action, { type: "amr" }>, "now">
  | Omit<Extract<Action, { type: "cctv" }>, "now">
  | { type: "reset" };

const simulations: { label: string; icon: IconName; color: string; action: SimulationAction }[] = [
  { label: "CCTV 02 파괴 경보", icon: "video", color: "text-red-700", action: { type: "cctv", detail: { camera: "cctv2", kind: "camera_destroyed" } } },
  { label: "CCTV 01 위험 물체 인식", icon: "hazard", color: "text-amber-800", action: { type: "cctv", detail: { camera: "cctv1", kind: "dangerous_object_detected" } } },
  { label: "AMR 02 용의자 발견", icon: "robot", color: "text-red-700", action: { type: "amr", detail: { robot: "robot2", task: "용의자 발견", battery: 82 } } },
  { label: "AMR 08 수색 투입", icon: "radar", color: "text-sky-700", action: { type: "amr", detail: amrSearchUpdate } },
  { label: "안전 상태 복구", icon: "shield", color: "text-emerald-700", action: { type: "reset" } },
];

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

  return (
    <div aria-label="KST 시각"
      className="flex items-center gap-1.5 rounded-xs border border-slate-600 bg-[#111b2c] px-2 py-1 font-mono text-[11px] whitespace-nowrap max-sm:hidden">
      <StatusDot />{time}<span className="text-slate-300">KST</span>
    </div>
  );
}

function SimulationMenu({ onSimulate }: { onSimulate: (action: Action) => void }) {
  const [open, setOpen] = useState(false);
  const menu = useRef<HTMLDivElement>(null);
  const trigger = useRef<HTMLButtonElement>(null);

  useEffect(() => {
    if (!open) return;
    function handleOutside(event: PointerEvent) {
      if (event.target instanceof Node && !menu.current?.contains(event.target)) setOpen(false);
    }
    function handleEscape(event: KeyboardEvent) {
      if (event.key !== "Escape") return;
      if (menu.current?.contains(document.activeElement)) trigger.current?.focus();
      setOpen(false);
    }

    document.addEventListener("pointerdown", handleOutside);
    document.addEventListener("keydown", handleEscape);
    return () => {
      document.removeEventListener("pointerdown", handleOutside);
      document.removeEventListener("keydown", handleEscape);
    };
  }, [open]);

  return (
    <div ref={menu} className="relative">
      <button type="button" ref={trigger} aria-expanded={open} aria-controls={open ? "sim-menu" : undefined}
        className={`${headerButton} flex items-center gap-1.5`} onClick={() => setOpen(!open)}>
        <Icon name="settings" className="text-sky-400" />모의 테스트<Icon name="chevron" />
      </button>
      {open && (
        <div id="sim-menu" className="absolute top-full right-0 z-25 mt-1 w-[214px] rounded-xs border border-slate-300 bg-white p-1 shadow-xl">
          <div className="border-b border-slate-200 px-[7px] py-1 font-mono text-[10px] text-slate-600">PSIM 이벤트 시뮬레이터</div>
          {simulations.map(({ label, icon, color, action }) => (
            <button key={label} type="button" className={`flex w-full items-center gap-2 rounded-xs px-[7px] py-1.5 text-left last:mt-[3px] last:border-t last:border-slate-200 hover:bg-slate-100 ${color}`}
              onClick={() => {
                onSimulate({ ...action, now: Date.now() });
                setOpen(false);
                trigger.current?.focus();
              }}>
              <Icon name={icon} />{label}
            </button>
          ))}
        </div>
      )}
    </div>
  );
}

function HealthStrip({ state }: { state: PsimState }) {
  const cameraCount = cameras.filter((id) => state.videos[id].connected).length;
  const robotCount = robots.filter((id) => state.robots[id].connected).length;
  const issues = channels.filter((id) => hasDeviceIssue(state, id)).length;
  const metric = "flex items-center gap-2 border-l border-[#506072] pl-4 max-sm:gap-[3px] max-sm:pl-[7px]";
  const metricValue = "font-mono text-base leading-snug max-sm:text-xs";

  return (
    <section aria-label="장비 수신 현황"
      className="flex min-h-[38px] flex-wrap items-center gap-x-6 gap-y-1.5 border-b-2 border-[#547c98] bg-[#26394c] px-4 py-[5px] text-[#c7d4df] max-sm:gap-x-2 max-sm:gap-y-[3px] max-sm:px-2 max-sm:text-[10px]">
      <strong className="text-white">장비 수신 현황</strong>
      <span className={metric}>CCTV 연결 <b className={`${metricValue} ${cameraCount === cameras.length ? "text-emerald-400" : "text-rose-300"}`}>{cameraCount}/{cameras.length}</b></span>
      <span className={metric}>AMR 연결 <b className={`${metricValue} ${robotCount === robots.length ? "text-sky-400" : "text-amber-400"}`}>{robotCount}/{robots.length}</b></span>
      <span className={metric}>이상 장비 <b className={`${metricValue} ${issues ? "text-rose-300" : "text-emerald-400"}`}>{issues}</b></span>
      <small className="ml-auto text-[11px] text-[#bdcddd] max-sm:hidden">축소 시험장 · 모의 데이터</small>
    </section>
  );
}

export function DashboardHeader({ state, layout, onLayoutChange, onSimulate }: {
  state: PsimState;
  layout: DashboardLayout;
  onLayoutChange: (layout: DashboardLayout) => void;
  onSimulate: (action: Action) => void;
}) {
  const { alarm } = state;
  const alarmStyle = alarm
    ? "border-red-400 bg-red-800 text-white motion-safe:animate-site-alarm max-sm:basis-full"
    : "border-[#388767] bg-[#1b3f42] text-emerald-200";

  return (
    <>
      <header className="relative z-30 flex min-h-[54px] flex-wrap items-center gap-x-3 gap-y-2 border-b border-slate-700 bg-steel px-4 py-2 text-slate-100 max-sm:gap-[7px] max-sm:px-2 max-sm:py-[7px] lg:flex-nowrap">
        <div className="flex shrink-0 items-center gap-2">
          <span className="rounded-xs bg-sky-500 px-2 py-0.5 font-mono font-extrabold text-[#082034]" aria-hidden="true">V/</span>
          <div>
            <h1 className="leading-[1.2] font-bold tracking-[.075em] text-white">VANGUARD PSIM <span className="text-sky-400">· S.W.A.T</span></h1>
            <div className="text-[10px] text-[#aab9ca]">공항 보안 관제 · 축소 시험장 · OP-01</div>
          </div>
        </div>
        <nav aria-label="관제 화면 배치" className="flex gap-1 border-l border-slate-600 pl-2.5 max-sm:order-3 max-sm:border-0 max-sm:pl-0">
          {layouts.map(([value, label]) => (
            <button key={value} type="button" aria-pressed={layout === value} onClick={() => onLayoutChange(value)}
              className={`${headerButton} aria-pressed:border-sky-400 aria-pressed:bg-[#16425c] aria-pressed:font-semibold aria-pressed:text-sky-100`}>
              {label}
            </button>
          ))}
        </nav>
        <div role="status"
          className={`mx-auto flex min-w-0 items-center gap-2 rounded-xs border px-3 py-1 whitespace-nowrap max-sm:order-4 max-sm:mr-0 max-sm:px-[7px] ${alarmStyle}`}>
          <StatusDot tone={alarm ? "danger" : "online"} className={alarm ? "size-[7px] bg-red-200" : "size-[7px]"} />
          <span className="text-[11px] text-slate-200 max-sm:hidden">현장 상태</span>
          <strong>{alarm ? "테러 상황 발생" : "안전"}</strong>
          {alarm && <small className="truncate font-mono text-[10px] text-red-100">{formatTime(alarm.timestamp)} · {devices[alarm.source].name} · {alarm.message}</small>}
        </div>
        <div className="ml-auto flex items-center gap-1.5">
          <Clock />
          <SimulationMenu onSimulate={onSimulate} />
        </div>
      </header>
      <HealthStrip state={state} />
    </>
  );
}
