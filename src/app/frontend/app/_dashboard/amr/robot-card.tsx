import { devices, formatTime, isCritical, type RobotId } from "../psim-state";
import { Badge, badgeColors } from "../ui";

export function RobotCard({ id, robot, showVideoStatus = false, onSelect }: {
  id: RobotId;
  robot: { connected: boolean | null; task: string | null; battery: number | null; updatedAt: number | null };
  showVideoStatus?: boolean;
  onSelect?: () => void;
}) {
  const status = !robot.task ? "neutral" : isCritical(robot.task) ? "danger" : robot.task === "수색 중" ? "info" : robot.task === "충전 중" ? "neutral" : "success";
  const surface = status === "danger" ? "border-l-red-600 bg-red-50" : "border-l-[#7994a8] bg-slate-50";
  const battery = robot.battery === null ? null : Math.round(robot.battery);
  const batteryColor = battery === null ? "" : battery <= 20 ? "bg-red-600" : battery <= 40 ? "bg-amber-600" : "bg-emerald-600";
  const stopped = !showVideoStatus && robot.connected === false;
  const name = devices[id].name;

  return (
    <article className={`rounded-xs border border-slate-200 border-l-[3px] px-2 py-[7px] ${surface}`}>
      <div className="flex items-center justify-between gap-1">
        <div className="flex items-center gap-[7px]">
          <span className={`grid size-7 place-items-center rounded-xs border font-mono font-bold ${badgeColors[id === "robot2" ? "success" : "info"]}`}>
            {name.slice(-2)}
          </span>
          <div>
            {onSelect
              ? <button type="button" className="leading-tight font-bold hover:text-sky-700 hover:underline" onClick={onSelect}>{name}</button>
              : <strong>{name}</strong>}
            <small className="block font-mono text-[10px] text-slate-600">/{id}</small>
          </div>
        </div>
        <Badge tone={stopped ? "caution" : status}>{stopped ? "수신 중단" : robot.task || "작업 미수신"}</Badge>
      </div>
      <div className="mt-[5px] flex items-center justify-between gap-1 font-mono text-[10px] text-slate-600">
        <span>갱신 <time>{robot.updatedAt !== null && Number.isFinite(robot.updatedAt) ? formatTime(robot.updatedAt) : "—"}</time></span>
        {showVideoStatus && <span>영상 {robot.connected === null ? "미수신" : robot.connected ? "연결" : "수신 중단"}</span>}
        <span className="flex items-center gap-[5px]">배터리 <strong className="text-slate-700">{battery === null ? "—" : `${battery}%`}</strong>
          {battery !== null && <span className="h-[5px] w-[clamp(32px,5vw,70px)] overflow-hidden rounded-xs bg-slate-200" aria-hidden="true">
            <span className={`block h-full motion-safe:transition-[width] ${batteryColor}`} style={{ width: `${battery}%` }} />
          </span>}
        </span>
      </div>
    </article>
  );
}
