import { devices, formatTime, isCritical, type RobotId, type RobotState } from "../psim-state";
import { Badge, badgeColors } from "../ui";

export function RobotCard({ id, robot, onSelect }: {
  id: RobotId;
  robot: RobotState;
  onSelect?: () => void;
}) {
  const status = !robot.task ? "neutral" : isCritical(robot.task) ? "danger" : robot.task === "수색 중" ? "info" : robot.task === "충전 중" ? "neutral" : "success";
  const surface = status === "danger" ? "border-l-red-600 bg-red-50" : "border-l-[#7994a8] bg-slate-50";
  const battery = robot.battery === null ? null : Math.round(robot.battery);
  const batteryColor = battery === null ? "" : battery <= 20 ? "bg-red-600" : battery <= 40 ? "bg-amber-600" : "bg-emerald-600";
  const moving = robot.motion && (robot.motion.speed > 0.01 || Math.abs(robot.motion.angularSpeed) > 0.01);
  const condition = robot.connected ? robot.task || (robot.motion ? moving ? "이동 중" : "정지" : "임무 미수신")
    : robot.updatedAt === null ? "상태 미수신" : "수신 중단";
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
        <Badge tone={robot.connected ? status : "caution"}>{condition}</Badge>
      </div>
      <div className="mt-[5px] flex items-center justify-between gap-1 font-mono text-[10px] text-slate-600">
        <span>갱신 <time>{robot.updatedAt !== null && Number.isFinite(robot.updatedAt) ? formatTime(robot.updatedAt) : "—"}</time></span>
        <span>영상 {robot.videoConnected === null ? "미수신" : robot.videoConnected ? "연결" : "수신 중단"}</span>
        {robot.ready !== null && <span>준비 {robot.ready ? "완료" : "대기"}</span>}
        <span className="flex items-center gap-[5px]">배터리 <strong className="text-slate-700">{battery === null ? "—" : `${battery}%`}</strong>
          {battery !== null && <span className="h-[5px] w-[clamp(32px,5vw,70px)] overflow-hidden rounded-xs bg-slate-200" aria-hidden="true">
            <span className={`block h-full motion-safe:transition-[width] ${batteryColor}`} style={{ width: `${battery}%` }} />
          </span>}
        </span>
      </div>
      {(robot.motion || robot.pose) && (
        <div className="mt-1 flex flex-wrap justify-between gap-x-2 font-mono text-[10px] text-slate-600">
          {robot.motion && <span>속도 {robot.motion.speed.toFixed(2)} m/s</span>}
          {robot.pose && <span>{robot.pose.frame} · {robot.pose.x.toFixed(2)}, {robot.pose.y.toFixed(2)} m</span>}
        </div>
      )}
    </article>
  );
}
