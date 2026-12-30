import { cameras, devices, doors, hasDeviceIssue, isRobot, robots, type ChannelId, type Door, type PsimState } from "../psim-state";
import { Badge, CloseButton, StatusDot } from "../ui";

const deviceGroups = [[cameras, "고정 CCTV"], [robots, "정찰 AMR"]] as const;

export function DeviceTree({ state, onSelect, onDoorToggle, onClose }: {
  state: PsimState;
  onSelect: (id: ChannelId) => void;
  onDoorToggle: (door: Door) => void;
  onClose: () => void;
}) {
  const row = "flex min-h-6 items-center justify-between gap-1 rounded-xs px-[7px] py-[3px] text-left hover:bg-sky-100";
  const heading = "px-1 text-[10px] font-bold text-slate-600";

  return (
    <aside id="device-tree" aria-label="장비 및 출입통제"
      className="absolute inset-y-2.5 left-2.5 z-10 flex w-56 max-w-[calc(100%-20px)] flex-col rounded-xs border border-slate-400 bg-white/98 shadow-lg">
      <div className="flex items-center justify-between gap-1.5 border-b border-slate-300 bg-panel-head px-2 py-1">
        <strong>장비 · 출입통제 (ACS)</strong>
        <CloseButton label="장비 트리 닫기" onClick={onClose} />
      </div>
      <div className="grid gap-2 overflow-y-auto p-2 text-[11px]">
        {deviceGroups.map(([ids, title]) => (
          <div className="grid gap-[3px]" key={title}>
            <h3 className={heading}>{title} ({ids.length})</h3>
            {ids.map((id) => {
              const device = devices[id];
              const status = isRobot(id)
                ? state.robots[id].connected ? state.robots[id].task : "오프라인"
                : device.zone;
              return (
                <button type="button" key={id} className={row} onClick={() => onSelect(id)}>
                  <span className="inline-flex items-center gap-[5px]">
                    <StatusDot tone={hasDeviceIssue(state, id) ? "danger" : "online"} />{device.name}
                  </span>
                  <small className="text-[10px] text-slate-600">{status}</small>
                </button>
              );
            })}
          </div>
        ))}
        <div className="grid gap-[3px]">
          <h3 className={heading}>출입통제 ACS ({doors.length})</h3>
          {doors.map((door) => {
            const status = state.doors[door];
            const tone = status === "봉쇄" ? "danger" : status === "개방" ? "info" : "success";
            return (
              <button type="button" key={door} className={`${row} border border-slate-200 bg-slate-50`}
                onClick={() => onDoorToggle(door)}>
                {door}<Badge tone={tone}>{status}</Badge>
              </button>
            );
          })}
        </div>
      </div>
    </aside>
  );
}
