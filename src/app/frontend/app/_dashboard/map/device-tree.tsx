import { deviceInfo, hasDeviceIssue, isRobot, robots, type ChannelId, type PsimState } from "../psim-state";
import { CloseButton, StatusDot } from "../ui";

export function DeviceTree({ state, onSelect, onClose }: {
  state: PsimState;
  onSelect: (id: ChannelId) => void;
  onClose: () => void;
}) {
  const deviceGroups = [[state.cameras, "고정 CCTV"], [robots, "AMR"]] as const;
  return (
    <aside id="device-tree" aria-label="장비 목록"
      className="absolute inset-y-2.5 left-2.5 z-10 flex w-56 max-w-[calc(100%-20px)] flex-col rounded-xs border border-slate-400 bg-white/98 shadow-lg">
      <div className="flex items-center justify-between gap-1.5 border-b border-slate-300 bg-panel-head px-2 py-1">
        <strong>장비 목록</strong>
        <CloseButton label="장비 트리 닫기" onClick={onClose} />
      </div>
      <div className="grid gap-2 overflow-y-auto p-2 text-[11px]">
        {deviceGroups.map(([ids, title]) => (
          <div className="grid gap-[3px]" key={title}>
            <h3 className="px-1 text-[10px] font-bold text-slate-600">{title}</h3>
            {ids.map((id) => {
              const connected = isRobot(id) ? state.robots[id].connected : state.videos[id].connected;
              const label = !connected ? "미연결" : isRobot(id) ? state.robots[id].task || "수신 중" : "수신 중";
              return (
                <button type="button" key={id}
                  className="flex min-h-6 items-center justify-between gap-1 rounded-xs px-2 py-1 text-left hover:bg-sky-100"
                  onClick={() => onSelect(id)}>
                  <span className="inline-flex items-center gap-[5px]">
                    <StatusDot tone={hasDeviceIssue(state, id) ? "danger" : "online"} />{deviceInfo(id).name}
                  </span>
                  <small className="text-slate-600">{label}</small>
                </button>
              );
            })}
          </div>
        ))}
      </div>
    </aside>
  );
}
