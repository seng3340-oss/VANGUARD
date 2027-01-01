import type { ChannelId, PsimState } from "../psim-state";
import { Panel, PanelHeading } from "../ui";
import { CameraTile } from "./camera-tile";

export function CameraPanel({ expanded, selectedChannel, state, onSelect }: {
  expanded: boolean;
  selectedChannel: ChannelId;
  state: PsimState;
  onSelect: (id: ChannelId) => void;
}) {
  const ids = expanded ? state.channels : state.cameras;
  if (!ids.length) return null;
  const columns = ids.length === 1 ? "grid-cols-1"
    : ids.length >= (expanded ? 5 : 3) ? "grid-cols-2 lg:grid-cols-3" : "grid-cols-2";
  return (
    <Panel className={expanded ? "min-h-0 flex-1" : "max-h-[42vh] shrink-0"}>
      <PanelHeading title="현장 영상" icon="video" className="gap-2.5">
        <small className="font-mono text-[10px] text-slate-600">ROS 2 실시간</small>
      </PanelHeading>
      <div role="group" aria-label="카메라 채널"
        className={`grid min-h-0 overflow-y-auto gap-1.5 bg-[#c8d2df] p-1.5 max-sm:gap-1 max-sm:p-1.25 ${columns} ${expanded ? "flex-1 auto-rows-[clamp(130px,28vw,260px)] lg:auto-rows-[minmax(148px,1fr)]" : ""}`}>
        {ids.map((id) => (
          <CameraTile key={id} id={id} state={state} variant={expanded ? "wall" : "strip"}
            selected={id === selectedChannel} onSelect={() => onSelect(id)} />
        ))}
      </div>
    </Panel>
  );
}
