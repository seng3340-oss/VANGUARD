import { cameras, channels, type ChannelId, type PsimState } from "../psim-state";
import { Panel, PanelHeading } from "../ui";
import { CameraTile } from "./camera-tile";

export function CameraPanel({ expanded, selectedChannel, videos, onSelect }: {
  expanded: boolean;
  selectedChannel: ChannelId;
  videos: PsimState["videos"];
  onSelect: (id: ChannelId) => void;
}) {
  return (
    <Panel className={expanded ? "flex-1" : "shrink-0"}>
      <PanelHeading title="현장 영상" icon="video" className="gap-2.5">
        <small className="font-mono text-[10px] text-slate-600">시점별 현장 사진 · 모의 채널</small>
      </PanelHeading>
      <div role="group" aria-label="카메라 채널"
        className={`grid grid-cols-2 gap-1.5 bg-[#c8d2df] p-1.5 max-sm:gap-1 max-sm:p-1.25 ${expanded ? "flex-1 auto-rows-[clamp(130px,28vw,260px)] lg:auto-rows-[minmax(148px,1fr)]" : ""}`}>
        {(expanded ? channels : cameras).map((id) => (
          <CameraTile key={id} id={id} video={videos[id]} variant={expanded ? "wall" : "strip"}
            selected={id === selectedChannel} onSelect={() => onSelect(id)} />
        ))}
      </div>
    </Panel>
  );
}
