import { deviceInfo, formatTime, type ChannelId, type PsimState } from "../psim-state";
import { StatusDot } from "../ui";

const pictureSizes = {
  strip: "aspect-video min-h-[95px] max-h-[clamp(114px,20vh,215px)]",
  wall: "min-h-[95px]",
  preview: "aspect-video",
};

export function CameraTile({ id, state, variant, selected, onSelect }: {
  id: ChannelId;
  state: PsimState;
  variant: keyof typeof pictureSizes;
  selected?: boolean;
  onSelect?: () => void;
}) {
  const video = state.videos[id];
  const { name, zone } = deviceInfo(id);
  const channel = `CH${String(state.channels.indexOf(id) + 1).padStart(2, "0")}`;
  const time = video.receivedAt === null ? "—" : formatTime(video.receivedAt);
  const overlay = "absolute rounded-xs bg-[#070d17de] px-1 py-0.5 font-mono text-[9px] whitespace-nowrap text-blue-100";

  const content = (
    <>
      <span className={`relative block w-full flex-1 overflow-hidden ${pictureSizes[variant]}`}>
        {video.url && (
          // eslint-disable-next-line @next/next/no-img-element -- ROS 원본 프레임은 브라우저 Blob URL로 표시한다.
          <img src={video.url} alt={`${name} 실시간 영상`} className="absolute inset-0 size-full object-contain" />
        )}
        <span className={`${overlay} top-1 left-1 flex items-center gap-1`}>
          <b className="rounded-xs bg-[#203347] px-1">{channel}</b>
          <StatusDot tone={video.connected ? "online" : "idle"} className="size-[5px]" />
          <strong className="text-sky-200 max-sm:text-[8px]">{name} · {zone}</strong>
        </span>
        <time className={`${overlay} top-1 right-1 ${onSelect ? "max-[410px]:top-auto max-[410px]:bottom-1" : ""}`}>{time}</time>
        {!video.url && (
          <span className="signal-noise absolute inset-0 grid place-items-center">
            <strong className="rounded-xs border border-slate-400 bg-slate-800 px-2 py-0.5 font-mono text-[10px] text-white">
              {video.receivedAt === null ? "영상 대기 중" : video.connected ? "프레임 수신 중" : "영상 수신 중단"}
            </strong>
          </span>
        )}
      </span>
      <span className="flex w-full flex-wrap justify-between gap-x-1 border-t border-slate-200 bg-slate-50 px-1.5 py-1 font-mono text-[10px] text-slate-600">
        <strong className={`inline-flex items-center gap-1 ${video.connected ? "text-emerald-700" : "text-red-700"}`}>
          <span className="size-1.5 rounded-full bg-current" aria-hidden="true" />
          {video.connected ? "수신 중" : video.receivedAt === null ? "미수신" : "수신 중단"}
        </strong>
        <span>마지막 수신 <time>{time}</time></span>
      </span>
    </>
  );
  const base = "flex min-w-0 flex-col overflow-hidden bg-video text-left";
  if (!onSelect) return <div className={base}>{content}</div>;

  const border = !video.connected
    ? "border-red-600"
    : selected
      ? "border-sky-600 ring-1 ring-sky-600"
      : "border-slate-400 hover:border-sky-600";

  return (
    <button type="button" className={`${base} border-2 ${border}`}
      aria-label={`${name} 채널 보기`} aria-pressed={selected ?? false} onClick={onSelect}>
      {content}
    </button>
  );
}
