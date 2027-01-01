import { formatTime, type CctvDetection } from "../psim-state";
import { Badge, Panel, PanelHeading, type BadgeTone } from "../ui";

export function CctvDetectionPanel({ detection }: { detection: CctvDetection | null }) {
  // 발행이 끊긴 상태와 발행자가 빈 배열을 보낸 상태를 별도 문구로 표시한다.
  const status = !detection ? "탐지 미수신" : detection.stale ? "탐지 갱신 중단"
    : detection.trackCount === 0 ? "활성 탐지 없음" : "탐지 수신 중";
  const tone: BadgeTone = !detection ? "neutral" : detection.stale ? "caution"
    : detection.trackCount === 0 ? "neutral" : "info";

  return (
    <Panel aria-label="CCTV 탐지 상태">
      <PanelHeading title="CCTV 탐지" icon="radar" className="justify-between">
        <span role="status"><Badge tone={tone}>{status}</Badge></span>
      </PanelHeading>
      {detection && (
        <div className="grid gap-1.5 p-2 text-slate-700">
          {detection.trackCount > 0 && (
            <>
              <dl className="grid grid-cols-3 gap-1.5 text-center">
                {[
                  ["추적 중", detection.tracking],
                  ["일시 가림", detection.occluded],
                  ["추적 상실", detection.lost],
                ].map(([label, count]) => (
                  <div key={label} className="rounded-xs border border-slate-200 bg-slate-50 px-2 py-1">
                    <dt className="text-[10px] text-slate-600">{label}</dt>
                    <dd className="font-mono font-bold text-slate-900">{count}건</dd>
                  </div>
                ))}
              </dl>
              <p className="break-words text-[11px]">상황 ID {detection.situationIds.join(", ")}</p>
            </>
          )}
          {Number.isFinite(detection.receivedAt) && (
            <p className="text-[11px] text-slate-600">
              마지막 수신 <time className="font-mono">{formatTime(detection.receivedAt)}</time>
            </p>
          )}
        </div>
      )}
    </Panel>
  );
}
