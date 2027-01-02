import { useState } from "react";
import { apiBase } from "../use-live-monitor";
import { formatTime, type CctvDetection } from "../psim-state";
import { Badge, Icon, Panel, PanelHeading, type BadgeTone } from "../ui";

export function CctvDetectionPanel({ detection }: { detection: CctvDetection | null }) {
  const [pending, setPending] = useState(false);
  const [error, setError] = useState("");
  const [retryId, setRetryId] = useState<number | null>(null);
  const report = detection?.reported;
  const position = report?.position;
  const situationId = detection?.situationIds.length === 1 ? detection.situationIds[0] : undefined;
  // 확정 후에는 탐지 발행이 멈춘다. 서비스 응답이 유실된 경우에도 동일한 ID만 재요청한다.
  const retry = situationId !== undefined && retryId === situationId;
  const available = situationId !== undefined && Boolean(report || retry || !detection?.stale);

  async function submit() {
    if (pending || !available) return;
    setError("");
    setPending(true);
    const action = report ? "end" : "start";
    // 클릭 이후 다른 탐지가 들어와도 요청 본문의 ID는 클릭 시점의 값으로 고정한다.
    // 모든 관제 창의 표시 상태는 CCTV가 확인한 결과를 WebSocket으로 받아 갱신한다.
    try {
      const response = await fetch(`${apiBase}/api/monitor/cctv/${action}-situation`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ situation_id: situationId }),
        signal: AbortSignal.timeout(6000),
      });
      const result = await response.json();
      if (!response.ok) {
        const detail = result.detail;
        setError(typeof detail === "string" ? detail : detail?.message ?? "요청을 처리하지 못했습니다.");
      } else if (!result.success || result.situation_id !== situationId) {
        setError(result.message || "상황 ID와 CCTV 응답을 확인하세요.");
      } else {
        setRetryId(null);
        return;
      }
    } catch {
      setError("응답을 확인할 수 없습니다. 같은 상황 ID로 다시 시도하세요.");
    } finally {
      setPending(false);
    }
    if (action === "start") setRetryId(situationId);
  }

  // 발행이 끊긴 상태와 발행자가 빈 배열을 보낸 상태를 별도 문구로 표시한다.
  const status = report ? "상황 발생 · 좌표 확정" : !detection ? "탐지 미수신" : detection.stale ? "탐지 갱신 중단"
    : detection.trackCount === 0 ? "활성 탐지 없음" : "탐지 수신 중";
  const tone: BadgeTone = report ? "caution" : !detection ? "neutral" : detection.stale ? "caution"
    : detection.trackCount === 0 ? "neutral" : "info";

  return (
    <Panel aria-label="CCTV 탐지 상태">
      <PanelHeading title="CCTV 탐지" icon="radar" className="justify-between">
        <span role="status"><Badge tone={tone}>{status}</Badge></span>
      </PanelHeading>
      {detection && (
        <div className="grid gap-1.5 p-2 text-slate-700">
          {!report && detection.trackCount > 0 && (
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
          {position && (
            <div className="rounded-xs border border-amber-300 bg-amber-50 p-2 text-xs">
              <p className="font-bold text-amber-950">상황 ID {report.situation_id}</p>
              <p className="mt-1 font-mono font-semibold text-slate-900">
                {position.frame_id} · X {position.x.toFixed(3)} m · Y {position.y.toFixed(3)} m
              </p>
              <p className="mt-1 text-[11px]">
                최종 관측 {formatTime(position.stamp.sec * 1000 + position.stamp.nanosec / 1e6)} · 탐지 발행 중지
              </p>
            </div>
          )}
          {!report && Number.isFinite(detection.receivedAt) && (
            <p className="text-[11px] text-slate-600">
              마지막 수신 <time className="font-mono">{formatTime(detection.receivedAt)}</time>
            </p>
          )}
        </div>
      )}
      <div className="grid gap-1.5 border-t border-slate-200 bg-slate-50 p-2">
        <button type="button" disabled={pending || !available} onClick={submit}
          className={`flex items-center justify-center gap-1.5 rounded-xs border py-2 text-sm font-bold text-white focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-sky-700 disabled:cursor-not-allowed disabled:border-slate-300 disabled:bg-slate-200 disabled:text-slate-600 ${
            report ? "border-slate-800 bg-slate-700 hover:bg-slate-800" : "border-red-800 bg-red-700 hover:bg-red-800"
          }`}>
          <Icon name="siren" className="size-4" />
          {pending ? "CCTV 응답 대기 중…" : report ? "상황 종료" : "상황 발생"}
        </button>
        {error && <p role="alert" className="text-xs text-red-800">{error}</p>}
        {!available && !error && <p className="text-[11px] text-slate-600">
          {detection?.stale ? "탐지 재수신 대기 중" : "활성 탐지 1건이 수신되면 요청할 수 있습니다."}
        </p>}
      </div>
    </Panel>
  );
}
