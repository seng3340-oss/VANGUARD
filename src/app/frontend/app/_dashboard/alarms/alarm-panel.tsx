import { devices, formatTime, type PsimState } from "../psim-state";
import { Badge, Panel, PanelHeading } from "../ui";

const responseSteps = [
  "인접 CCTV·AMR 실시간 영상 확인",
  "출입통제(ACS) 봉쇄 및 AMR 투입",
  "공항 특수부대(S.W.A.T) 상황 전파",
];

export function AlarmPanel({ alarm, onAcknowledge, onDispatch }: {
  alarm: PsimState["alarm"];
  onAcknowledge: () => void;
  onDispatch: () => void;
}) {
  const tone = alarm ? alarm.acknowledged ? "caution" : "danger" : "success";
  const status = alarm ? alarm.acknowledged ? "대응 중" : "긴급 대응" : "대기";
  const summary = alarm
    ? `[경보] ${formatTime(alarm.timestamp)} · ${devices[alarm.source].name} · ${alarm.message}`
    : "활성 경보가 없습니다. 전 구역 정상 감시 중입니다.";

  return (
    <Panel>
      <PanelHeading title="경보 대응 절차 (SOP)" icon="siren" iconColor="text-red-700" className="justify-between">
        <Badge tone={tone}>{status}</Badge>
      </PanelHeading>
      <div className="grid gap-1.5 p-2 text-[11px]">
        <p className={`rounded-xs border px-2 py-[7px] ${alarm ? "border-red-300 bg-red-50 font-semibold text-red-800" : "border-slate-200 bg-slate-50 text-slate-600"}`}>
          {summary}
        </p>
        {alarm && (
          <div key={alarm.id} className="grid gap-0.5">
            {responseSteps.map((step, index) => (
              <label key={step} className="flex cursor-pointer items-baseline gap-[5px] p-[3px] text-slate-700 hover:bg-slate-100">
                <input type="checkbox" className="accent-sky-600" />
                <span>{index + 1}. {step}</span>
              </label>
            ))}
            <div className="mt-[3px] flex gap-1.5 font-semibold text-white">
              <button type="button" disabled={alarm.acknowledged} onClick={onAcknowledge}
                className="flex-1 rounded-xs bg-red-700 px-2.5 py-1.25 hover:bg-red-800 disabled:bg-slate-200 disabled:text-slate-600">
                {alarm.acknowledged ? "인지 완료 (ACK)" : "경보 인지 (ACK)"}
              </button>
              <button type="button" className="rounded-xs bg-sky-700 px-2.5 py-1.25 hover:bg-sky-800" onClick={onDispatch}>
                AMR 투입
              </button>
            </div>
          </div>
        )}
      </div>
    </Panel>
  );
}
