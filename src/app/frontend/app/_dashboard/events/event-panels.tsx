import { useState } from "react";
import { CameraTile } from "../cameras/camera-tile";
import { devices, formatDateTime, formatTime, isRobot, type AuditEvent, type PsimState } from "../psim-state";
import { Badge, Panel, PanelHeading } from "../ui";

export function EventPanels({ events, selectedEvent, videos, onInspect }: {
  events: AuditEvent[];
  selectedEvent: AuditEvent | null;
  videos: PsimState["videos"];
  onInspect: (event: AuditEvent) => void;
}) {
  const [filterAlerts, setFilterAlerts] = useState(false);
  const visibleEvents = filterAlerts ? events.filter((event) => event.warning) : events;
  const cell = "px-2 py-[5px]";
  const filterButton = "rounded-xs px-1.5 py-0.5 text-slate-600 hover:bg-slate-200";
  const selectedDevice = selectedEvent ? devices[selectedEvent.source] : null;

  return (
    <>
      <Panel>
        <PanelHeading title="최근 이벤트" icon="events" iconColor="text-amber-700" className="justify-between">
          <div role="group" aria-label="이벤트 필터" className="flex items-center gap-1 text-[10px] whitespace-nowrap">
            <button type="button" aria-pressed={!filterAlerts} onClick={() => setFilterAlerts(false)}
              className={`${filterButton} aria-pressed:bg-sky-100 aria-pressed:font-bold aria-pressed:text-sky-900`}>전체</button>
            <button type="button" aria-pressed={filterAlerts} onClick={() => setFilterAlerts(true)}
              className={`${filterButton} aria-pressed:bg-red-100 aria-pressed:font-bold aria-pressed:text-red-800`}>경보만</button>
            <span className="min-w-[26px] text-right font-mono text-slate-600">{visibleEvents.length}건</span>
          </div>
        </PanelHeading>
        <table aria-label="최근 이벤트" className="w-full border-collapse text-[11px]">
          <thead className="border-b border-slate-300 bg-[#e6ecf4] text-left text-slate-700">
            <tr>
              <th scope="col" className={`${cell} w-px font-semibold whitespace-nowrap`}>시각</th>
              <th scope="col" className={`${cell} w-px font-semibold whitespace-nowrap`}>장비</th>
              <th scope="col" className={`${cell} font-semibold`}>내용</th>
            </tr>
          </thead>
          <tbody className="divide-y divide-slate-200">
            {visibleEvents.map((event) => {
              const selected = event.id === selectedEvent?.id;
              const highlight = selected
                ? "bg-[#e4f2fb]"
                : event.warning ? "bg-red-50 hover:bg-red-100" : "hover:bg-slate-100";
              return (
                <tr key={event.id} className={`cursor-pointer ${highlight}`} onClick={() => onInspect(event)}>
                  <td className={`${cell} border-l-[3px] whitespace-nowrap ${event.warning ? "border-red-600" : "border-sky-600"}`}>
                    <time className="font-mono text-slate-600">{formatTime(event.timestamp)}</time>
                  </td>
                  <td className={cell}>
                    <Badge tone={isRobot(event.source) ? "success" : "info"} className="font-mono">{devices[event.source].name}</Badge>
                  </td>
                  <td className={cell}>
                    <button type="button" aria-pressed={selected}
                      className={`block min-h-4.5 w-full text-left ${event.warning ? "font-semibold text-red-700" : ""}`}
                      aria-label={`${devices[event.source].name} · ${event.message} · 지도와 영상 보기`}>
                      {event.message}
                    </button>
                  </td>
                </tr>
              );
            })}
            {!visibleEvents.length && (
              <tr><td colSpan={3} className="p-2.5 text-slate-600">표시할 경보가 없습니다.</td></tr>
            )}
          </tbody>
        </table>
      </Panel>

      {selectedEvent && selectedDevice && <Panel aria-label="선택한 이벤트 상세">
        <PanelHeading title="선택한 이벤트" className="justify-between">
          <strong className="text-sky-700">현재 영상</strong>
        </PanelHeading>
        <CameraTile id={selectedEvent.source} video={videos[selectedEvent.source]} variant="detail" />
        <dl className="grid grid-cols-[auto_minmax(0,1fr)] gap-x-3 gap-y-1 px-[11px] py-2 [&>dd]:wrap-anywhere [&>dd]:font-semibold [&>dt]:text-slate-600">
          <dt>장비</dt><dd>{selectedDevice.name}</dd>
          <dt>발생 원인</dt><dd>{selectedEvent.message}</dd>
          <dt>발생 시각 (KST)</dt><dd className="font-mono">{formatDateTime(selectedEvent.timestamp)}</dd>
        </dl>
      </Panel>}
    </>
  );
}
