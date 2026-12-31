"use client";

import { useCallback, useRef, useState } from "react";
import { AlarmPanel } from "./alarms/alarm-panel";
import { RobotPanel } from "./amr/robot-panel";
import { CameraPanel } from "./cameras/camera-panel";
import { DashboardHeader, type DashboardLayout } from "./dashboard-header";
import { EventPanels } from "./events/event-panels";
import { MapPanel, type MapPanelHandle } from "./map/map-panel";
import type { AuditEvent, ChannelId } from "./psim-state";
import { useLiveMonitor } from "./use-live-monitor";

export default function Dashboard() {
  const [acknowledged, setAcknowledged] = useState<string | null>(null);
  const { state, phase } = useLiveMonitor(acknowledged);
  const [layout, setLayout] = useState<DashboardLayout>("split");
  const [selectedEvent, setSelectedEvent] = useState<AuditEvent | null>(null);
  const [selectedChannel, setSelectedChannel] = useState<ChannelId>("cctv1");
  const map = useRef<MapPanelHandle>(null);

  function changeLayout(next: DashboardLayout) {
    map.current?.closePreview();
    setLayout(next);
  }

  function inspectEvent(event: AuditEvent) {
    map.current?.closePreview();
    setSelectedEvent(event);
    setSelectedChannel(event.source);
  }

  const selectDevice = useCallback((id: ChannelId, scrollToMap = false) => {
    setSelectedChannel(id);
    map.current?.showDevice(id, scrollToMap);
  }, []);

  return (
    <div className="flex min-h-dvh flex-col lg:h-dvh lg:min-h-[620px]">
      <DashboardHeader state={state} phase={phase} layout={layout} onLayoutChange={changeLayout} />
      <main className="grid min-h-0 flex-1 grid-cols-[minmax(0,1fr)] gap-1.5 p-1.5 lg:grid-cols-[minmax(0,2.45fr)_minmax(320px,1fr)]">
        <section aria-label="지도 및 현장 영상" className="flex min-h-0 min-w-0 flex-col gap-1.5">
          <MapPanel ref={map} state={state} visible={layout !== "video"} selectedChannel={selectedChannel}
            onSelect={setSelectedChannel} />
          {layout !== "map" && (
            <CameraPanel expanded={layout === "video"} videos={state.videos}
              selectedChannel={selectedChannel} onSelect={selectDevice} />
          )}
        </section>

        <aside aria-label="이벤트 및 AMR 상태"
          className="flex min-h-0 min-w-0 flex-col gap-1.5 lg:overflow-y-auto lg:pr-0.5 [&>section]:shrink-0 [&>section]:border-t-2 [&>section]:border-t-[#66869e]">
          <RobotPanel statuses={state.robots} onSelect={(id) => selectDevice(id, true)} />
          <AlarmPanel alarm={state.alarm} onAcknowledge={() => setAcknowledged(state.alarm?.id ?? null)} />
          <EventPanels events={state.events} videos={state.videos} selectedEvent={selectedEvent} onInspect={inspectEvent} />
        </aside>
      </main>
    </div>
  );
}
