"use client";

import { useEffect, useReducer, useRef, useState } from "react";
import { AlarmPanel } from "./alarms/alarm-panel";
import { RobotPanel } from "./amr/robot-panel";
import { CameraPanel } from "./cameras/camera-panel";
import { DashboardHeader, type DashboardLayout } from "./dashboard-header";
import { EventPanels } from "./events/event-panels";
import { MapPanel, type MapPanelHandle } from "./map/map-panel";
import { amrSearchUpdate, initialState, psimReducer, readBridgeEvent, type AuditEvent, type ChannelId } from "./psim-state";

const bridgeEvents = ["swat:video", "swat:amr", "swat:cctv"];

export default function Dashboard() {
  const [state, dispatch] = useReducer(psimReducer, initialState);
  const [layout, setLayout] = useState<DashboardLayout>("split");
  const [selectedEvent, setSelectedEvent] = useState(initialState.events[0]);
  const [selectedChannel, setSelectedChannel] = useState(initialState.events[0].source);
  const map = useRef<MapPanelHandle>(null);

  useEffect(() => {
    function handleTelemetry(event: Event) {
      const action = readBridgeEvent(event);
      if (action) dispatch(action);
    }
    bridgeEvents.forEach((name) => window.addEventListener(name, handleTelemetry));
    return () => bridgeEvents.forEach((name) => window.removeEventListener(name, handleTelemetry));
  }, []);

  function changeLayout(next: DashboardLayout) {
    map.current?.closePreview();
    setLayout(next);
  }

  function inspectEvent(event: AuditEvent) {
    map.current?.closePreview();
    setSelectedEvent(event);
    setSelectedChannel(event.source);
  }

  function selectDevice(id: ChannelId, scrollToMap = false) {
    setSelectedChannel(id);
    map.current?.showDevice(id, scrollToMap);
  }

  return (
    <div className="flex min-h-dvh flex-col lg:h-dvh lg:min-h-[620px]">
      <DashboardHeader state={state} layout={layout} onLayoutChange={changeLayout} onSimulate={dispatch} />

      <main className="grid min-h-0 flex-1 grid-cols-[minmax(0,1fr)] gap-1.5 p-1.5 lg:grid-cols-[minmax(0,2.45fr)_minmax(320px,1fr)]">
        <section aria-label="지도 및 현장 영상" className="flex min-h-0 min-w-0 flex-col gap-1.5">
          <MapPanel ref={map} state={state} visible={layout !== "video"} selectedChannel={selectedChannel}
            eventChannel={selectedEvent.source} onSelect={setSelectedChannel}
            onDoorToggle={(door) => dispatch({ type: "door", door, now: Date.now() })} />
          {layout !== "map" && (
            <CameraPanel expanded={layout === "video"} videos={state.videos}
              selectedChannel={selectedChannel} onSelect={selectDevice} />
          )}
        </section>

        <aside aria-label="이벤트 및 AMR 상태"
          className="flex min-h-0 min-w-0 flex-col gap-1.5 lg:overflow-y-auto lg:pr-0.5 lg:[scrollbar-gutter:stable] lg:[scrollbar-width:thin] lg:[scrollbar-color:#94a3b8_#e2e8f0] [&>section]:shrink-0 [&>section]:border-t-2 [&>section]:border-t-[#66869e]">
          <EventPanels events={state.events} videos={state.videos} selectedEvent={selectedEvent} onInspect={inspectEvent} />
          <AlarmPanel alarm={state.alarm} onAcknowledge={() => dispatch({ type: "ack", now: Date.now() })}
            onDispatch={() => dispatch({ type: "amr", detail: amrSearchUpdate, now: Date.now() })} />
          <RobotPanel status={state.robots} onSelect={(id) => selectDevice(id, true)} />
        </aside>
      </main>
    </div>
  );
}
