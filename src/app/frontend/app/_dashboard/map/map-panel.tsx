import { useCallback, useEffect, useImperativeHandle, useRef, useState, type Ref } from "react";
import type { ChannelId, Door, PsimState } from "../psim-state";
import { Badge, Icon, Panel } from "../ui";
import { DevicePreview, type Preview } from "./device-preview";
import { DeviceTree } from "./device-tree";
import SiteMap from "./site-map";

export type MapPanelHandle = {
  showDevice: (id: ChannelId, scrollToMap?: boolean) => void;
  closePreview: () => void;
};

type MapPanelProps = {
  ref: Ref<MapPanelHandle>;
  state: PsimState;
  visible: boolean;
  selectedChannel: ChannelId;
  eventChannel: ChannelId;
  onSelect: (id: ChannelId) => void;
  onDoorToggle: (door: Door) => void;
};

const mapButton = "inline-flex items-center gap-1 rounded-xs border border-slate-400 bg-white px-[7px] py-0.5 text-[11px] whitespace-nowrap text-slate-700 hover:bg-slate-200 aria-pressed:border-sky-600 aria-pressed:bg-sky-50 aria-pressed:text-sky-900";
const legend = [
  ["bg-sky-600 rounded-xs", "CCTV 정상"],
  ["bg-red-600 rounded-xs", "경보/파괴"],
  ["bg-green-600 rounded-full", "AMR 02"],
  ["bg-sky-600 rounded-full", "AMR 08"],
] as const;

export function MapPanel({ ref, state, visible, selectedChannel, eventChannel, onSelect, onDoorToggle }: MapPanelProps) {
  const [treeOpen, setTreeOpen] = useState(false);
  const [preview, setPreview] = useState<Preview | null>(null);
  const [fov, setFov] = useState(true);
  const [grid, setGrid] = useState(true);
  const [survey, setSurvey] = useState(true);
  const [zoom, setZoom] = useState(1);
  const viewport = useRef<HTMLDivElement>(null);
  const closeTimer = useRef<number | undefined>(undefined);

  const cancelClose = useCallback(() => window.clearTimeout(closeTimer.current), []);
  const closePreview = useCallback(() => {
    cancelClose();
    setPreview(null);
  }, [cancelClose]);
  const openPreview = useCallback((channel: ChannelId, marker: SVGGElement) => {
    cancelClose();
    onSelect(channel);
    setPreview({ channel, marker });
  }, [cancelClose, onSelect]);

  function deferClose() {
    cancelClose();
    closeTimer.current = window.setTimeout(closePreview, 240);
  }

  const showDevice = useCallback((id: ChannelId, scrollToMap = false) => {
    if (!visible) return;

    const marker = viewport.current?.querySelector<SVGGElement>(`[data-device="${id}"]`);
    if (marker) {
      if (scrollToMap) marker.scrollIntoView({ block: "nearest" });
      openPreview(id, marker);
    }
  }, [openPreview, visible]);

  useImperativeHandle(ref, () => ({ showDevice, closePreview }), [showDevice, closePreview]);

  useEffect(() => {
    function handleOutside(event: PointerEvent) {
      if (event.target instanceof Element && !event.target.closest("[data-device], #device-preview")) closePreview();
    }

    function handleEscape(event: KeyboardEvent) {
      if (event.key === "Escape") {
        closePreview();
        setTreeOpen(false);
      }
    }

    document.addEventListener("pointerdown", handleOutside);
    document.addEventListener("keydown", handleEscape);
    return () => {
      document.removeEventListener("pointerdown", handleOutside);
      document.removeEventListener("keydown", handleEscape);
      cancelClose();
    };
  }, [cancelClose, closePreview]);

  function updateZoom(change: number) {
    setZoom((previous) => Math.max(.8, Math.min(1.8, Math.round((previous + change) * 10) / 10)));
  }

  return (
    <Panel hidden={!visible} aria-label="현장 실측 도면"
      className="h-[clamp(365px,62vw,530px)] shrink-0 border-t-2 border-t-[#38779b] lg:h-auto lg:min-h-0 lg:flex-1">
      <div className="flex min-h-8 shrink-0 flex-wrap items-center justify-between gap-[7px] border-b border-slate-300 bg-panel-head px-2.5 py-1 max-sm:px-[7px]">
        <div className="flex items-center gap-2">
          <button type="button" aria-expanded={treeOpen} aria-controls={treeOpen ? "device-tree" : undefined}
            className={`${mapButton} font-semibold aria-expanded:border-sky-600 aria-expanded:bg-sky-50`}
            onClick={() => setTreeOpen(!treeOpen)}>
            <Icon name="tree" className="text-sky-700" />장비 트리
          </button>
          <h2 className="flex items-center gap-1.5 text-[13px] font-bold whitespace-nowrap">
            <Icon name="map" className="text-sky-700" />현장 실측 도면
          </h2>
          <Badge tone="info" className="font-mono">5cm/cell</Badge>
        </div>
        <div role="group" aria-label="지도 도구" className="flex items-center gap-1">
          <button type="button" className={mapButton} aria-pressed={fov} onClick={() => setFov(!fov)}>CCTV 시야각</button>
          <button type="button" className={mapButton} aria-pressed={survey} onClick={() => setSurvey(!survey)}>실측 윤곽</button>
          <button type="button" className={mapButton} aria-pressed={grid} onClick={() => setGrid(!grid)}>격자</button>
          <div className="ml-[3px] flex divide-x divide-slate-300 rounded-xs border border-slate-400 bg-white font-mono text-[11px] [&>button]:px-[7px] [&>button]:py-0.5 [&>button:hover]:bg-slate-200">
            <button type="button" aria-label="지도 확대" onClick={() => updateZoom(.2)}>+</button>
            <button type="button" aria-label="지도 축소" onClick={() => updateZoom(-.2)}>−</button>
            <button type="button" aria-label="지도 확대 초기화" onClick={() => setZoom(1)}>1:1</button>
          </div>
        </div>
      </div>

      <div ref={viewport} className={`relative min-h-0 flex-1 overflow-hidden bg-blueprint ${grid ? "blueprint-grid" : ""}`}>
        <SiteMap state={state} selectedChannel={selectedChannel} eventChannel={eventChannel}
          previewChannel={preview?.channel} zoom={zoom} fov={fov} grid={grid} survey={survey}
          onOpen={openPreview} onLeave={deferClose} />
        {treeOpen && <DeviceTree state={state} onSelect={showDevice} onDoorToggle={onDoorToggle} onClose={() => setTreeOpen(false)} />}
      </div>

      <div className="flex flex-wrap justify-between gap-x-3 gap-y-1 border-t border-slate-300 bg-[#eef2f7] px-2.5 py-1 text-[10px] text-slate-600 max-sm:px-[7px]">
        <div className="flex flex-wrap gap-x-[11px] gap-y-[3px]">
          {legend.map(([color, label]) => (
            <span key={label} className="flex items-center gap-1"><i className={`size-[9px] ${color}`} />{label}</span>
          ))}
        </div>
        <span>하늘색 점선형 윤곽 · 라이다 실측 / 장비 위치·시야각은 예시</span>
      </div>

      {visible && preview && <DevicePreview preview={preview} state={state} onClose={closePreview}
        onEnter={cancelClose} onLeave={deferClose} />}
    </Panel>
  );
}
