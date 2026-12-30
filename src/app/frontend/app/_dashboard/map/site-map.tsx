import type { KeyboardEvent } from "react";
import {
  cameras,
  channels,
  devices,
  hasDeviceIssue,
  isRobot,
  type ChannelId,
  type PsimState,
} from "../psim-state";

const walls = "M7.5 17.5H558.5V332H495V376.5H7.5Z M98 112H149.5V376.5 M7.5 198.5H65 M378 17.5V247 M378 362V376.5 M257 318V376.5 M501.5 92.5H558.5";
const footprint = "M7.5 17.5H558.5V332H495V376.5H7.5Z";
const fixtures = "M253 152H290.5V211.5H253Z M378 150.5H412V189H378Z M109 292H149.5V332.5H109Z";
const cameraViews = {
  cctv1: "M62 34L180 78A125 125 0 0 1 92 155Z",
  cctv2: "M467 54L352 108A125 125 0 0 0 432 176Z",
};

type MapProps = {
  state: PsimState;
  selectedChannel: ChannelId;
  eventChannel?: ChannelId;
  previewChannel?: ChannelId;
  zoom: number;
  grid: boolean;
  survey: boolean;
  fov: boolean;
  onOpen: (id: ChannelId, marker: SVGGElement) => void;
  onLeave: () => void;
};

export default function SiteMap({
  state, selectedChannel, eventChannel, previewChannel,
  zoom, grid, survey, fov, onOpen, onLeave,
}: MapProps) {
  function handleMarkerKey(event: KeyboardEvent<SVGGElement>, id: ChannelId) {
    if (event.key === "Enter" || event.key === " ") {
      event.preventDefault();
      onOpen(id, event.currentTarget);
    }
  }

  return (
    <svg className="absolute inset-0 size-full motion-safe:transition-transform motion-safe:duration-150" viewBox="-25 -24 620 460" role="group"
      aria-label="현장 평면도, 방 1과 방 2 및 복도" style={{ transform: `scale(${zoom})` }}>
      <defs>
        <pattern id="survey-minor" patternUnits="userSpaceOnUse" width="10" height="10">
          <path d="M0 10V0H10" fill="none" stroke="#66a5b8" strokeOpacity=".22" strokeWidth=".65" />
        </pattern>
        <pattern id="survey-major" patternUnits="userSpaceOnUse" width="50" height="50">
          <rect width="50" height="50" fill="url(#survey-minor)" />
          <path d="M0 50V0H50" fill="none" stroke="#8ac1d0" strokeOpacity=".38" />
          <path d="M0 3V0H3" fill="none" stroke="#9bd7e4" />
        </pattern>
        <pattern id="survey-hatch" patternUnits="userSpaceOnUse" width="5" height="5">
          <rect width="5" height="5" fill="#3e5769" />
          <path d="M-1 1L1 -1M0 5L5 0M4 6L6 4" stroke="#9cb6c0" strokeWidth=".8" />
        </pattern>
        <clipPath id="floor-boundary"><path d={footprint} /></clipPath>
      </defs>
      <g pointerEvents="none" aria-hidden="true">
        <rect x="-28" y="-26" width="628" height="464" fill="#132636" />
        <path d={footprint} fill="#203c4d" />
        <g clipPath="url(#floor-boundary)">
          <rect width="150" height="390" fill="#274351" />
          <rect x="378" width="190" height="390" fill="#254052" />
          {grid && <rect width="570" height="390" fill="url(#survey-major)" />}
        </g>
        {survey && <image className="[image-rendering:pixelated]" href="/survey-contour.png" width="570" height="390" opacity=".72" />}
        <path d={walls} transform="translate(0 2.4)" fill="none" stroke="#061822" strokeWidth="5.5" />
        <path d={walls} fill="none" stroke="#bad1d9" strokeWidth="4.3" />
        <path d={walls} fill="none" stroke="#52758a" strokeWidth="1.3" />
        <path d={fixtures} transform="translate(1.4 2.4)" fill="#0a202c" />
        <path d={fixtures} fill="url(#survey-hatch)" stroke="#c0d7dd" strokeWidth="1.5" />
        <g fill="#d5e7ee" fontSize="11" textAnchor="middle" fontWeight="600">
          <text x="78" y="245">방 2</text>
          <text x="276" y="85">방 1</text>
          <text x="469" y="231">복도</text>
        </g>
        <g fill="#b6cdd9" className="font-mono" fontSize="8" textAnchor="middle">
          {[0, 1, 2, 3, 4, 5].map((meter) => (
            <g key={meter} transform={`translate(${meter * 100} 0)`}>
              <path d="M0 6v-4" stroke="#759bae" />
              <text y="-3">{meter} m</text>
            </g>
          ))}
          {[1, 2, 3].map((meter) => (
            <text key={meter} x="-3" y={meter * 100} textAnchor="end">{meter} m</text>
          ))}
        </g>
        <g fill="#c1d7df" fontSize="9">
          <text x="8" y="404">SWAT_map · 114 × 78 cells · 0.05 m/cell</text>
          <text x="8" y="419">실측 윤곽 + 직각 정렬 평면도</text>
        </g>
        <path d="M445 406v-5h50v5h50v-5" fill="none" stroke="#dceaf0" strokeWidth="1.5" />
        <g fill="#dceaf0" className="font-mono" fontSize="8">
          <text x="443" y="418">0</text><text x="533" y="418">1 m</text>
        </g>
      </g>
      {fov && <g aria-hidden="true" pointerEvents="none">
        {cameras.map((id) => (
          <path key={id} d={cameraViews[id]}
            fill={hasDeviceIssue(state, id) ? "#dc2626" : "#0284c7"} fillOpacity=".19"
            stroke={hasDeviceIssue(state, id) ? "#f87171" : "#79cef1"} strokeOpacity=".75"
            strokeDasharray={state.videos[id].connected ? undefined : "4 4"} />
        ))}
      </g>}
      <g strokeDasharray="5 4" fill="none" opacity=".9" strokeWidth="2.2" aria-hidden="true" pointerEvents="none">
        <path d="M184 166L222 105L330 92" stroke="#16a34a" />
        <path d="M462 184V282H385" stroke="#0284c7" />
      </g>
      {channels.map((id) => {
        const { name, x, y, color } = devices[id];
        const robot = isRobot(id);
        const issue = hasDeviceIssue(state, id);
        const body = {
          className: "group-data-[event=true]/marker:stroke-blue-200 group-data-[event=true]/marker:stroke-[2.8] group-data-[selected=true]/marker:drop-shadow-[0_1px_4px_#38bdf8] group-aria-expanded/marker:stroke-sky-200 group-focus-visible/marker:stroke-sky-200 group-hover/marker:stroke-sky-200",
          fill: issue ? "#dc2626" : color,
          stroke: "white",
          strokeWidth: 1.6,
        };
        return (
          <g key={id} className="group/marker cursor-pointer outline-none" data-device={id}
            data-selected={selectedChannel === id} data-event={eventChannel === id}
            transform={`translate(${x} ${y})`} tabIndex={0} role="button"
            aria-label={`${name} 영상 미리보기`} aria-expanded={previewChannel === id}
            aria-controls={previewChannel === id ? "device-preview" : undefined}
            onPointerEnter={(event) => onOpen(id, event.currentTarget)}
            onPointerLeave={onLeave} onBlur={onLeave}
            onFocus={(event) => onOpen(id, event.currentTarget)}
            onClick={(event) => onOpen(id, event.currentTarget)}
            onKeyDown={(event) => handleMarkerKey(event, id)}>
            {robot && <g transform={`rotate(${state.robots[id].heading})`}
              pointerEvents="none" aria-hidden="true">
              <path d="M0 0L72.75 -42A84 84 0 0 1 72.75 42Z" fill={color} fillOpacity=".48" stroke={color} />
              <path d="M17 0H32M27 -4L32 0L27 4" fill="none" stroke={color} strokeWidth="2" />
            </g>}
            {issue && <circle className="motion-safe:animate-alarm-ring" r="19" fill="none" stroke="#ef4444" strokeWidth="2.2" pointerEvents="none" />}
            {robot ? <circle r="15" {...body} /> : <rect x="-32" y="-11" width="64" height="22" rx="3" {...body} />}
            <text y="4" textAnchor="middle" fill="white" fontSize={robot ? "11" : "10"}
              className="font-mono" fontWeight="700" pointerEvents="none">{robot ? name.slice(-2) : name}</text>
          </g>
        );
      })}
    </svg>
  );
}
