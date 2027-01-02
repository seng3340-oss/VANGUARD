import { devices, robots, type ChannelId, type PsimState } from "../psim-state";

const walls = "M7.5 17.5H558.5V332H495V376.5H7.5Z M98 112H149.5V376.5 M7.5 198.5H65 M378 17.5V247 M378 362V376.5 M257 318V376.5 M501.5 92.5H558.5";
const footprint = "M7.5 17.5H558.5V332H495V376.5H7.5Z";
const fixtures = "M253 152H290.5V211.5H253Z M378 150.5H412V189H378Z M109 292H149.5V332.5H109Z";
// 첨부 도면에서 읽은 SVG 좌표다. ROS 지도 좌표와는 별도로 관리한다.
const cameraMounts = [
  { label: "CCTV 1", x: 558.5, y: 182, labelX: -27, rotation: -90 },
  { label: "CCTV 2", x: 315, y: 376.5, labelX: 0, rotation: 0 },
] as const;

function ExampleFloorPlan({ zoom, grid }: { zoom: number; grid: boolean }) {
  return (
    <svg className="absolute inset-0 size-full motion-safe:transition-transform motion-safe:duration-150" viewBox="-25 -24 620 460" role="group"
      aria-label="예시 평면도, 방 1과 방 2 및 복도" style={{ transform: `scale(${zoom})` }}>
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
        <image className="[image-rendering:pixelated]" href="/survey-contour.png" width="570" height="390" opacity=".72" />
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
          <text x="8" y="419">예시 평면도 · 실시간 지도 수신 대기</text>
        </g>
        <path d="M445 406v-5h50v5h50v-5" fill="none" stroke="#dceaf0" strokeWidth="1.5" />
        <g fill="#dceaf0" className="font-mono" fontSize="8">
          <text x="443" y="418">0</text><text x="533" y="418">1 m</text>
        </g>
      </g>
      {cameraMounts.map(({ label, x, y, labelX, rotation }) => (
        <g key={label} transform={`translate(${x} ${y})`} role="img" aria-label={`${label} 고정 위치`}>
          <polygon points="0,0 -5,-9 5,-9" transform={`rotate(${rotation})`} strokeLinejoin="round" fill="#38bdf8" stroke="white" strokeWidth="1.5" />
          <rect x={labelX - 19} y="-25" width="38" height="13" rx="2" fill="#102a3c" stroke="#7dd3fc" />
          <text x={labelX} y="-16" textAnchor="middle" fill="white" fontSize="8" fontWeight="700">{label}</text>
        </g>
      ))}
    </svg>
  );
}

export default function SiteMap({ state, selectedChannel, zoom, grid, onOpen, onLeave }: {
  state: PsimState;
  selectedChannel: ChannelId;
  zoom: number;
  grid: boolean;
  onOpen: (id: ChannelId, marker: SVGGElement) => void;
  onLeave: () => void;
}) {
  const map = state.map;
  if (!map) {
    return <ExampleFloorPlan zoom={zoom} grid={grid} />;
  }

  const { width, height, image, originX, originY, originYaw, resolution, frame } = map;
  const markerRadius = Math.min(width, height) * 0.045;
  const padding = markerRadius * 2;
  const cos = Math.cos(originYaw);
  const sin = Math.sin(originYaw);
  const gridStep = 1 / resolution;

  return (
    <svg className="absolute inset-0 size-full" viewBox={`${-padding} ${-padding} ${width + padding * 2} ${height + padding * 2}`}
      role="group" aria-label="ROS 2 지도와 실제 AMR 위치" style={{ transform: `scale(${zoom})` }}>
      <defs>
        <pattern id="live-map-grid" width={gridStep} height={gridStep} patternUnits="userSpaceOnUse">
          <path d={`M${gridStep} 0H0V${gridStep}`} fill="none" stroke="#1e3a5f" strokeOpacity=".45" strokeWidth={resolution * 6} />
        </pattern>
      </defs>
      <image href={image} width={width} height={height} className="[image-rendering:pixelated]" />
      {grid && <rect width={width} height={height} fill="url(#live-map-grid)" />}
      {robots.map((id) => {
        const pose = state.robots[id].pose;
        if (!pose || pose.frame !== frame) return null;

        // 지도 원점의 회전을 빼고, ROS의 위쪽 Y축을 화면의 아래쪽 Y축으로 바꾼다.
        const dx = pose.x - originX;
        const dy = pose.y - originY;
        const x = (cos * dx + sin * dy) / resolution;
        const y = height - (-sin * dx + cos * dy) / resolution;
        if (x < 0 || x > width || y < 0 || y > height) return null;

        const angle = (originYaw - pose.yaw) * 180 / Math.PI;
        const { name, color } = devices[id];
        return (
          <g key={id} data-device={id} transform={`translate(${x} ${y})`} tabIndex={0} role="button"
            className="cursor-pointer outline-none focus-visible:brightness-125" aria-label={`${name} 위치 및 상세`}
            onPointerEnter={(event) => onOpen(id, event.currentTarget)} onPointerLeave={onLeave}
            onFocus={(event) => onOpen(id, event.currentTarget)} onBlur={onLeave}
            onClick={(event) => onOpen(id, event.currentTarget)}
            onKeyDown={(event) => {
              if (event.key !== "Enter" && event.key !== " ") return;
              event.preventDefault();
              onOpen(id, event.currentTarget);
            }}>
            <circle r={markerRadius} fill={color} stroke={id === selectedChannel ? "#fde047" : "white"} strokeWidth={markerRadius * 0.25} />
            <path d={`M0 0H${markerRadius * 2.1}l${-markerRadius * .6} ${-markerRadius * .4}m${markerRadius * .6} ${markerRadius * .4}l${-markerRadius * .6} ${markerRadius * .4}`}
              transform={`rotate(${angle})`} fill="none" stroke={color} strokeWidth={markerRadius * .3} />
            <text y={markerRadius * .32} textAnchor="middle" fontSize={markerRadius} fill="white">{name.slice(-2)}</text>
          </g>
        );
      })}
    </svg>
  );
}
