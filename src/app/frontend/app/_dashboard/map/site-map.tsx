import { devices, robots, type ChannelId, type PsimState } from "../psim-state";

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
    return <div className="grid h-full place-items-center text-sm text-slate-300">ROS 2 지도 수신 대기 중</div>;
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
