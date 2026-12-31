import { useLayoutEffect, useRef } from "react";
import { RobotCard } from "../amr/robot-card";
import { CameraTile } from "../cameras/camera-tile";
import { devices, isRobot, type ChannelId, type PsimState } from "../psim-state";
import { CloseButton } from "../ui";

export type Preview = { channel: ChannelId; marker: SVGGElement };

export function DevicePreview({ preview, state, onClose, onEnter, onLeave }: {
  preview: Preview;
  state: PsimState;
  onClose: () => void;
  onEnter: () => void;
  onLeave: () => void;
}) {
  const panel = useRef<HTMLElement>(null);
  const { channel, marker } = preview;
  const device = devices[channel];
  const pose = isRobot(channel) ? state.robots[channel].pose : null;

  useLayoutEffect(() => {
    const element = panel.current;
    if (!element) return;

    const position = () => {
      const bounds = marker.getBoundingClientRect();
      if (!bounds.width || bounds.bottom < 0 || bounds.top > window.innerHeight) {
        onClose();
        return;
      }
      const right = bounds.right + 10;
      const left = right + element.offsetWidth < window.innerWidth - 8
        ? right
        : Math.max(8, bounds.left - element.offsetWidth - 10);
      const top = Math.max(8, Math.min(bounds.top - 16, window.innerHeight - element.offsetHeight - 8));
      element.style.left = `${left}px`;
      element.style.top = `${top}px`;
    };

    position();
    const observer = new ResizeObserver(position);
    observer.observe(element);
    window.addEventListener("scroll", position, true);
    window.addEventListener("resize", position);
    return () => {
      observer.disconnect();
      window.removeEventListener("scroll", position, true);
      window.removeEventListener("resize", position);
    };
    // AMR 위치가 바뀌면 상세 패널도 지도 마커의 새 위치를 따라간다.
  }, [marker, onClose, pose?.x, pose?.y]);

  return (
    <aside id="device-preview" ref={panel} aria-label={`${device.name} 상세`}
      className="fixed z-50 max-h-[min(80vh,420px)] w-[min(330px,calc(100vw-24px))] overflow-auto rounded-sm border-2 border-sky-600 bg-white shadow-[0_14px_36px_#0f172a52]"
      onPointerEnter={onEnter} onPointerLeave={onLeave} onFocus={onEnter}
      onBlur={(event) => { if (!event.currentTarget.contains(event.relatedTarget)) onLeave(); }}>
      <div className="flex items-center justify-between gap-1.5 border-b border-slate-300 bg-panel-head px-2 py-1">
        <strong>{device.name} · {device.zone}</strong>
        <CloseButton label="미리보기 닫기" onClick={onClose} />
      </div>
      <CameraTile id={channel} video={state.videos[channel]} variant="preview" />
      {isRobot(channel) && <RobotCard id={channel} robot={state.robots[channel]} />}
    </aside>
  );
}
