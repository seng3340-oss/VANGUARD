import type { ComponentProps, ReactNode } from "react";

const iconPaths = {
  map: "M3 6l6-3 6 3 6-3v15l-6 3-6-3-6 3zM9 3v15m6-12v15",
  tree: "M3 5h6l2 2h7v5H3zM6 12v7h7m-7-3h4m3 1h6v4h-6z",
  video: "M2 4h20v13H2zM8 21h8m-4-4v4m-2-13 5 2.5-5 2.5z",
  events: "m2 6 2 2 3-4m-5 9 2 2 3-4m3-5h11m-11 7h11m-11 7h11",
  siren: "M4 20h16v-4h-2v-4a6 6 0 0 0-12 0v4H4zM12 2v2M3 7l2 2m16-2-2 2M6 16h12",
  robot: "M4 8h16v12H4zM12 8V4m-2 0h4M1 13h3m16 0h3M8 13v2m8-2v2",
  settings: "M3 6h6m3 0h9m-12-3v6M3 12h12m3 0h3m-6-3v6M3 18h3m3 0h12m-15-3v6",
  chevron: "m6 9 6 6 6-6",
  close: "m6 6 12 12M18 6 6 18",
  hazard: "M12 3 2 20h20zM12 9v4m0 3v.1",
  radar: "M20 16a8 8 0 1 1-12-11m10 9a5 5 0 1 1-7-7m1 5 8-8m-8 8h.01",
  shield: "M12 22S4 18 4 10V5l8-3 8 3v5c0 8-8 12-8 12zM9 12l2 2 4-4",
};

export type IconName = keyof typeof iconPaths;

export function Icon({ name, className = "" }: { name: IconName; className?: string }) {
  return (
    <svg className={`block size-3.5 shrink-0 ${className}`} viewBox="0 0 24 24" fill="none"
      stroke="currentColor" strokeWidth="1.8" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true">
      <path d={iconPaths[name]} />
    </svg>
  );
}

export function CloseButton({ label, onClick }: { label: string; onClick: () => void }) {
  return (
    <button type="button" aria-label={label} onClick={onClick}
      className="grid size-[23px] place-items-center rounded-xs text-slate-600 hover:bg-slate-200">
      <Icon name="close" />
    </button>
  );
}

export function Panel({ className = "", ...props }: ComponentProps<"section">) {
  return (
    <section {...props}
      className={`flex min-w-0 flex-col overflow-hidden rounded-sm border border-panel-border bg-white ${className}`} />
  );
}

export function PanelHeading({ title, icon, iconColor = "text-sky-700", children, className = "" }: {
  title: string;
  icon?: IconName;
  iconColor?: string;
  children?: ReactNode;
  className?: string;
}) {
  return (
    <div className={`flex min-h-8 shrink-0 items-center gap-1.5 border-b border-slate-300 bg-panel-head px-2.5 py-1 text-slate-800 ${className}`}>
      <h2 className="flex items-center gap-1.5 text-[13px] font-bold whitespace-nowrap">
        {icon && <Icon name={icon} className={iconColor} />}{title}
      </h2>
      {children}
    </div>
  );
}

export const badgeColors = {
  info: "border-sky-200 bg-sky-100 text-sky-900",
  success: "border-emerald-200 bg-emerald-100 text-emerald-900",
  neutral: "border-slate-300 bg-slate-100 text-slate-600",
  caution: "border-amber-200 bg-amber-100 text-amber-900",
  danger: "border-red-200 bg-red-100 text-red-800",
};

export type BadgeTone = keyof typeof badgeColors;

export function Badge({ tone, children, className = "" }: {
  tone: BadgeTone;
  children: ReactNode;
  className?: string;
}) {
  return (
    <span className={`inline-block rounded-xs border px-1.5 py-px text-[10px] leading-[1.4] font-semibold whitespace-nowrap ${badgeColors[tone]} ${className}`}>
      {children}
    </span>
  );
}

const dotColors = {
  online: "bg-emerald-500",
  idle: "bg-slate-400",
  danger: "bg-red-500",
};

export function StatusDot({ tone = "online", className = "size-[7px]" }: {
  tone?: keyof typeof dotColors;
  className?: string;
}) {
  return <span aria-hidden="true" className={`inline-block shrink-0 rounded-full ${dotColors[tone]} ${className}`} />;
}
