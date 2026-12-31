import { robots, type RobotId, type RobotState } from "../psim-state";
import { Panel, PanelHeading } from "../ui";
import { RobotCard } from "./robot-card";

export function RobotPanel({ statuses, onSelect }: {
  statuses: Record<RobotId, RobotState>;
  onSelect: (id: RobotId) => void;
}) {
  return (
    <Panel>
      <PanelHeading title="AMR 상태" icon="robot" iconColor="text-emerald-700" className="justify-between">
        <small className="font-mono text-[10px] text-slate-600">ROS 2</small>
      </PanelHeading>
      <div role="group" aria-label="AMR 장비" className="grid gap-1.5 p-2">
        {robots.map((id) => <RobotCard key={id} id={id} robot={statuses[id]} onSelect={() => onSelect(id)} />)}
      </div>
    </Panel>
  );
}
