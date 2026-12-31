import { TaskMonitor } from "./_task-monitor/task-monitor";

export default function Template({ children }: { children: React.ReactNode }) {
  return (
    <div className="flex min-h-dvh flex-col lg:h-dvh lg:min-h-[620px]">
      <TaskMonitor />
      <div className="min-h-0 flex-1 lg:[&>div]:h-full lg:[&>div]:min-h-0">{children}</div>
    </div>
  );
}
