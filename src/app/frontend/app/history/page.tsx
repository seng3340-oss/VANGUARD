"use client";

import Link from "next/link";
import { useEffect, useRef, useState, type FormEvent } from "react";
import { formatDateTime } from "../_dashboard/psim-state";
import { apiBase } from "../_dashboard/use-live-monitor";

type StoredEvent = {
  eventId: string;
  topic: string;
  messageType: string;
  receivedAt: string;
  payload: unknown;
  hasImage: boolean;
};
type EventPage = { events: StoredEvent[]; hasMore: boolean };

const sources = [
  ["", "모든 ROS 토픽"],
  ["cctv", "CCTV 영상"],
  ["/cam/detect", "CCTV 탐지"],
  ["/robot2/odom", "AMR 02 오도메트리"],
  ["/robot8/odom", "AMR 08 오도메트리"],
  ["/robot2/battery_state", "AMR 02 배터리"],
  ["/robot8/battery_state", "AMR 08 배터리"],
  ["/robot2/amcl_pose", "AMR 02 지도 위치"],
  ["/robot8/amcl_pose", "AMR 08 지도 위치"],
  ["custom", "토픽 직접 입력"],
] as const;

const field = "rounded border border-slate-400 bg-white px-2 py-1.5 text-slate-800";
const button = "rounded border border-slate-400 bg-white px-3 py-1.5 font-semibold hover:bg-sky-50 disabled:opacity-50";

export default function History() {
  const [source, setSource] = useState("");
  const [cameraNumber, setCameraNumber] = useState("1");
  const [customTopic, setCustomTopic] = useState("");
  const [start, setStart] = useState("");
  const [end, setEnd] = useState("");
  const [range, setRange] = useState<string | null>(null);
  const [pages, setPages] = useState<EventPage[]>([]);
  const [pageIndex, setPageIndex] = useState(0);
  const [selected, setSelected] = useState<StoredEvent | null>(null);
  const [playing, setPlaying] = useState(false);
  const [loadedImage, setLoadedImage] = useState<string | null>(null);
  const [imageError, setImageError] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState("");
  const request = useRef<AbortController | null>(null);
  const page = pages[pageIndex];
  const nextFrame = selected?.hasImage
    ? page?.events.slice(page.events.indexOf(selected) + 1).find((item) => item.hasImage && item.topic === selected.topic)
    : undefined;

  useEffect(() => () => request.current?.abort(), []);

  useEffect(() => {
    if (!playing || !selected || loadedImage !== selected.eventId) return;
    // 저장된 프레임 간 시간차를 재생에 반영한다. 긴 끊김 구간은 1초까지만 기다린다.
    const gap = nextFrame ? Date.parse(nextFrame.receivedAt) - Date.parse(selected.receivedAt) : 0;
    const timer = window.setTimeout(() => {
      if (nextFrame) setSelected(nextFrame);
      else setPlaying(false);
    }, Math.min(1000, Math.max(30, gap)));
    return () => window.clearTimeout(timer);
  }, [loadedImage, nextFrame, playing, selected]);

  async function fetchPage(query: string, index: number) {
    request.current?.abort();
    const controller = new AbortController();
    request.current = controller;
    setBusy(true);
    setPlaying(false);
    setMessage("");
    try {
      const response = await fetch(`${apiBase}/api/events?${query}`, { signal: controller.signal, cache: "no-store" });
      if (!response.ok) throw new Error("events");
      const result: EventPage = await response.json();
      if (controller.signal.aborted) return;
      setPages((previous) => [...previous.slice(0, index), result]);
      setPageIndex(index);
      setSelected(result.events[0] ?? null);
      setMessage(result.events.length ? "" : "이 기간에 저장된 기록이 없습니다.");
    } catch {
      if (!controller.signal.aborted) setMessage("저장 이력을 불러오지 못했습니다.");
    } finally {
      if (!controller.signal.aborted) setBusy(false);
    }
  }

  function search(event: FormEvent<HTMLFormElement>) {
    event.preventDefault();
    const to = end ? new Date(end) : new Date();
    const from = start ? new Date(start) : new Date(to.getTime() - 10 * 60 * 1000);
    if (!Number.isFinite(from.getTime()) || !Number.isFinite(to.getTime()) || from >= to) {
      setMessage("종료 시각은 시작 시각보다 뒤여야 합니다.");
      return;
    }
    const query = new URLSearchParams({ start: from.toISOString(), end: to.toISOString() });
    const topic = source === "cctv" ? `/cam${Number(cameraNumber)}/rgb/compressed`
      : source === "custom" ? customTopic.trim() : source;
    if (topic) query.set("topic", topic);
    setRange(query.toString());
    setPages([]);
    setPageIndex(0);
    setSelected(null);
    void fetchPage(query.toString(), 0);
  }

  function changePage(index: number) {
    setPlaying(false);
    setMessage("");
    if (pages[index]) {
      setPageIndex(index);
      setSelected(pages[index].events[0] ?? null);
      return;
    }
    const last = page?.events.at(-1);
    if (!last || !range) return;
    // 같은 밀리초에 수신된 이벤트도 ID까지 비교하면 페이지 사이에서 빠지지 않는다.
    const query = new URLSearchParams(range);
    query.set("after", last.receivedAt);
    query.set("after_id", last.eventId);
    void fetchPage(query.toString(), index);
  }

  return (
    <main className="mx-auto flex min-h-dvh max-w-6xl flex-col gap-4 px-4 py-5 text-sm sm:px-6">
      <header className="flex flex-wrap items-center justify-between gap-4 border-b border-slate-300 pb-3">
        <h1 className="text-2xl font-bold">저장 이력</h1>
        <Link className={button} href="/">실시간 관제</Link>
      </header>
      <form onSubmit={search} className="flex flex-wrap items-end gap-3 rounded border border-slate-300 bg-slate-50 p-3">
        <label className="grid gap-1">ROS 토픽
          <select className={field} value={source} onChange={(event) => setSource(event.target.value)}>
            {sources.map(([topic, label]) => <option key={topic} value={topic}>{label}</option>)}
          </select>
        </label>
        {source === "cctv" && <label className="grid gap-1">CCTV 번호
          <input className={field} type="number" min={1} max={254} required value={cameraNumber}
            onChange={(event) => setCameraNumber(event.target.value)} />
        </label>}
        {source === "custom" && <label className="grid gap-1">토픽 이름
          <input className={field} required pattern="/.+" value={customTopic} onChange={(event) => setCustomTopic(event.target.value)} />
        </label>}
        <label className="grid gap-1">시작 (브라우저 현지 시각)
          <input className={field} type="datetime-local" value={start} onChange={(event) => setStart(event.target.value)} />
        </label>
        <label className="grid gap-1">종료 (브라우저 현지 시각)
          <input className={field} type="datetime-local" value={end} onChange={(event) => setEnd(event.target.value)} />
        </label>
        <button className={button} type="submit" disabled={busy}>조회</button>
        <small className="basis-full text-slate-600">시각을 비우면 최근 10분을 조회합니다. 결과 시각은 KST로 표시합니다.</small>
      </form>

      {(busy || message) && <p role="status" className="text-slate-700">{busy ? "저장 이력을 불러오는 중" : message}</p>}
      {page?.events.length > 0 && (
        <div className="grid items-start gap-4 md:grid-cols-[minmax(0,1fr)_minmax(0,1.2fr)]">
          <section aria-label="저장 이벤트 목록" className="rounded border border-slate-300 bg-white">
            <ul className="max-h-[32rem] divide-y divide-slate-200 overflow-auto">
              {page.events.map((item) => (
                <li key={item.eventId}>
                  <button type="button" aria-pressed={item.eventId === selected?.eventId}
                    className="flex w-full flex-col gap-0.5 px-3 py-2 text-left hover:bg-sky-50 aria-pressed:bg-sky-100"
                    onClick={() => { setPlaying(false); setSelected(item); }}>
                    <strong className="break-all font-mono text-xs">{item.topic}</strong>
                    <span className="text-xs text-slate-600">{formatDateTime(Date.parse(item.receivedAt))}{item.hasImage && " · 영상 프레임"}</span>
                  </button>
                </li>
              ))}
            </ul>
            <nav aria-label="이벤트 페이지" className="flex items-center justify-between border-t border-slate-300 p-2">
              <button className={button} disabled={busy || pageIndex === 0} onClick={() => changePage(pageIndex - 1)}>이전</button>
              <span>{pageIndex + 1} 페이지</span>
              <button className={button} disabled={busy || !page.hasMore} onClick={() => changePage(pageIndex + 1)}>다음</button>
            </nav>
          </section>
          {selected && <section aria-label="저장 이벤트 상세" className="grid gap-2 rounded border border-slate-300 bg-white p-3">
            <h2 className="break-all font-mono font-bold">{selected.topic}</h2>
            <p className="text-xs text-slate-600">{formatDateTime(Date.parse(selected.receivedAt))} · {selected.messageType}</p>
            {selected.hasImage && <>
              {/* DB에서 조회한 원본 프레임을 이미지 최적화나 재인코딩 없이 표시한다. */}
              {/* eslint-disable-next-line @next/next/no-img-element */}
              <img key={selected.eventId} src={`${apiBase}/api/events/${selected.eventId}/image`}
                alt="저장된 CCTV 프레임" className="aspect-video w-full bg-slate-900 object-contain"
                onLoad={() => setLoadedImage(selected.eventId)}
                onError={() => { setPlaying(false); setImageError(selected.eventId); }} />
              {imageError === selected.eventId && <p role="status">저장된 프레임을 불러오지 못했습니다.</p>}
              <div className="flex gap-2">
                <button className={button} type="button" disabled={!nextFrame && !playing}
                  onClick={() => setPlaying(!playing)}>{playing ? "일시정지" : "현재 페이지에서 재생"}</button>
                <button className={button} type="button" disabled={!nextFrame} onClick={() => {
                  if (nextFrame) { setPlaying(false); setSelected(nextFrame); }
                }}>다음 프레임</button>
              </div>
            </>}
            <details open={!selected.hasImage}>
              <summary className="cursor-pointer font-semibold">ROS 메시지</summary>
              <pre className="mt-1 max-h-64 overflow-auto rounded bg-slate-100 p-2 text-xs">{JSON.stringify(selected.payload, null, 2)}</pre>
            </details>
          </section>}
        </div>
      )}
    </main>
  );
}
