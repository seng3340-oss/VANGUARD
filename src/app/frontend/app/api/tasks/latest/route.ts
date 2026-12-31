export async function GET() {
  const base = process.env.VANGUARD_API_URL || process.env.NEXT_PUBLIC_API_BASE_URL || "http://127.0.0.1:8000";
  try {
    const result = await fetch(new URL("/api/tasks/latest", base), {
      cache: "no-store", signal: AbortSignal.timeout(7000),
    });
    if (result.ok) return Response.json(await result.json(), { headers: { "Cache-Control": "no-store" } });
  } catch {
    // 백엔드 재시작 중에도 관제 화면은 다음 조회를 계속한다.
  }
  return Response.json({ detail: "도킹 기록 조회 실패" }, { status: 503, headers: { "Cache-Control": "no-store" } });
}
