import { NextRequest, NextResponse } from "next/server";
import { apiOrigin } from "./api-origin";

export async function proxy(request: NextRequest) {
  const token = request.cookies.get("vanguard_session")?.value;
  if (token && /^[a-f0-9]{64}$/.test(token)) {
    try {
      const session = await fetch(`${apiOrigin}/api/auth/session`, {
        headers: { Cookie: `vanguard_session=${token}` },
        cache: "no-store",
        signal: AbortSignal.timeout(5000),
      });
      if (session.ok) return NextResponse.next();
      if (session.status !== 401) throw new Error("Session service unavailable");
    } catch {
      return new NextResponse("인증 서버에 연결할 수 없습니다. 잠시 후 다시 시도하세요.", { status: 503 });
    }
  }
  const url = new URL("/login", request.url);
  if (request.nextUrl.pathname === "/history") url.searchParams.set("next", "/history");
  return NextResponse.redirect(url);
}

export const config = { matcher: ["/", "/history/:path*"] };
