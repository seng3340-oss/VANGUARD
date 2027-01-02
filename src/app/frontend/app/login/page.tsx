"use client";

import { useState, type FormEvent } from "react";

export default function Login() {
  const [error, setError] = useState("");
  const [pending, setPending] = useState(false);

  async function submit(event: FormEvent<HTMLFormElement>) {
    event.preventDefault();
    const form = new FormData(event.currentTarget);
    setPending(true);
    setError("");
    try {
      const response = await fetch("/api/auth/login", {
        method: "POST", headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ username: form.get("username"), password: form.get("password") }),
      });
      if (response.ok) {
        const next = new URLSearchParams(window.location.search).get("next");
        window.location.replace(next === "/history" ? "/history" : "/");
        return;
      }
      setError(response.status === 401 ? "아이디 또는 비밀번호를 확인하세요." : "로그인을 처리할 수 없습니다. 잠시 후 다시 시도하세요.");
    } catch {
      setError("인증 서버에 연결할 수 없습니다.");
    }
    setPending(false);
  }

  const field = "mt-2 w-full rounded border border-slate-500 bg-slate-900 px-3 py-2.5 text-white focus:outline-2 focus:outline-sky-400";
  return (
    <main className="grid min-h-dvh place-items-center bg-[#162333] px-5 text-slate-100">
      <section className="w-full max-w-sm rounded border border-slate-600 bg-[#233347] p-7 shadow-xl">
        <p className="mb-6 flex items-center gap-2 text-sm font-bold tracking-wider">
          <span aria-hidden="true" className="rounded-xs bg-sky-400 px-2 py-1 font-mono text-slate-950">V/</span>
          VANGUARD 관제
        </p>
        <h1 className="mb-6 text-2xl font-bold">로그인</h1>
        <form onSubmit={submit} className="grid gap-4">
          <label>아이디<input name="username" autoComplete="username" maxLength={100} required className={field} /></label>
          <label>비밀번호<input name="password" type="password" autoComplete="current-password" maxLength={256} required className={field} /></label>
          {error && <p role="alert" className="text-sm text-red-200">{error}</p>}
          <button disabled={pending} className="mt-2 rounded bg-sky-400 p-3 font-bold text-slate-950 hover:bg-sky-300 disabled:opacity-60">
            {pending ? "로그인 중…" : "로그인"}
          </button>
        </form>
      </section>
    </main>
  );
}
