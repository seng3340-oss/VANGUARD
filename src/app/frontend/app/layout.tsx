import type { Metadata } from "next";
import "./globals.css";

export const metadata: Metadata = {
  title: "VANGUARD",
  description: "Doosan Rokey 10기 VANGUARD팀의 SWAT",
};

export default function RootLayout({ children }: LayoutProps<"/">) {
  return (
    <html lang="ko">
      <body>{children}</body>
    </html>
  );
}
