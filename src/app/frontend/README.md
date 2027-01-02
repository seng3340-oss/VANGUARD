This is a [Next.js](https://nextjs.org) project bootstrapped with [`create-next-app`](https://nextjs.org/docs/app/api-reference/cli/create-next-app).

## Getting Started

First, run the development server:

```bash
npm run dev
# or
yarn dev
# or
pnpm dev
# or
bun dev
```

Open [http://localhost:3000](http://localhost:3000) with your browser to see the result.

You can start editing the page by modifying `app/page.tsx`. The page auto-updates as you edit the file.

This project uses [`next/font`](https://nextjs.org/docs/app/building-your-application/optimizing/fonts) to automatically optimize and load [Geist](https://vercel.com/font), a new font family for Vercel.

## Learn More

To learn more about Next.js, take a look at the following resources:

- [Next.js Documentation](https://nextjs.org/docs) - learn about Next.js features and API.
- [Learn Next.js](https://nextjs.org/learn) - an interactive Next.js tutorial.

You can check out [the Next.js GitHub repository](https://github.com/vercel/next.js) - your feedback and contributions are welcome!

## Deploy on Vercel

The easiest way to deploy your Next.js app is to use the [Vercel Platform](https://vercel.com/new?utm_medium=default-template&filter=next.js&utm_source=create-next-app&utm_campaign=create-next-app-readme) from the creators of Next.js.

Check out our [Next.js deployment documentation](https://nextjs.org/docs/app/building-your-application/deploying) for more details.

### 관제 로그인

백엔드 DB 접속 설정을 마친 뒤 `src/app/backend`에서 `uv run python -m app.create_user`를 실행해 최초 계정을 등록합니다. 아이디는 `user_info._id`에 저장하며 비밀번호는 계정별 salt를 사용한 scrypt 해시로 보관합니다. 등록한 계정으로 프런트엔드의 `/` 또는 `/history`에 접속해 로그인합니다. 세션은 8시간 뒤 만료되며 대시보드에서 로그아웃할 수 있습니다.

프런트엔드 서버는 API와 실시간 연결을 같은 출처의 `/api` 경로로 전달합니다. 기본 백엔드 주소는 `http://127.0.0.1:8000`입니다. 다른 주소는 프런트엔드 빌드 및 실행 시 `VANGUARD_API_URL`로 지정합니다. HTTPS 배포 시 백엔드의 `VANGUARD_FRONTEND_ORIGINS`에 브라우저에서 접속하는 HTTPS 출처를 등록하세요.
