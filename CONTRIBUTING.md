# Git 규칙

main 기록을 한 줄로 깔끔하게 유지하려고 **merge 대신 rebase** 를 씁니다.

## 1. 브랜치

기능 하나 = 브랜치 하나. **main 에 직접 커밋하지 않습니다.**

| 이름 | 용도 | 예시 |
|---|---|---|
| `feat/*` | 기능 개발 | `feat/cctv-tracking` |
| `fix/*` | 버그 수정 | `fix/map-offset` |
| `docs/*` | 문서 | `docs/readme-setup` |

## 2. 커밋 메시지

형식은 `<타입>: <내용>` 입니다.

| 타입 | 용도 | 예시 |
|---|---|---|
| `feat` | 새 기능 | `feat: CCTV 위험 물품 탐지 추가` |
| `fix` | 버그 수정 | `fix: 지도 좌표 방향 오류 수정` |
| `docs` | 문서 | `docs: 실행 방법 추가` |
| `refactor` | 동작은 같고 코드만 정리 | `refactor: 추적 코드 분리` |
| `test` | 시험 | `test: 좌표 변환 시험 추가` |
| `chore` | 설정, 폴더 정리 | `chore: 폴더 구조 생성` |

## 3. 작업 순서

```bash
# 1) 최신 main 에서 새 브랜치
git switch main
git pull origin main --rebase
git switch -c feat/기능명

# 2) 작업 후 커밋 (올릴 파일만 지정)
git status
git add <파일이나 폴더>
git commit -m "feat: 내용"

# 3) 최신 main 위로 옮기기
git fetch origin
git rebase origin/main

# 4) 실행해서 확인한 뒤 올리기
git push -u origin HEAD          # 처음
git push --force-with-lease      # 이미 올린 브랜치를 rebase 한 뒤
```

5) GitHub 에서 PR 을 만들고 양식을 채웁니다.
6) 머지는 **리뷰어가 Rebase and merge** 로 합니다. 머지된 브랜치는 다시 쓰지 않습니다.

## 4. 충돌이 났을 때

```bash
git add <고친 파일>
git rebase --continue
git rebase --abort               # 포기하고 원래대로
```

## 5. 지킬 것

- `--force` 는 쓰지 않고 `--force-with-lease` 만 씁니다.
- 한 브랜치는 한 사람만 씁니다.
- 자기 파트 폴더만 고칩니다. 다른 파트를 고쳐야 하면 담당자에게 먼저 말합니다.
- 메시지 이름이나 형식을 바꾸면 PR 에 적고 관련 파트에 알립니다.
- 올리지 않는 것: `build/`, `install/`, `log/`, `__pycache__/`, `.env`, 학습 데이터, 3D 스캔 원본. 100 MB 넘는 파일은 GitHub 이 거절합니다.
