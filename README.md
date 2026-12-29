# VANGUARD

CCTV와 터틀봇4 두 대로 위험 상황을 찾아 관제 화면에 알리는 시스템입니다.

## 폴더 구조

```
VANGUARD/
├── src/                      실제 시스템 코드
│   ├── vision/               카메라 AI
│   │   ├── cctv/             고정 카메라: 위험 대상 탐지, 추적, 지도 좌표 변환
│   │   └── amr_camera/       로봇 카메라: 무기 소지 여부, 폭탄 판별, 사진 보고
│   ├── amr/                  ROS 2: 순찰, 출동, 주행
│   └── app/                  관제 시스템
│       ├── frontend/         화면: 영상, 상태, 지도, 선포 버튼
│       └── backend/          서버와 DB: 이벤트 저장, 조회
├── isaac/                    Isaac Sim 5.1.0: 시뮬레이션, 합성 데이터
├── docs/                     설계 문서, 사진
├── .github/                  PR, 이슈 양식
└── CONTRIBUTING.md           Git 규칙 (작업 전에 꼭 읽기)
```

## 실행 방법

(파트별로 작성)
