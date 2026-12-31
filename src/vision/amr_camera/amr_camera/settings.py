"""판단에 쓰는 숫자. 값을 바꿀 때는 이 파일만 고친다."""

CLASSES = ("terrorist", "hostage", "gun", "bomb", "box", "hazard")  # 팀 클래스 표. 순서가 클래스 번호(0~5)
OBJECT_CLASSES = tuple(name for name in CLASSES if name != "gun")  # 1차 모델이 찾는 것. 총은 2차 모델이 찾음
GUN_OWNER = "terrorist"  # 이 물체를 찾았을 때만 총을 확인한다

MIN_SCORE = 0.35      # AI 점수가 이보다 낮은 상자는 버림
FIRST_SCORE = {}      # 처음 확정할 때만 기준을 높일 물체. 예: {"hazard": 0.85} (README 의 "신뢰도 기준 바꾸기")
HINT_SCORE = 0.1      # 총은 이 점수까지 받아서, 이미 찾은 총을 따라갈 때만 씀
IMAGE_SIZE = 960      # AI 입력 크기. 학습할 때와 같아야 함

CROP_SCALE = 1.2      # 테러리스트 상자의 긴 변을 이만큼 넓혀서 자름
OWNER_MARGIN = 0.15   # 총의 가운데가 테러리스트 상자를 이 비율 넘게 벗어나면 버림
MIN_SHARPNESS = 4.0   # 이보다 흐린 사진으로는 총을 판단하지 않음

VOTES_WINDOW = 4      # 최근 4장 중
VOTES_NEEDED = 3      # 3장에서 보이면 확정
FORGET_AFTER = 1.0    # 이 시간(초) 넘게 안 보이면 앞의 기록과 알림을 지움
GUN_JUMP = 0.15       # 총이 테러리스트 상자 크기의 이 비율 넘게 튀면 잘못 본 것으로 의심
GUN_SMOOTH = 0.4      # 총 자리를 옮길 때 새 위치를 섞는 비율. 작을수록 덜 떨리고 늦게 따라감
GUN_SURE = 0.7        # 점수가 이보다 높으면 튀어도 바로 믿음
GUN_LOST = 5          # 선명한 사진에서 이만큼 연달아 못 찾으면 자리를 믿지 않고 상자를 숨김
SIZE_SMOOTH = 0.3     # 다리가 잘렸을 때 몸 크기를 바꾸는 빠르기
