"""실행 로그. 판단이 바뀐 순간만 적는다.  [주요] 알림이 바뀜  [분기] 코드가 다른 길로 감"""
from amr_camera.pipeline import Alert, FrameResult, GunState
from amr_camera.settings import MIN_SHARPNESS, VOTES_NEEDED, VOTES_WINDOW

ALERTS = {
    Alert.NONE: "알림 해제: 테러리스트가 1초 넘게 안 보임",
    Alert.TARGET_FOUND: "1단계 테러리스트 발견",
    Alert.GUN_CONFIRMED: "2단계 총 확정",
}


class EventLog:
    """바로 앞 사진과 달라진 것만 file 에 한 줄씩 적는다."""

    def __init__(self, file):
        self.file = file
        self.alert, self.branches, self.confirmed = Alert.NONE, {}, set()

    def add(self, number: int, result: FrameResult):
        def write(tag, text):
            self.file.write(f"{result.time:7.2f}초  {number:5d}번  [{tag}] {text}\n")

        for name, text in self._branches(result):
            if self.branches.get(name) != text.split(":")[0]:
                self.branches[name] = text.split(":")[0]
                write("분기", f"{name} | {text}")
        for name in sorted(set(result.confirmed) - self.confirmed):
            write("주요", f"물체 확정: {name}")
        self.confirmed = set(result.confirmed)
        if result.alert is not self.alert:
            write("주요", ALERTS[result.alert])
            self.alert = result.alert

    def _branches(self, result):
        """pipeline.py 의 갈림길 네 곳에서 이번 사진이 간 길"""
        state = result.gun_state
        if state is GunState.NO_TARGET:
            yield "A 테러리스트", "없음: 총 확인 안 함"
            return
        yield "A 테러리스트", "있음: 총 확인 시작"
        if state is GunState.BLURRY:
            yield "B 선명도", f"흐림: {result.sharpness:.1f} < {MIN_SHARPNESS:.0f}, 총 모델 건너뜀"
        else:
            yield "B 선명도", f"선명: {result.sharpness:.1f} >= {MIN_SHARPNESS:.0f}, 총 모델 실행"
            votes = f"최근 {VOTES_WINDOW}장 중 {result.gun_votes}장"
            enough = "확정 조건 충족" if result.gun_votes >= VOTES_NEEDED else "확정 조건 부족"
            yield "C 투표", f"{enough}: {votes}"
        if result.gun or result.alert is Alert.GUN_CONFIRMED:
            if result.gun is None:
                yield "D 총 자리", "숨김: 화면 밖이거나 믿을 수 없음"
            elif result.gun_estimated:
                yield "D 총 자리", "기억한 자리: 이번 사진에서는 못 찾음"
            else:
                yield "D 총 자리", f"직접 찾음: 점수 {result.gun.score:.2f}"
