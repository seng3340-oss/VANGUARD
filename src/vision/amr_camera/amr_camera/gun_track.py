"""총 위치 기억. 흐리거나 한두 장 놓쳐도 표시가 끊기지 않게, 테러리스트 상자를 따라 총 자리를 옮긴다."""
from .detector import Box
from .settings import GUN_JUMP, GUN_LOST, GUN_SMOOTH, GUN_SURE, SIZE_SMOOTH, VOTES_NEEDED

EDGE = 3           # 상자가 화면 끝에서 이 픽셀 안에 있으면 몸이 잘린 것으로 봄
BODY_SHAPE = 0.5   # 몸 전체를 본 적이 없을 때 쓰는 가로 / 세로


class GunTrack:
    """사진마다 follow() 를 먼저 부르고, 총을 찾아봤으면 update(), 그릴 때 locate() 를 부른다."""

    def __init__(self):
        self.clear()

    def clear(self):
        self.place = None  # 몸 안에서의 총 자리. 0 = 왼쪽(위) 끝, 1 = 오른쪽(아래) 끝
        self.shape = BODY_SHAPE
        self.height = None  # 잘린 부분까지 더한 몸의 세로 길이
        self.jumps = self.misses = 0

    def follow(self, owner: Box, screen: tuple):
        """테러리스트의 몸 전체 크기와 위치를 구한다. 화면 끝에서 잘린 부분은 가로 / 세로 비율로 채운다."""
        x1, y1, x2, y2 = owner.xyxy
        width, height = x2 - x1, y2 - y1
        cut_left, cut_right, cut_bottom = x1 < EDGE, x2 > screen[0] - EDGE, y2 > screen[1] - EDGE
        cut_side = cut_left or cut_right
        if not cut_bottom:
            self.height = height
            if not cut_side:
                self.shape = width / height
        elif not cut_side:  # 가까워서 다리가 잘림: 가로 길이로 세로를 짐작. 흐리면 가로가 번지므로 천천히 바꿈
            guess = max(height, width / self.shape)
            self.height = guess if self.height is None else self.height + SIZE_SMOOTH * (guess - self.height)
        self.height = max(self.height or 0, height)
        if cut_side:
            width = max(width, self.shape * self.height)
        self.body = (x2 - width if cut_left else x1), y1, width, self.height
        self.screen = screen

    def update(self, gun: Box | None, hints: list[Box]) -> bool:
        """선명한 사진에서 찾은 결과로 자리를 고친다. 이번에 찾은 총을 믿었으면 True.

        hints: 점수가 낮아 총이라고 하기엔 부족하지만, 기억한 자리와 가까우면 따라가는 데는 쓸 수 있는 상자
        """
        if gun and self._accept(gun):
            self.misses = 0
            return True
        near = [hint for hint in hints if self.place and distance(self._place_of(hint), self.place) <= GUN_JUMP]
        if near:
            self._move(self._place_of(max(near, key=lambda hint: hint.score)))
            self.misses = 0
        else:
            self.misses += 1
        return False

    def locate(self, score: float) -> Box | None:
        """기억한 자리를 지금 테러리스트 위치에 맞춰 옮긴다. 믿을 수 없거나 화면 밖이면 None."""
        if self.place is None or self.misses >= GUN_LOST:
            return None
        left, top, width, height = self.body
        x1, y1, x2, y2 = self.place
        gun = Box("gun", score, (left + x1 * width, top + y1 * height, left + x2 * width, top + y2 * height))
        x, y = gun.center
        return gun if 0 <= x < self.screen[0] and 0 <= y < self.screen[1] else None

    def _accept(self, gun):
        """점수가 높으면 바로 믿는다. 낮은데 먼 곳으로 튀면 버리고, 연달아 3번 나오면 옮긴 것으로 본다."""
        place = self._place_of(gun)
        if self.place and distance(place, self.place) <= GUN_JUMP:
            self._move(place)
        else:
            self.jumps += 1
            if self.place and gun.score < GUN_SURE and self.jumps < VOTES_NEEDED:
                return False
            self.place = place
        self.jumps = 0
        return True

    def _move(self, place):
        """가까운 움직임은 섞어서 떨림을 줄인다."""
        self.place = tuple(old + GUN_SMOOTH * (new - old) for old, new in zip(self.place, place))

    def _place_of(self, gun):
        left, top, width, height = self.body
        x1, y1, x2, y2 = gun.xyxy
        return (x1 - left) / width, (y1 - top) / height, (x2 - left) / width, (y2 - top) / height


def distance(a, b):
    """두 자리의 가운데가 떨어진 정도. 테러리스트 상자의 가로·세로를 1 로 본 값"""
    return abs(a[0] + a[2] - b[0] - b[2]) / 2 + abs(a[1] + a[3] - b[1] - b[3]) / 2
