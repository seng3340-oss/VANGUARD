"""AI 모델과 로봇 없이 판단 규칙만 확인한다.  python -m pytest test"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from amr_camera.crop import crop_around, sharpness
from amr_camera.detector import Box
from amr_camera.gun_track import GunTrack
from amr_camera.pipeline import Alert, GunState, Pipeline, belongs_to
from amr_camera.settings import FIRST_SCORE
from amr_camera.vote import Vote
from video_check.totals import Totals, table

FRAME = 1 / 15
SCREEN = (640, 480)
TERRORIST = Box("terrorist", 0.9, (300, 200, 340, 300))
HOSTAGE = Box("hostage", 0.9, (100, 200, 140, 300))
GUN = Box("gun", 0.8, (460, 460, 500, 500))  # 자른 사진의 가운데
SHARP = np.random.default_rng(0).integers(0, 255, (480, 640, 3), np.uint8)
BLURRED = np.full((480, 640, 3), 120, np.uint8)


def run(frames):
    """frames: [(사진, 1차 결과, 총 결과), ...] 를 15 FPS 로 넣고 결과 목록을 돌려준다."""
    now = {}
    pipeline = Pipeline(lambda rgb: now["objects"], lambda rgb: now["guns"])
    results = []
    for number, (image, objects, guns) in enumerate(frames):
        now.update(objects=objects, guns=guns)
        results.append(pipeline(image, number * FRAME))
    return results


def test_vote_needs_three_of_four():
    vote, confirmed = Vote(), []
    for number, seen in enumerate([True, True, False, True, False]):
        vote.add(number * FRAME, seen)
        confirmed.append(vote.confirmed(number * FRAME))
    assert confirmed == [False, False, False, True, False]


def test_vote_forgets_after_one_second():
    vote = Vote()
    for number in range(3):
        vote.add(number * FRAME, True)
    assert not vote.confirmed(2.0)
    vote.add(2.0, True)
    assert not vote.confirmed(2.0)


def test_missing_object_expires():
    vote = Vote()
    vote.add(0, True)
    vote.miss(0.5)
    assert list(vote.votes) == [True, False] and vote.last_time == 0


def test_crop_returns_to_screen_position():
    crop = crop_around(SHARP, TERRORIST)
    back = crop.to_screen(Box("gun", 0.8, (480, 480, 480, 480)))
    assert crop.rgb.shape == (960, 960, 3) and crop.size == 120
    assert back.xyxy[:2] == pytest.approx(TERRORIST.center, abs=1)


@pytest.mark.parametrize("box", [(0, 0, 40, 100), (600, 380, 640, 480)])
def test_crop_works_at_screen_edge(box):
    assert crop_around(SHARP, Box("terrorist", 0.9, box)).rgb.shape == (960, 960, 3)


def test_sharpness_tells_blur():
    assert sharpness(crop_around(SHARP, TERRORIST).rgb) > 4 > sharpness(crop_around(BLURRED, TERRORIST).rgb)


def test_gun_far_from_terrorist_is_ignored():
    assert belongs_to(Box("gun", 0.8, (310, 240, 330, 260)), TERRORIST)
    assert not belongs_to(Box("gun", 0.8, (380, 240, 400, 260)), TERRORIST)


def test_two_step_alert():
    """흐릴 때는 테러리스트 발견만 알리고, 선명해지면 총 확정으로 올라간다."""
    results = run([(BLURRED, [TERRORIST], [GUN])] * 3 + [(SHARP, [TERRORIST], [GUN])] * 3)
    assert [r.alert for r in results] == [Alert.NONE] * 2 + [Alert.TARGET_FOUND] * 3 + [Alert.GUN_CONFIRMED]
    assert [r.gun_state for r in results] == [GunState.BLURRY] * 3 + [GunState.SEEN] * 3


@pytest.mark.parametrize("image, count", [(BLURRED, 20), (SHARP, 4)])
def test_confirmed_gun_follows_terrorist(image, count):
    """확정 뒤에는 흐리거나 몇 장 놓쳐도 알림이 유지되고, 총 상자가 테러리스트를 따라간다."""
    moved = Box("terrorist", 0.9, (400, 200, 440, 300))
    results = run([(SHARP, [TERRORIST], [GUN])] * 3 + [(image, [moved], [])] * count)
    assert all(r.alert is Alert.GUN_CONFIRMED for r in results[2:])
    assert results[-1].gun_estimated and not results[2].gun_estimated
    assert results[-1].gun.center == pytest.approx((results[2].gun.center[0] + 100, results[2].gun.center[1]))


def test_gun_is_shown_at_once_and_stays():
    """한 장에서만 보여도 총 상자를 바로 띄우고, 놓치거나 흐려져도 깜빡이지 않는다. 확정 알림은 보내지 않는다."""
    results = run([(SHARP, [TERRORIST], [])] * 3 + [(SHARP, [TERRORIST], [GUN])]
                  + [(SHARP, [TERRORIST], []), (BLURRED, [TERRORIST], [])] * 4)
    assert results[2].gun is None
    assert all(r.alert is Alert.TARGET_FOUND and r.gun for r in results[3:])


def test_alert_ends_after_terrorist_is_gone():
    results = run([(SHARP, [TERRORIST], [GUN])] * 3 + [(SHARP, [], [])] * 20)
    assert results[10].alert is Alert.GUN_CONFIRMED and results[10].gun is None
    assert results[-1].alert is Alert.NONE


def tracked(*guns):
    """guns 를 한 장씩 차례로 찾은 뒤의 GunTrack 과, 매번 믿었는지"""
    track = GunTrack()
    track.follow(TERRORIST, SCREEN)
    return track, [track.update(gun, []) for gun in guns]


def gun_at(x, y=245, score=0.5):
    return Box("gun", score, (x - 5, y - 5, x + 5, y + 5))


def test_weak_gun_jump_needs_three_frames():
    assert tracked(gun_at(335), *[gun_at(305)] * 3)[1] == [True, False, False, True]


def test_sure_gun_is_trusted_at_once():
    """가까이서는 조금만 돌아도 총 자리가 크게 바뀐다. 점수가 높으면 바로 따라간다."""
    track, trusted = tracked(gun_at(335), gun_at(305, score=0.86))
    assert trusted == [True, True] and track.locate(0.86).center[0] == pytest.approx(305)


def test_weak_hint_keeps_following():
    track, _ = tracked(gun_at(330))
    for _ in range(20):
        track.update(None, [gun_at(333, score=0.15)])
    assert track.locate(0).center[0] == pytest.approx(333, abs=0.1)


def test_small_shake_is_smoothed():
    assert 335 < tracked(gun_at(335), gun_at(339))[0].locate(0.5).center[0] < 339


def test_box_is_hidden_when_sharp_frames_keep_missing():
    """선명한데 5장 연달아 없으면 기억이 틀린 것으로 보고 상자만 숨긴다. 알림은 유지한다."""
    results = run([(SHARP, [TERRORIST], [GUN])] * 3 + [(SHARP, [TERRORIST], [])] * 8 + [(SHARP, [TERRORIST], [GUN])])
    assert results[6].gun and results[10].gun is None and results[-1].gun
    assert all(r.alert is Alert.GUN_CONFIRMED for r in results[2:])


def test_one_wrong_frame_gives_no_alert():
    results = run([(SHARP, [], [])] * 2 + [(SHARP, [TERRORIST], [GUN])] + [(SHARP, [], [])] * 3)
    assert all(r.alert is Alert.NONE for r in results)


def test_weak_bag_is_ignored(monkeypatch):
    """FIRST_SCORE 를 켰을 때: 로봇 충전기는 낮은 점수의 검은 가방으로 보인다. 점수가 높은 진짜 가방만 확정한다."""
    monkeypatch.setitem(FIRST_SCORE, "hazard", 0.85)
    for score, confirmed in [(0.6, []), (0.9, ["hazard"])]:
        bag = Box("hazard", score, (100, 100, 200, 200))
        assert run([(SHARP, [bag], [])] * 4)[-1].confirmed == confirmed


def test_confirmed_bag_is_kept_at_low_score(monkeypatch):
    """FIRST_SCORE 를 켰을 때: 확정한 가방은 움직여서 점수가 떨어져도 이어 가고, 1초 넘게 사라지면 다시 높은 점수를 요구한다."""
    monkeypatch.setitem(FIRST_SCORE, "hazard", 0.85)
    strong, weak = [Box("hazard", score, (100, 100, 200, 200)) for score in (0.9, 0.5)]
    results = run([(SHARP, [strong], [])] * 3 + [(SHARP, [weak], [])] * 20 + [(SHARP, [], [])] * 20 + [(SHARP, [weak], [])] * 5)
    assert all(result.confirmed == ["hazard"] for result in results[2:23])
    assert not any(result.confirmed for result in results[23:])


def test_hostage_never_checks_gun():
    results = run([(SHARP, [HOSTAGE], [GUN])] * 5)
    assert results[-1].confirmed == ["hostage"]
    assert all(r.gun_state is GunState.NO_TARGET and r.alert is Alert.NONE for r in results)


def test_gun_position_when_body_is_cut_by_right_edge():
    """오른쪽 끝에서 몸이 반만 보일 때: 왼손 총은 제자리, 화면 밖 오른손 총은 그리지 않는다."""
    for gun_x, expected in ((305, 625), (335, None)):
        track, _ = tracked(gun_at(gun_x))
        track.follow(Box("terrorist", 0.9, (620, 200, 640, 300)), SCREEN)
        gun = track.locate(0)
        assert (gun and gun.center[0]) == (expected and pytest.approx(expected))


def test_gun_is_hidden_when_it_leaves_bottom_edge():
    """가까이 와서 윗몸만 보일 때: 아래에 있던 총을 몸통 위에 잘못 그리지 않는다."""
    track, _ = tracked(gun_at(335, 270))
    for _ in range(10):
        track.follow(Box("terrorist", 0.9, (300, 400, 380, 480)), SCREEN)
    assert track.locate(0) is None


def test_totals_count_seen_and_confirmed_time():
    """3장째부터 확정 -> 15장(1초) 보이면 확정 시간은 13장. 1초 넘게 사라지면 다시 나온 것으로 센다."""
    totals = Totals(fps=15)
    for result in run(([(SHARP, [TERRORIST], [GUN])] * 15 + [(SHARP, [], [])] * 20) * 2):
        totals.add(result, ms=10)
    assert totals.seconds("gun") == pytest.approx((2.0, 26 / 15))
    assert [visit.confirm_after for visit in totals.visits["gun"]] == pytest.approx([2 / 15] * 2)


def test_table_is_markdown():
    assert table("대상 | 횟수", [("총", 3)]) == "| 대상 | 횟수 |\n|---|---|\n| 총 | 3 |"
