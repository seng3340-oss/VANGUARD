"""CCTV와 Task 사이에 오가는 JSON의 필드와 값의 범위를 검사한다."""

import json
from math import isfinite
from typing import TypedDict, cast
from uuid import UUID


# 다른 언어에서도 정수 식별자를 정확히 표현할 수 있도록 범위를 제한한다.
MAX_JSON_ID = (1 << 53) - 1
TRACKING = 0
OCCLUDED = 1
LOST = 2


class Stamp(TypedDict):
    """CCTV에서 기록한 ROS 시각의 초와 나노초를 담는다."""

    sec: int
    nanosec: int


class MapHeader(TypedDict):
    stamp: Stamp
    frame_id: str


class Point(TypedDict):
    x: float
    y: float
    z: float


class TrackPoint(TypedDict):
    """경로에 포함된 한 관측점과 그 관측이 이루어진 시각을 담는다."""

    header: MapHeader
    point: Point


class DetectionTrack(TypedDict):
    """한 추적 항목의 상황 식별자, 관측 상태, 지도 좌표와 이력을 담는다.

    위치가 유효하지 않으면 position에 이전 좌표가 남을 수 있다.
    호출부는 position_valid와 tracking_state를 먼저 확인한다.
    """

    situation_id: int
    global_id: int
    position: Point
    position_valid: bool
    last_seen: Stamp
    tracking_state: int
    confidence: float
    path: list[TrackPoint]


class DetectionSnapshot(TypedDict):
    """CCTV가 해당 시각에 보낸 활성 상황의 전체 상태를 담는다."""

    header: MapHeader
    tracks: list[DetectionTrack]


class EndSituationResponse(TypedDict):
    """CCTV가 처리한 요청의 두 식별자와 처리 결과를 담는다."""

    request_id: str
    situation_id: int
    success: bool
    message: str


def _reject_constant(token: str) -> None:
    """표준 JSON에서 지원하지 않는 비유한 숫자 표기를 거부한다."""
    raise ValueError(f"허용되지 않는 숫자 표기입니다: {token}")


def _finite_float(token: str) -> float:
    """지수 표기가 파이썬에서 무한대로 변환되는 경우도 거부한다."""
    number = float(token)
    if not isfinite(number):
        raise ValueError(f"유한하지 않은 숫자입니다: {token}")
    return number


def _object(value: object, field: str) -> dict:
    if not isinstance(value, dict):
        raise ValueError(f"{field}는 JSON 객체여야 합니다.")
    return value


def _array(value: object, field: str) -> list:
    if not isinstance(value, list):
        raise ValueError(f"{field}는 JSON 배열이어야 합니다.")
    return value


def _integer(value: object, field: str, minimum: int, maximum: int) -> int:
    # 파이썬에서는 불리언도 정수 계열이므로 실제 정수 타입인지 확인한다.
    if type(value) is not int or not minimum <= value <= maximum:
        raise ValueError(f"{field}는 {minimum}부터 {maximum} 사이의 정수여야 합니다.")
    return value


def _number(value: object, field: str) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"{field}는 유한한 숫자여야 합니다.")
    try:
        number = float(value)
    except OverflowError as error:
        raise ValueError(f"{field}는 표현할 수 있는 숫자 범위를 넘어섰습니다.") from error
    if not isfinite(number):
        raise ValueError(f"{field}는 유한한 숫자여야 합니다.")
    return number


def _boolean(value: object, field: str) -> bool:
    if type(value) is not bool:
        raise ValueError(f"{field}는 불리언이어야 합니다.")
    return value


def _decode_object(data: str) -> dict:
    # 소수, 지수, 특수 숫자 표기를 파싱 단계에서 검사한다.
    return _object(
        json.loads(data, parse_float=_finite_float, parse_constant=_reject_constant),
        "메시지",
    )


def _validate_stamp(value: object, field: str) -> None:
    stamp = _object(value, field)
    _integer(stamp.get("sec"), f"{field}.sec", -(1 << 31), (1 << 31) - 1)
    _integer(stamp.get("nanosec"), f"{field}.nanosec", 0, 999_999_999)


def _validate_header(value: object, field: str) -> None:
    header = _object(value, field)
    _validate_stamp(header.get("stamp"), f"{field}.stamp")
    if header.get("frame_id") != "map":
        raise ValueError(f"{field}.frame_id는 map이어야 합니다.")


def _validate_point(value: object, field: str) -> None:
    point = _object(value, field)
    _number(point.get("x"), f"{field}.x")
    _number(point.get("y"), f"{field}.y")
    if _number(point.get("z"), f"{field}.z") != 0.0:
        raise ValueError(f"{field}.z는 2차원 지도 규격에 따라 0이어야 합니다.")


def validate_situation_id(value: object) -> int:
    """상황 식별자에 허용된 정수 범위를 검사한다."""
    return _integer(value, "situation_id", 0, MAX_JSON_ID)


def validate_request_id(value: object) -> str:
    """요청 식별자가 UUID인지 확인하고 원래 표기를 유지한다."""
    if not isinstance(value, str):
        raise ValueError("request_id는 UUID 문자열이어야 합니다.")
    try:
        UUID(value)
    except ValueError as error:
        raise ValueError("request_id가 유효한 UUID 형식이 아닙니다.") from error
    return value


def _validate_track(value: object, field: str) -> None:
    track = _object(value, field)
    _integer(track.get("situation_id"), f"{field}.situation_id", 0, MAX_JSON_ID)
    _integer(track.get("global_id"), f"{field}.global_id", 0, MAX_JSON_ID)
    _validate_point(track.get("position"), f"{field}.position")
    _boolean(track.get("position_valid"), f"{field}.position_valid")
    _validate_stamp(track.get("last_seen"), f"{field}.last_seen")
    _integer(track.get("tracking_state"), f"{field}.tracking_state", TRACKING, LOST)
    confidence = _number(track.get("confidence"), f"{field}.confidence")
    if not 0.0 <= confidence <= 1.0:
        raise ValueError(f"{field}.confidence는 0부터 1 사이여야 합니다.")

    # 경로의 각 점은 관측 시각과 지도 기준을 자체적으로 갖는다.
    for index, path_value in enumerate(_array(track.get("path"), f"{field}.path")):
        path_field = f"{field}.path[{index}]"
        path_point = _object(path_value, path_field)
        _validate_header(path_point.get("header"), f"{path_field}.header")
        _validate_point(path_point.get("point"), f"{path_field}.point")


def decode_detection(data: str) -> DetectionSnapshot:
    """배열 전체를 검증한 뒤 원래 좌표와 추적 상태를 전달한다."""
    snapshot = _decode_object(data)
    _validate_header(snapshot.get("header"), "header")
    for index, track in enumerate(_array(snapshot.get("tracks"), "tracks")):
        _validate_track(track, f"tracks[{index}]")
    return cast(DetectionSnapshot, snapshot)


def decode_end_response(data: str) -> EndSituationResponse:
    """종료 응답 식별자, 성공 여부, 설명의 형식을 검사한다."""
    response = _decode_object(data)
    validate_request_id(response.get("request_id"))
    validate_situation_id(response.get("situation_id"))
    _boolean(response.get("success"), "success")
    if not isinstance(response.get("message"), str):
        raise ValueError("message는 문자열이어야 합니다.")
    return cast(EndSituationResponse, response)
