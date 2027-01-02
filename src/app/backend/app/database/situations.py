"""MongoDB 상황 이력 규격과 설치 명령. 실행할 때만 새 컬렉션과 인덱스를 추가한다."""

import asyncio

from pymongo import ASCENDING, DESCENDING, IndexModel
from pymongo.asynchronous.database import AsyncDatabase
from pymongo.errors import CollectionInvalid, OperationFailure

from app.database.mongo import connect_mongo

STATUSES = ("DETECTED", "REPORT_PENDING", "CONFIRMED", "END_PENDING", "ENDED")


def object_schema(fields: dict) -> dict:
    """값이 아직 없는 필드도 명시적으로 null을 넣어 누락과 미확정을 구별한다."""
    return {
        "bsonType": "object", "required": list(fields), "additionalProperties": False,
        "properties": fields,
    }


# ROS의 시각을 Date 한 개로 바꾸면 마지막 세 자리보다 정밀한 정보가 사라진다.
# 좌표는 원본의 초와 나노초를 보존하고, 버튼 처리 시각은 서버 UTC의 Date로 둔다.
STAMP = object_schema({
    "sec": {"bsonType": "int"},
    "nanosec": {"bsonType": "int", "minimum": 0, "maximum": 999_999_999},
})
POSITION = object_schema({
    "frameId": {"bsonType": "string", "minLength": 1},
    "stamp": STAMP,
    "x": {"bsonType": "double"}, "y": {"bsonType": "double"}, "z": {"bsonType": "double"},
})
TEXT = {"bsonType": "string", "minLength": 1}
OPTIONAL_TEXT = {"bsonType": ["string", "null"], "minLength": 1}
DATE = {"bsonType": "date"}
OPTIONAL_DATE = {"bsonType": ["date", "null"]}

# 서비스가 거절한 원점이나 유실된 응답의 기본값을 실제 위치로 기록하지 않는다.
# 성공 여부에 따라 번호, 시각, 좌표가 하나의 상태 변경에서 완성되도록 강제한다.
SCHEMA = object_schema({
    "_id": TEXT, "dataId": TEXT,
    "rosSituationId": {"bsonType": "long", "minimum": 0, "maximum": (1 << 53) - 1},
    "cameraId": OPTIONAL_TEXT, "recordingId": OPTIONAL_TEXT,
    "status": {"enum": list(STATUSES)},
    "detectedAt": DATE, "lastDetectionReceivedAt": DATE,
    "requestedAt": OPTIONAL_DATE, "confirmedAt": OPTIONAL_DATE, "endedAt": OPTIONAL_DATE,
    "finalPosition": {"oneOf": [POSITION, {"bsonType": "null"}]},
    "endRequestId": OPTIONAL_TEXT, "lastError": OPTIONAL_TEXT, "updatedAt": DATE,
})

# 상태와 시각의 관련 규칙은 일반 MongoDB 필터로 표현한다. 오탐을 직접 종료한 경우에는
# endedAt이 있어도 confirmedAt과 finalPosition은 둘 다 null일 수 있다.
VALIDATOR = {"$and": [
    {"$jsonSchema": SCHEMA},
    {"$or": [
        {"status": "ENDED", "endedAt": {"$type": "date"}},
        {"status": {"$ne": "ENDED"}, "endedAt": None},
    ]},
    {"$or": [
        {"status": {"$in": ["END_PENDING", "ENDED"]}, "endRequestId": {"$type": "string"}},
        {"status": {"$nin": ["END_PENDING", "ENDED"]}, "endRequestId": None},
    ]},
    {"$or": [
        {"status": {"$in": ["DETECTED", "REPORT_PENDING", "END_PENDING", "ENDED"]},
         "confirmedAt": None, "finalPosition": None},
        {"status": {"$in": ["CONFIRMED", "END_PENDING", "ENDED"]},
         "requestedAt": {"$type": "date"}, "confirmedAt": {"$type": "date"},
         "finalPosition": {"$type": "object"}},
    ]},
    {"$or": [{"status": {"$ne": "REPORT_PENDING"}}, {"requestedAt": {"$type": "date"}}]},
]}

INDEXES = [
    # ROS ID를 세션이나 카메라 밖에서 전역 고유 번호로 가정하지 않는다.
    IndexModel([("dataId", ASCENDING), ("cameraId", ASCENDING), ("rosSituationId", ASCENDING)], unique=True),
    IndexModel([("dataId", ASCENDING), ("detectedAt", ASCENDING)]),
    IndexModel([("status", ASCENDING), ("updatedAt", DESCENDING)]),
]


async def install(database: AsyncDatabase) -> None:
    """처음 설정하는 환경에서 실행한다. 기존 문서나 다른 컬렉션은 수정하지 않는다."""
    try:
        await database.create_collection("situations", validator=VALIDATOR,
                                         validationLevel="strict", validationAction="error")
    except (CollectionInvalid, OperationFailure) as error:
        if isinstance(error, OperationFailure) and error.code != 48:
            raise
        # 기존 운영 규칙이 다르면 다른 버전의 서버가 사용 중일 수 있다. 이 경우에는
        # 자동 변경하지 않고 배포자가 두 버전의 필드 차이를 확인하게 한다.
        if (await database.situations.options()).get("validator") != VALIDATOR:
            raise RuntimeError("기존 situations 컬렉션의 검증 규칙이 현재 버전과 다릅니다.") from error
    await database.situations.create_indexes(INDEXES)


async def main() -> None:
    async with connect_mongo() as client:
        db = client.get_default_database(default="vanguard")
        if db.name != "vanguard":
            raise RuntimeError("설치 대상 DB 이름을 확인하세요. 이번 작업 대상은 vanguard입니다.")
        await install(db)
        options = await db.situations.options()
        if options.get("validator") != VALIDATOR:
            raise RuntimeError("상황 문서 검증 규칙이 일치하지 않습니다.")
        print("DB:", db.name, "컬렉션: situations", "문서 수:", await db.situations.count_documents({}))
        indexes = await db.situations.list_indexes()
        for index in await indexes.to_list():
            print(index["name"], "unique" if index.get("unique") else "")


if __name__ == "__main__":
    asyncio.run(main())
