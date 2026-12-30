from datetime import datetime

from pydantic import BaseModel, Field


# MongoDB 문서에서 관제 화면의 AMR 카드에 필요한 값만 JSON 응답으로 변환한다.
class RobotStatus(BaseModel):
    # MongoDB에서 읽을 때는 문서의 _id를 받고 API 응답에는 robot이라는 이름으로 내보낸다.
    robot: str = Field(validation_alias="_id")

    # 상태 값이 아직 저장되지 않았거나 문서에 필드가 없으면 화면에서 미수신으로 표시할 수 있게 null을 보낸다.
    task: str | None = None

    # 배터리 값은 백분율로 전달하며 허용 범위는 0부터 100까지다. 0%도 유효한 값이다.
    batteryPct: float | None = Field(default=None, ge=0, le=100)

    # 저장된 갱신 시각은 ISO 8601 문자열로 직렬화되어 브라우저가 화면 표시 형식으로 바꿀 수 있다.
    updatedAt: datetime | None = None

    # 영상 연결 상태다. true는 연결, false는 수신 중단, null은 상태 미수신을 나타낸다.
    videoConnected: bool | None = None
