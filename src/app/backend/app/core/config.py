import os
from pathlib import Path

from dotenv import dotenv_values


# config.py의 경로를 기준으로 core/와 app/의 상위인 backend/를 찾는다.
# 서버를 어느 작업 디렉터리에서 실행해도 같은 backend/.env를 읽는다.
ENV_FILE = Path(__file__).resolve().parents[2] / ".env"


def get_mongo_config() -> tuple[str, str, str]:
    # .env를 사전으로 읽고 운영체제 환경 변수를 나중에 합친다.
    # 같은 키가 양쪽에 있으면 실행 환경에서 명시한 값이 우선한다.
    values = {**dotenv_values(ENV_FILE), **os.environ}

    # URI에는 접속 주소와 연결 옵션을 담고, 사용자 이름과 비밀번호는 별도로 읽는다.
    uri = values.get("MONGODB_URI")
    username = values.get("MONGODB_USERNAME")
    password = values.get("MONGODB_PASSWORD")

    # 값이 누락되거나 비어 있으면 MongoDB 클라이언트를 만들기 전에 시작을 중단한다.
    # 오류 메시지에는 필요한 키 이름만 표시해 연결 정보와 비밀번호를 보호한다.
    if not uri or not username or not password:
        raise RuntimeError(
            "Set MONGODB_URI, MONGODB_USERNAME, and MONGODB_PASSWORD "
            "in the backend .env or environment."
        )

    return uri, username, password
