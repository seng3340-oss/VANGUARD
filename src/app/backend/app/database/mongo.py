from collections.abc import AsyncIterator
from contextlib import asynccontextmanager

from pymongo import AsyncMongoClient

from app.core.config import get_mongo_config


@asynccontextmanager
async def connect_mongo() -> AsyncIterator[AsyncMongoClient]:
    uri, username, password = get_mongo_config()

    # 클라이언트 하나의 연결 풀을 서버가 실행되는 동안 여러 요청에서 재사용한다.
    # 인증 정보를 별도 인자로 넘기므로 사용자 이름이나 비밀번호를 URI에 조립할 필요가 없다.
    # serverSelectionTimeoutMS는 사용할 MongoDB 서버를 고르는 대기 시간의 한도다.
    # tz_aware=True는 BSON 날짜에 시간대 정보를 붙여 화면에서 정확한 시각으로 변환할 수 있게 한다.
    async with AsyncMongoClient(
        uri, username=username, password=password, serverSelectionTimeoutMS=5000, tz_aware=True
    ) as client:
        # 클라이언트 생성만으로는 실제 명령이 성공하는지 알 수 없으므로 시작 중 ping을 보낸다.
        # ping을 완료해야 아래 yield까지 도달해 FastAPI가 이 클라이언트로 요청을 처리할 수 있다.
        await client.admin.command("ping")

        # yield 동안 호출자가 클라이언트를 사용한다. 정상 종료나 예외로 async with를 벗어나면
        # 클라이언트가 닫히고 연결 풀이 정리된다. 시작 중 ping이 실패할 때도 같은 정리 절차를 탄다.
        yield client
