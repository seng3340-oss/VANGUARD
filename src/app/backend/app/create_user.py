"""관제 운영자가 터미널에서 계정을 등록한다."""
import asyncio
import secrets
from getpass import getpass

from pymongo.errors import DuplicateKeyError

from app.database.mongo import connect_mongo
from app.routers.auth import password_hash


async def main():
    username = input("아이디: ").strip()
    password = getpass("비밀번호 (12~256자): ")
    if not 1 <= len(username) <= 100 or not 12 <= len(password) <= 256:
        raise SystemExit("아이디 또는 비밀번호 길이를 확인하세요.")
    if password != getpass("비밀번호 확인: "):
        raise SystemExit("비밀번호가 일치하지 않습니다.")
    salt = secrets.token_bytes(16)
    async with connect_mongo() as client:
        users = client.get_default_database(default="vanguard").user_info
        try:
            await users.insert_one({"_id": username, "salt": salt, "password_hash": password_hash(password, salt)})
        except DuplicateKeyError:
            raise SystemExit("이미 등록된 아이디입니다.") from None
    print("계정을 등록했습니다.")


if __name__ == "__main__":
    asyncio.run(main())
