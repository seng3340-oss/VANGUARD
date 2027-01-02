"""관제 계정 인증과 만료 가능한 서버 측 세션."""
import asyncio
import hashlib
import secrets
from datetime import datetime, timedelta, timezone

from fastapi import APIRouter, HTTPException, Request, Response
from pydantic import BaseModel, Field, SecretStr
from starlette.requests import HTTPConnection

router = APIRouter(prefix="/api/auth", tags=["Auth"])
COOKIE = "vanguard_session"
SESSION_AGE = 8 * 3600


def password_hash(password: str, salt: bytes) -> bytes:
    return hashlib.scrypt(password.encode(), salt=salt, n=2**15, r=8, p=1, maxmem=64 << 20)


def database(connection: HTTPConnection):
    return connection.state.mongo_client.get_default_database(default="vanguard")


def session_key(connection: HTTPConnection) -> str | None:
    token = connection.cookies.get(COOKIE, "")
    if len(token) != 64 or not token.isascii():
        return None
    return hashlib.sha256(token.encode()).hexdigest()


async def current_session(connection: HTTPConnection):
    key = session_key(connection)
    if key:
        return await database(connection).user_sessions.find_one({
            "_id": key, "expires_at": {"$gt": datetime.now(timezone.utc)},
        })
    return None


async def require_user(request: Request):
    if request.method == "POST":
        check_origin(request)
    if not await current_session(request):
        raise HTTPException(401, "로그인이 필요합니다.")


def check_origin(request: Request):
    origin = request.headers.get("origin")
    if origin and origin not in request.app.state.frontend_origins:
        raise HTTPException(403, "허용되지 않은 요청입니다.")


class Credentials(BaseModel):
    username: str = Field(min_length=1, max_length=100)
    password: SecretStr = Field(min_length=1, max_length=256)


@router.post("/login")
async def login(body: Credentials, request: Request, response: Response):
    check_origin(request)
    db = database(request)
    user = await db.user_info.find_one({"_id": body.username})
    digest = await asyncio.to_thread(password_hash, body.password.get_secret_value(),
                                     user["salt"] if user else bytes(16))
    if not secrets.compare_digest(digest, user["password_hash"] if user else bytes(64)) or not user:
        raise HTTPException(401, "아이디 또는 비밀번호를 확인하세요.")
    token = secrets.token_hex(32)
    await db.user_sessions.insert_one({
        "_id": hashlib.sha256(token.encode()).hexdigest(), "username": body.username,
        "expires_at": datetime.now(timezone.utc) + timedelta(seconds=SESSION_AGE),
    })
    response.set_cookie(COOKIE, token, max_age=SESSION_AGE, httponly=True, samesite="lax",
                        secure=request.url.scheme == "https" or request.headers.get("origin", "").startswith("https://"))
    response.headers["Cache-Control"] = "no-store"
    return {"username": body.username}


@router.get("/session")
async def session(request: Request, response: Response):
    record = await current_session(request)
    if not record:
        raise HTTPException(401, "로그인이 필요합니다.")
    response.headers["Cache-Control"] = "no-store"
    return {"username": record["username"]}


@router.post("/logout")
async def logout(request: Request, response: Response):
    check_origin(request)
    key = session_key(request)
    if key:
        await database(request).user_sessions.delete_one({"_id": key})
    response.delete_cookie(COOKIE)
    return {"ok": True}
