"""상태 - .runtime 상태 파일, 카메라 프레임, 프로세스 슬롯, 정지 버튼."""

import asyncio
import json
import os

from fastapi import APIRouter, HTTPException, Query, Request
from fastapi.responses import FileResponse, StreamingResponse

from ..paths import COORDS_FRAME_JPG, FRAME_JPG
from ..process_manager import manager
from ..runtime_bus import bus

router = APIRouter()


@router.get("")
def get_status():
    return bus.snapshot()


@router.get("/frame.jpg")
def get_frame(kind: str = Query("frame", pattern="^(frame|coords)$")):
    path = FRAME_JPG if kind == "frame" else COORDS_FRAME_JPG
    if not os.path.isfile(path):
        raise HTTPException(404, "아직 저장된 프레임이 없습니다.")
    # 프론트가 캐시버스터를 붙여 반복 요청하므로 캐시를 막는다
    return FileResponse(
        path,
        media_type="image/jpeg",
        headers={"Cache-Control": "no-store, max-age=0"},
    )


@router.get("/process")
def get_process(log_tail: int = 40):
    return {
        "robot": manager.robot.status(log_tail=log_tail),
        "voice": manager.voice.status(log_tail=log_tail),
    }


@router.post("/stop")
def stop_robot():
    """상단 STOP 버튼. 로봇 슬롯 프로세스 그룹에 SIGINT -> TERM -> KILL."""
    return manager.stop_robot()


@router.get("/events")
async def events(request: Request):
    """SSE. 스냅샷 version이 올라갈 때만 전송하고, 15초마다 heartbeat.

    루프를 끊는 조건이 둘이다.
      - request.is_disconnected(): 탭을 닫거나 새로고침한 경우. 이걸 안 보면
        죽은 연결마다 제너레이터가 남아 계속 폴링한다.
      - bus.is_stopping(): 종료 중이면 더 보내지 않는다. 다만 uvicorn은 "열린
        연결이 닫히기를 기다린 뒤" lifespan shutdown을 부르므로 이 조건만으로는
        Ctrl+C가 풀리지 않는다. 그쪽은 server.py의 timeout_graceful_shutdown이
        담당하고, 여기서는 종료 중 불필요한 전송을 막는 역할만 한다.
    """

    async def gen():
        last_version = -1
        last_beat = 0.0
        while not bus.is_stopping():
            if await request.is_disconnected():
                break
            snap = bus.snapshot()
            version = snap.get("version", 0)
            now = asyncio.get_event_loop().time()
            if version != last_version:
                last_version = version
                last_beat = now
                yield f"data: {json.dumps(snap, default=str)}\n\n"
            elif now - last_beat > 15:
                last_beat = now
                yield ": heartbeat\n\n"
            await asyncio.sleep(0.25)

    return StreamingResponse(
        gen(),
        media_type="text/event-stream",
        headers={"Cache-Control": "no-store", "X-Accel-Buffering": "no"},
    )
