"""
server.py

Ditto Pendant UI 백엔드 진입점.

    ros2 run ditto_ui ui_server            # http://127.0.0.1:8010
    ros2 run ditto_ui ui_server --host 0.0.0.0 --port 8010

이 프로세스는 rclpy를 초기화하지 않는다. 로봇과 관련된 모든 일은
process_manager가 띄우는 ditto_system 서브프로세스와 jog_server(:8020)가 한다.
"""

import argparse
import os
from contextlib import asynccontextmanager

from fastapi import FastAPI, HTTPException, Request
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse
from fastapi.staticfiles import StaticFiles

from .paths import WEB_DIR, WS_ROOT, ensure_dirs
from .process_manager import RobotBusy, manager
from .routers import gripper, jog, pipeline, skills, status, system, task, workcell
from .runtime_bus import bus

DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 8010


class NoCacheStaticFiles(StaticFiles):
    """프론트를 소스 트리에서 직접 서빙하기 때문에 편집이 즉시 보여야 한다.

    기본 StaticFiles는 ETag/Last-Modified만 주는데, 브라우저는 ES 모듈을 공격적으로
    캐시해서 F5를 눌러도 옛 모듈을 그대로 쓴다(하드 새로고침을 해야 갱신됨).
    no-cache는 '캐시하지 말라'가 아니라 '쓰기 전에 매번 서버에 물어보라'는 뜻이라,
    안 바뀐 파일은 304로 끝나고 바뀐 파일만 다시 내려간다.
    """

    async def get_response(self, path: str, scope):
        response = await super().get_response(path, scope)
        response.headers["Cache-Control"] = "no-cache, must-revalidate"
        return response


@asynccontextmanager
async def lifespan(app: FastAPI):
    ensure_dirs()
    bus.start()
    yield
    bus.stop()
    # 백엔드가 내려갈 때 로봇을 잡고 있는 프로세스를 남겨두면 다음 기동에서
    # 슬롯이 막히고 하드웨어도 물려 있다. 반드시 정리한다.
    manager.stop_robot()
    manager.stop_voice()


def create_app() -> FastAPI:
    app = FastAPI(title="Ditto Pendant UI", version="0.1.0", lifespan=lifespan)

    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_methods=["*"],
        allow_headers=["*"],
    )

    @app.exception_handler(RobotBusy)
    async def robot_busy_handler(request: Request, exc: RobotBusy):
        return JSONResponse(
            status_code=409,
            content={"detail": str(exc), "occupied_by": exc.exe, "label": exc.label},
        )

    app.include_router(status.router, prefix="/api/status", tags=["status"])
    app.include_router(workcell.router, prefix="/api/workcell", tags=["workcell"])
    app.include_router(skills.router, prefix="/api/skills", tags=["skills"])
    app.include_router(pipeline.router, prefix="/api/pipeline", tags=["pipeline"])
    app.include_router(task.router, prefix="/api/task", tags=["task"])
    app.include_router(jog.router, prefix="/api/jog", tags=["jog"])
    app.include_router(gripper.router, prefix="/api/gripper", tags=["gripper"])
    app.include_router(system.router, prefix="/api/system", tags=["system"])

    # SSE는 화면 전체가 쓰는 공용 스트림이라 짧은 경로로도 노출한다
    app.add_api_route("/api/events", status.events, methods=["GET"], tags=["status"])

    @app.get("/api/health")
    def health():
        return {"ok": True, "workspace": WS_ROOT, "web_dir": WEB_DIR}

    if os.path.isdir(WEB_DIR):
        # /api/* 라우터를 먼저 등록한 뒤 "/"에 정적 프론트를 마운트해야 경로가 안 겹친다
        app.mount("/", NoCacheStaticFiles(directory=WEB_DIR, html=True), name="web")
    else:
        @app.get("/")
        def missing_web():
            raise HTTPException(500, f"정적 프론트 디렉터리를 찾을 수 없습니다: {WEB_DIR}")

    return app


def main():
    parser = argparse.ArgumentParser(description="Ditto Pendant UI 백엔드")
    parser.add_argument("--host", default=os.environ.get("DITTO_UI_HOST", DEFAULT_HOST))
    parser.add_argument(
        "--port", type=int, default=int(os.environ.get("DITTO_UI_PORT", DEFAULT_PORT))
    )
    parser.add_argument("--reload", action="store_true", help="개발용 자동 리로드")
    args = parser.parse_args()

    import uvicorn

    print(f"[ditto_ui] workspace : {WS_ROOT}")
    print(f"[ditto_ui] web       : {WEB_DIR}")
    print(f"[ditto_ui] listening : http://{args.host}:{args.port}/")
    uvicorn.run(
        "ditto_ui.server:create_app" if args.reload else create_app(),
        factory=args.reload,
        host=args.host,
        port=args.port,
        reload=args.reload,
        log_level="info",
        # /api/events는 클라이언트가 붙어 있는 한 끝나지 않는 SSE 요청이다.
        # uvicorn의 graceful shutdown은 "열린 연결이 닫히기를 기다린 뒤" lifespan
        # shutdown을 부르므로, 이 값이 없으면 브라우저 탭 하나 때문에 Ctrl+C로
        # 서버가 영원히 안 죽는다 (실측: SIGINT 후 10초+ 생존).
        timeout_graceful_shutdown=3,
    )


if __name__ == "__main__":
    main()
