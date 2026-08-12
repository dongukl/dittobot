"""
조그 - jog_server(:8020) 프록시 + 서버 자체의 기동/정지.

jog_server는 DSR_ROBOT2에 붙어 movej를 직접 쏘는 프로세스라 로봇 슬롯을 점유한다.
녹화/재현/task_executor 실행 중에는 기동 요청이 409로 거부된다(그 반대도 마찬가지).

응답 모양은 jog_server가 주는 그대로 통과시킨다. 여기서 형태를 바꾸면 로봇 쪽
리밋/enabled 상태와 UI 표시가 어긋날 수 있다.
"""

import json
import socket
import subprocess
import time
import urllib.error
import urllib.request
from typing import Any, Dict, List, Optional
from urllib.parse import urlparse

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel

from ..process_manager import RobotBusy, manager
from ..ros_env import load_config

router = APIRouter()

TIMEOUT_SEC = 15.0  # movej는 이동이 끝날 때까지(mwait) 응답하지 않는다

# colcon install 레이아웃(install/<pkg>/lib/<pkg>/<exe>)이 고정이라 이 문자열로
# jog_server 실행 파일만 정확히 골라낼 수 있다. ui_server 등 다른 프로세스의
# 커맨드라인에는 안 들어간다.
JOG_SERVER_PROC_PATTERN = "ditto_system/lib/ditto_system/jog_server"
ORPHAN_KILL_WAIT_SEC = 6.0


class EnableRequest(BaseModel):
    workspace_cleared: bool = False
    estop_ready: bool = False
    acknowledge_direct_motion: bool = False
    operator_id: str = "pendant"


class MoveJRequest(BaseModel):
    target_joint_positions_deg: List[float]


def _base_url() -> str:
    return load_config()["jog_server_url"].rstrip("/")


def _call(path: str, payload: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    url = _base_url() + path
    data = None
    headers = {}
    if payload is not None:
        data = json.dumps(payload).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers, method="POST" if data else "GET")
    try:
        with urllib.request.urlopen(req, timeout=TIMEOUT_SEC) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        body = e.read().decode("utf-8", "replace")
        try:
            detail = json.loads(body).get("detail", body)
        except json.JSONDecodeError:
            detail = body
        raise HTTPException(e.code, detail)
    except (urllib.error.URLError, OSError, TimeoutError) as e:
        raise HTTPException(
            503,
            f"조그 서버({_base_url()})에 연결할 수 없습니다. 조그 서버를 먼저 켜세요. ({e})",
        )


@router.get("/status")
def status():
    running = manager.robot.is_running() and manager.robot.exe == "jog_server"
    if not running:
        return {
            "server_running": False,
            "enabled": False,
            "detail": "조그 서버가 실행 중이 아닙니다.",
            "joint_positions_deg": None,
            "occupied_by": manager.robot.meta.get("label") if manager.robot.is_running() else None,
        }
    payload = _call("/status")
    payload["server_running"] = True
    return payload


def _host_port() -> tuple:
    parsed = urlparse(_base_url())
    return parsed.hostname or "127.0.0.1", parsed.port or 8020


def _port_busy() -> bool:
    host, port = _host_port()
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.settimeout(1.0)
        return sock.connect_ex((host, port)) == 0


def _is_jog_server_pid(pid: str) -> bool:
    """정말 jog_server 실행 파일을 돌리는 프로세스인지 /proc으로 재확인한다.

    pgrep -f는 커맨드라인에 그 문자열이 "들어있기만" 해도 잡는다 - 예를 들어
    같은 경로를 인자로 언급하는 편집기/셸 명령도 걸린다. 로봇에 붙은
    프로세스를 죽이는 코드라 여기서 한 번 더 좁힌다: argv 중 하나가 실제로
    그 실행 파일 경로여야 한다.
    """
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            argv = [a for a in f.read().decode("utf-8", "replace").split("\0") if a]
    except OSError:
        return False
    return any(a.endswith(JOG_SERVER_PROC_PATTERN) for a in argv)


def _orphan_pids() -> List[str]:
    """프로세스 매니저가 모르는(고아) jog_server의 PID들."""
    try:
        result = subprocess.run(
            ["pgrep", "-f", JOG_SERVER_PROC_PATTERN], capture_output=True, text=True
        )
    except OSError:
        return []
    return [pid for pid in result.stdout.split() if pid.strip() and _is_jog_server_pid(pid)]


def _reclaim_port() -> bool:
    """이전 세션에서 남은 jog_server가 포트를 붙들고 있으면 정리한다.

    왜 필요한가: ManagedProcess는 자식을 start_new_session=True로 띄운다(프로세스
    그룹째 종료하려고). 그래서 UI 서버만 재시작하면 예전 jog_server는 고아로
    살아남아 :8020을 계속 점유하고, 새 ProcessManager는 그 존재를 모른 채 슬롯이
    비었다고 판단해 새 jog_server를 띄운다 -> 새 프로세스는 bind에서 Errno 98로
    즉시 죽는다. UI에서는 "서버 시작을 눌렀는데 저절로 꺼짐"으로만 보였다.

    UI에는 이 고아를 끌 수단이 없다('서버 정지' 버튼은 매니저가 소유한 서버가
    running일 때만 나온다). 그래서 시작 요청을 받은 이 자리에서 정리한다.
    포트를 잡고 있는 게 우리 jog_server가 아니면 아무것도 죽이지 않고 알린다.
    """
    if not _port_busy():
        return False

    host, port = _host_port()
    pids = _orphan_pids()
    if not pids:
        raise HTTPException(
            409,
            f"{host}:{port}를 조그 서버가 아닌 다른 프로세스가 점유하고 있습니다. "
            f"'ss -ltnp | grep {port}'로 확인 후 정리하세요.",
        )

    print(f"[jog] 이전 세션의 jog_server(pid {', '.join(pids)})가 {host}:{port}를 "
          f"점유 중 - 정리하고 새로 시작합니다.")
    subprocess.run(["kill"] + pids, check=False)

    deadline = time.time() + ORPHAN_KILL_WAIT_SEC
    while time.time() < deadline:
        if not _port_busy():
            return True
        time.sleep(0.2)

    subprocess.run(["kill", "-9"] + pids, check=False)
    deadline = time.time() + ORPHAN_KILL_WAIT_SEC
    while time.time() < deadline:
        if not _port_busy():
            return True
        time.sleep(0.2)

    raise HTTPException(
        409,
        f"이전 조그 서버(pid {', '.join(pids)})를 정리하지 못해 {host}:{port}가 "
        f"계속 점유 중입니다. 터미널에서 직접 종료한 뒤 다시 시도하세요.",
    )


@router.post("/server/start")
def start_server():
    if manager.robot.is_running() and manager.robot.exe == "jog_server":
        return manager.robot.status()
    try:
        manager.require_free()
    except RobotBusy as e:
        raise HTTPException(409, str(e))
    reclaimed = _reclaim_port()
    # 조그 서버 자체는 작업 이력이 아니므로 run_log에 남기지 않는다
    payload = manager.start_robot(
        "jog_server", [], kind="jog", label="수동 조그", log_run=False
    )
    payload["reclaimed_orphan"] = reclaimed
    return payload


@router.post("/server/stop")
def stop_server():
    return manager.stop_robot()


@router.post("/enable")
def enable(req: EnableRequest):
    if not (req.workspace_cleared and req.estop_ready and req.acknowledge_direct_motion):
        raise HTTPException(400, "안전 확인 3가지를 모두 체크해야 조그를 켤 수 있습니다.")
    return _call("/enable", req.model_dump())


@router.post("/movej")
def movej(req: MoveJRequest):
    if len(req.target_joint_positions_deg) != 6:
        raise HTTPException(400, "target_joint_positions_deg는 길이 6이어야 합니다.")
    return _call("/movej", req.model_dump())


@router.post("/stop")
def stop():
    return _call("/stop", {})
