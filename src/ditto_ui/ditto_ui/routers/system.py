"""시스템 - 음성 노드 제어, ROS 환경 설정 조회/저장, 진단."""

import os
import shutil
import subprocess
from typing import Any, Dict

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel

from .. import ros_env
from ..paths import (
    CANONICAL_DIR,
    RUNTIME_DIR,
    SKILLS_ROOT,
    TASKS_DIR,
    WEB_DIR,
    WS_ROOT,
)
from ..process_manager import manager

router = APIRouter()


class ConfigPatch(BaseModel):
    values: Dict[str, Any]


# --- 음성 (get_keyword) ---
@router.post("/voice/start")
def voice_start():
    return manager.ensure_voice_running()


@router.post("/voice/stop")
def voice_stop():
    return manager.stop_voice()


@router.get("/voice")
def voice_status():
    return manager.voice.status()


# --- 설정 ---
@router.get("/config")
def get_config():
    return ros_env.summary()


@router.put("/config")
def put_config(patch: ConfigPatch):
    unknown = [k for k in patch.values if k not in ros_env.DEFAULTS]
    if unknown:
        raise HTTPException(400, f"알 수 없는 설정 항목: {', '.join(unknown)}")
    try:
        saved = ros_env.save_config(patch.values)
    except ros_env.ConfigInvalid as e:
        raise HTTPException(400, str(e))
    return {"saved": True, "config": saved, "note": "다음에 띄우는 프로세스부터 적용됩니다."}


@router.post("/config/reset")
def reset_config(patch: ConfigPatch):
    """지정한 키를 기본값으로 되돌린다 (모션 튜닝을 헤맸을 때의 탈출구)."""
    unknown = [k for k in patch.values if k not in ros_env.DEFAULTS]
    if unknown:
        raise HTTPException(400, f"알 수 없는 설정 항목: {', '.join(unknown)}")
    defaults = {k: ros_env.DEFAULTS[k] for k in patch.values}
    saved = ros_env.save_config(defaults)
    return {"saved": True, "config": saved, "note": "기본값으로 되돌렸습니다."}


@router.get("/paths")
def get_paths():
    entries = {
        "workspace": WS_ROOT,
        "skills": SKILLS_ROOT,
        "canonical": CANONICAL_DIR,
        "runtime": RUNTIME_DIR,
        "tasks": TASKS_DIR,
        "web": WEB_DIR,
    }
    return {
        "paths": [
            {"key": k, "path": v, "exists": os.path.isdir(v)} for k, v in entries.items()
        ]
    }


@router.get("/diagnostics")
def diagnostics():
    """UI가 기대하는 것들이 실제로 있는지 한 번에 확인한다."""
    cfg = ros_env.load_config()
    checks = []

    def add(name: str, ok: bool, detail: str):
        checks.append({"name": name, "ok": ok, "detail": detail})

    add("워크스페이스", os.path.isdir(WS_ROOT), WS_ROOT)
    add(
        "install/setup.bash",
        os.path.isfile(os.path.join(WS_ROOT, "install", "setup.bash")),
        "colcon build 후 생성됩니다.",
    )
    add(
        "cobot_ws (DSR_ROBOT2)",
        os.path.isfile(os.path.join(cfg["cobot_ws"], "install", "setup.bash")),
        cfg["cobot_ws"],
    )
    add("ros2 실행파일", shutil.which("ros2") is not None, shutil.which("ros2") or "PATH에 없음")
    add("canonical 스킬 디렉터리", os.path.isdir(CANONICAL_DIR), CANONICAL_DIR)
    add("정적 프론트", os.path.isdir(WEB_DIR), WEB_DIR)

    ros_nodes = []
    try:
        result = subprocess.run(
            ["bash", "-lc", f"{ros_env.build_setup_cmd(cfg)} && ros2 node list"],
            capture_output=True,
            text=True,
            timeout=8,
        )
        ros_nodes = [n for n in result.stdout.splitlines() if n.strip()]
        add(
            "ROS2 그래프",
            bool(ros_nodes),
            f"{len(ros_nodes)}개 노드" if ros_nodes else "노드 없음 (브링업 미실행)",
        )
    except (subprocess.TimeoutExpired, OSError) as e:
        add("ROS2 그래프", False, f"조회 실패: {e}")

    return {
        "checks": checks,
        "nodes": ros_nodes,
        "process": manager.snapshot(),
        "config": cfg,
    }
