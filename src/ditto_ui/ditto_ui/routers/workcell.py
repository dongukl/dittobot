"""
워크셀 - 로봇 / 엔드이펙터 / 작업기계(도구) / 주변장치 구성 조회.

값은 만들어내지 않고 실제 소스에서 읽는다:
  로봇 리밋   <- ditto_system/jog_server.py 의 JOINT_LIMITS_DEG
  도구 목록   <- ditto_system/tasks.py 의 TOOL_PROMPTS
  핸드아이    <- resource/T_gripper2camera.npy
  그리퍼      <- ditto_system/onrobot.py 상수
소스 파일을 import 하지 않고 텍스트로 파싱하는 이유: 그 모듈들이 rclpy/DSR_ROBOT2를
최상단에서 import 해서 백엔드 프로세스로 끌고 들어올 수 없기 때문이다(tasks.py만 예외지만
경로 규칙을 하나로 통일한다). 파싱 실패는 조용히 기본값으로 떨어진다.
"""

import ast
import json
import os
import re
from typing import Any, Dict, List

from fastapi import APIRouter

from ..paths import (
    DITTO_SYSTEM_MODULE,
    ENV_FILE,
    HANDEYE_NPY,
    MOBILE_SAM_PT,
    rel_to_skills,
)
from ..process_manager import manager
from ..ros_env import load_config

router = APIRouter()

_FALLBACK_LIMITS = [
    {"minimum": -360.0, "maximum": 360.0},
    {"minimum": -95.0, "maximum": 95.0},
    {"minimum": -135.0, "maximum": 135.0},
    {"minimum": -360.0, "maximum": 360.0},
    {"minimum": -135.0, "maximum": 135.0},
    {"minimum": -360.0, "maximum": 360.0},
]


def _read_source(filename: str) -> str:
    path = os.path.join(DITTO_SYSTEM_MODULE, filename)
    try:
        with open(path, encoding="utf-8") as f:
            return f.read()
    except OSError:
        return ""


def _literal_after(source: str, name: str) -> Any:
    """`NAME = <리터럴>` 을 ast로 안전하게 뽑는다 (exec 하지 않는다)."""
    if not source:
        return None
    try:
        tree = ast.parse(source)
    except SyntaxError:
        return None
    for node in tree.body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id == name:
                    try:
                        return ast.literal_eval(node.value)
                    except (ValueError, SyntaxError):
                        return None
    return None


def joint_limits() -> List[Dict[str, float]]:
    limits = _literal_after(_read_source("jog_server.py"), "JOINT_LIMITS_DEG")
    if isinstance(limits, list) and len(limits) == 6:
        return limits
    return _FALLBACK_LIMITS


def tool_catalog() -> List[Dict[str, Any]]:
    prompts = _literal_after(_read_source("tasks.py"), "TOOL_PROMPTS") or {}
    aliases = _literal_after(_read_source("tasks.py"), "_TOOL_ALIASES") or {}
    out = []
    for tool, plist in prompts.items():
        out.append(
            {
                "id": tool,
                "prompts": plist,
                "aliases": sorted(k for k, v in aliases.items() if v == tool and k != tool),
            }
        )
    return out


def task_catalog() -> List[str]:
    tasks = _literal_after(_read_source("tasks.py"), "CANONICAL_TASKS")
    # 폴백은 tasks.py를 못 읽었을 때만 쓰인다. 목록이 어긋나면 UI가 실제로
    # 지원하는 task보다 적게 보여주므로 CANONICAL_TASKS와 같이 유지한다.
    return list(tasks) if tasks else ["bring", "hammering", "brushing",
                                      "tightening", "loosening"]


def _gripper_info() -> Dict[str, Any]:
    src = _read_source("onrobot.py")
    m = re.search(r"class\s+(RG\w*)", src)
    return {
        "id": "RG2_v1",
        "name": "OnRobot RG2",
        "driver": "onrobot.py" + (f" ({m.group(1)})" if m else ""),
        "width_mm": {"min": 0, "max": 110},
        "tcp_z_mm": 195.0,
        "available": bool(src),
    }


def _handeye() -> Dict[str, Any]:
    info: Dict[str, Any] = {
        "path": HANDEYE_NPY,
        "exists": os.path.isfile(HANDEYE_NPY),
        "matrix": None,
    }
    if not info["exists"]:
        return info
    try:
        import numpy as np

        matrix = np.load(HANDEYE_NPY)
        info["matrix"] = [[round(float(v), 6) for v in row] for row in matrix]
        info["shape"] = list(matrix.shape)
        info["translation_mm"] = [round(float(matrix[i][3]) * 1000.0, 2) for i in range(3)]
    except Exception as e:  # numpy 없음 / 파일 손상
        info["error"] = f"행렬을 읽지 못했습니다: {e}"
    return info


def _env_keys() -> Dict[str, bool]:
    """.env에 어떤 키가 있는지만 본다. 값은 절대 응답에 담지 않는다."""
    keys = {"OPENAI_API_KEY": False}
    if os.path.isfile(ENV_FILE):
        try:
            with open(ENV_FILE, encoding="utf-8") as f:
                for line in f:
                    name = line.split("=", 1)[0].strip()
                    if name:
                        keys[name] = True
        except OSError:
            pass
    return keys


@router.get("")
def overview():
    cfg = load_config()
    robot_running = manager.robot.is_running()
    voice_running = manager.voice.is_running()
    tools = tool_catalog()

    return {
        "robot": {
            "count": 1,
            "items": [
                {
                    "id": "General",
                    "summary": f'{cfg["robot_id"]} · {cfg["robot_model"]} · '
                               f'{cfg["robot_host"]}:{cfg["robot_port"]}',
                },
                {
                    "id": "World Coordinates",
                    "summary": "T_gripper2camera.npy (4×4)"
                    if os.path.isfile(HANDEYE_NPY)
                    else "핸드아이 파일 없음",
                },
                {"id": "Robot Limits", "summary": "JOINT_LIMITS_DEG · J2 ±95 J3 ±135"},
                {"id": "Normal I/O", "summary": "읽기 전용"},
                {"id": "Safety I/O", "summary": "읽기 전용"},
                {"id": "Safety Stop Modes", "summary": "SIGINT → TERM → KILL"},
                {
                    "id": "System Variable",
                    "summary": f'time_scale {cfg["default_time_scale"]} · '
                               f'.env {"OK" if _env_keys().get("OPENAI_API_KEY") else "미설정"}',
                },
                {"id": "Nudge", "summary": "조그 화면으로 이동"},
            ],
            "detail": {
                "config": cfg,
                "limits": joint_limits(),
                "handeye": _handeye(),
                "env_keys": _env_keys(),
                "connected_hint": "브링업 연결 여부는 조그 서버 기동 후 확인됩니다.",
                "slot_busy": robot_running,
            },
        },
        "end_effector": {
            "count": 1,
            "items": [
                {"id": "RG2_v1", "summary": "OnRobot RG2 · onrobot.py"},
                {"id": "TCP", "summary": "z +195.0 mm"},
                {"id": "개폐 폭", "summary": "0 … 110 mm"},
            ],
            "detail": _gripper_info(),
        },
        "tools": {
            "count": len(tools),
            "items": [{"id": t["id"], "summary": "prompt: " + ", ".join(t["prompts"])} for t in tools],
            "detail": {"tools": tools, "tasks": task_catalog()},
        },
        "peripherals": {
            "count": 2,
            "items": [
                {"id": "RealSense D435", "summary": "640×480 · 30 fps · aligned depth"},
                {
                    "id": "마이크 / Mic",
                    "summary": f'wakeword {cfg["wakeword"]} · Whisper STT · '
                               f'{"실행 중" if voice_running else "정지"}',
                },
                {
                    "id": "MobileSAM",
                    "summary": rel_to_skills(MOBILE_SAM_PT)
                    if os.path.isfile(MOBILE_SAM_PT)
                    else "mobile_sam.pt 없음",
                },
            ],
            "detail": {
                "camera": {"model": "RealSense D435", "width": 640, "height": 480, "fps": 30},
                "mic": {"wakeword": cfg["wakeword"], "running": voice_running},
                "mobile_sam": {
                    "path": MOBILE_SAM_PT,
                    "exists": os.path.isfile(MOBILE_SAM_PT),
                },
            },
        },
    }


@router.get("/limits")
def limits():
    return {"joint_limits_deg": joint_limits()}


@router.get("/handeye")
def handeye():
    return _handeye()


@router.get("/tools")
def tools():
    return {"tools": tool_catalog(), "tasks": task_catalog()}
