"""
paths.py

ditto_ui가 쓰는 모든 경로를 한 곳에서 해석한다.

ditto_system.paths와 같은 규칙(DITTO_WS -> 후보 경로 -> 파일 위치 역추적)을 쓰지만
import 하지는 않는다. ditto_ui는 ditto_system을 install 없이도 띄울 수 있어야 하고
(백엔드는 subprocess로만 ditto_system을 부른다), 반대로 ditto_system이 UI 때문에
빌드 순서에 묶이는 것도 피하기 위해서다. 규칙이 12줄이라 중복 비용이 결합 비용보다 싸다.
"""

import os

_WS_CANDIDATES = [
    os.environ.get("DITTO_WS"),
    os.path.expanduser("~/Desktop/ditto_ws"),
    os.path.expanduser("~/Desktop/Dittobot/ditto_ws"),
]


def _find_workspace() -> str:
    for cand in _WS_CANDIDATES:
        if cand and os.path.isdir(os.path.join(cand, "src", "ditto_system")):
            return cand
    here = os.path.dirname(os.path.abspath(__file__))
    for _ in range(6):
        if os.path.isdir(os.path.join(here, "src", "ditto_system")):
            return here
        here = os.path.dirname(here)
    raise RuntimeError(
        "ditto_ws 워크스페이스를 찾지 못했습니다. 환경변수 DITTO_WS를 "
        "워크스페이스 루트(예: ~/Desktop/ditto_ws)로 지정하세요."
    )


WS_ROOT = _find_workspace()
SRC_ROOT = os.path.join(WS_ROOT, "src")

# --- ditto_system 쪽 (읽기 전용) ---
DITTO_SYSTEM_PKG = os.path.join(SRC_ROOT, "ditto_system")
DITTO_SYSTEM_MODULE = os.path.join(DITTO_SYSTEM_PKG, "ditto_system")
SKILLS_ROOT = os.path.join(DITTO_SYSTEM_PKG, "skills")
RESOURCE_DIR = os.path.join(DITTO_SYSTEM_PKG, "resource")

RAW_DIR = os.path.join(SKILLS_ROOT, "raw")
SMOOTH_DIR = os.path.join(SKILLS_ROOT, "smooth")
VERIFY_DIR = os.path.join(SKILLS_ROOT, "verify")
CLASSIFY_DIR = os.path.join(SKILLS_ROOT, "classify")
GENERATE_DIR = os.path.join(SKILLS_ROOT, "generate")
CANONICAL_DIR = os.path.join(SKILLS_ROOT, "canonical")

STAGES = ("raw", "smooth", "verify", "classify", "generate", "canonical")

HANDEYE_NPY = os.path.join(RESOURCE_DIR, "T_gripper2camera.npy")
MOBILE_SAM_PT = os.path.join(RESOURCE_DIR, "mobile_sam.pt")
ENV_FILE = os.path.join(RESOURCE_DIR, ".env")

# --- 런타임 상태 버스 ---
RUNTIME_DIR = os.path.join(WS_ROOT, ".runtime")
STATUS_JSON = os.path.join(RUNTIME_DIR, "status.json")
VOICE_STATUS_JSON = os.path.join(RUNTIME_DIR, "voice_status.json")
FRAME_JPG = os.path.join(RUNTIME_DIR, "frame.jpg")
COORDS_FRAME_JPG = os.path.join(RUNTIME_DIR, "coords_frame.jpg")

# ditto_ui가 새로 만드는 것들 (ditto_system은 건드리지 않는다)
RUN_LOG = os.path.join(RUNTIME_DIR, "run_log.jsonl")
TASKS_DIR = os.path.join(RUNTIME_DIR, "tasks")
UI_CONFIG_JSON = os.path.join(RUNTIME_DIR, "ui_config.json")

# --- 정적 프론트 (colcon 미설치, 소스 트리 직접 서빙) ---
WEB_DIR = os.path.join(SRC_ROOT, "ditto_ui", "web")


def stage_dir(stage: str) -> str:
    if stage not in STAGES:
        raise ValueError(f"알 수 없는 stage: {stage}")
    return os.path.join(SKILLS_ROOT, stage)


def resolve_skill_path(rel_or_abs: str) -> str:
    """UI가 보낸 경로를 skills/ 안쪽으로 강제한다.

    LLM/프론트가 만든 문자열이 그대로 subprocess 인자로 들어가므로,
    skills/ 밖을 가리키면 거부한다 (skill_registry.py가 파일 경로를 직접
    못 만들게 막는 것과 같은 취지).
    """
    path = rel_or_abs
    if not os.path.isabs(path):
        # "skills/raw/x.json", "src/ditto_system/skills/raw/x.json", "raw/x.json" 모두 허용
        for base in (WS_ROOT, DITTO_SYSTEM_PKG, SKILLS_ROOT):
            cand = os.path.normpath(os.path.join(base, path))
            if os.path.exists(cand):
                path = cand
                break
        else:
            path = os.path.normpath(os.path.join(SKILLS_ROOT, path))
    real = os.path.realpath(path)
    if os.path.commonpath([real, os.path.realpath(SKILLS_ROOT)]) != os.path.realpath(SKILLS_ROOT):
        raise ValueError(f"skills/ 밖의 경로는 사용할 수 없습니다: {rel_or_abs}")
    return real


def rel_to_skills(path: str) -> str:
    try:
        return os.path.relpath(path, SKILLS_ROOT)
    except ValueError:
        return path


def ensure_dirs():
    for d in (RUNTIME_DIR, TASKS_DIR):
        os.makedirs(d, exist_ok=True)
