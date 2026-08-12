"""
paths.py

패키지 전체에서 쓰는 데이터 경로를 한 곳에서 관리한다.

기존 문제: 각 스크립트가 SKILLS_ROOT를 "~/Desktop/Dittobot/ditto_ws/..." 로
하드코딩했는데, 이 머신의 실제 워크스페이스는 "~/Desktop/ditto_ws" 라서
(~/Desktop/Dittobot 안에는 ditto_ws.zip만 있음) 저장/로드가 서로 다른 위치를
보는 문제가 있었다. 여기서는:

  1) 환경변수 DITTO_WS 가 있으면 그걸 워크스페이스 루트로 쓰고,
  2) 없으면 실제 존재하는 후보 경로를 순서대로 찾는다.

skills/ 하위 디렉터리 구조:
  raw/        사람 시연 원본 (dittobot_demo_v2)
  smooth/     필터링된 dense trajectory (dittobot_demo_v2, smoothing 메타 포함)
  verify/     검증 플롯
  classify/   (레거시 v1) 세그먼트 분류 결과
  generate/   (레거시 v1) move plan
  canonical/  최종 Canonical Skill JSON (dittobot_skill_v2) - Skill Registry가 읽는 곳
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
    # 최후: 이 파일 위치에서 역추적 (src 트리에서 직접 실행하는 경우)
    here = os.path.dirname(os.path.abspath(__file__))
    for _ in range(5):
        if os.path.isdir(os.path.join(here, "src", "ditto_system")):
            return here
        here = os.path.dirname(here)
    raise RuntimeError(
        "ditto_ws 워크스페이스를 찾지 못했습니다. 환경변수 DITTO_WS를 "
        "워크스페이스 루트(예: ~/Desktop/ditto_ws)로 지정하세요."
    )


WS_ROOT = _find_workspace()
SKILLS_ROOT = os.path.join(WS_ROOT, "src", "ditto_system", "skills")
RUNTIME_DIR = os.path.join(WS_ROOT, ".runtime")

RAW_DIR = os.path.join(SKILLS_ROOT, "raw")
SMOOTH_DIR = os.path.join(SKILLS_ROOT, "smooth")
VERIFY_DIR = os.path.join(SKILLS_ROOT, "verify")
CLASSIFY_DIR = os.path.join(SKILLS_ROOT, "classify")
GENERATE_DIR = os.path.join(SKILLS_ROOT, "generate")
CANONICAL_DIR = os.path.join(SKILLS_ROOT, "canonical")


def ensure_dirs():
    for d in (RAW_DIR, SMOOTH_DIR, VERIFY_DIR, CLASSIFY_DIR, GENERATE_DIR, CANONICAL_DIR, RUNTIME_DIR):
        os.makedirs(d, exist_ok=True)
