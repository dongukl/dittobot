"""
파이프라인 - Task Writer의 5스텝(녹화 -> 스무딩 -> 검증 -> 재현 -> 스킬화).

실행명령어.txt PIPELINE A를 그대로 API로 옮긴 것이다. 스무딩/검증/스킬화는
하드웨어 없이 짧게 끝나므로 동기 실행하고 stdout을 파싱해서 PASS/FAIL을 뽑는다.
녹화와 재현은 로봇을 점유하므로 robot 슬롯을 통해 비동기로 띄운다.
"""

import re
from typing import Any, Dict, Optional

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel

from ..paths import resolve_skill_path
from ..process_manager import RobotBusy, manager

router = APIRouter()


class RecordRequest(BaseModel):
    action: str = "start"      # start | stop
    no_robot: bool = False     # 카메라만으로 시연 테스트
    # record_trajectory가 시작 직후 input()으로 묻는 4가지
    name: Optional[str] = None
    task: Optional[str] = None
    tool: Optional[str] = None
    target: Optional[str] = None


class InputPathRequest(BaseModel):
    input_path: str


class ReplayRequest(BaseModel):
    input_path: str
    time_scale: float = 3.0
    dry_run: bool = True
    fixed_orientation: bool = False
    no_pick: bool = False
    # dense_replay는 stdin이 tty가 아니면 'yes' 확인을 건너뛴다(sys.stdin.isatty()).
    # 서브프로세스는 항상 non-tty라 그 게이트가 무력화되므로, 실물 실행 확인을
    # UI 쪽 명시적 플래그로 대체한다.
    confirm: bool = False


# stdout에서 결과 신호를 뽑는다. 노드들이 구조화 출력을 내지 않으므로
# 화면 배지에 쓸 최소한의 신호(성공/실패, 산출 파일, 수치)만 정규식으로 건진다.
_PATTERNS = {
    "output_path": re.compile(r"(skills/[\w./-]+\.(?:json|png))"),
    "rmse_mm": re.compile(r"position_rmse(?:_mm)?[=: ]+([\d.]+)"),
    "max_error_mm": re.compile(r"max_position_error(?:_mm)?[=: ]+([\d.]+)"),
    "reversal": re.compile(r"reversals?\s+(\d+)\s*(?:->|→)\s*(\d+)"),
    "segments": re.compile(r"segments=(\d+)"),
}
_FAIL_TOKENS = ("FAILED", "FAIL", "INVALID", "Traceback", "Error:", "에러")


def _analyze(result: Dict[str, Any]) -> Dict[str, Any]:
    text = (result.get("stdout") or "") + "\n" + (result.get("stderr") or "")
    found: Dict[str, Any] = {}
    for key, pattern in _PATTERNS.items():
        m = pattern.search(text)
        if not m:
            continue
        if key == "reversal":
            found["reversal_original"] = int(m.group(1))
            found["reversal_reconstructed"] = int(m.group(2))
        elif key == "output_path":
            found["output_path"] = m.group(1)
        else:
            found[key] = float(m.group(1)) if "." in m.group(1) else int(m.group(1))
    outputs = sorted(set(_PATTERNS["output_path"].findall(text)))
    failed = any(tok in text for tok in _FAIL_TOKENS)
    result["parsed"] = found
    result["outputs"] = outputs
    result["verdict"] = "PASS" if (result["ok"] and not failed) else "FAIL"
    return result


def _resolve(input_path: str) -> str:
    try:
        return resolve_skill_path(input_path)
    except ValueError as e:
        raise HTTPException(400, str(e))


def _run_sync(exe: str, input_path: str, timeout: float = 300.0) -> Dict[str, Any]:
    path = _resolve(input_path)
    return _analyze(manager.run_sync(exe, [path], timeout=timeout))


@router.post("/record")
def record(req: RecordRequest):
    """record_trajectory는 OpenCV 창에서 ESC로 끝나는 대화형 노드라,
    API로는 start로 띄우고 stop(SIGINT)으로 정리한다."""
    if req.action == "start":
        try:
            manager.require_free()
        except RobotBusy as e:
            raise HTTPException(409, str(e))
        if not (req.name and req.task and req.tool):
            raise HTTPException(400, "파일명 / Task / Tool은 필수입니다.")
        args = ["--no-robot"] if req.no_robot else []
        stdin_data = "".join(
            f"{v}\n" for v in (req.name, req.task, req.tool, req.target or "unknown")
        )
        return manager.start_robot(
            "record_trajectory",
            args,
            kind="record",
            label=f"시연 녹화 {req.name}",
            stdin_data=stdin_data,
        )
    if req.action == "stop":
        return manager.stop_robot()
    raise HTTPException(400, "action은 'start' 또는 'stop'만 가능합니다.")


@router.post("/smooth")
def smooth(req: InputPathRequest):
    return _run_sync("smooth_trajectory", req.input_path)


@router.post("/verify")
def verify(req: InputPathRequest):
    return _run_sync("verify_trajectory", req.input_path)


@router.post("/segment")
def segment(req: InputPathRequest):
    """세그멘테이션 + primitive fitting + fidelity 검사 -> canonical 스킬 저장."""
    return _run_sync("segment_trajectory", req.input_path, timeout=600.0)


@router.post("/classify")
def classify(req: InputPathRequest):
    return _run_sync("classify_trajectory", req.input_path)


@router.post("/replay")
def replay(req: ReplayRequest):
    """dense_replay. dry_run=False는 실제로 로봇이 움직인다."""
    path = _resolve(req.input_path)
    args = [path, "--time-scale", req.time_scale]
    if req.dry_run:
        args.append("--dry-run")
    if req.fixed_orientation:
        args.append("--fixed-orientation")
    if req.no_pick:
        args.append("--no-pick")

    if req.dry_run:
        # dry-run은 로봇을 안 움직이지만 브링업 연결은 필요하다. 짧게 끝나므로 동기 실행.
        return _analyze(manager.run_sync("dense_replay", args, timeout=300.0))

    if not req.confirm:
        raise HTTPException(
            400, "실물 재현은 confirm=true가 필요합니다. dry-run 통과 후 확인 창에서 진행하세요."
        )
    try:
        manager.require_free()
    except RobotBusy as e:
        raise HTTPException(409, str(e))
    return manager.start_robot(
        "dense_replay", args, kind="replay", label=f"재현 {req.input_path.split('/')[-1]}"
    )


@router.get("/status")
def pipeline_status():
    return manager.robot.status()
