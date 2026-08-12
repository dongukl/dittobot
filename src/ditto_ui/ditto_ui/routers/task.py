"""
태스크 - Task Builder가 만든 스킬 시퀀스 저장/실행, 실행 이력.

시퀀스 파일은 .runtime/tasks/<name>.json 에 둔다. skills/ 는 ditto_system의
산출물 영역이라 UI가 만든 파일을 섞지 않는다.

실행은 task_executor의 디버그 모드(--task/--tool)를 스텝마다 순차로 부르는 대신,
지금은 시퀀스의 각 스텝을 하나씩 실행하는 러너를 백엔드에 두지 않고 "첫 스텝 실행 +
나머지는 목록 표시"로 제한한다. task_executor가 이미 픽업->확인->핸드오버 같은
내부 상태기계를 갖고 있어서, 그 위에 UI 러너를 얹으면 두 개의 실행 주체가 생긴다.
(시퀀스 전체 실행은 task_executor 쪽에 시퀀스 입력을 추가한 뒤 연결하는 것이 맞다)
"""

import json
import os
import re
import time
from typing import Any, Dict, List, Optional

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel

from .. import run_log
from ..paths import TASKS_DIR
from ..process_manager import RobotBusy, manager
from .skills import list_canonical

router = APIRouter()

_NAME_RE = re.compile(r"^[A-Za-z0-9_.-]{1,64}$")


class TaskStep(BaseModel):
    kind: str = "skill"          # skill | bring | place_back | home
    skill_id: Optional[str] = None
    task: Optional[str] = None
    tool: Optional[str] = None
    time_scale: float = 3.0
    target_mode: Optional[str] = None
    label: Optional[str] = None
    options: Dict[str, Any] = {}


class TaskDoc(BaseModel):
    name: str
    steps: List[TaskStep] = []
    note: str = ""


class RunRequest(BaseModel):
    # 단일 스킬/태스크 직접 실행
    task: Optional[str] = None
    tool: Optional[str] = None
    skill_id: Optional[str] = None
    # 저장된 시퀀스의 첫 스텝 실행
    name: Optional[str] = None


def _task_path(name: str) -> str:
    if not _NAME_RE.match(name):
        raise HTTPException(400, "이름은 영문/숫자/._- 만 쓸 수 있습니다.")
    return os.path.join(TASKS_DIR, f"{name}.json")


@router.get("")
def list_tasks():
    os.makedirs(TASKS_DIR, exist_ok=True)
    out = []
    for fn in sorted(os.listdir(TASKS_DIR)):
        if not fn.endswith(".json"):
            continue
        path = os.path.join(TASKS_DIR, fn)
        try:
            with open(path, encoding="utf-8") as f:
                doc = json.load(f)
        except (OSError, json.JSONDecodeError):
            continue
        out.append(
            {
                "name": doc.get("name", fn[:-5]),
                "step_count": len(doc.get("steps") or []),
                "note": doc.get("note", ""),
                "mtime": os.path.getmtime(path),
            }
        )
    return {"tasks": sorted(out, key=lambda t: t["mtime"], reverse=True)}


@router.get("/{name}")
def get_task(name: str):
    path = _task_path(name)
    if not os.path.isfile(path):
        raise HTTPException(404, f"시퀀스를 찾을 수 없습니다: {name}")
    with open(path, encoding="utf-8") as f:
        return json.load(f)


@router.put("/{name}")
def put_task(name: str, doc: TaskDoc):
    path = _task_path(name)
    os.makedirs(TASKS_DIR, exist_ok=True)
    payload = doc.model_dump()
    payload["name"] = name
    payload["updated_at"] = time.time()
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2, ensure_ascii=False)
    return payload


@router.delete("/{name}")
def delete_task(name: str):
    path = _task_path(name)
    if os.path.isfile(path):
        os.remove(path)
    return {"deleted": name}


@router.post("/run")
def run_task(req: RunRequest):
    """task_executor를 --task/--tool 디버그 모드로 띄운다.

    음성 없이 UI에서 바로 실행하는 경로다. 음성 루프로 돌리려면 인자 없이
    task_executor를 띄우고 get_keyword(음성 슬롯)를 켜면 된다.
    """
    task, tool = req.task, req.tool

    if req.name:
        doc = get_task(req.name)
        steps = doc.get("steps") or []
        if not steps:
            raise HTTPException(400, f"'{req.name}' 시퀀스에 스텝이 없습니다.")
        first = steps[0]
        task = first.get("task") or task
        tool = first.get("tool") or tool
        if first.get("skill_id") and not task:
            req.skill_id = first["skill_id"]

    if req.skill_id and not task:
        entry = next((s for s in list_canonical() if s["skill_id"] == req.skill_id), None)
        if entry is None:
            raise HTTPException(404, f"canonical 스킬을 찾을 수 없습니다: {req.skill_id}")
        if not entry["fidelity"]["pass"]:
            raise HTTPException(400, "fidelity FAIL 스킬은 실행할 수 없습니다.")
        task, tool = entry["task"], entry["tool"]

    if not task:
        raise HTTPException(400, "task 또는 skill_id 중 하나는 있어야 합니다.")

    try:
        manager.require_free()
    except RobotBusy as e:
        raise HTTPException(409, str(e))

    args = ["--task", task]
    if tool:
        args += ["--tool", tool]
    label = req.name or req.skill_id or f"{task}/{tool or '-'}"
    return manager.start_robot("task_executor", args, kind="task", label=label)


@router.post("/voice-loop")
def run_voice_loop():
    """음성 루프 모드: 인자 없는 task_executor + get_keyword."""
    try:
        manager.require_free()
    except RobotBusy as e:
        raise HTTPException(409, str(e))
    manager.ensure_voice_running()
    return manager.start_robot("task_executor", [], kind="task", label="음성 루프")


@router.get("/history/summary")
def history(days: int = 7):
    return run_log.daily_summary(days=days)
