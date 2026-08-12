"""스킬 - skills/ 스테이지별 파일 목록과 canonical 스킬 레지스트리."""

import json
import os
from typing import Any, Dict, List

from fastapi import APIRouter, HTTPException
from fastapi.responses import FileResponse, JSONResponse

from ..paths import CANONICAL_DIR, STAGES, rel_to_skills, stage_dir

router = APIRouter()

SKILL_FORMAT = "dittobot_skill_v2"


def _tool_fields(raw: Any) -> Dict[str, Any]:
    """스킬 JSON의 tool 필드 -> UI가 쓰는 세 가지 형태.

    하나의 스킬을 여러 도구에 공용으로 쓸 수 있게 tool은 문자열/리스트를
    모두 허용한다 (segment_trajectory가 "hammer, brush" 입력을 리스트로
    저장한다). 프런트는 아래 셋을 용도별로 나눠 쓴다:
      tools      전체 목록 (필터링/뱃지)
      tool       대표값 하나 — `--tool` 인자로 그대로 넘길 수 있어야 하므로
                 반드시 스칼라여야 한다 (리스트를 넘기면 명령이 깨진다)
      tool_label 사람이 읽을 표기 ("hammer / brush")
    """
    if raw is None:
        tools = []
    elif isinstance(raw, str):
        tools = [p for p in raw.replace(",", " ").split() if p]
    elif isinstance(raw, (list, tuple)):
        tools = [str(v).strip() for v in raw if str(v).strip()]
    else:
        tools = [str(raw)]
    return {
        "tools": tools,
        "tool": tools[0] if tools else None,
        "tool_label": " / ".join(tools) if tools else None,
    }


def _canonical_entry(path: str) -> Dict[str, Any]:
    """canonical 스킬 1개 요약. Home 카드 / Builder 팔레트 / Writer 결과가 공용으로 쓴다."""
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    fidelity = data.get("fidelity") or {}
    segments = data.get("segments") or []
    return {
        "skill_id": data.get("skill_id") or os.path.basename(path)[:-5],
        "task": data.get("task"),
        **_tool_fields(data.get("tool")),
        "target": data.get("target"),
        "target_mode": data.get("target_mode"),
        "orientation_source": data.get("orientation_source"),
        "source_demo": data.get("source_demo"),
        "segment_count": len(segments),
        "trajectory_points": len(data.get("trajectory") or []),
        "duration_sec": round(sum(s.get("duration_sec", 0.0) for s in segments), 3),
        "fidelity": {
            "pass": bool(fidelity.get("pass")),
            "position_rmse_mm": fidelity.get("position_rmse_mm"),
            "max_position_error_mm": fidelity.get("max_position_error_mm"),
            "path_length_ratio": fidelity.get("path_length_ratio"),
            "reversals_original": fidelity.get("reversals_original"),
            "reversals_reconstructed": fidelity.get("reversals_reconstructed"),
            "reversal_preserved": fidelity.get("reversal_preserved"),
        },
        "segments": [
            {
                "index": i + 1,
                "label": s.get("label"),
                "type": s.get("type"),
                "duration_sec": s.get("duration_sec"),
                "path_length_mm": s.get("path_length_mm"),
                "fit_error_mm": s.get("fit_error_mm"),
                "point_count": s.get("point_count"),
            }
            for i, s in enumerate(segments)
        ],
        "path": rel_to_skills(path),
        "mtime": os.path.getmtime(path),
    }


def list_canonical() -> List[Dict[str, Any]]:
    """canonical 스킬 목록. 형식이 안 맞거나 깨진 파일은 조용히 건너뛴다."""
    out: List[Dict[str, Any]] = []
    if not os.path.isdir(CANONICAL_DIR):
        return out
    for fn in sorted(os.listdir(CANONICAL_DIR)):
        if not fn.endswith(".json"):
            continue
        path = os.path.join(CANONICAL_DIR, fn)
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
            if data.get("format") != SKILL_FORMAT:
                continue
            out.append(_canonical_entry(path))
        except (OSError, json.JSONDecodeError, KeyError):
            continue
    return sorted(out, key=lambda s: s["mtime"], reverse=True)


def _summarize(stage: str, filename: str) -> Dict[str, Any]:
    path = os.path.join(stage_dir(stage), filename)
    entry = {
        "stage": stage,
        "filename": filename,
        "path": rel_to_skills(path),
        "size": os.path.getsize(path),
        "mtime": os.path.getmtime(path),
        "kind": "image" if filename.endswith(".png") else "json",
    }
    if filename.endswith(".json"):
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
            if isinstance(data, dict):
                entry["format"] = data.get("format")
                entry["task"] = data.get("task")
                entry.update(_tool_fields(data.get("tool")))
                for key in ("frames", "poses", "segments", "trajectory"):
                    if isinstance(data.get(key), list):
                        entry[f"{key}_count"] = len(data[key])
        except (OSError, json.JSONDecodeError):
            entry["error"] = "JSON을 읽지 못했습니다."
    return entry


@router.get("")
def list_all():
    result = {}
    for stage in STAGES:
        d = stage_dir(stage)
        if not os.path.isdir(d):
            result[stage] = []
            continue
        result[stage] = sorted(
            (_summarize(stage, f) for f in os.listdir(d)),
            key=lambda e: e["mtime"],
            reverse=True,
        )
    return result


@router.get("/canonical")
def canonical():
    return {"skills": list_canonical(), "root": rel_to_skills(CANONICAL_DIR)}


@router.get("/canonical/{skill_id}")
def canonical_detail(skill_id: str):
    for entry in list_canonical():
        if entry["skill_id"] == skill_id:
            return entry
    raise HTTPException(404, f"canonical 스킬을 찾을 수 없습니다: {skill_id}")


@router.get("/{stage}/{filename}")
def get_file(stage: str, filename: str):
    if stage not in STAGES:
        raise HTTPException(404, f"알 수 없는 stage입니다: {stage}")
    if "/" in filename or ".." in filename:
        raise HTTPException(400, "잘못된 파일명입니다.")
    path = os.path.join(stage_dir(stage), filename)
    if not os.path.isfile(path):
        raise HTTPException(404, "파일을 찾을 수 없습니다.")
    if filename.endswith(".json"):
        with open(path, encoding="utf-8") as f:
            return JSONResponse(json.load(f))
    return FileResponse(path)
