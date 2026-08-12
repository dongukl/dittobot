"""
tasks.py

Task / Tool 이름 정규화(canonicalization).

사용자가 터미널이나 음성으로 어떤 표기(대소문자/한글)를 쓰든 내부에서는
canonical 값(bring / hammering / brushing, hammer / brush / ...)으로 통일한다.
"""

from typing import Optional

# tightening/loosening은 같은 "렌치 돌리기" 동작의 방향만 다른 쌍이다. 하나의
# task에 방향 파라미터를 두지 않고 둘로 나눈 이유: SkillRegistry가 (task, tool)로
# 스킬을 찾기 때문에(skill_registry.resolve), 한 task에 스킬이 둘이면 최신 것
# 하나만 선택돼 나머지를 영영 못 부른다.
CANONICAL_TASKS = ("bring", "hammering", "brushing", "tightening", "loosening")

_TASK_ALIASES = {
    "bring": "bring",
    "가져와": "bring",
    "가져오기": "bring",
    "fetch": "bring",
    "deliver": "bring",
    "hammering": "hammering",
    "hammer": "hammering",
    "망치질": "hammering",
    "타격": "hammering",
    "brushing": "brushing",
    "brush": "brushing",
    "솔질": "brushing",
    "청소": "brushing",
    "tightening": "tightening",
    "tighten": "tightening",
    "조이기": "tightening",
    "조임": "tightening",
    "시계방향": "tightening",
    "loosening": "loosening",
    "loosen": "loosening",
    "풀기": "loosening",
    "풀림": "loosening",
    "반시계방향": "loosening",
}

_TOOL_ALIASES = {
    "hammer": "hammer",
    "망치": "hammer",
    "해머": "hammer",
    "brush": "brush",
    "솔": "brush",
    "붓": "brush",
    "screwdriver": "screwdriver",
    "드라이버": "screwdriver",
    "wrench": "wrench",
    "스패너": "wrench",
    "렌치": "wrench",
}

# GroundedSAM 검출 프롬프트 후보 (robot_replay.py의 TOOL_PROMPTS와 동일 컨셉)
TOOL_PROMPTS = {
    "hammer": ["hammer"],
    "screwdriver": ["screwdriver"],
    "wrench": ["wrench"],
    "brush": ["brush", "scrub brush", "cleaning brush", "hand brush"],
}


def normalize_task(text: str) -> Optional[str]:
    """입력(대소문자/한글 무관) -> canonical task 이름. 모르면 None."""
    if not text:
        return None
    return _TASK_ALIASES.get(text.strip().lower())


def normalize_tool(text: str) -> Optional[str]:
    """입력 -> canonical tool 이름. 등록 안 된 도구는 소문자 그대로 반환
    (open-vocabulary 검출이라 미등록 도구도 프롬프트로 쓸 수 있다)."""
    if not text:
        return None
    t = text.strip().lower()
    return _TOOL_ALIASES.get(t, t)


def normalize_tool_list(value) -> list:
    """스킬 JSON의 tool 필드 -> canonical tool 이름 리스트.

    하나의 스킬을 여러 도구에 공용으로 쓸 수 있게 tool은 문자열/리스트를
    모두 허용한다 (예: bring 궤적은 도구가 hammer든 brush든 동일한 운반
    동작이라 같은 스킬을 공유할 수 있다).
        "hammer"              -> ["hammer"]
        ["hammer", "brush"]   -> ["hammer", "brush"]
        "hammer, brush"       -> ["hammer", "brush"]
    """
    if value is None:
        return []
    if isinstance(value, str):
        parts = [p for p in value.replace(",", " ").split() if p]
    else:
        parts = [str(v) for v in value]

    out = []
    for p in parts:
        t = normalize_tool(p)
        if t and t not in out:
            out.append(t)
    return out


# 도구의 "머리"(작업하는 쪽) 전용 검출 프롬프트.
#
# 왜 필요한가: 마스크 주축(PCA)은 180도 주기라 도구가 어느 축으로 누워 있는지는
# 알아도 머리가 어느 쪽 끝인지는 모른다. 망치질은 머리로 때리는 동작이라 이게
# 뒤집히면 손잡이로 때리게 된다. 마스크 굵기 비대칭으로 추측해봤지만 실기에서
# 실패했다 - 망치를 물리적으로 180도 뒤집어도 같은 값이 나왔다(굵기비 1.03).
# 그래서 머리를 아예 따로 검출해서 "관측"한다. detect_multi()는 프롬프트 여러
# 개를 DINO 한 번 호출로 처리하므로 추가 비용이 거의 없다.
TOOL_HEAD_PROMPTS = {
    "hammer": ["hammer head", "hammerhead"],
    "brush": ["brush bristles", "brush head"],
    "screwdriver": ["screwdriver tip"],
    "wrench": ["wrench jaw"],
}


def tool_prompts(tool: str) -> list:
    """canonical tool -> GroundedSAM 프롬프트 후보 리스트."""
    return TOOL_PROMPTS.get(tool, [tool])


def tool_head_prompts(tool: str) -> list:
    """canonical tool -> 그 도구의 "머리" 검출 프롬프트 후보. 없으면 빈 리스트."""
    return TOOL_HEAD_PROMPTS.get(tool, [])
