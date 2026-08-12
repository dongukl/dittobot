"""
intent.py

STT 결과 문장 -> Task Intent {"task": ..., "tool": ...} 추출.

두 단계:
  1) extract_intent_rule(): 결정적(deterministic) 규칙. LLM 없이도
     "망치 가져와 / 망치질 해줘 / 솔질 해줘" 같은 핵심 명령은 확실히 처리.
  2) extract_intent_llm(): GPT-4o (langchain). 규칙이 못 잡는 자유 발화를
     처리. 출력은 JSON 스키마 검증을 통과해야 하며, 실패하면 규칙 결과
     (또는 None)로 폴백한다. LLM은 task/tool "분류"만 하고 좌표/경로/스킬
     파일 경로는 절대 만들지 않는다.
"""

import json
import re
from typing import Optional

from .tasks import normalize_task, normalize_tool, CANONICAL_TASKS

# 도구 별칭 (문장 검색용)
_TOOL_WORDS = {
    "hammer": ["hammer", "망치", "해머"],
    "brush": ["brush", "솔", "붓", "브러시"],
    "screwdriver": ["screwdriver", "드라이버"],
    "wrench": ["wrench", "스패너", "렌치", "몽키"],
}

# [주의] 순서가 의미를 바꾼다. bring의 "줘"는 "조여줘"/"풀어줘"의 부분 문자열이라,
# bring을 먼저 보면 "조여줘"가 bring으로 분류돼 버린다. 아래 검사 루프는 동작
# task를 전부 본 뒤 마지막에 bring을 보도록 되어 있다.
_TASK_ACTION_WORDS = {
    "hammering": ["망치질", "때려", "쳐줘", "타격", "두드려", "박아", "hammering"],
    "brushing": ["솔질", "쓸어", "닦아", "청소해", "brushing", "브러싱"],
    "tightening": ["조여", "조임", "잠가", "잠궈", "조여줘", "tighten", "시계방향"],
    "loosening": ["풀어", "풀림", "느슨", "빼줘", "풀어줘", "loosen", "반시계"],
    "bring": ["가져와", "가져다", "갖다", "건네", "줘", "가지고 와", "bring"],
}

_DEFAULT_TOOL_FOR_TASK = {
    "hammering": "hammer",
    "brushing": "brush",
    "tightening": "wrench",
    "loosening": "wrench",
}


def extract_intent_rule(text: str) -> Optional[dict]:
    """결정적 규칙 기반 intent. 판단 불가면 None."""
    if not text:
        return None
    t = text.strip().lower()

    tool = None
    for canonical, words in _TOOL_WORDS.items():
        if any(w in t for w in words):
            tool = canonical
            break

    task = None
    # 동작 task(hammering/brushing)를 bring보다 먼저 본다 —
    # "망치질 해줘"에는 '망치'(tool)도 들어있어서 순서가 중요하다.
    for cand in ("hammering", "brushing", "tightening", "loosening", "bring"):
        if any(w in t for w in _TASK_ACTION_WORDS[cand]):
            task = cand
            break

    if task is None and tool is not None:
        task = "bring"  # 도구만 말하면 가져오기로 해석
    if task is None:
        return None
    if tool is None:
        tool = _DEFAULT_TOOL_FOR_TASK.get(task)
    if tool is None:
        return None
    return {"task": task, "tool": tool}


_LLM_PROMPT = """당신은 로봇 명령 분류기입니다. 사용자 문장에서 task와 tool을 추출해
JSON 한 줄로만 답하세요. 다른 텍스트를 출력하지 마세요.

task는 반드시 다음 중 하나: "bring"(도구를 가져다 달라), "hammering"(망치질 동작 수행),
"brushing"(솔질 동작 수행), "tightening"(렌치로 시계방향으로 조이기),
"loosening"(렌치로 반시계방향으로 풀기).
tool은 다음 중 하나: "hammer", "brush", "screwdriver", "wrench".

예시:
"망치 가져와" -> {{"task": "bring", "tool": "hammer"}}
"망치질 해줘" -> {{"task": "hammering", "tool": "hammer"}}
"솔질 해줘" -> {{"task": "brushing", "tool": "brush"}}
"못 박아줘" -> {{"task": "hammering", "tool": "hammer"}}
"조여줘" -> {{"task": "tightening", "tool": "wrench"}}
"볼트 풀어줘" -> {{"task": "loosening", "tool": "wrench"}}
"스패너 가져와" -> {{"task": "bring", "tool": "wrench"}}
판단이 불가능하면 {{"task": null, "tool": null}}.

주의: "조여줘"/"풀어줘"의 '줘'는 bring이 아니다. 동작을 수행하라는 뜻이다.

사용자 문장: "{user_input}"
"""


def extract_intent_llm(text: str, llm) -> Optional[dict]:
    """langchain LLM으로 intent 추출 + 스키마 검증. 실패 시 None."""
    try:
        response = llm.invoke(_LLM_PROMPT.format(user_input=text))
        raw = response.content.strip()
        m = re.search(r"\{.*\}", raw, re.S)
        if not m:
            return None
        parsed = json.loads(m.group(0))
        task = normalize_task(parsed.get("task") or "")
        tool = normalize_tool(parsed.get("tool") or "")
        if task not in CANONICAL_TASKS or not tool:
            return None
        return {"task": task, "tool": tool}
    except Exception as e:
        print(f"[intent] LLM 추출 실패: {e}")
        return None


def extract_intent(text: str, llm=None) -> Optional[dict]:
    """규칙 우선, 실패 시 LLM 폴백."""
    intent = extract_intent_rule(text)
    if intent is not None:
        return intent
    if llm is not None:
        return extract_intent_llm(text, llm)
    return None
