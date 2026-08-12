"""
skill_registry.py

Local Skill Registry: skills/canonical/*.json (dittobot_skill_v2)을 스캔해서
  skill_id -> 실제 파일 경로
매핑을 만든다. LLM이 file path를 직접 만들지 못하게 하는 안전층 —
실행기는 반드시 이 registry를 통해서만 스킬 파일에 접근한다 (66항).

resolver: (task, tool) -> 스킬. 같은 조합이 여러 개면 파일 수정시간이
가장 최근인 것을 쓴다 (deterministic).
"""

import json
import os
from typing import Dict, List, Optional

from .paths import CANONICAL_DIR
from .tasks import normalize_task, normalize_tool, normalize_tool_list

SKILL_FORMAT = "dittobot_skill_v2"


class SkillRegistry:
    def __init__(self, root: str = CANONICAL_DIR):
        self.root = root
        self._by_id: Dict[str, dict] = {}
        self.refresh()

    def refresh(self):
        self._by_id = {}
        if not os.path.isdir(self.root):
            return
        for fn in sorted(os.listdir(self.root)):
            if not fn.endswith(".json"):
                continue
            path = os.path.join(self.root, fn)
            try:
                with open(path) as f:
                    data = json.load(f)
            except (OSError, json.JSONDecodeError):
                continue
            if data.get("format") != SKILL_FORMAT:
                continue
            skill_id = data.get("skill_id") or fn[:-5]
            # tool은 문자열/리스트 둘 다 허용 (하나의 스킬을 여러 도구에 공용).
            tools = normalize_tool_list(data.get("tool"))
            self._by_id[skill_id] = {
                "skill_id": skill_id,
                "task": normalize_task(data.get("task", "")) or data.get("task"),
                "tools": tools,
                "tool": tools[0] if tools else None,   # 표시/하위호환용 대표값
                "target": data.get("target"),
                "target_mode": data.get("target_mode"),
                "path": path,
                "mtime": os.path.getmtime(path),
            }

    def list_skills(self) -> List[dict]:
        return sorted(self._by_id.values(), key=lambda s: s["skill_id"])

    def get(self, skill_id: str) -> Optional[dict]:
        return self._by_id.get(skill_id)

    def load(self, skill_id: str) -> Optional[dict]:
        """skill_id -> 스킬 JSON 전체. registry 밖 경로는 절대 열지 않는다."""
        entry = self._by_id.get(skill_id)
        if entry is None:
            return None
        with open(entry["path"]) as f:
            return json.load(f)

    def resolve(self, task: str, tool: str) -> Optional[dict]:
        """(task, tool) -> registry entry. 스킬이 여러 도구를 지원하면 그 중
        하나만 맞아도 후보가 된다. 후보 여러 개면 최신 파일."""
        task = normalize_task(task) or task
        tool = normalize_tool(tool)
        cands = [s for s in self._by_id.values()
                 if s["task"] == task and tool in s["tools"]]
        if not cands:
            return None
        return max(cands, key=lambda s: s["mtime"])


def main():
    reg = SkillRegistry()
    skills = reg.list_skills()
    if not skills:
        print(f"등록된 스킬 없음 ({reg.root})")
        return
    print(f"등록된 스킬 {len(skills)}개 ({reg.root}):")
    for s in skills:
        tools = "/".join(s["tools"]) or "-"
        print(f"  {s['skill_id']:<40} task={s['task']:<10} tool={tools:<14} "
              f"target={s['target']} mode={s['target_mode']}")


if __name__ == "__main__":
    main()
