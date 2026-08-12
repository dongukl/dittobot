"""
run_log.py

.runtime/run_log.jsonl - UI가 실행시킨 작업의 이력. 1줄 = 1건.

ditto_system 노드는 자기 실행 이력을 남기지 않는다(남기게 고치면 노드를 수정해야 함).
그래서 프로세스를 띄운 주체인 백엔드가 시작/종료를 관찰해서 직접 기록한다.
Home의 "작업현황" 차트가 이걸 일자별로 집계해서 보여준다.

레코드: {ts, kind, label, args, exit_code, result, duration_sec}
  kind   : task | replay | record | pipeline
  result : success | failed | canceled | running
"""

import json
import os
import time
from collections import OrderedDict
from datetime import datetime, timedelta
from typing import Any, Dict, List, Optional

from .paths import RUN_LOG, RUNTIME_DIR


def append(kind: str, label: str, **extra: Any) -> Dict[str, Any]:
    rec = {"ts": time.time(), "kind": kind, "label": label}
    rec.update(extra)
    os.makedirs(RUNTIME_DIR, exist_ok=True)
    try:
        with open(RUN_LOG, "a", encoding="utf-8") as f:
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")
    except OSError:
        pass
    return rec


def read_all(limit: int = 500) -> List[Dict[str, Any]]:
    if not os.path.isfile(RUN_LOG):
        return []
    out: List[Dict[str, Any]] = []
    try:
        with open(RUN_LOG, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    out.append(json.loads(line))
                except json.JSONDecodeError:
                    continue
    except OSError:
        return []
    return out[-limit:]


def daily_summary(days: int = 7) -> Dict[str, Any]:
    """최근 N일의 성공/실패 건수. 기록이 없는 날도 0으로 채워서 차트 축이 흔들리지 않게 한다."""
    buckets: "OrderedDict[str, Dict[str, int]]" = OrderedDict()
    today = datetime.now().date()
    for i in range(days - 1, -1, -1):
        key = (today - timedelta(days=i)).isoformat()
        buckets[key] = {"date": key, "success": 0, "failed": 0}

    total = {"success": 0, "failed": 0, "canceled": 0, "running": 0}
    for rec in read_all(limit=5000):
        result = rec.get("result", "running")
        if result in total:
            total[result] += 1
        key = datetime.fromtimestamp(rec.get("ts", 0)).date().isoformat()
        if key in buckets and result in ("success", "failed"):
            buckets[key][result] += 1

    return {
        "days": list(buckets.values()),
        "total": total,
        "recent": list(reversed(read_all(limit=20))),
    }


def last_completed(kind: Optional[str] = None) -> Optional[Dict[str, Any]]:
    for rec in reversed(read_all(limit=200)):
        if rec.get("result") == "running":
            continue
        if kind and rec.get("kind") != kind:
            continue
        return rec
    return None
