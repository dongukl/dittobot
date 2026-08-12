"""
runtime_bus.py

.runtime/* 파일 + 프로세스 슬롯 + jog_server 상태를 한 스냅샷으로 합쳐서
SSE(/api/events)로 프론트에 밀어준다.

프론트가 6개 엔드포인트를 각각 폴링하면 화면마다 타이밍이 어긋나고 요청도 많아진다.
여기서 5Hz로 한 번만 읽고, 값이 실제로 바뀐 경우에만 이벤트를 보낸다.

jog_server(:8020)는 로봇 슬롯이 jog_server일 때만 조회한다. 안 떠 있을 때 매번
HTTP 타임아웃을 기다리면 폴링 주기가 무너지기 때문이다.
"""

import json
import os
import threading
import time
import urllib.error
import urllib.request
from typing import Any, Dict, Optional

from .paths import (
    COORDS_FRAME_JPG,
    FRAME_JPG,
    STATUS_JSON,
    VOICE_STATUS_JSON,
)
from .process_manager import manager
from .ros_env import load_config

POLL_INTERVAL = 0.2      # 5Hz
JOG_POLL_INTERVAL = 0.5  # jog_server는 2Hz면 충분 (조인트 표시용)
STALE_AFTER_SEC = 20.0   # 이 시간 넘게 갱신이 없으면 "오래된 상태"로 표시


def _read_json(path: str) -> Optional[Dict[str, Any]]:
    if not os.path.isfile(path):
        return None
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError):
        return None


def _file_info(path: str) -> Dict[str, Any]:
    if not os.path.isfile(path):
        return {"exists": False, "mtime": None, "age_sec": None}
    mtime = os.path.getmtime(path)
    return {"exists": True, "mtime": mtime, "age_sec": round(time.time() - mtime, 2)}


class RuntimeBus:
    def __init__(self):
        self._lock = threading.Lock()
        self._snapshot: Dict[str, Any] = {"version": 0}
        self._version = 0
        self._jog: Dict[str, Any] = {"reachable": False, "detail": "조그 서버 미실행"}
        self._jog_checked_at = 0.0
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()

    # --- 수집 ---
    def _poll_jog(self) -> Dict[str, Any]:
        """로봇 슬롯이 jog_server일 때만 실제로 조회한다."""
        robot = manager.robot
        if not (robot.is_running() and robot.exe == "jog_server"):
            return {"reachable": False, "detail": "조그 서버 미실행", "joint_positions_deg": None}
        now = time.time()
        if now - self._jog_checked_at < JOG_POLL_INTERVAL:
            return self._jog
        self._jog_checked_at = now
        url = load_config()["jog_server_url"].rstrip("/") + "/status"
        try:
            with urllib.request.urlopen(url, timeout=1.0) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            data["reachable"] = True
            return data
        except (urllib.error.URLError, OSError, json.JSONDecodeError, TimeoutError) as e:
            return {
                "reachable": False,
                "detail": f"조그 서버 응답 없음: {e}",
                "joint_positions_deg": None,
            }

    def _collect(self) -> Dict[str, Any]:
        status = _read_json(STATUS_JSON) or {
            "phase": "IDLE",
            "status_text": "실행 중인 노드가 없습니다.",
            "updated_at": None,
        }
        updated_at = status.get("updated_at")
        status["stale"] = bool(
            updated_at and (time.time() - float(updated_at)) > STALE_AFTER_SEC
        )
        voice = _read_json(VOICE_STATUS_JSON) or {"state": "off", "detail": "음성 노드 미실행"}
        self._jog = self._poll_jog()

        procs = manager.snapshot()
        cfg = load_config()
        return {
            "ts": time.time(),
            "status": status,
            "voice": voice,
            "process": procs,
            "jog": self._jog,
            "frame": {
                "frame": _file_info(FRAME_JPG),
                "coords": _file_info(COORDS_FRAME_JPG),
            },
            "robot": {
                "id": cfg["robot_id"],
                "model": cfg["robot_model"],
                "mode": cfg["robot_mode"],
                "host": f'{cfg["robot_host"]}:{cfg["robot_port"]}',
            },
        }

    @staticmethod
    def _signature(snap: Dict[str, Any]) -> str:
        """ts처럼 매번 바뀌는 값은 빼고 '의미 있는 변화'만 비교한다."""
        proc = snap["process"]
        return json.dumps(
            {
                "status": snap["status"],
                "voice": snap["voice"],
                "robot_running": proc["robot"]["running"],
                "robot_exe": proc["robot"]["exe"],
                "robot_log": proc["robot"]["log_tail"][-3:],
                "voice_running": proc["voice"]["running"],
                "last_exit": proc["robot"]["last_exit"],
                "jog": {
                    k: v for k, v in snap["jog"].items() if k != "capabilities"
                },
                "frame_mtime": snap["frame"]["frame"]["mtime"],
                "coords_mtime": snap["frame"]["coords"]["mtime"],
            },
            sort_keys=True,
            default=str,
        )

    # --- 스레드 ---
    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def is_stopping(self) -> bool:
        """종료가 시작됐는지. SSE 스트림이 스스로 빠져나오기 위해 본다.

        uvicorn의 graceful shutdown은 진행 중인 요청이 끝나기를 기다리는데,
        SSE는 클라이언트가 붙어 있는 한 끝나지 않는 요청이다. 브라우저 탭 하나만
        열려 있어도 Ctrl+C로 서버가 안 죽는 이유가 이것이라, 종료 신호를
        스트림 쪽에서 직접 확인해 루프를 닫는다.
        """
        return self._stop.is_set()

    def _run(self) -> None:
        last_sig = None
        while not self._stop.is_set():
            try:
                snap = self._collect()
                sig = self._signature(snap)
                if sig != last_sig:
                    last_sig = sig
                    with self._lock:
                        self._version += 1
                        snap["version"] = self._version
                        self._snapshot = snap
                else:
                    with self._lock:
                        snap["version"] = self._version
                        self._snapshot = snap
            except Exception as e:  # 폴링 스레드는 어떤 경우에도 죽으면 안 된다
                with self._lock:
                    self._snapshot = {
                        "version": self._version,
                        "error": f"상태 수집 실패: {e}",
                        "ts": time.time(),
                    }
            self._stop.wait(POLL_INTERVAL)

    # --- 조회 ---
    def snapshot(self) -> Dict[str, Any]:
        with self._lock:
            if not self._snapshot.get("ts"):
                # 스레드 첫 수집 전 요청이 오면 즉석에서 한 번 읽는다
                snap = self._collect()
                snap["version"] = self._version
                return snap
            return dict(self._snapshot)

    def version(self) -> int:
        with self._lock:
            return self._version


bus = RuntimeBus()
