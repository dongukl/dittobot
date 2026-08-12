"""
process_manager.py

ditto_system 노드를 subprocess로 실행/추적/종료한다.

왜 import가 아니라 subprocess인가:
robot_replay.py / task_executor.py / jog_server.py 등은 모듈 최상단에서 rclpy.init()과
카메라·그리퍼를 직접 잡는다. FastAPI 프로세스 안으로 import하면 rclpy 중복 초기화,
이벤트루프 블로킹, 하드웨어 이중 연결이 난다. jog_server.py 주석에 남아있는 "spin
재진입 시 generator already executing" 실측이 같은 이유다. 그래서 실행명령어.txt와
똑같은 `ros2 run ditto_system <exe>` 셸 명령을 그대로 띄운다.

슬롯 구조:
  robot  - 로봇/카메라/그리퍼를 점유하는 프로세스. 동시에 하나만.
           (record_trajectory / dense_replay / task_executor / jog_server)
  voice  - get_keyword. 웨이크워드 대기 상시 서비스라 별도 슬롯.
"""

import os
import shlex
import signal
import subprocess
import threading
import time
from collections import deque
from typing import Any, Callable, Deque, Dict, List, Optional

from . import run_log
from .ros_env import build_setup_cmd

LOG_LINES_KEPT = 400
LOG_TAIL_DEFAULT = 40


class ManagedProcess:
    """오래 붙잡고 있는 ros2 run 프로세스 하나."""

    def __init__(self, name: str):
        self.name = name
        self._proc: Optional[subprocess.Popen] = None
        self._log: Deque[str] = deque(maxlen=LOG_LINES_KEPT)
        self._lock = threading.RLock()
        self.started_at: Optional[float] = None
        self.exe: Optional[str] = None
        self.args: List[str] = []
        self.meta: Dict[str, Any] = {}
        self.last_exit: Optional[Dict[str, Any]] = None
        self._on_exit: Optional[Callable[["ManagedProcess", int], None]] = None
        self._generation = 0

    def is_running(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def start(
        self,
        exe: str,
        args: Optional[List[str]] = None,
        meta: Optional[Dict[str, Any]] = None,
        on_exit: Optional[Callable[["ManagedProcess", int], None]] = None,
        stdin_data: Optional[str] = None,
    ) -> None:
        """stdin_data: 노드가 input()으로 묻는 값들을 미리 채워 넣는다.

        record_trajectory는 파일명/Task/Tool/Target 4줄을, dense_replay 실물 실행은
        'yes' 한 줄을 stdin으로 묻는다. 서버의 tty를 물려주면 응답이 없어 영영 멈추므로
        항상 PIPE로 잡고, 줄 수만큼 써 넣은 뒤 닫는다(EOF).
        """
        with self._lock:
            if self.is_running():
                raise RuntimeError(
                    f"'{self.name}' 슬롯이 이미 '{self.exe}'로 실행 중입니다."
                )
            args = [str(a) for a in (args or [])]
            arg_str = " ".join(shlex.quote(a) for a in args)
            cmd = f"{build_setup_cmd()} && exec ros2 run ditto_system {exe} {arg_str}"
            self._log.clear()
            self._log.append(f"$ ros2 run ditto_system {exe} {arg_str}".rstrip())
            self._proc = subprocess.Popen(
                ["bash", "-lc", cmd],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,  # 프로세스 그룹째로 종료하기 위해
            )
            if self._proc.stdin is not None:
                try:
                    if stdin_data:
                        self._proc.stdin.write(stdin_data)
                        self._proc.stdin.flush()
                    self._proc.stdin.close()
                except (BrokenPipeError, OSError):
                    pass
            self.exe = exe
            self.args = args
            self.meta = meta or {}
            self.started_at = time.time()
            self.last_exit = None
            self._on_exit = on_exit
            self._generation += 1
            threading.Thread(
                target=self._watch, args=(self._proc, self._generation), daemon=True
            ).start()

    def _watch(self, proc: subprocess.Popen, generation: int) -> None:
        if proc.stdout is not None:
            for line in proc.stdout:
                self._log.append(line.rstrip("\n"))
        code = proc.wait()
        with self._lock:
            if generation != self._generation:
                return  # 이미 다음 프로세스가 시작됨 - 늦게 도착한 종료 알림 무시
            self.last_exit = {
                "exit_code": code,
                "exe": self.exe,
                "args": list(self.args),
                "meta": dict(self.meta),
                "at": time.time(),
                "duration_sec": time.time() - (self.started_at or time.time()),
            }
            callback = self._on_exit
        if callback:
            try:
                callback(self, code)
            except Exception:  # 콜백 실패가 프로세스 관리까지 망가뜨리면 안 된다
                pass

    def stop(self, timeout: float = 5.0, sigint_timeout: float = 12.0) -> None:
        """SIGINT -> SIGTERM -> SIGKILL. 노드들이 SIGINT에서 그리퍼/카메라를 정리한다.

        SIGINT 뒤에는 더 오래 기다린다: record_trajectory는 SIGINT를 받으면
        CoTracker 잔여 프레임을 회수하고 시연 JSON을 저장한 뒤에 끝난다. 여기서
        일찍 SIGTERM/SIGKILL로 올라가면 그 저장이 잘려서 녹화분이 통째로 사라진다.
        정상 종료 프로세스는 어차피 즉시 끝나므로 이 여유는 비용이 없다.
        """
        with self._lock:
            if not self.is_running():
                return
            pid = self._proc.pid
        try:
            pgid = os.getpgid(pid)
        except ProcessLookupError:
            return
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                return
            try:
                self._proc.wait(timeout=sigint_timeout if sig == signal.SIGINT else timeout)
                return
            except subprocess.TimeoutExpired:
                continue

    def status(self, log_tail: int = LOG_TAIL_DEFAULT) -> Dict[str, Any]:
        running = self.is_running()
        return {
            "slot": self.name,
            "running": running,
            "exe": self.exe if running else None,
            "args": self.args if running else [],
            "meta": self.meta if running else {},
            "started_at": self.started_at if running else None,
            "elapsed_sec": (time.time() - self.started_at) if running and self.started_at else None,
            "last_exit": self.last_exit,
            "log_tail": list(self._log)[-log_tail:],
        }


class ProcessManager:
    def __init__(self):
        self.robot = ManagedProcess("robot")
        self.voice = ManagedProcess("voice")

    # --- 로봇 슬롯 ---
    def start_robot(
        self,
        exe: str,
        args: Optional[List[str]] = None,
        kind: str = "task",
        label: str = "",
        log_run: bool = True,
        stdin_data: Optional[str] = None,
    ) -> Dict[str, Any]:
        meta = {"kind": kind, "label": label or exe}

        def on_exit(proc: ManagedProcess, code: int) -> None:
            if not log_run:
                return
            result = "success" if code == 0 else ("canceled" if code in (130, -2, 2) else "failed")
            run_log.append(
                kind,
                meta["label"],
                exe=exe,
                args=[str(a) for a in (args or [])],
                exit_code=code,
                result=result,
                duration_sec=round((proc.last_exit or {}).get("duration_sec", 0.0), 2),
            )

        self.robot.start(
            exe,
            args,
            meta=meta,
            on_exit=on_exit if log_run else None,
            stdin_data=stdin_data,
        )
        return self.robot.status()

    def stop_robot(self) -> Dict[str, Any]:
        self.robot.stop()
        return self.robot.status()

    def require_free(self) -> None:
        """로봇 슬롯이 비어 있어야 하는 동작 앞에서 호출. 점유 중이면 예외."""
        if self.robot.is_running():
            raise RobotBusy(self.robot.exe or "?", self.robot.meta.get("label", ""))

    # --- 음성 슬롯 ---
    def ensure_voice_running(self) -> Dict[str, Any]:
        if not self.voice.is_running():
            self.voice.start("get_keyword", meta={"kind": "voice", "label": "get_keyword"})
        return self.voice.status()

    def stop_voice(self) -> Dict[str, Any]:
        self.voice.stop()
        return self.voice.status()

    # --- 짧게 끝나는 동기 작업 (스무딩/검증/스킬화) ---
    def run_sync(self, exe: str, args: List[str], timeout: float = 300.0) -> Dict[str, Any]:
        arg_str = " ".join(shlex.quote(str(a)) for a in args)
        cmd = f"{build_setup_cmd()} && exec ros2 run ditto_system {exe} {arg_str}"
        started = time.time()
        try:
            # input=""로 stdin을 PIPE+EOF로 만든다. 서버 tty를 물려주면 노드가 input()에서
            # 영영 멈춘다. dense_replay는 sys.stdin.isatty()로 확인 프롬프트를 건너뛴다.
            result = subprocess.run(
                ["bash", "-lc", cmd],
                capture_output=True,
                text=True,
                timeout=timeout,
                input="",
            )
            out, err, code = result.stdout, result.stderr, result.returncode
        except subprocess.TimeoutExpired as e:
            out = (e.stdout or b"").decode() if isinstance(e.stdout, bytes) else (e.stdout or "")
            err = f"{timeout}초 안에 끝나지 않아 중단했습니다."
            code = -1
        return {
            "exe": exe,
            "args": [str(a) for a in args],
            "exit_code": code,
            "ok": code == 0,
            "duration_sec": round(time.time() - started, 2),
            "stdout": out[-16000:],
            "stderr": err[-8000:],
        }

    def snapshot(self) -> Dict[str, Any]:
        return {"robot": self.robot.status(), "voice": self.voice.status(log_tail=10)}


class RobotBusy(RuntimeError):
    """로봇 슬롯 점유 충돌. 라우터가 409로 변환한다."""

    def __init__(self, exe: str, label: str = ""):
        self.exe = exe
        self.label = label
        super().__init__(
            f"로봇 슬롯을 '{label or exe}'가 점유 중입니다. 정지 후 다시 시도하세요."
        )


manager = ProcessManager()
