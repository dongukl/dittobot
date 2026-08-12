"""
task_executor_v2.py

task_executor.py의 "사람 손 실시간 추종" 단계만 hand_follow_v2(servol 스트리밍)로
바꿔서 돌려보는 실험용 실행 파일.

    ros2 run ditto_system task_executor_v2 --task hammering --tool hammer

--------------------------------------------------------------------------
왜 통째로 복사하지 않았나
--------------------------------------------------------------------------
task_executor.py는 1100줄인데 실제로 바뀌는 건 손 추종 부분뿐이다. 복사하면
도구 픽업 / 자세 정규화 / 스킬 실행 / 도구 반환 / 음성까지 전부 사본이 되고,
그 순간부터 두 파일이 갈라져서 버그를 고칠 때마다 양쪽에 해야 한다.

그래서 TaskExecutor를 **상속**하고 메서드 2개만 덮어썼다:

    _update_hand_follow_state()   카메라 스레드가 매 프레임 부르는 상태 갱신
    follow_hand_until_pinch()     추종 루프 본체

부모의 execute_motion_task()는 self.follow_hand_until_pinch()를 부르므로,
상속만으로 자동으로 v2 경로를 타게 된다 (부모 파일은 한 글자도 안 고쳤다).
원본 task_executor.py를 고치면 그 수정이 여기에도 그대로 반영된다.
되돌리려면 그냥 task_executor를 실행하면 된다.

--------------------------------------------------------------------------
로봇 자세 latch — hand_follow_v2가 요구하는 "시간 동기화"를 어떻게 얻었나
--------------------------------------------------------------------------
v2의 핵심은 "프레임을 잡은 그 순간의 로봇 자세로 base 변환을 고정"하는 것이다
(원래는 최대 100ms 뒤 추종 루프에서 변환해서, 그 사이 로봇이 움직인 만큼이
통째로 오차가 됐다 - eye-in-hand라 이 오차가 다시 로봇을 움직이는 폐루프가 된다).

hand_follow_v2.py의 연결법 주석은 카메라 스레드에서 get_current_posx()를 직접
부르라고 되어 있지만, 이 구조에서는 그렇게 하면 안 된다:

  (1) get_current_posx()는 내부에서 rclpy.spin_until_future_complete()를 호출한다.
      jog_server.py:44-49에 이 로봇에서 실측된 문제가 적혀 있다 - spin은 재진입이
      안 되고, 다른 스레드의 spin과 겹치면 "generator already executing"으로 죽는다.
  (2) 부모의 _update_hand_follow_state()는 cam_lock을 쥔 채로 호출된다. 그 안에서
      DSR 락을 잡으면 (cam_lock -> dsr_lock), 추종 루프는 반대로 (dsr_lock ->
      set_status -> cam_lock) 순서라 교착(ABBA deadlock)이 난다.

그래서 전용 폴링 스레드(_PoseLatch)를 두고, 추종 구간에만 로봇 자세를 계속
읽어 (시각, posx) 링버퍼에 쌓는다. 카메라 스레드는 ROS 호출 없이 그 버퍼에서
"프레임 시각에 가장 가까운" 자세를 골라 쓴다. 덤으로 카메라 루프에 서비스
왕복 지연이 안 얹힌다 (hand_follow_v2.py:576이 걱정한 부분).

[남은 오차] 이 파일이 시각을 찍는 지점은 카메라가 프레임을 잡은 순간이 아니라
MediaPipe 손 검출이 끝난 뒤다 (부모 _camera_worker의 호출 지점이 거기라서).
그만큼(~20ms) 로봇이 움직인 게 잔여 오차로 남는다 - 추종 속도 100mm/s면 약 2mm.
원래 구조의 오차(최대 100ms 이상)보다 훨씬 작지만 0은 아니다. 이걸 없애려면
_camera_worker 자체를 덮어써서 wait_for_frames() 직후에 시각을 찍어야 한다.
먼저 dry-run으로 diag의 last_age_ms를 재보고, 이 20ms가 문제가 될 때 하면 된다.

--------------------------------------------------------------------------
안전
--------------------------------------------------------------------------
기본값이 dry-run이다. --live를 주지 않으면 servol을 publish하지 않고 로그와
진단 수치만 남긴다 (로봇은 추종 단계에서 전혀 안 움직인다). 순서:

  1) 그냥 실행        -> dry-run. diag의 last_age_ms(측정→명령 지연) 확인
  2) --live --slow    -> 속도 낮춰서 실제 추종
  3) --live           -> 기본 속도

도구 픽업/스킬 실행/반환은 dry-run과 무관하게 항상 실제로 움직인다
(부모 코드 그대로다). dry-run은 "손 추종 구간만" 안 움직인다는 뜻이다.
"""

import argparse
import sys
import threading
import time

import numpy as np

from . import hand_follow_v2 as hf2
from .hand_follow_v2 import HandFollowerV2, HandFollowStateV2, update_hand_follow_state_v2
from .task_executor import TaskError, TaskExecutor

# 자세 폴링 주기. 카메라가 30Hz라 그보다 빠르면 프레임마다 신선한 자세를 고를 수
# 있다. 서비스 왕복이 이 주기보다 오래 걸리면 루프가 알아서 느려진다(진단에 기록).
POSE_LATCH_HZ = 40.0
POSE_LATCH_HISTORY = 60          # (시각, posx) 링버퍼 길이 = 약 1.5초분

# --slow 로 실행했을 때 쓰는 보수적 속도. hand_follow_v2.py의 실기 절차 (b)가
# "SERVO_VEL_LIMIT를 [100, 45] 정도로 낮춰서 시작하라"고 한 값이다.
SLOW_SERVO_VEL_LIMIT = [100.0, 45.0]
SLOW_SERVO_ACC_LIMIT = [200.0, 90.0]


class _PoseLatch:
    """추종 구간 동안 로봇 자세를 계속 읽어 (시각, posx)로 쌓아두는 스레드.

    카메라 스레드가 ROS 호출 없이 "그 프레임 시각의 자세"를 꺼내 쓰게 하는 게
    목적이다. 이유는 파일 상단 설명 참고.

    lock: 이 프로세스에서 rclpy를 spin하는 모든 곳이 공유하는 락. get_current_posx()가
    내부에서 spin하므로, 추종 루프가 쓰는 DSR 호출들과 반드시 같은 락을 써야 한다.
    """

    def __init__(self, get_current_posx, lock, hz=POSE_LATCH_HZ):
        self._get_current_posx = get_current_posx
        self._dsr_lock = lock
        self._period = 1.0 / hz
        self._buf = []                      # [(ts, posx)] 오래된 것부터
        self._buf_lock = threading.Lock()   # 버퍼 전용 - DSR 락과 절대 겹치지 않게 짧게만
        self._thread = None
        self._running = False
        self.diag = {"samples": 0, "fail": 0, "mean_call_ms": 0.0, "max_call_ms": 0.0}

    def start(self):
        if self._running:
            return
        with self._buf_lock:
            self._buf.clear()
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _loop(self):
        while self._running:
            t0 = time.time()
            try:
                with self._dsr_lock:
                    posx, _ = self._get_current_posx()
            except Exception as e:
                self.diag["fail"] += 1
                if self.diag["fail"] <= 3:
                    print(f"[pose latch] 자세 조회 실패: {e}")
                time.sleep(self._period)
                continue
            t1 = time.time()

            # 서비스 왕복 중간 시점을 그 자세의 시각으로 본다 (왕복의 절반이 지연).
            ts = (t0 + t1) / 2.0
            with self._buf_lock:
                self._buf.append((ts, [float(v) for v in posx]))
                if len(self._buf) > POSE_LATCH_HISTORY:
                    del self._buf[:-POSE_LATCH_HISTORY]

            call_ms = (t1 - t0) * 1000.0
            n = self.diag["samples"] + 1
            self.diag["samples"] = n
            self.diag["mean_call_ms"] += (call_ms - self.diag["mean_call_ms"]) / n
            self.diag["max_call_ms"] = max(self.diag["max_call_ms"], call_ms)

            time.sleep(max(0.0, self._period - (time.time() - t0)))

    def nearest(self, ts):
        """주어진 시각에 가장 가까운 자세. 아직 표본이 없으면 (None, None)."""
        with self._buf_lock:
            if not self._buf:
                return None, None
            best_ts, best_posx = min(self._buf, key=lambda e: abs(e[0] - ts))
        return best_posx, abs(best_ts - ts)


class TaskExecutorV2(TaskExecutor):
    """손 추종만 v2로 바꾼 TaskExecutor. 나머지는 전부 부모 그대로."""

    def __init__(self, use_voice=True, dry_run=True, slow=False):
        super().__init__(use_voice=use_voice)

        self.follow_dry_run = dry_run
        # servol은 부모의 _connect_robot()이 안 가져온다 (부모는 안 쓰므로).
        # 여기서 따로 import한다 - 이 시점엔 이미 DR_init/rclpy 초기화가 끝나 있다.
        from DSR_ROBOT2 import servol

        # rclpy spin은 재진입 불가다 (jog_server.py:44-49 실측). 이 프로세스에서
        # spin이 일어나는 곳(자세 폴링 + 추종 루프의 DSR 호출)을 이 락 하나로 묶는다.
        # 부모의 다른 DSR 호출(픽업/스킬 실행 등)은 추종 구간 밖에서만 일어나고
        # 그때는 폴링 스레드가 꺼져 있으므로 감쌀 필요가 없다.
        self._dsr_lock = threading.RLock()

        def locked(fn):
            def wrapper(*args, **kwargs):
                with self._dsr_lock:
                    return fn(*args, **kwargs)
            return wrapper

        # HandFollowerV2가 기대하는 api dict. spin하는 것만 락으로 감싼다
        # (servol은 토픽 publish라 spin하지 않으므로 그대로 둔다 - 감싸면
        #  폴링 스레드 때문에 스트리밍이 끊길 수 있다).
        self.api = {
            "servol": servol,
            "movel": locked(self.movel),
            "mwait": locked(self.mwait),
            "get_current_posx": locked(self.get_current_posx),
            "DR_BASE": self.DR_BASE,
            "DR_MV_MOD_ABS": self.DR_MV_MOD_ABS,
            "DR_MV_RA_OVERRIDE": self.DR_MV_RA_OVERRIDE,
        }

        self.hand_state_v2 = HandFollowStateV2()
        self.pose_latch = _PoseLatch(self.get_current_posx, self._dsr_lock)
        self._latch_warned = False

        if slow:
            hf2.SERVO_VEL_LIMIT = list(SLOW_SERVO_VEL_LIMIT)
            hf2.SERVO_ACC_LIMIT = list(SLOW_SERVO_ACC_LIMIT)

        print(f"[v2] 손 추종 = hand_follow_v2 (servol 스트리밍) / "
              f"dry_run={dry_run} / servo_vel={hf2.SERVO_VEL_LIMIT}")

    # ------------------------------------------------------------------
    # 카메라 스레드 쪽 (부모가 cam_lock을 쥔 채로 매 프레임 호출한다)
    # ------------------------------------------------------------------
    def _update_hand_follow_state(self, hand, depth_img):
        """[부모] camera 좌표만 저장 -> 추종 루프가 나중에 base로 변환 (시간 불일치)
        [v2]   이 프레임 시각에 가장 가까운 로봇 자세를 latch에서 꺼내
               여기서 base 좌표까지 변환해 저장한다.

        ROS 호출을 하지 않는다 - cam_lock을 쥔 상태라 여기서 DSR 락을 잡으면
        추종 루프와 교착이 난다 (파일 상단 설명 참고).
        """
        now = time.time()
        capture_posx, age = self.pose_latch.nearest(now)
        if capture_posx is None:
            # 폴링이 아직 첫 표본을 못 채웠다. 이 프레임은 건너뛴다 - 틀린 자세로
            # 변환하느니 갱신을 한 번 거르는 게 낫다.
            if not self._latch_warned:
                print("[v2] 자세 latch가 아직 비어 있어 이 프레임은 건너뜁니다.")
                self._latch_warned = True
            return

        update_hand_follow_state_v2(
            self.hand_state_v2, hand, depth_img, self.intrinsics,
            self.handeye, capture_posx, capture_ts=now,
        )

    # ------------------------------------------------------------------
    # 추종 루프 (부모 execute_motion_task가 이 이름으로 호출한다)
    # ------------------------------------------------------------------
    def follow_hand_until_pinch(self, timeout_sec=180.0):
        """[부모] amovel(override) + 데드밴드 + sleep(0.1) 폴링
        [v2]   servol 스트리밍 + One-Euro + 속도 예측 + 프레임 이벤트 구동

        반환/예외 계약은 부모와 같다: base 좌표 target(ndarray) 반환, 못 찾으면
        TaskError("POINTING_NOT_FOUND"). HandFollowerV2는 TimeoutError를 던지므로
        여기서 변환한다 - 안 그러면 부모 run_task의 TaskError 처리(홈 복귀)를
        건너뛰고 프로세스가 그냥 죽는다.
        """
        self.set_phase("HAND_FOLLOW", "손 추종 준비 중 (v2)")
        follower = HandFollowerV2(
            self.api, self.hand_state_v2, self.handeye,
            on_status=lambda s: self.set_phase("HAND_FOLLOW", s),
            dry_run=self.follow_dry_run,
        )

        self._latch_warned = False
        self.pose_latch.start()
        try:
            target = follower.run(timeout_sec=timeout_sec)
        except TimeoutError as e:
            raise TaskError("POINTING_NOT_FOUND", str(e))
        finally:
            self.pose_latch.stop()
            print(f"[v2 추종 진단] {follower.diag}")
            print(f"[v2 자세 latch 진단] {self.pose_latch.diag}")
            if self.follow_dry_run:
                print("[v2] dry-run이라 로봇은 추종 단계에서 움직이지 않았습니다. "
                      "last_age_ms를 보고 PREDICT_LEAD_SEC를 정한 뒤 --live로 실행하세요.")
        return np.asarray(target, dtype=float)

    def shutdown(self):
        self.pose_latch.stop()
        super().shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--task", help="음성 없이 단일 태스크 실행 (bring/hammering/brushing)")
    parser.add_argument("--tool", default="hammer")
    parser.add_argument("--live", action="store_true",
                        help="추종 단계에서 실제로 servol을 보낸다 (기본은 dry-run: 로그만)")
    parser.add_argument("--slow", action="store_true",
                        help="추종 속도를 보수적으로 낮춘다 (--live 첫 시운전용)")
    args, _ = parser.parse_known_args()

    if args.live:
        print("=" * 60)
        print(" [주의] --live: 손 추종 단계에서 로봇이 실제로 움직입니다.")
        print("        비상정지에 손이 닿는 위치에 있는지 확인하세요.")
        print("=" * 60)

    ex = None
    try:
        ex = TaskExecutorV2(use_voice=(args.task is None),
                            dry_run=not args.live, slow=args.slow)
        if args.task:
            ex.run_task(args.task, args.tool)
        else:
            ex.run_voice_loop()
    except KeyboardInterrupt:
        print("\n[종료] Ctrl+C")
    except TaskError as e:
        print(f"\n[초기화 실패] {e}")
        sys.exit(1)
    finally:
        if ex is not None:
            ex.shutdown()


if __name__ == "__main__":
    main()
