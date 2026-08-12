"""
hand_follow_v2.py

task_executor.py의 "사람 손 실시간 추종" 부분(_update_hand_follow_state /
follow_hand_until_pinch)을 재작성한 v2. 원본 파일은 건드리지 않고 이 모듈만
새로 만들었다 — task_executor.py는 995줄이라 통째로 복사하면 원본과 갈라져서
관리가 안 되기 때문에, 실제로 바뀌는 "추종 서브시스템"만 떼어냈다.
(연결 방법은 이 파일 맨 아래 "== task_executor.py 연결법 ==" 참고)

주석 규약: 바뀐 곳마다 [원래] / [v2] 를 달아뒀다.

---------------------------------------------------------------------------
왜 바꿨나 — 원래 구조가 "실시간 느낌"이 안 났던 4가지 이유
---------------------------------------------------------------------------
(1) 좌표 변환의 시간 불일치  ★근본 원인★
    [원래] task_executor.py:757
        hand_base = handeye.transform_to_base(st["hand_xyz_m"] * 1000.0)
      base2cam 인자를 안 넘겨서 handeye.py:44-45가 내부에서 get_current_posx()를
      "지금" 조회한다. 그런데 hand_xyz_m은 카메라 스레드가 최대 100ms 전에
      측정한 값이다. 카메라가 그리퍼에 붙어있으므로(handeye.py:9, eye-in-hand)
      그 사이 로봇이 움직인 만큼이 통째로 오차가 된다.

          t0: 카메라가 손 측정      (로봇 자세 A)
          t1: 그 값을 자세 B로 변환  → (B - A) 만큼 오차
          → 오차가 로봇을 움직이고, 움직이면 카메라가 움직이고, 다시 오차...

      robot_replay.py:19-25가 "계속 쫓아가기는 발산해서 못 고친다"고 포기한
      현상의 실체가 이것이다. eye-in-hand라서 발산하는 게 아니라, 시각 t0의
      측정값에 시각 t1의 변환행렬을 곱해서 발산한다.
    [v2] 카메라 스레드가 프레임을 잡은 "그 순간"의 로봇 자세로 base2cam을
      고정(latch)해서, 공유 상태에 camera 좌표가 아니라 **base 좌표**를 넣는다.
      추종 루프는 로봇 자세를 조회할 일이 아예 없어지고, 관측이 로봇 움직임과
      분리된다. 잔여 오차 = 노출→취득 지연(~20ms) x 손 속도 ≈ 수 mm.

(2) amovel(override)는 연속 추종용 프리미티브가 아님
    [원래] task_executor.py:766, HAND_FOLLOW_ACC_MM_S2 = 100.0
      100mm/s에 도달하는 데 1초 / 그 사이 50mm를 간다. 재목표 주기는 100ms라
      로봇은 순항 속도에 도달할 기회 없이 계속 가속 초입에서 재계획된다.
      → "굼뜬" 체감의 직접 원인.
    [v2] servol() 스트리밍(DSR_ROBOT2.py:1554). servol_stream 토픽으로 publish
      하는 non-blocking API라 매 사이클 목표를 흘려보내면 컨트롤러가 이어서
      블렌딩한다. servol_rt와 달리 별도 RT 모드 셋업이 필요 없다.

(3) 데드밴드가 계단식 움직임을 만듦
    [원래] HAND_FOLLOW_DEADBAND_MM=25 / HAND_FOLLOW_RETARGET_MM=15
      (1)의 노이즈를 가리려는 대증요법인데, "25mm 참다가 툭" 튀는 느낌을 만든다.
    [v2] 데드밴드 제거. (1)로 노이즈 원인을 없애고 One-Euro 필터로 잔떨림을
      잡는다. One-Euro는 원래 이런 대화형 저지연 추종용 필터다.

(4) 지연 보상이 전혀 없음
    [원래] 순수 위치 추종 → 항상 손 뒤를 늦게 따라간다.
    [v2] 속도 피드포워드(lead prediction): target = pos + v_hand * t_lead.
      "늦게 따라오는" 걸 "같이 움직이는"으로 바꿔주는 핵심.
      단, 트래킹이 한 프레임 튀었을 때 로봇이 튀어나가면 안 되므로
      예측량은 PREDICT_MAX_MM으로 클램프한다.

---------------------------------------------------------------------------
안전 (servol은 amovel과 달리 안전 프로파일이 내장돼 있지 않다)
---------------------------------------------------------------------------
publish 전에 우리 코드에서 직접 클램프한다:
  - 작업범위      : MAX_REACH_MM / MIN_SAFE_Z_MM  (원래 task_executor.py:759와 동일)
  - 사이클당 변위 : MAX_STEP_MM  [v2 신규] 한 사이클에 이 이상 못 움직인다
  - 손 놓침       : [원래] 상태문구만 바꾸고 방치 → 스트리밍에서는 마지막 목표가
                    계속 나가므로 위험. [v2] 명시적으로 현재 위치 홀드.

!! 실기 미검증 !!  이 파일은 하드웨어 없이 작성했다. 첫 실행 전 확인할 것:
  - inspect.signature(DSR_ROBOT2.servol) 로 파라미터 순서/이름 확인
  - SERVO_* 상수는 보수적으로 잡아뒀다. 반드시 낮은 값에서 시작해 올릴 것
  - 첫 시운전은 SAFE_DRY_RUN=True (publish 없이 로그만) 로 궤적을 먼저 볼 것
"""

import threading
import time

import numpy as np

from . import pose_estimation as pe

# ---------------------------------------------------------------------------
# 상수 — [원래] 값은 task_executor.py:86-96
# ---------------------------------------------------------------------------
DEPTH_SCALE = 0.001

HAND_FOLLOW_ABOVE_MM = 120.0     # [원래와 동일] 추종 중 손 위에서 유지할 높이

# [원래] HAND_FOLLOW_DEADBAND_MM=25 / HAND_FOLLOW_RETARGET_MM=15
# [v2]   삭제. 필터+시간동기화로 대체 (위 (3) 참고)

# [원래] HAND_FOLLOW_LOOP_SEC = 0.1 (10Hz, time.sleep 고정)
# [v2]   새 프레임이 오면 깨어나는 이벤트 구동. 아래는 상한/하한.
FOLLOW_PERIOD_SEC = 0.033        # 스트리밍 목표 주기 (~30Hz)
FOLLOW_WAIT_TIMEOUT_SEC = 0.1    # 새 프레임이 안 와도 이 주기로는 깨어남

# [원래] HAND_FOLLOW_VEL_MM_S=100 / HAND_FOLLOW_ACC_MM_S2=100 (amovel용)
# [v2]   servol용 limit. vel/acc는 [직선 mm/s, 회전 deg/s] 2원소 리스트.
SERVO_VEL_LIMIT = [250.0, 90.0]
SERVO_ACC_LIMIT = [500.0, 180.0]
# servol의 time = 이 명령을 몇 초에 걸쳐 수행할지. 주기보다 약간 크게 잡아야
# 명령 사이가 매끄럽게 블렌딩된다 (너무 크면 굼뜨고, 너무 작으면 덜컥거림).
SERVO_TIME_SEC = 0.06

# [v2 신규] One-Euro 필터 파라미터.
# smooth_trajectory.py:137 _one_euro와 같은 수식이지만 그건 전체 배열을 한 번에
# 처리하는 오프라인 배치 버전이라 실시간에 못 쓴다. 여기서는 스트리밍(1샘플씩)
# 버전으로 다시 구현했다. 값은 smooth_trajectory.py:137의 기본값과 동일.
ONE_EURO_MIN_CUTOFF = 1.5        # 낮을수록 부드럽지만 지연↑
ONE_EURO_BETA = 0.02             # 클수록 빠른 움직임에서 필터가 약해짐(지연↓)
ONE_EURO_D_CUTOFF = 1.0

# [v2 신규] 이상치 게이트.
# One-Euro는 "빠른 움직임에서 필터를 약하게" 거는 게 설계라, 트래킹이 한 프레임
# 튄 것과 진짜 빠른 손을 구분하지 못한다 (실측: 200mm 스파이크 -> 필터 출력이
# 165mm 따라감). 그래서 필터 앞단에서 먼저 걸러낸다.
OUTLIER_REJECT_MM = 80.0         # 한 프레임에 이 이상 튀면 일단 거부
OUTLIER_MAX_REJECT = 3           # 연속 이만큼 거부되면 진짜 이동으로 인정(리셋)

# [v2 신규] 지연 보상 (위 (4))
PREDICT_LEAD_SEC = 0.12          # 실측 지연으로 교체할 것 (측정법은 파일 하단)
PREDICT_MAX_MM = 50.0            # 예측 보정 상한 — 트래킹 튐 방지
VEL_SMOOTH_ALPHA = 0.35          # 속도 추정 저역통과 (0=안 믿음, 1=생값)

# 안전
MAX_REACH_MM = 900.0             # [원래와 동일] task_executor.py:101
MIN_SAFE_Z_MM = 20.0             # [원래와 동일] task_executor.py:70
MAX_STEP_MM = 25.0               # [v2 신규] 한 사이클 최대 변위
HAND_LOST_SEC = 0.6              # [원래와 동일] task_executor.py:92

# pinch — [원래와 동일] task_executor.py:94-96
PINCH_TARGET_THRESHOLD_M = 0.10
PINCH_CONFIRM_FRAMES = 5
PINCH_SETTLE_COLLECT_SEC = 0.5

# [v2 신규] 첫 시운전용. True면 servol을 publish하지 않고 로그만 찍는다.
SAFE_DRY_RUN = True

_PALM_LANDMARKS = [0, 5, 9, 13, 17]   # [원래와 동일] task_executor.py:645
_THUMB_TIP, _INDEX_TIP = 4, 8


# ---------------------------------------------------------------------------
# One-Euro 필터 (스트리밍 버전)
# ---------------------------------------------------------------------------
class _LowPass:
    def __init__(self):
        self.y = None

    def __call__(self, x, alpha):
        self.y = x if self.y is None else alpha * x + (1.0 - alpha) * self.y
        return self.y


def _alpha(cutoff, dt):
    return 1.0 / (1.0 + 1.0 / (2.0 * np.pi * cutoff * dt))


class OneEuro3D:
    """3D 위치용 One-Euro 필터 + 속도 추정기.

    [원래] 필터 없음 — 매 프레임 raw depth median을 그대로 썼다
           (task_executor.py:664). 잔떨림은 25mm 데드밴드로 가렸다.
    [v2]   빠르게 움직일수록 cutoff를 높여(=필터를 약하게) 지연을 줄이고,
           멈춰 있을 때는 강하게 걸어 떨림을 없앤다. 부산물로 나오는
           속도 추정값(dx_hat)을 지연 보상 예측에 그대로 재사용한다.
    """

    def __init__(self, min_cutoff=ONE_EURO_MIN_CUTOFF, beta=ONE_EURO_BETA,
                 d_cutoff=ONE_EURO_D_CUTOFF):
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self._x = [_LowPass() for _ in range(3)]
        self._dx = [_LowPass() for _ in range(3)]
        self._prev_raw = None        # ★ 미분용: 직전 "생" 측정값
        self._prev_out = None        # 출력(이상치 게이트 기준점)
        self._prev_t = None
        self._reject_run = 0
        self.velocity = np.zeros(3)  # 필터링된 속도 [mm/s]

    def reset(self):
        self.__init__(self.min_cutoff, self.beta, self.d_cutoff)

    def __call__(self, x, t):
        x = np.asarray(x, dtype=float)
        if self._prev_raw is None:
            self._prev_raw, self._prev_out, self._prev_t = x.copy(), x.copy(), t
            for i in range(3):
                self._x[i](x[i], 1.0)
            return x.copy()

        dt = max(t - self._prev_t, 1e-3)

        # --- 이상치 게이트 [v2 신규] ---
        # 직전 출력에서 한 프레임에 OUTLIER_REJECT_MM 이상 튀면 버린다.
        # 다만 연속으로 계속 튀면 그건 노이즈가 아니라 진짜로 손이 순간이동한
        # 것(재검출 등)이므로 리셋하고 받아들인다.
        if np.linalg.norm(x - self._prev_out) > OUTLIER_REJECT_MM:
            self._reject_run += 1
            if self._reject_run <= OUTLIER_MAX_REJECT:
                return self._prev_out.copy()     # 이번 측정 무시, 시간도 안 넘김
            self.reset()
            self._prev_raw, self._prev_out, self._prev_t = x.copy(), x.copy(), t
            for i in range(3):
                self._x[i](x[i], 1.0)
            return x.copy()
        self._reject_run = 0
        self._prev_t = t

        out = np.empty(3)
        for i in range(3):
            # [수정] 미분 기준을 직전 "필터 출력"에서 직전 "생 측정값"으로 바꿈.
            # 필터 출력은 뒤처져 있어서 (x - out_prev)/dt 는 속도를 과대추정한다
            # (실측: 참값 200mm/s -> 328mm/s, +64%). 예측에 그 값을 쓰면 손을
            # 앞질러 가고, 과예측은 진동의 양성 피드백이라 위험하다.
            # smooth_trajectory.py:137의 오프라인 버전은 이 형태지만, 거기선
            # 속도 추정값을 cutoff 조절에만 쓰고 예측에는 안 써서 문제가 없었다.
            dx = (x[i] - self._prev_raw[i]) / dt
            dx_hat = self._dx[i](dx, _alpha(self.d_cutoff, dt))
            self.velocity[i] = dx_hat
            cutoff = self.min_cutoff + self.beta * abs(dx_hat)
            out[i] = self._x[i](x[i], _alpha(cutoff, dt))
        self._prev_raw = x.copy()
        self._prev_out = out.copy()
        return out


# ---------------------------------------------------------------------------
# 카메라 스레드 쪽 — 시간 동기화된 상태 갱신
# ---------------------------------------------------------------------------
class HandFollowStateV2:
    """카메라 스레드가 쓰고 추종 루프가 읽는 공유 상태.

    [원래] task_executor.py:282-288의 dict + cam_lock.
           camera 좌표(hand_xyz_m)를 저장 → 읽는 쪽에서 뒤늦게 base로 변환.
    [v2]   base 좌표를 저장한다. 변환은 프레임을 잡은 카메라 스레드가
           "그 순간의 로봇 자세"로 이미 끝내둔다 (위 (1)).
           또 Condition을 써서 새 프레임이 들어오면 추종 루프를 깨운다
           ([원래]는 time.sleep(0.1) 고정 폴링).
    """

    def __init__(self):
        self.cond = threading.Condition()
        self.seq = 0                 # 프레임 일련번호 (루프가 새 데이터 판별용)
        self.ts = 0.0                # 프레임 캡처 시각
        self.hand_base_mm = None     # 손 중심, base 좌표 [mm]
        self.pinch_base_mm = None    # pinch 중점, base 좌표 [mm]
        self.pinch_dist_m = None
        self.pinch_streak = 0
        self.pinch_history = []      # [(ts, base_mm)] 정밀 재측정용

    def reset(self):
        with self.cond:
            self.seq = 0
            self.ts = 0.0
            self.hand_base_mm = None
            self.pinch_base_mm = None
            self.pinch_dist_m = None
            self.pinch_streak = 0
            self.pinch_history.clear()

    def reset_streak(self):
        """손을 놓쳤을 때 pinch 진행도만 끊는다.

        [원래] task_executor.py:379-380은 카메라 스레드가 hand=None인 프레임에서
        직접 streak을 0으로 만들었다. v2는 hand가 있는 프레임에서만 상태를
        갱신하므로 그 경로가 없다 - 대신 추종 루프가 '손 놓침'을 판정할 때
        여기를 부른다. 안 그러면 손이 사라진 동안 streak이 남아 있다가
        (depth 실패 프레임은 streak을 안 끊는 규칙과 겹쳐) 손이 다시
        나타나는 순간 엉뚱하게 pinch가 확정될 수 있다."""
        with self.cond:
            self.pinch_streak = 0

    def snapshot(self):
        with self.cond:
            return {
                "seq": self.seq, "ts": self.ts,
                "hand_base_mm": None if self.hand_base_mm is None else self.hand_base_mm.copy(),
                "pinch_base_mm": None if self.pinch_base_mm is None else self.pinch_base_mm.copy(),
                "pinch_dist_m": self.pinch_dist_m,
                "pinch_streak": self.pinch_streak,
            }

    def wait_new(self, last_seq, timeout):
        """새 프레임(seq 변화)을 기다린다. [v2 신규 — 원래는 sleep 고정]"""
        with self.cond:
            if self.seq != last_seq:
                return
            self.cond.wait(timeout)


def update_hand_follow_state_v2(state, hand, depth_img, intrinsics, handeye,
                                capture_posx, capture_ts=None):
    """카메라 스레드에서 매 프레임 호출.

    [원래] task_executor.py:647-690 _update_hand_follow_state(hand, depth_img)
           → camera 좌표만 저장. base 변환은 추종 루프가 나중에 수행.
    [v2]   capture_posx(= 이 프레임을 잡은 순간의 로봇 posx)를 받아서
           base2cam을 고정하고, base 좌표까지 여기서 변환해 저장한다.
           handeye.get_base2cam(posx)는 이미 이 인자를 받게 돼 있다
           (handeye.py:30) — 설계는 준비돼 있었는데 추종 경로에서만 안 썼다.

    Args:
        capture_posx: wait_for_frames() 직후 조회한 get_current_posx()[0]
        capture_ts:   프레임 캡처 시각 (None이면 time.time())
    """
    now = capture_ts if capture_ts is not None else time.time()

    # ★ 이 프레임 전용 변환행렬을 고정. 이후 이 함수 안에서만 쓴다.
    base2cam = handeye.get_base2cam(capture_posx)

    def to_base_mm(xyz_m):
        return np.asarray(handeye.transform_to_base(np.asarray(xyz_m) * 1000.0,
                                                    base2cam=base2cam), dtype=float)

    # --- 손 중심: palm landmark 픽셀 평균 + depth median (원래 로직 그대로) ---
    hand_base = None
    depths, us, vs = [], [], []
    for li in _PALM_LANDMARKS:
        u, v = hand[li]
        d = pe.robust_pixel_depth_m(depth_img, u, v, DEPTH_SCALE, patch_radius=3)
        if d is not None and d > 0:
            depths.append(d)
            us.append(u)
            vs.append(v)
    if len(depths) >= 2:
        depth_m = float(np.median(depths))
        u_c, v_c = float(np.mean(us)), float(np.mean(vs))
        hand_base = to_base_mm(pe.pixel_to_camera_xyz_m(u_c, v_c, depth_m, intrinsics))

    # --- pinch: 엄지끝(4) - 검지끝(8) (원래 로직 그대로) ---
    pinch_base, pinch_dist = None, None
    d_t = pe.robust_pixel_depth_m(depth_img, hand[_THUMB_TIP][0], hand[_THUMB_TIP][1],
                                  DEPTH_SCALE, patch_radius=4)
    d_i = pe.robust_pixel_depth_m(depth_img, hand[_INDEX_TIP][0], hand[_INDEX_TIP][1],
                                  DEPTH_SCALE, patch_radius=4)
    if d_t is not None and d_i is not None:
        p_t = pe.pixel_to_camera_xyz_m(hand[_THUMB_TIP][0], hand[_THUMB_TIP][1], d_t, intrinsics)
        p_i = pe.pixel_to_camera_xyz_m(hand[_INDEX_TIP][0], hand[_INDEX_TIP][1], d_i, intrinsics)
        pinch_dist = float(np.linalg.norm(np.asarray(p_t) - np.asarray(p_i)))
        pinch_base = to_base_mm((np.asarray(p_t) + np.asarray(p_i)) / 2.0)

    with state.cond:
        if hand_base is not None:
            state.hand_base_mm = hand_base
            state.ts = now
        if pinch_dist is not None:
            state.pinch_dist_m = pinch_dist
            state.pinch_base_mm = pinch_base
            if pinch_dist <= PINCH_TARGET_THRESHOLD_M:
                state.pinch_streak += 1
                state.pinch_history.append((now, pinch_base))
                if len(state.pinch_history) > 40:
                    del state.pinch_history[:-40]
            else:
                state.pinch_streak = 0
        else:
            state.pinch_dist_m = None
            # [원래와 동일] depth 실패 프레임은 streak을 끊지 않는다
        state.seq += 1
        state.cond.notify_all()      # [v2 신규] 추종 루프 깨우기


# ---------------------------------------------------------------------------
# 추종 루프 (servol 스트리밍)
# ---------------------------------------------------------------------------
class HandFollowerV2:
    """[원래] task_executor.py:692-784 follow_hand_until_pinch
       [v2]   같은 계약(= base 좌표 target ndarray 반환 / 실패 시 예외)이지만
              내부는 시간동기화 상태 + One-Euro + 예측 + servol 스트리밍.

    Args:
        api: DSR 함수 묶음 dict. task_executor._connect_robot()이 만드는 것과
             같은 형태를 기대하며, 최소한 아래 키가 있어야 한다:
               servol, movel, mwait, get_current_posx,
               DR_BASE, DR_MV_MOD_ABS, DR_MV_RA_OVERRIDE
        state: HandFollowStateV2
        on_status: 상태문구 콜백 (UI용). 없으면 무시.
    """

    def __init__(self, api, state, handeye, on_status=None, dry_run=SAFE_DRY_RUN):
        self.api = api
        self.state = state
        self.handeye = handeye
        self.on_status = on_status or (lambda s: None)
        self.dry_run = dry_run
        self.filter = OneEuro3D()
        # 진단용 — 실기에서 지연/속도를 눈으로 보려고 남겨둔다
        self.diag = {"cycles": 0, "published": 0, "max_step_mm": 0.0,
                     "last_age_ms": 0.0, "clamped": 0}

    # -- 안전 클램프 -------------------------------------------------------
    def _clamp(self, target, last_cmd):
        """[v2 신규] servol은 안전 프로파일이 내장돼 있지 않으므로
        publish 직전에 직접 건다. 하나라도 걸리면 diag['clamped'] 증가."""
        t = np.asarray(target, dtype=float).copy()
        clamped = False

        # 1) 사이클당 변위 제한 — 트래킹이 튀어도 로봇은 천천히만 반응
        if last_cmd is not None:
            step = t - last_cmd
            n = float(np.linalg.norm(step))
            if n > MAX_STEP_MM:
                t = last_cmd + step * (MAX_STEP_MM / n)
                clamped = True
            self.diag["max_step_mm"] = max(self.diag["max_step_mm"], min(n, MAX_STEP_MM))

        # 2) 최소 안전 높이 [원래와 동일한 기준]
        if t[2] < MIN_SAFE_Z_MM:
            t[2] = MIN_SAFE_Z_MM
            clamped = True

        # 3) 작업범위 — [원래] 범위 밖이면 그냥 추종 보류(task_executor.py:777)
        #    [v2] 스트리밍은 중간에 빼먹으면 덜컥거리므로, 버리지 말고
        #         반경 안으로 끌어당긴 목표를 계속 흘려보낸다.
        r = float(np.linalg.norm(t))
        if r > MAX_REACH_MM:
            t = t * (MAX_REACH_MM / r)
            clamped = True

        if clamped:
            self.diag["clamped"] += 1
        return t, clamped

    def _servol(self, xyz, rpy):
        """[원래] amovel(..., ra=DR_MV_RA_OVERRIDE)  (task_executor.py:766)
        [v2]   servol 스트리밍. non-blocking이라 mwait 하지 않는다."""
        pos = [float(v) for v in (*xyz, *rpy)]
        if self.dry_run:
            self.diag["published"] += 1
            return
        self.api["servol"](pos,
                           vel=[float(v) for v in SERVO_VEL_LIMIT],
                           acc=[float(a) for a in SERVO_ACC_LIMIT],
                           time=float(SERVO_TIME_SEC))
        self.diag["published"] += 1

    def _halt(self):
        """추종 정지. [원래와 동일] 현재 위치로 movel override 후 mwait.

        !! 실기 확인 필요 !! servol 스트리밍을 흘리다가 movel로 덮어쓰는 게
        이 컨트롤러에서 매끄럽게 처리되는지 확인할 것. 덜컥거리면 스트리밍을
        먼저 몇 사이클 "현재 위치 고정"으로 흘려 감속시킨 뒤 movel 할 것."""
        cur, _ = self.api["get_current_posx"]()
        self.api["movel"]([float(v) for v in cur],
                          vel=100.0, acc=100.0,
                          ref=self.api["DR_BASE"],
                          mod=self.api["DR_MV_MOD_ABS"],
                          ra=self.api["DR_MV_RA_OVERRIDE"])
        self.api["mwait"]()

    # -- 메인 루프 ---------------------------------------------------------
    def run(self, timeout_sec=180.0):
        """손을 추종하다가 pinch가 확정되면 base 좌표 target(ndarray)을 반환.

        [원래] task_executor.py:717-784의 while 루프
        [v2]   달라진 점:
                 - sleep(0.1) 폴링 → 새 프레임 이벤트 대기
                 - 매 사이클 get_current_posx() 2회 → 0회 (자세는 시작 시 1회 latch)
                 - 데드밴드 게이팅 삭제 → 매 사이클 목표 스트리밍
                 - One-Euro 필터 + 속도 예측 추가
                 - 손 놓쳤을 때 '보류'(방치) → 현재 위치 홀드
        """
        self.state.reset()
        self.filter.reset()
        self.on_status("손 추종 중 - 엄지와 검지를 모으면 그 위치가 타겟이 됩니다")

        # [v2] 자세는 시작 시 한 번만 읽어서 고정한다.
        # [원래]는 매 사이클 get_current_posx()로 읽어 cur[3:6]을 그대로 재사용했는데
        # (task_executor.py:760,766), 그러면 자기 명령의 결과를 다시 입력으로
        # 먹는 셈이라 회전축이 서서히 드리프트할 수 있다.
        start_posx, _ = self.api["get_current_posx"]()
        hold_rpy = [float(start_posx[3]), float(start_posx[4]), float(start_posx[5])]
        last_cmd = np.array([float(start_posx[0]), float(start_posx[1]), float(start_posx[2])])

        start = time.time()
        last_seq = -1
        streaming = False

        while True:
            now = time.time()
            if now - start > timeout_sec:
                if streaming:
                    self._halt()
                raise TimeoutError(
                    f"POINTING_NOT_FOUND: {timeout_sec}초 내 pinch 제스처를 확인하지 못함")

            # [v2] 새 프레임이 올 때까지 대기 (없으면 timeout으로 깨어남)
            self.state.wait_new(last_seq, FOLLOW_WAIT_TIMEOUT_SEC)
            st = self.state.snapshot()
            last_seq = st["seq"]
            self.diag["cycles"] += 1

            # --- 1) pinch 확정? (원래 로직 유지, 좌표계만 base로) ---
            # 상태가 신선할 때만 인정한다 - 손을 놓친 동안 남아 있던 streak으로
            # 확정되는 것을 막는다 (reset_streak 설명 참고).
            state_fresh = now - st["ts"] <= HAND_LOST_SEC
            if (state_fresh and st["pinch_streak"] >= PINCH_CONFIRM_FRAMES
                    and st["pinch_base_mm"] is not None):
                # pinch_dist_m은 depth가 빈 프레임에서 None이 된다(위 규칙). 확정
                # 순간에 하필 None이면 예전에는 여기서 TypeError로 죽었다.
                dist_txt = (f"{st['pinch_dist_m']:.3f}m" if st["pinch_dist_m"] is not None
                            else "직전 프레임 depth 없음")
                print(f"[PINCH_DETECTED] 거리 {dist_txt} "
                      f"({st['pinch_streak']}프레임 연속) -> 로봇 정지 후 정밀 측정")
                self._halt()
                streaming = False
                # 정지 상태에서 신선한 샘플만 다시 수집.
                # [원래] 로봇이 움직이는 동안 모인 샘플은 (1)의 오차로 오염돼
                #        있어서 반드시 버려야 했다.
                # [v2]  (1)을 고쳤으므로 움직이는 중 샘플도 원리상 유효하지만,
                #       정지 재측정이 더 정확한 건 그대로라 유지한다.
                with self.state.cond:
                    self.state.pinch_history.clear()
                time.sleep(PINCH_SETTLE_COLLECT_SEC)
                t_ref = time.time()
                with self.state.cond:
                    fresh = [p for ts, p in self.state.pinch_history
                             if ts >= t_ref - PINCH_SETTLE_COLLECT_SEC and p is not None]
                if fresh:
                    target = np.median(np.stack(fresh), axis=0)
                    src = f"정지 후 재측정 {len(fresh)}샘플"
                else:
                    target = st["pinch_base_mm"]   # 손을 이미 뗐으면 직전 값
                    src = "추종 중 마지막 측정값"
                print(f"[PINCH_CONFIRMED] target(base) = {np.round(target, 1)} mm ({src})")
                return np.asarray(target, dtype=float)

            # --- 2) 손 유효성 ---
            fresh_hand = (st["hand_base_mm"] is not None
                          and now - st["ts"] <= HAND_LOST_SEC)
            if not fresh_hand:
                # [원래] 상태문구만 바꾸고 아무것도 안 함 → 스트리밍에선 위험
                # [v2]  현재 위치를 계속 흘려보내 명시적으로 정지시킨다
                if streaming:
                    self._servol(last_cmd, hold_rpy)
                self.filter.reset()          # 다시 잡히면 과거 속도로 튀지 않게
                self.state.reset_streak()    # 놓친 동안 남은 pinch 진행도 폐기
                self.on_status("손 탐색 중... (손을 카메라에 보여주세요)")
                continue

            # --- 3) 필터 + 지연 보상 예측 ---
            # [v2 신규] 여기가 "실시간 느낌"을 만드는 핵심 두 줄
            filtered = self.filter(st["hand_base_mm"], st["ts"])
            lead = self.filter.velocity * PREDICT_LEAD_SEC
            n = float(np.linalg.norm(lead))
            if n > PREDICT_MAX_MM:           # 트래킹 튐이 로봇 급발진으로 가지 않도록
                lead = lead * (PREDICT_MAX_MM / n)

            goal = filtered + lead + np.array([0.0, 0.0, HAND_FOLLOW_ABOVE_MM])

            # --- 4) 안전 클램프 후 스트리밍 ---
            cmd, clamped = self._clamp(goal, last_cmd)
            self._servol(cmd, hold_rpy)
            last_cmd = cmd
            streaming = True

            age_ms = (now - st["ts"]) * 1000.0
            self.diag["last_age_ms"] = age_ms
            dtxt = f"{st['pinch_dist_m']:.2f}m" if st["pinch_dist_m"] is not None else "-"
            self.on_status(f"손 추종 중 (지연 {age_ms:.0f}ms, pinch {dtxt})"
                           f"{' [clamp]' if clamped else ''} - 엄지+검지를 모으세요")

            # 스트리밍 주기 유지 (프레임이 30Hz보다 빨리 와도 과publish 방지)
            dt = time.time() - now
            if dt < FOLLOW_PERIOD_SEC:
                time.sleep(FOLLOW_PERIOD_SEC - dt)


# ---------------------------------------------------------------------------
# == task_executor.py 연결법 ==  (원본을 안 건드렸으므로 아래 3곳만 손대면 된다)
# ---------------------------------------------------------------------------
# 1) __init__ (task_executor.py:282 근처) — 상태 객체 교체
#       from .hand_follow_v2 import HandFollowStateV2, HandFollowerV2
#       self.hand_follow_v2 = HandFollowStateV2()
#
# 2) _camera_worker (task_executor.py:316 직후) — 캡처 순간의 로봇 자세 latch
#       frames = self.pipeline.wait_for_frames(5000)
#       cap_ts = time.time()
#       cap_posx = None
#       if self.phase == "HAND_FOLLOW":
#           cap_posx, _ = self.get_current_posx()   # ★ 프레임과 같은 시점
#    그리고 task_executor.py:376-380의 HAND_FOLLOW 분기를 아래로 교체:
#       if phase == "HAND_FOLLOW" and cap_posx is not None:
#           if hand is not None:
#               update_hand_follow_state_v2(
#                   self.hand_follow_v2, hand, depth_img, self.intrinsics,
#                   self.handeye, cap_posx, cap_ts)
#           else:
#               with self.hand_follow_v2.cond:
#                   self.hand_follow_v2.pinch_streak = 0
#                   self.hand_follow_v2.seq += 1
#                   self.hand_follow_v2.cond.notify_all()
#
#    ※ 위 (5) 부수 병목: task_executor.py:403-415의 JPEG 인코딩 + 파일 2개 쓰기 +
#      imshow가 매 프레임 돈다. HAND_FOLLOW 중에는 10Hz로 throttle 할 것
#      (예: if phase != "HAND_FOLLOW" or camera_tick % 3 == 0:).
#
#    ※ get_current_posx()는 ROS 서비스 호출이라 카메라 루프에 지연을 얹는다.
#      실측해서 10ms를 넘으면 /dsr01/msg/current_posx 토픽 구독으로 바꿀 것.
#
# 3) execute_motion_task (task_executor.py:909 근처) — 호출부 교체
#       [원래] target = self.follow_hand_until_pinch()
#       [v2]   follower = HandFollowerV2(self.api, self.hand_follow_v2,
#                                        self.handeye,
#                                        on_status=lambda s: self.set_phase("HAND_FOLLOW", s))
#              target = follower.run()
#              print("[추종 진단]", follower.diag)
#
# ---------------------------------------------------------------------------
# == 실기에서 할 일 (순서대로) ==
# ---------------------------------------------------------------------------
# (a) SAFE_DRY_RUN=True 로 먼저 실행. diag의 last_age_ms(측정→명령 지연)를 본다.
#     이 값이 PREDICT_LEAD_SEC를 정하는 근거다:
#       PREDICT_LEAD_SEC ≈ (last_age_ms 평균 + 로봇 응답지연) / 1000
#     로봇 응답지연은 servol 명령 후 실제 TCP가 움직이기 시작할 때까지의 시간을
#     get_current_posx()로 찍어 재면 된다. 모르겠으면 0.12에서 시작해
#     "손을 앞질러 간다" 싶으면 줄이고, "여전히 뒤따라온다" 싶으면 늘린다.
#
# (b) SAFE_DRY_RUN=False, 단 SERVO_VEL_LIMIT를 [100, 45] 정도로 낮춰서 시작.
#     떨림 없이 붙으면 단계적으로 올린다.
#
# (c) 발산 여부 확인: 손을 완전히 고정한 채 30초 두고 last_cmd가 한 방향으로
#     계속 흐르는지 본다. 흐르면 (1)이 아직 안 잡힌 것 →
#     cap_posx가 정말 그 프레임 시점인지, handeye 캘리브레이션이 맞는지 확인.
#     robot_replay.py:44-56이 말하는 "Z가 끝없이 올라감"이 이 증상이다.
#
# (d) 그래도 미세하게 흐르면 One-Euro를 세게(min_cutoff 1.5→0.8) 걸어보되,
#     그건 증상 완화지 해결이 아니라는 걸 기억할 것.
#
# ---------------------------------------------------------------------------
# == 시뮬레이션 검증 결과 (하드웨어 없이, 합성 데이터) ==
# ---------------------------------------------------------------------------
# depth 노이즈 σ=5mm / 30Hz 가정:
#   - 정지한 손 : raw 8.2mm -> 필터 후 3.6mm  (잔떨림 44%)
#   - 200mm/s 등속 이동 : 속도추정 205mm/s (참값 200), 예측 후 잔여오차 7.7mm
#   - 200mm 한프레임 스파이크 : 필터 출력 이동 0.0mm (이상치 게이트가 차단)
#
# ※ 남은 이슈: 정지 시 3.6mm 잔떨림이 그대로 로봇에 전달된다.
#   [원래]는 25mm 데드밴드가 이걸 가려줬지만 대신 계단식 움직임을 만들었다.
#   실기에서 로봇이 미세하게 웅웅거리면 ONE_EURO_MIN_CUTOFF를 1.5 -> 0.8로
#   낮춘다 (떨림↓, 지연↑ 트레이드오프). 데드밴드를 다시 넣는 건 마지막 수단.
#
# ※ 위 수치는 합성 노이즈 기준이다. 실제 RealSense depth는 거리/각도/재질에
#   따라 노이즈 특성이 다르므로 (a)에서 반드시 실측할 것.
