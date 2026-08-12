"""
task_executor.py

[Phase B] Hello Rokey -> STT -> LLM Intent -> Skill 선택 -> Task 실행.

지원 Task:
  bring     : "망치 가져와"  — 도구 픽업 -> (맞아/아니야) -> [bring skill 궤적]
              -> 사람 손 접근(50mm offset) -> 주먹(fist) 감지 -> 전달 -> 홈
  hammering : "망치질 해줘" — 도구 픽업 -> 도구 자세 정규화 -> (맞아/아니야)
              -> 손 따라가기(50mm) -> Pointing(검지) 확정 -> 검지 끝 = Runtime Target
              -> 시연 스킬을 target 기준 상대 궤적으로 실행 -> 도구 원위치 -> 홈
  brushing  : "솔질 해줘"   — hammering과 동일 흐름, brushing 스킬 실행

핵심 설계:
  - Skill = HOW (사람이 보여준 움직임, canonical skill JSON의 상대 궤적)
    Runtime Target = WHERE (실행 시 검지 끝으로 지정)      (91항)
  - LLM은 task/tool 분류만. 스킬 파일은 SkillRegistry(skill_id->path)로만
    접근 — LLM이 경로를 만들 수 없다.                       (66항)
  - 도구 확인: 잡고 들어올린 뒤 STT로 "맞아/아니야". 아니야면 원위치에
    내려놓고 재탐색, 최대 3회. 3회 실패 = TOOL_SELECTION_FAILED. (68~69항)
  - 손 접근: 손 위치 자체가 아니라 hand->로봇 방향으로 50mm 떨어진 지점.
    한 번 이동 후 정지 (eye-in-hand 피드백 발산 방지).       (77~78항)
  - 도구 자세 정규화: 스킬 궤적은 "시연 때 도구가 놓여 있던 방향" 기준의 상대
    변위라, 도구를 가로로 놓고 실행하면 파지는 축에 맞춰 잘 되어도 이어지는
    궤적이 세로 기준으로 움직여 어긋나 보인다. 그래서 잡아 올린 직후 손목만
    돌려 도구를 기준 방향으로 세운 뒤 스킬을 실행한다
    (NORMALIZE_TOOL_ORIENTATION / compute_grasp_rz).
  - 실행 primitive: movel / movec / movesx(spline) — 실측 확인된 API만 사용.

사용:
    ros2 run ditto_system task_executor          # 음성 루프 (Hello Rokey)
    ros2 run ditto_system task_executor --task hammering --tool hammer
                                                 # 음성 없이 단일 태스크 (디버그)
"""

import argparse
import json
import os
import sys
import threading
import time
from collections import deque

os.environ.setdefault("TF_CPP_MIN_LOG_LEVEL", "3")
os.environ.setdefault("GLOG_minloglevel", "2")
os.environ.setdefault("HF_HUB_DISABLE_PROGRESS_BARS", "1")

import cv2
import numpy as np

from .paths import RAW_DIR, RUNTIME_DIR, SMOOTH_DIR, ensure_dirs
from .tasks import normalize_task, normalize_tool, tool_head_prompts, tool_prompts
from .text_overlay import put_texts
from .tuning import describe, tunable_bool, tunable_float
from .skill_registry import SkillRegistry
from . import pose_estimation as pe
# (hand_pointing의 포인팅 포즈 판별은 실전 인식률 문제로 미사용 —
#  검지 끝 연속 추적 + 2초 정지 판정(wait_fingertip_still_target)으로 대체)

# ---------------- 로봇/자세 상수 (robot_replay.py 실측값과 동일) ----------------
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ORIENTATION_RX_DEG = 155.69
ORIENTATION_RY_DEG = 179.97
ORIENTATION_RZ_DEG = 156.20
TOOL_AXIS_REFERENCE_DEG = 89.13
HOME_JOINT_DEG = [0, 0, 90, 0, 90, 0]

# --- 도구 자세 정규화 (도구가 어떤 방향으로 놓여 있어도 "시연 때 방향"으로 세워서 실행) ---
# 스킬 궤적(canonical skill)은 시연 당시의 베이스 좌표계 상대 변위다. 도구를
# 시연과 다른 방향으로 놓고 실행하면 파지는 도구 축에 맞춰 잘 되지만, 이어지는
# 궤적은 여전히 시연 방향으로 나가서 동작이 어긋나 보인다. 그래서 잡아 올린
# 직후 손목을 돌려 도구를 시연 때 방향으로 되돌린 다음 스킬을 실행한다.
# (UI 설정 > 모션 튜닝에서 끌 수 있다 — 정규화가 오히려 방해되는 도구가 있을 때)
NORMALIZE_TOOL_ORIENTATION = tunable_bool("NORMALIZE_TOOL_ORIENTATION", True)

# 정규화 목표는 "그 스킬을 시연할 때 도구가 놓여 있던 방향"이다. 이건 상수로
# 둘 수 없다 - 스킬마다 다르기 때문이다 (실측: ham222=13.5deg, hammer12=11.4deg,
# ham1=278.1deg, hammer04=266.4deg ... 거의 직각으로 갈린다). 그래서 스킬의
# 시연 파일에서 매번 읽어온다 (demo_tool_axis_base_deg 참고).
#
# 아래 상수는 시연 파일에서 방향을 못 읽었을 때만 쓰는 수동 대체값이다
# (구형 시연 파일에는 grasp_point_base_mm가 없다). None이면 그런 경우 정규화를
# 건너뛴다. 값을 넣고 싶으면: 시연과 똑같은 방향으로 도구를 놓고 실행했을 때
# 로그에 찍히는 "파지 rz" 값을 그대로 넣으면 된다.
SKILL_TOOL_GRASP_RZ_DEG = None

# 시연 방향 추정을 신뢰할 최대 산포(도). 시연 중 도구를 고쳐 쥐었거나 추적이
# 흔들리면 커진다. 실측된 정상값은 0.5~3.2도라 20도면 충분히 느슨하다.
DEMO_AXIS_MAX_SPREAD_DEG = tunable_float("DEMO_AXIS_MAX_SPREAD_DEG", 20.0)

# --- 도구 머리(head) 앞/뒤 판정 ---
# 마스크 굵기 비대칭으로 추측하다가 실패했다 - 망치를 물리적으로 180도 뒤집어도
# 검출값이 같았다(굵기비 1.03~1.52, 실기 확인). 지금은 두 가지 관측을 순서대로 쓴다:
#   1) Grounding DINO의 "hammer head" 박스 (tasks.TOOL_HEAD_PROMPTS)
#   2) 양 끝의 실제 높이 - 망치 머리는 손잡이보다 두꺼워 테이블 위로 더 솟는다
# 둘 다 못 쓰면 축만 맞추고 앞뒤는 그대로 둔다.

# 머리 박스 중심이 도구 중심에서 도구 길이의 이 비율 이상 치우쳐 있어야 방향
# 근거로 인정한다. DINO가 부분 프롬프트에 물체 전체 박스를 돌려주면 중심이
# 거의 같은 자리라 방향 정보가 없다 (실기: 오프셋 14px = 길이의 6%).
HEAD_BOX_MIN_OFFSET_RATIO = tunable_float("HEAD_BOX_MIN_OFFSET_RATIO", 0.15)
# 양 끝 높이차(베이스 Z, mm)가 이보다 작으면 앞뒤 판정 근거가 약하다고 본다.
# 망치 머리-손잡이 두께 차이는 보통 10mm 이상이고, depth 노이즈는 중앙값을
# 수백 픽셀에 걸쳐 취하므로 mm 수준이다.
HEAD_HEIGHT_MIN_DIFF_MM = tunable_float("HEAD_HEIGHT_MIN_DIFF_MM", 4.0)

DEPTH_SCALE = 0.001
# UI 설정 > 모션 튜닝에서 바꿀 수 있다 (느리게 검증하고 싶으면 30으로 되돌린다).
# 이력: 30(초기) -> 60(08-11 시연 세션) -> 90 -> 180(현재). 스킬 재생 movel
# 구간은 아래 seg 실행부에서 구간 길이/시간으로 속도를 다시 계산하므로(최대 200),
# 이 값이 직접 쓰이는 곳은 픽업/이동 같은 정형 모션과 movec 구간이다.
# [주의] movec은 이 값의 2배로 돈다(seg 실행부) - 180이면 실제 360mm/s.
VEL_MM_S = tunable_float("VEL_MM_S", 180.0)
ACC_MM_S2 = tunable_float("ACC_MM_S2", 60.0)
JOINT_VEL_DEG_S = tunable_float("JOINT_VEL_DEG_S", 30.0)
JOINT_ACC_DEG_S2 = tunable_float("JOINT_ACC_DEG_S2", 30.0)
GRIPPER_SETTLE_SEC = 1.0
POSITION_TOLERANCE_MM = 5.0
Z_GRASP_OFFSET_MM = tunable_float("Z_GRASP_OFFSET_MM", -30.0)
MIN_SAFE_Z_MM = 20.0
APPROACH_HEIGHT_MM = 80.0

HAND_SAFE_OFFSET_MM = 50.0          # 사람 손에서 유지할 거리 (77항: 5cm)
HAND_DET_SAMPLES_REQUIRED = 8
TARGET_Z_OFFSET_MM = 5.0            # runtime target 위 안전 여유

# --- 손 전체 실시간 추종 -> 엄지+검지 pinch로 runtime target 확정 ---
# 검지 끝 단독 추적은 depth가 자주 튀어 실전 인식이 불안정했다. 대신:
#   1) 손 전체(손목+MCP 관절들의 중심)를 3D로 추적 — 여러 landmark의 depth
#      median이라 훨씬 안정적이다.
#   2) 로봇은 amovel(ra=DR_MV_RA_OVERRIDE)로 손 위를 "끊기지 않고" 계속
#      따라다닌다 (새 목표가 오면 진행 중 모션을 부드럽게 덮어씀).
#   3) 엄지 끝(4)과 검지 끝(8)의 3D 거리가 PINCH_TARGET_THRESHOLD_M(0.1m)
#      이하로 PINCH_CONFIRM_FRAMES 연속 유지되면, 로봇을 멈추고 정지
#      상태에서 pinch 중점(엄지-검지 사이)을 다시 측정해 target으로 쓴다.
HAND_FOLLOW_ABOVE_MM = 120.0        # 추종 중 손 위에서 유지할 높이
HAND_FOLLOW_DEADBAND_MM = 25.0      # 이내면 새 이동 명령 안 보냄
HAND_FOLLOW_RETARGET_MM = 15.0      # 직전 명령 목표와 이만큼 달라야 재명령
HAND_FOLLOW_VEL_MM_S = 100.0
HAND_FOLLOW_ACC_MM_S2 = 100.0
HAND_FOLLOW_LOOP_SEC = 0.1          # 추종 루프 주기 (~10Hz 재목표)
HAND_LOST_SEC = 0.6                 # 이보다 오래 손을 못 보면 추종 일시정지

PINCH_TARGET_THRESHOLD_M = 0.10     # 엄지-검지 3D 거리 임계 (m)
PINCH_CONFIRM_FRAMES = 5            # 연속 프레임 유지 시 확정
PINCH_SETTLE_COLLECT_SEC = 0.5      # 로봇 정지 후 정밀 재측정 시간

SKILL_TIME_SCALE = 2.0              # 사람 시연 대비 전체 감속 배율 (45항)
SPLINE_VEL_LIMIT = [120.0, 60.0]
SPLINE_ACC_LIMIT = [120.0, 60.0]
MAX_REACH_MM = 900.0

MAX_TOOL_ATTEMPTS = 3               # 맞아/아니야 재시도 한계 (69항)

CONFIRM_PHRASES = ["맞아", "맞어", "맞습니다", "응", "네", "예", "그래", "좋아", "오케이", "ok"]
REJECT_PHRASES = ["아니야", "아니에요", "아니예요", "아니", "틀렸", "다른 거", "다른거", "no"]
CONFIRM_LISTEN_SEC = 4

FIST_CURL_RATIO = 0.85
FIST_MIN_CURLED_FINGERS = 3
FIST_CONFIRM_SEC = 0.3
FIST_LOST_GRACE_SEC = 0.5

DET_SAMPLES_REQUIRED = 8
DET_SAMPLE_TIMEOUT_SEC = 5.0
DET_MIN_CONF = 0.35


# ---------------------------------------------------------------------------
# 오류 코드 (93항)
# ---------------------------------------------------------------------------
class TaskError(RuntimeError):
    def __init__(self, code, msg=""):
        super().__init__(f"{code}: {msg}" if msg else code)
        self.code = code


def _fl(values):
    """DSR API는 vel/acc 등에 type(x) == float 강타입 검사를 해서
    numpy.float64가 섞이면 'Invalid type' 오류로 죽는다 (실기 확인).
    API에 넘기는 모든 수치는 이 헬퍼로 Python float로 변환한다."""
    return [float(v) for v in values]


# ---------------------------------------------------------------------------
# 주먹(fist) 판정 — robot_replay.py와 동일 로직
# ---------------------------------------------------------------------------
_WRIST = 0
_FINGER_MCP_TIP_PAIRS = [(5, 8), (9, 12), (13, 16), (17, 20)]


def is_fist(hand):
    mcp_indices = [m for m, _ in _FINGER_MCP_TIP_PAIRS]
    palm_pts = [hand[_WRIST]] + [hand[i] for i in mcp_indices]
    pc = (sum(p[0] for p in palm_pts) / len(palm_pts),
          sum(p[1] for p in palm_pts) / len(palm_pts))

    def dist(a, b):
        return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5

    curled = sum(
        1 for m, t in _FINGER_MCP_TIP_PAIRS
        if dist(hand[t], pc) < dist(hand[m], pc) * FIST_CURL_RATIO
    )
    return curled >= FIST_MIN_CURLED_FINGERS


# ---------------------------------------------------------------------------
# 시연 당시 도구가 놓여 있던 방향 (베이스 좌표계)
# ---------------------------------------------------------------------------
def _circular_mean_spread_deg(angles_deg):
    """각도 평균은 단순 산술평균을 쓰면 안 된다(359도와 1도의 평균이 180이 됨).
    단위벡터로 바꿔 평균낸 뒤 각도로 되돌린다. 반환: (평균, 산포).
    산포는 벡터 평균 길이에서 온 값으로, 0이면 완전히 일치."""
    rad = np.radians(np.asarray(angles_deg, dtype=float))
    vec = np.mean(np.exp(1j * rad))
    mean = float(np.degrees(np.angle(vec)) % 360.0)
    spread = float(np.degrees(np.arccos(np.clip(abs(vec), 0.0, 1.0))))
    return mean, spread


def demo_tool_axis_base_deg(skill):
    """스킬을 시연할 때 도구 장축이 향하던 방향(베이스 XY 평면, 0~360도).

    시연 기록(dittobot_demo_v2)에는 프레임마다 두 점이 들어 있다:
      tool_pose_base.position_mm   도구 keypoint들의 중심 (머리 쪽으로 치우침)
      grasp_point_base_mm          사람이 실제로 쥔 지점 (손잡이)
    이 둘을 잇는 벡터가 곧 그 시연에서의 도구 장축이다 - 머리에서 손잡이를
    향하는 방향이고, 이미 베이스 좌표계라 카메라 각도와 무관하다.

    실측 산포는 0.5~3.2도로 매우 안정적이다. 스킬마다 값이 크게 다르므로
    (ham222=13.5deg vs hammer04=266.4deg) 상수로 둘 수 없고 반드시 여기서
    읽어야 한다.

    반환: (각도, 산포, 표본수). 못 읽으면 (None, None, 0).
    """
    source = skill.get("source_demo")
    if not source:
        return None, None, 0

    # source_demo는 보통 스무딩본 이름이다. 스무딩본에도 원본과 같은 필드가
    # 그대로 남아 있지만(실측 확인), 없으면 raw 원본으로 되돌아가 찾는다.
    base = os.path.basename(source)
    candidates = [os.path.join(SMOOTH_DIR, base), os.path.join(RAW_DIR, base)]
    if base.endswith("_smoothed.json"):
        candidates.append(os.path.join(RAW_DIR, base[: -len("_smoothed.json")] + ".json"))

    data = None
    for path in candidates:
        if os.path.exists(path):
            try:
                with open(path) as f:
                    data = json.load(f)
                break
            except (OSError, json.JSONDecodeError):
                continue
    if data is None:
        return None, None, 0

    angles = []
    for frame in data.get("frames", []):
        grasp = frame.get("grasp_point_base_mm")
        pose = frame.get("tool_pose_base")
        if not grasp or not pose:
            continue
        vec = np.array(grasp[:2], dtype=float) - np.array(pose["position_mm"][:2], dtype=float)
        if np.linalg.norm(vec) < 1e-6:
            continue
        angles.append(np.degrees(np.arctan2(vec[1], vec[0])))
    if len(angles) < 10:
        return None, None, len(angles)

    mean, spread = _circular_mean_spread_deg(angles)
    return mean, spread, len(angles)


# ---------------------------------------------------------------------------
# ROS / DSR 연결
#
# [중요] 이 코드는 반드시 "클래스 밖" 모듈 레벨 함수여야 한다.
# 클래스 메서드 안에서 `DR_init.__dsr__id = ...` 를 쓰면 Python name
# mangling이 속성명을 `DR_init._TaskExecutor__dsr__id` 로 바꿔버려서,
# DSR_ROBOT2 import 시점에 __dsr__id/__dsr__node 가 비어 있게 되고
# "'NoneType' object has no attribute 'create_client'" 로 죽는다
# (실기에서 확인된 버그).
# ---------------------------------------------------------------------------
def _connect_robot():
    import rclpy
    import DR_init
    DR_init.__dsr__id = ROBOT_ID
    DR_init.__dsr__model = ROBOT_MODEL
    rclpy.init()
    node = rclpy.create_node("task_executor", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    from DSR_ROBOT2 import (
        movel, movej, movec, movesx, amovel, mwait, get_current_posx,
        DR_BASE, DR_MV_MOD_ABS, DR_MV_RA_OVERRIDE,
    )
    from DR_common2 import posx
    api = {
        "movel": movel, "movej": movej, "movec": movec, "movesx": movesx,
        "amovel": amovel, "mwait": mwait, "get_current_posx": get_current_posx,
        "DR_BASE": DR_BASE, "DR_MV_MOD_ABS": DR_MV_MOD_ABS,
        "DR_MV_RA_OVERRIDE": DR_MV_RA_OVERRIDE, "posx": posx,
    }
    return rclpy, node, api


def _log_tuning():
    """UI에서 덮어쓴 튜닝값을 시작 로그에 남긴다.

    UI 설정으로 바꾼 값은 셸 env로만 전달되므로(process_manager -> ros_env),
    로그에 안 찍으면 "왜 어제와 다르게 움직이지"를 나중에 추적할 수가 없다.
    덮어쓴 항목이 없으면 아무것도 출력하지 않는다.
    """
    applied = describe({
        "VEL_MM_S": VEL_MM_S,
        "ACC_MM_S2": ACC_MM_S2,
        "JOINT_VEL_DEG_S": JOINT_VEL_DEG_S,
        "JOINT_ACC_DEG_S2": JOINT_ACC_DEG_S2,
        "Z_GRASP_OFFSET_MM": Z_GRASP_OFFSET_MM,
        "NORMALIZE_TOOL_ORIENTATION": NORMALIZE_TOOL_ORIENTATION,
        "DEMO_AXIS_MAX_SPREAD_DEG": DEMO_AXIS_MAX_SPREAD_DEG,
        "HEAD_BOX_MIN_OFFSET_RATIO": HEAD_BOX_MIN_OFFSET_RATIO,
        "HEAD_HEIGHT_MIN_DIFF_MM": HEAD_HEIGHT_MIN_DIFF_MM,
    })
    overridden = {n: d["value"] for n, d in applied.items() if d["overridden"]}
    if overridden:
        print(f"[tuning] UI 설정으로 덮어쓴 값: {overridden}")


# ===========================================================================
# Executor 본체 — 하드웨어 초기화는 전부 main()/__init__에서
# ===========================================================================
class TaskExecutor:
    def __init__(self, use_voice=True):
        ensure_dirs()
        _log_tuning()
        self.registry = SkillRegistry()
        skills = self.registry.list_skills()
        print(f"[registry] 등록된 스킬 {len(skills)}개")
        for s in skills:
            print(f"   - {s['skill_id']} (task={s['task']}, tool={'/'.join(s['tools']) or '-'})")

        # ---- ROS / DSR (name mangling 때문에 모듈 레벨 함수에서 처리) ----
        self.rclpy, self.node, api = _connect_robot()
        self.movel, self.movej = api["movel"], api["movej"]
        self.movec, self.movesx = api["movec"], api["movesx"]
        self.amovel = api["amovel"]
        self.mwait, self.get_current_posx = api["mwait"], api["get_current_posx"]
        self.DR_BASE, self.DR_MV_MOD_ABS = api["DR_BASE"], api["DR_MV_MOD_ABS"]
        self.DR_MV_RA_OVERRIDE = api["DR_MV_RA_OVERRIDE"]
        self.posx = api["posx"]

        # ---- 그리퍼 ----
        from .onrobot import RG
        try:
            self.gripper = RG("rg2", "192.168.1.1", "502")
            self.gripper.move_gripper(800)
        except Exception as e:
            raise TaskError("ROBOT_NOT_READY", f"그리퍼 연결 실패: {e}")

        # ---- 음성 ----
        self.use_voice = use_voice
        self.voice_node = None
        self.get_keyword_client = None
        self.stt = None
        if use_voice:
            from std_srvs.srv import Trigger
            self.Trigger = Trigger
            self.voice_node = self.rclpy.create_node("task_executor_voice_client")
            self.get_keyword_client = self.voice_node.create_client(Trigger, "get_keyword")
            try:
                from dotenv import load_dotenv
                from ament_index_python.packages import get_package_share_directory
                from voice_processing.stt import STT
                env = os.path.join(get_package_share_directory("ditto_system"), "resource", ".env")
                load_dotenv(dotenv_path=env)
                key = os.getenv("OPENAI_API_KEY")
                if key:
                    self.stt = STT(openai_api_key=key)
                    self.stt.duration = CONFIRM_LISTEN_SEC
                else:
                    print("[음성] OPENAI_API_KEY 없음 - 맞아/아니야 확인 비활성화")
            except Exception as e:
                print(f"[음성] STT 초기화 실패 - 확인 비활성화: {e}")

        # ---- 카메라 / 비전 ----
        import pyrealsense2 as rs
        from ament_index_python.packages import get_package_share_directory
        from .tool_detector import GroundedSamDetector, mask_yaw_deg
        from .hand_pinch import HandPinchTracker
        self.mask_yaw_deg = mask_yaw_deg

        # 첫 프레임 검증 + 실패 시 hardware_reset 재시도 (rs_camera.py 참고).
        # 이전 실행이 비정상 종료되면 카메라가 멈춘 상태로 남아
        # "Frame didn't arrive within 5000"이 무한 반복된다 (실기 확인).
        from .rs_camera import start_pipeline, restart_pipeline
        self._restart_pipeline = restart_pipeline
        self.pipeline, profile = start_pipeline(640, 480, 30)
        self.align = rs.align(rs.stream.color)
        # depth를 color 프레임에 align했으므로 역투영 intrinsics도 color 것을
        # 써야 한다 (depth intrinsics를 쓰면 화면 중앙에서 멀수록 좌표가 틀어짐)
        intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.intrinsics = {"fx": intr.fx, "fy": intr.fy, "cx": intr.ppx, "cy": intr.ppy}

        sam = os.path.join(get_package_share_directory("ditto_system"), "resource", "mobile_sam.pt")
        self.detector = GroundedSamDetector(depth_scale=DEPTH_SCALE, sam_model=sam)
        self.hand_pinch = HandPinchTracker(max_num_hands=1)

        from .handeye import handeye
        self.handeye = handeye

        # ---- 카메라 스레드 공유 상태 ----
        self.cam_lock = threading.Lock()
        self.cam_running = True
        self.phase = "IDLE"
        self.status_text = "Waiting..."
        self.current_prompts = ["hammer"]
        self.current_head_prompts = []      # 도구 "머리" 검출 프롬프트 (앞/뒤 판정용)
        self.latest_tool_det = None
        self.latest_hand = None
        self.latest_depth = None
        self.latest_is_fist = None
        self.tool_det_history = deque(maxlen=15)
        self.hand_det_history = deque(maxlen=15)
        # 손 추종 상태 (카메라 스레드가 매 프레임 갱신, 추종 루프가 읽음)
        self.hand_follow_state = {
            "ts": 0.0,               # 마지막 유효 손 검출 시각
            "hand_xyz_m": None,      # 손 중심 카메라 좌표 [m]
            "pinch_dist_m": None,    # 엄지-검지 3D 거리 [m]
            "pinch_xyz_m": None,     # pinch 중점 카메라 좌표 [m]
            "pinch_streak": 0,       # 연속으로 threshold 이하였던 프레임 수
        }
        self.pinch_xyz_history = deque(maxlen=40)    # (ts, xyz_m) 정밀 재측정용

        self._initial_tool_pose = None   # {"hover_posx", "grasp_posx"} (89항)
        # 지금 실행할 스킬을 시연할 때 도구가 놓여 있던 방향(베이스 XY, deg).
        # resolve_skill()에서 시연 파일을 읽어 채운다. 도구 자세 정규화의 목표값.
        self._demo_axis_deg = None

        self.cam_thread = threading.Thread(target=self._camera_worker, daemon=True)
        self.cam_thread.start()

    # ------------------------------------------------------------------
    # 카메라 스레드
    # ------------------------------------------------------------------
    def set_phase(self, phase, text=None):
        with self.cam_lock:
            if phase == "TOOL_SEARCH" and self.phase != "TOOL_SEARCH":
                self.tool_det_history.clear()
            if phase == "HAND_SEARCH" and self.phase != "HAND_SEARCH":
                self.hand_det_history.clear()
            self.phase = phase
            if text is not None:
                self.status_text = text
        print(f"[{phase}] {text or ''}")

    def _camera_worker(self):
        status_path = os.path.join(RUNTIME_DIR, "status.json")
        frame_path = os.path.join(RUNTIME_DIR, "frame.jpg")
        cv2.namedWindow("task_executor", cv2.WINDOW_NORMAL)
        cam_fail_streak = 0
        while self.cam_running:
            try:
                frames = self.pipeline.wait_for_frames(5000)
                frames = self.align.process(frames)
                color = frames.get_color_frame()
                depth = frames.get_depth_frame()
                if not color or not depth:
                    continue
                frame_bgr = np.asanyarray(color.get_data())
                depth_img = np.asanyarray(depth.get_data())
                rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
                cam_fail_streak = 0
            except Exception as e:
                print(f"[카메라 오류] {e}")
                cam_fail_streak += 1
                # 타임아웃이 연속되면 카메라가 멈춘 것 — hardware reset으로
                # 자가 복구한다 (align/intrinsics는 그대로 재사용 가능).
                if cam_fail_streak >= 2 and self.cam_running:
                    print("[카메라 복구] hardware reset 후 파이프라인 재시작 중...")
                    try:
                        self.pipeline, _ = self._restart_pipeline(self.pipeline)
                        cam_fail_streak = 0
                        print("[카메라 복구] 완료 - 프레임 수신 재개")
                    except Exception as re_err:
                        print(f"[카메라 복구 실패] {re_err}")
                        time.sleep(1.0)
                else:
                    time.sleep(0.05)
                continue

            with self.cam_lock:
                phase = self.phase
                prompts = self.current_prompts
                text = self.status_text

            tool_det = None
            hand = None
            fist_now = None

            if phase == "TOOL_SEARCH":
                try:
                    with self.cam_lock:
                        head_prompts = self.current_head_prompts
                    # 도구 프롬프트와 머리 프롬프트를 한 번에 넘기되(DINO 1회 호출),
                    # 후보 선정은 반드시 분리한다 - 같이 섞으면 "hammer head"가
                    # confidence로 이겨서 머리를 도구로 잡을 수 있다.
                    results = self.detector.detect_multi(
                        rgb, depth_img, self.intrinsics,
                        list(prompts) + list(head_prompts),
                        exempt_prompts=list(head_prompts))
                    cands = [results.get(p) for p in prompts]
                    cands = [c for c in cands if c is not None]
                    tool_det = max(cands, key=lambda r: r["conf"]) if cands else None
                    if tool_det is not None:
                        heads = [results.get(p) for p in head_prompts]
                        heads = [h for h in heads if h is not None]
                        tool_det["head"] = max(heads, key=lambda r: r["conf"]) if heads else None
                        # 앞뒤 판정(머리 쪽이 더 높다)에 쓸 원본 depth/영상을 이
                        # 검출과 짝지어 남긴다. RealSense 버퍼는 재사용되므로
                        # 반드시 복사해야 하고, 그리기 전 프레임이어야 한다.
                        tool_det["depth"] = depth_img.copy()
                        tool_det["frame"] = frame_bgr.copy()
                except Exception as e:
                    print(f"[도구 검출 오류] {e}")
            elif phase in ("HAND_SEARCH", "HAND_FOLLOW", "GRASP_WAIT"):
                try:
                    hands = self.hand_pinch.process(rgb)
                    hand = hands[0] if hands else None
                except Exception:
                    hand = None
                if phase == "GRASP_WAIT" and hand is not None:
                    fist_now = is_fist(hand)

            with self.cam_lock:
                self.latest_tool_det = tool_det
                self.latest_hand = hand
                self.latest_depth = depth_img
                if phase == "TOOL_SEARCH":
                    if tool_det is not None:
                        self.tool_det_history.append((tool_det["xyz"], tool_det["conf"]))
                    else:
                        self.tool_det_history.clear()
                if phase == "HAND_SEARCH":
                    if hand is not None:
                        from .hand_pinch import HandPinchTracker
                        cx, cy = HandPinchTracker.center_px(hand)
                        depth_m = pe.robust_pixel_depth_m(depth_img, cx, cy, DEPTH_SCALE)
                        if depth_m is not None:
                            self.hand_det_history.append(
                                pe.pixel_to_camera_xyz_m(cx, cy, depth_m, self.intrinsics))
                    else:
                        self.hand_det_history.clear()
                if phase == "GRASP_WAIT":
                    self.latest_is_fist = fist_now
                if phase == "HAND_FOLLOW":
                    if hand is not None:
                        self._update_hand_follow_state(hand, depth_img)
                    else:
                        self.hand_follow_state["pinch_streak"] = 0

            # --- 표시 ---
            if tool_det is not None:
                x1, y1, x2, y2 = tool_det["box"]
                cv2.rectangle(frame_bgr, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
            if hand is not None:
                col = (0, 255, 0) if fist_now else (255, 128, 0)
                for (x, y) in hand:
                    cv2.circle(frame_bgr, (int(x), int(y)), 2, col, -1)
                if phase == "HAND_FOLLOW":
                    tx, ty = hand[4]
                    ix, iy = hand[8]
                    d = self.hand_follow_state.get("pinch_dist_m")
                    pinch_on = d is not None and d <= PINCH_TARGET_THRESHOLD_M
                    pc = (0, 0, 255) if pinch_on else (0, 255, 255)
                    cv2.line(frame_bgr, (int(tx), int(ty)), (int(ix), int(iy)), pc, 2)
                    mx, my = (tx + ix) / 2, (ty + iy) / 2
                    cv2.putText(frame_bgr, f"{d:.3f}m" if d is not None else "N/A",
                                (int(mx) + 8, int(my)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, pc, 2)
            # 상태 문구는 한글이라 cv2.putText로는 글자마다 '?'가 찍힌다
            # (FONT_HERSHEY_* 폰트에 ASCII 글리프밖에 없음). put_texts가
            # 한글이 섞였을 때만 PIL 경로로 그린다.
            put_texts(frame_bgr, [
                (f"phase: {phase}", (20, 25), (200, 200, 200)),
                (text, (20, 55), (0, 255, 0)),
            ])
            try:
                ok, buf = cv2.imencode(".jpg", frame_bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    with open(frame_path + ".tmp", "wb") as f:
                        f.write(buf.tobytes())
                    os.replace(frame_path + ".tmp", frame_path)
                with open(status_path + ".tmp", "w") as f:
                    json.dump({"phase": phase, "status_text": text, "updated_at": time.time()}, f)
                os.replace(status_path + ".tmp", status_path)
            except OSError:
                pass
            cv2.imshow("task_executor", frame_bgr)
            cv2.waitKey(1)
        cv2.destroyAllWindows()

    # ------------------------------------------------------------------
    # 기본 동작
    # ------------------------------------------------------------------
    def clamp_z(self, z, label):
        if z < MIN_SAFE_Z_MM:
            raise TaskError("EXECUTION_FAILED",
                            f"{label}: z={z:.1f}mm < MIN_SAFE_Z {MIN_SAFE_Z_MM}mm")
        return z

    def move_and_verify(self, posx_vals, label, vel=None, acc=None):
        posx_vals = _fl(posx_vals)
        self.movel(posx_vals, vel=float(vel or VEL_MM_S), acc=float(acc or ACC_MM_S2),
                   ref=self.DR_BASE, mod=self.DR_MV_MOD_ABS)
        self.mwait()
        actual, _ = self.get_current_posx()
        dist = sum((a - b) ** 2 for a, b in zip(actual[:3], posx_vals[:3])) ** 0.5
        if dist > POSITION_TOLERANCE_MM:
            raise TaskError("EXECUTION_FAILED",
                            f"{label}: 목표 도달 실패 (차이 {dist:.1f}mm)")

    def go_home(self):
        self.set_phase("MOVING", "홈 복귀")
        self.movej(HOME_JOINT_DEG, vel=JOINT_VEL_DEG_S, acc=JOINT_ACC_DEG_S2)
        self.mwait()

    # ------------------------------------------------------------------
    # 음성
    # ------------------------------------------------------------------
    def wait_intent(self, timeout_sec=120.0):
        """get_keyword 서비스 (Hello Rokey -> STT -> intent JSON)."""
        if not self.get_keyword_client.wait_for_service(timeout_sec=5.0):
            raise TaskError("ROBOT_NOT_READY",
                            "get_keyword 서비스 없음 (get_keyword 노드 실행 필요)")
        print("\n[음성 대기] 'Hello Rokey' 라고 부른 뒤 명령을 말씀하세요.")
        future = self.get_keyword_client.call_async(self.Trigger.Request())
        self.rclpy.spin_until_future_complete(self.voice_node, future, timeout_sec=timeout_sec)
        if not future.done() or future.result() is None or not future.result().success:
            return None
        msg = future.result().message.strip()
        try:
            data = json.loads(msg)
            task = normalize_task(data.get("task") or "")
            tool = normalize_tool(data.get("tool") or "")
            if task and tool:
                return {"task": task, "tool": tool}
        except json.JSONDecodeError:
            # 레거시 공백 구분 도구 리스트 폴백 -> bring으로 해석
            for w in msg.split():
                tool = normalize_tool(w)
                if tool:
                    return {"task": "bring", "tool": tool}
        return None

    def listen_confirmation(self):
        """도구 확인: True(맞아)/False(아니야)/None(불명). STT 없으면 True."""
        if self.stt is None:
            print("[확인] STT 비활성 - 자동 승인")
            return True
        print(f"[확인] 이 도구가 맞나요? {CONFIRM_LISTEN_SEC}초간 듣습니다 (맞아/아니야)")
        try:
            text = self.stt.speech2text()
        except Exception as e:
            print(f"[확인] STT 오류: {e}")
            return None
        print(f"[확인] 인식: '{text}'")
        if any(p in text for p in REJECT_PHRASES):
            return False
        if any(p in text for p in CONFIRM_PHRASES):
            return True
        return None

    # ------------------------------------------------------------------
    # 도구 픽업 (+ 초기 위치 기억)
    # ------------------------------------------------------------------
    def _stable_tool_xyz(self):
        start = time.time()
        while time.time() - start < DET_SAMPLE_TIMEOUT_SEC:
            with self.cam_lock:
                samples = [xyz for xyz, conf in self.tool_det_history if conf >= DET_MIN_CONF]
            if len(samples) >= DET_SAMPLES_REQUIRED:
                arr = np.array(samples[-DET_SAMPLES_REQUIRED:])
                return np.median(arr, axis=0)
            time.sleep(0.05)
        return None

    @staticmethod
    def _head_side_from_box(det, center, principal, span):
        """머리 전용 검출 박스로 앞뒤를 가른다. 반환: +1/-1 (주축 부호), 못 쓰면 None.

        DINO는 부분 프롬프트에 물체 전체 박스를 돌려주는 일이 잦다. 그러면 박스
        중심이 도구 중심과 거의 같은 자리라 방향 정보가 없다 - 실기에서 오프셋
        14px(도구 길이의 6%)로 나온 게 그 경우다. 그래서 축 방향으로 충분히
        치우쳐 있을 때만 인정한다."""
        head_det = det.get("head")
        if head_det is None:
            return None
        hx1, hy1, hx2, hy2 = head_det["box"]
        head_px = np.array([(hx1 + hx2) / 2.0, (hy1 + hy2) / 2.0])
        proj = float((head_px - center) @ principal)
        if abs(proj) <= HEAD_BOX_MIN_OFFSET_RATIO * span:
            print(f"[도구 축] 머리 박스가 도구 중심과 거의 겹쳐 "
                  f"({abs(proj):.0f}px < {HEAD_BOX_MIN_OFFSET_RATIO * span:.0f}px) "
                  f"- 높이로 판정합니다.")
            return None
        print(f"[도구 축] 머리 박스로 앞뒤 확정 (conf={head_det['conf']:.2f}, "
              f"오프셋 {proj:+.0f}px / 길이 {span:.0f}px)")
        return 1 if proj > 0 else -1

    def _head_side_from_height(self, det, pts, along, span):
        """양 끝의 "높이"를 재서 두꺼운 쪽을 머리로 본다. 반환: +1/-1, 못 쓰면 None.

        망치 머리는 손잡이보다 두꺼워서 테이블 위로 더 높이 솟는다. 카메라
        depth를 그대로 쓰면 안 되는 이유: 테이블면이 카메라 광축과 수직이 아니면
        도구 축을 따라 깊이 경사가 생겨서 그게 두께 차이를 덮어버린다. 그래서
        베이스 좌표계의 Z(=테이블 기준 높이)로 변환해서 비교한다 - 테이블 높이는
        베이스 Z로 일정하므로 경사 성분이 사라진다.

        마스크 굵기 비대칭(실패한 접근)과 달리 이건 실제 물리량이라, 도구를
        뒤집으면 반드시 부호가 뒤집힌다.
        """
        depth_img = det.get("depth")
        if depth_img is None:
            return None

        t_lo, t_hi = np.percentile(along, [10, 90])
        near_pos = along >= t_hi - span / 3.0      # +주축 쪽 바깥 1/3
        near_neg = along <= t_lo + span / 3.0      # -주축 쪽 바깥 1/3

        base2cam = self.handeye.get_base2cam()
        fx, fy = self.intrinsics["fx"], self.intrinsics["fy"]
        cx, cy = self.intrinsics["cx"], self.intrinsics["cy"]
        h, w = depth_img.shape[:2]

        def median_base_z(selection):
            sel = pts[selection]
            if len(sel) < 20:
                return None
            if len(sel) > 400:                     # 계산량 제한 (정확도엔 영향 없음)
                sel = sel[np.linspace(0, len(sel) - 1, 400).astype(int)]
            u = np.clip(sel[:, 0].astype(int), 0, w - 1)
            v = np.clip(sel[:, 1].astype(int), 0, h - 1)
            d = depth_img[v, u].astype(np.float64) * DEPTH_SCALE * 1000.0   # mm
            ok = np.isfinite(d) & (d > 0)
            if ok.sum() < 20:
                return None
            u, v, d = u[ok], v[ok], d[ok]
            cam = np.stack([(u - cx) * d / fx, (v - cy) * d / fy, d], axis=1)
            base = cam @ base2cam[:3, :3].T + base2cam[:3, 3]
            return float(np.median(base[:, 2]))

        z_pos, z_neg = median_base_z(near_pos), median_base_z(near_neg)
        if z_pos is None or z_neg is None:
            print("[도구 축] 양 끝 높이를 못 재서 앞뒤 미확정.")
            return None

        diff = z_pos - z_neg
        if abs(diff) < HEAD_HEIGHT_MIN_DIFF_MM:
            print(f"[도구 축] 양 끝 높이차가 작아({abs(diff):.1f}mm < "
                  f"{HEAD_HEIGHT_MIN_DIFF_MM}mm) 앞뒤 미확정.")
            return None
        print(f"[도구 축] 높이로 앞뒤 확정 (양 끝 높이 {z_pos:.1f} vs {z_neg:.1f}mm, "
              f"차이 {diff:+.1f}mm -> 높은 쪽이 머리)")
        return 1 if diff > 0 else -1

    def measure_tool_axis_base_deg(self, det):
        """지금 테이블에 놓인 도구의 장축 방향을 베이스 좌표계에서 잰다.

        반환: (각도 0~360, 방향확정 여부).

        머리(head)가 따로 검출됐으면 시연 데이터와 같은 의미의 **머리->손잡이**
        방향을 돌려주고 방향확정=True가 된다. 이러면 180도 뒤집힘이 원천적으로
        사라진다. 머리를 못 찾으면 PCA 주축의 임의 부호를 그대로 쓰므로
        180도 주기로만 유효하다(방향확정=False).

        마스크 주축의 양 끝점(10/90 백분위)을 픽셀로 잡아 두 점 다 도구 중심의
        depth로 3D 복원한 뒤 베이스로 변환하고, 그 차이의 XY 각도를 쓴다.
        두 점에 같은 depth를 쓰는 이유: 도구는 테이블에 평평하게 놓여 있으므로
        깊이 차이는 거의 0이고, 얇은 손잡이 끝의 depth는 노이즈가 크다. 같은
        depth를 쓰면 방향이 카메라 기하만으로 결정돼 훨씬 안정적이다.

        시연 방향과 같은 좌표계(베이스)에서 재야 둘을 직접 비교할 수 있다 -
        이미지 각도로는 카메라 자세에 따라 값이 달라져 비교가 안 된다.
        """
        mask = det.get("mask")
        xyz = det.get("xyz")
        if mask is None or xyz is None:
            return None, False

        ys, xs = np.nonzero(mask)
        if xs.size < 20:
            return None, False
        pts = np.stack([xs, ys], axis=1).astype(np.float64)
        center = pts.mean(axis=0)
        centered = pts - center
        eigvals, eigvecs = np.linalg.eigh(np.cov(centered.T))
        principal = eigvecs[:, int(np.argmax(eigvals))]

        along0 = centered @ principal
        span = float(np.percentile(along0, 90) - np.percentile(along0, 10))

        # 주축의 부호를 "머리 -> 손잡이"로 맞춘다 (시연 벡터와 같은 의미).
        # 1순위: 머리를 직접 검출한 박스. 2순위: 높이(머리가 더 두껍다).
        oriented = False
        head_side = self._head_side_from_box(det, center, principal, span)
        if head_side is None:
            head_side = self._head_side_from_height(det, pts, along0, span)
        if head_side is not None:
            if head_side > 0:
                principal = -principal      # 머리 반대쪽(손잡이)을 향하게
            oriented = True

        along = centered @ principal
        p1 = center + principal * float(np.percentile(along, 10))
        p2 = center + principal * float(np.percentile(along, 90))

        depth_m = float(xyz[2])
        if depth_m <= 0:
            return None, False
        base2cam = self.handeye.get_base2cam()

        def to_base(px):
            cam_m = pe.pixel_to_camera_xyz_m(px[0], px[1], depth_m, self.intrinsics)
            return np.asarray(self.handeye.transform_to_base(np.asarray(cam_m) * 1000.0,
                                                             base2cam=base2cam), dtype=float)

        d = to_base(p2)[:2] - to_base(p1)[:2]
        if float(np.linalg.norm(d)) < 1.0:      # 1mm 미만이면 방향을 못 믿는다
            return None, False
        return float(np.degrees(np.arctan2(d[1], d[0])) % 360.0), oriented

    def compute_grasp_rz(self, det, base_rz):
        """(파지 rz, 정규화 rz)를 계산한다.

        파지 rz: 도구가 놓인 축에 그리퍼를 맞춘 각도 (실측으로 맞춰둔 기존 로직
                 그대로 - 건드리지 않는다).
        정규화 rz: 잡아 올린 뒤 도구를 "이 스킬을 시연할 때의 방향"으로 되돌릴
                 손목 각도.

        원리 (상수 없이 매번 자기 캘리브레이션):
          도구를 쥐면 강체로 붙으므로, 손목 각도 rz와 도구의 베이스 방향은
              도구 방향(base) = J0 - rz
          로 대응한다 (ZYZ에서 ry가 180 근처라 마지막 Z축이 아래를 향하고,
          그래서 rz가 커지면 베이스 기준으로는 반대로 돈다). J0는 그리퍼에
          도구가 물린 방식으로 정해지는 상수인데, 파지 순간에는 그리퍼가 도구
          축에 정렬돼 있으므로
              J0 = (지금 잰 도구 방향) + (파지 rz)
          로 그 자리에서 구해진다. 따라서 시연 방향으로 세우는 손목 각도는
              정규화 rz = J0 - 시연 방향
                        = 지금 잰 도구 방향 + 파지 rz - 시연 방향
          이고, 캘리브레이션 상수가 하나도 필요 없다.

        [이전 버전의 오류] 정규화 목표를 base_rz(=ORIENTATION_RZ_DEG)로 고정했다.
        그건 그리퍼 파지 정렬용 캘리브레이션 각도일 뿐 시연 방향이 아니다.
        게다가 시연 방향은 스킬마다 다르므로 애초에 상수로 둘 수 없다.
        """
        mask = det.get("mask") if det else None
        if mask is None:
            return base_rz, base_rz

        ang = self.mask_yaw_deg(mask)
        if ang is None:
            return base_rz, base_rz

        delta = ((ang - TOOL_AXIS_REFERENCE_DEG + 90) % 180) - 90
        rz_grasp = base_rz + delta

        rz_norm, oriented = self._normalized_rz(det, rz_grasp)
        if rz_norm is None:
            print(f"[도구 축] 축={ang:.1f}deg, 파지 rz={rz_grasp:.1f}deg "
                  f"(시연 방향을 못 구해 자세 정규화 건너뜀)")
            return rz_grasp, rz_grasp

        print(f"[도구 축] 파지 rz={rz_grasp:.1f}deg -> 정규화 rz={rz_norm:.1f}deg "
              f"(회전량 {rz_norm - rz_grasp:+.1f}deg, "
              f"{'축+머리 방향' if oriented else '축만'} 정렬)")
        return rz_grasp, rz_norm

    def _normalized_rz(self, det, rz_grasp):
        """도구를 이 스킬의 시연 방향으로 세우는 손목 각도.

        반환: (각도, 머리방향까지_맞췄는지). 못 구하면 (None, False).
        우선순위: 시연 파일에서 읽은 방향 > 수동 상수(SKILL_TOOL_GRASP_RZ_DEG)
        """
        if not NORMALIZE_TOOL_ORIENTATION:
            return None, False

        demo_deg = self._demo_axis_deg
        oriented = False
        if demo_deg is not None:
            axis_now, oriented = self.measure_tool_axis_base_deg(det)
            if axis_now is None:
                print("[도구 축] 지금 도구 방향(베이스)을 못 재서 정규화를 건너뜁니다.")
                return None, False
            # J0 = 지금 방향 + 파지 rz  (파지 순간 그리퍼가 도구 축에 정렬돼 있음)
            j0 = axis_now + rz_grasp
            target = j0 - demo_deg
            print(f"[도구 축] 지금 도구 방향(base)={axis_now:.1f}deg"
                  f"{' [앞뒤 확정]' if oriented else ' [축만, 앞뒤 미확정]'}, "
                  f"시연 방향(base)={demo_deg:.1f}deg, J0={j0 % 360:.1f}deg")
        elif SKILL_TOOL_GRASP_RZ_DEG is not None:
            target = SKILL_TOOL_GRASP_RZ_DEG
            print(f"[도구 축] 시연 파일에서 방향을 못 읽어 수동 상수 "
                  f"SKILL_TOOL_GRASP_RZ_DEG={target:.1f}를 씁니다.")
        else:
            return None, False

        if oriented:
            # 머리 방향까지 확정됐다 - 목표 각도를 180도 단위로 바꾸면 머리가
            # 뒤집힌다. 물리적으로 동일한 ±360만 허용해서 손목 이동만 줄인다.
            step, span = 360.0, range(-1, 2)
        else:
            # 앞뒤를 모르니 축만 맞춘다(180도 주기). 손목이 가장 덜 도는 쪽.
            step, span = 180.0, range(-4, 5)
        rz_norm = min((target + step * k for k in span), key=lambda v: abs(v - rz_grasp))
        return rz_norm, oriented

    def normalize_tool_orientation(self, hover_posx, rz_grasp, rz_norm):
        """잡아 올린 뒤, 제자리에서 손목만 돌려 도구를 시연 기준 방향으로 세운다.

        hover 높이(파지점 +APPROACH_HEIGHT_MM)에서 도는 이유: 도구는 파지점을
        중심으로 회전하므로 도구 길이의 절반만큼 반경으로 쓸고 지나간다.
        테이블에 닿은 채로 돌리면 도구 끝이 긁히거나 주변 물건을 친다.
        (원래 놓여 있던 자리 위를 도는 것이라 그 반경 안에 다른 물건이 없어야
        한다 - 도구 주변은 비워둘 것.)
        """
        if not NORMALIZE_TOOL_ORIENTATION or abs(rz_norm - rz_grasp) < 0.5:
            return
        self.set_phase("MOVING",
                       f"도구 자세 정규화 ({rz_grasp:.0f}deg -> {rz_norm:.0f}deg)")
        target = [hover_posx[0], hover_posx[1], hover_posx[2],
                  ORIENTATION_RX_DEG, ORIENTATION_RY_DEG, rz_norm]
        self.move_and_verify(target, "도구 자세 정규화")

    def pick_tool(self, tool, timeout_sec=30.0):
        """도구 검출 -> 수평이동 -> hover -> 파지 -> 상승. 초기 위치 기억."""
        with self.cam_lock:
            self.current_prompts = tool_prompts(tool)
            self.current_head_prompts = tool_head_prompts(tool)
        self.set_phase("TOOL_SEARCH", f"'{tool}' 탐색 중")
        start = time.time()
        while time.time() - start < timeout_sec:
            with self.cam_lock:
                det = self.latest_tool_det
            if det is None:
                time.sleep(0.05)
                continue
            xyz_m = self._stable_tool_xyz()
            if xyz_m is None:
                continue

            robot_xyz = self.handeye.transform_to_base(xyz_m * 1000.0)
            grasp_z = self.clamp_z(robot_xyz[2] + Z_GRASP_OFFSET_MM, "도구 픽업")
            rz, rz_norm = self.compute_grasp_rz(det, ORIENTATION_RZ_DEG)
            cur, _ = self.get_current_posx()

            self.gripper.open_gripper()
            self.set_phase("MOVING", "도구로 이동")
            horiz = [robot_xyz[0], robot_xyz[1], cur[2],
                     ORIENTATION_RX_DEG, ORIENTATION_RY_DEG, rz]
            self.move_and_verify(horiz, "픽업 수평이동")
            hover = [robot_xyz[0], robot_xyz[1], grasp_z + APPROACH_HEIGHT_MM,
                     ORIENTATION_RX_DEG, ORIENTATION_RY_DEG, rz]
            self.move_and_verify(hover, "픽업 hover")
            grasp = [robot_xyz[0], robot_xyz[1], grasp_z,
                     ORIENTATION_RX_DEG, ORIENTATION_RY_DEG, rz]
            self.move_and_verify(grasp, "픽업 하강")
            self.gripper.close_gripper()
            time.sleep(GRIPPER_SETTLE_SEC)
            # 반환용 위치는 "잡았을 때의 자세"로 기억한다 - 그래야 return_tool()이
            # 도구를 원래 놓여 있던 방향 그대로 내려놓는다 (정규화로 돌린 만큼
            # 되돌아가는 회전은 movel이 알아서 보간한다).
            self._initial_tool_pose = {"hover_posx": hover, "grasp_posx": grasp}
            self.move_and_verify(hover, "픽업 상승")
            self.normalize_tool_orientation(hover, rz, rz_norm)
            return True
        return False

    def return_tool(self):
        """도구를 초기 위치(픽업 지점)로 되돌려 놓는다 (90항)."""
        if self._initial_tool_pose is None:
            raise TaskError("EXECUTION_FAILED", "초기 도구 위치 기록 없음")
        hover = self._initial_tool_pose["hover_posx"]
        grasp = self._initial_tool_pose["grasp_posx"]
        self.set_phase("MOVING", "도구 원위치 반환")
        self.move_and_verify(hover, "반환 hover")
        self.move_and_verify(grasp, "반환 하강")
        self.gripper.open_gripper()
        time.sleep(GRIPPER_SETTLE_SEC)
        self.move_and_verify(hover, "반환 상승")

    def pick_tool_confirmed(self, tool):
        """픽업 + 맞아/아니야 확인, 최대 MAX_TOOL_ATTEMPTS회 (68~69항)."""
        for attempt in range(1, MAX_TOOL_ATTEMPTS + 1):
            self.go_home()
            if not self.pick_tool(tool):
                print(f"[시도 {attempt}] TOOL_NOT_FOUND")
                if attempt == MAX_TOOL_ATTEMPTS:
                    raise TaskError("TOOL_SELECTION_FAILED",
                                    f"{MAX_TOOL_ATTEMPTS}회 모두 도구를 찾지 못함")
                continue
            ans = self.listen_confirmation()
            if ans is False:
                print(f"[시도 {attempt}] TOOL_CONFIRMATION_REJECTED -> 원위치 반환 후 재탐색")
                self.return_tool()
                if attempt == MAX_TOOL_ATTEMPTS:
                    raise TaskError("TOOL_SELECTION_FAILED",
                                    f"{MAX_TOOL_ATTEMPTS}회 모두 거부됨")
                continue
            return True
        raise TaskError("TOOL_SELECTION_FAILED")

    # ------------------------------------------------------------------
    # 손 접근 (50mm offset) / 주먹 대기 / 포인팅
    # ------------------------------------------------------------------
    def _stable_hand_xyz_m(self, timeout_sec=None):
        self.set_phase("HAND_SEARCH", "손 탐색 중")
        start = time.time()
        while True:
            with self.cam_lock:
                samples = list(self.hand_det_history)
            if len(samples) >= HAND_DET_SAMPLES_REQUIRED:
                return np.median(np.array(samples[-HAND_DET_SAMPLES_REQUIRED:]), axis=0)
            if timeout_sec is not None and time.time() - start > timeout_sec:
                raise TaskError("HAND_NOT_FOUND", f"{timeout_sec}초 내 손 미검출")
            time.sleep(0.05)

    def approach_hand_offset(self, timeout_sec=60.0):
        """손 위치에서 hand->로봇(TCP) 방향으로 50mm 떨어진 지점으로 한 번만
        이동 (78항: 단순 +Z가 아니라 기하 기반 안전 방향)."""
        hand_m = self._stable_hand_xyz_m(timeout_sec)
        hand_mm = self.handeye.transform_to_base(hand_m * 1000.0)
        cur, _ = self.get_current_posx()
        tcp = np.array(cur[:3])
        direction = tcp - hand_mm
        norm = np.linalg.norm(direction)
        if norm < 1e-3:
            direction = np.array([0.0, 0.0, 1.0])
        else:
            direction = direction / norm
        if direction[2] < 0.2:            # 최소한 살짝 위쪽 성분은 갖게
            direction[2] = 0.2
            direction = direction / np.linalg.norm(direction)
        target = hand_mm + direction * HAND_SAFE_OFFSET_MM
        target[2] = self.clamp_z(target[2], "손 접근")
        posx_vals = [target[0], target[1], target[2], cur[3], cur[4], cur[5]]
        self.set_phase("MOVING", f"손 근처({HAND_SAFE_OFFSET_MM:.0f}mm)로 이동")
        self.move_and_verify(posx_vals, "손 접근")

    def wait_fist_and_release(self):
        self.set_phase("GRASP_WAIT", "주먹(fist) 대기")
        close_since = None
        last_seen = None
        while True:
            with self.cam_lock:
                fist = self.latest_is_fist
            now = time.time()
            if fist is not None:
                last_seen = now
                close_since = (close_since or now) if fist else None
            elif last_seen is not None and now - last_seen <= FIST_LOST_GRACE_SEC:
                pass
            else:
                close_since = None
            if close_since is not None and now - close_since >= FIST_CONFIRM_SEC:
                break
            time.sleep(0.03)
        print("[FIST_CONFIRMED] 그리퍼 오픈")
        self.gripper.open_gripper()
        time.sleep(GRIPPER_SETTLE_SEC)

    # 손 중심 depth에 쓸 landmark: 손목(0) + 네 손가락 MCP — 손바닥이라
    # 표면이 넓고 depth가 안정적이다.
    _PALM_LANDMARKS = [0, 5, 9, 13, 17]

    def _update_hand_follow_state(self, hand, depth_img):
        """카메라 스레드에서 매 프레임 호출 (cam_lock 보유 상태).
        손 중심 3D + 엄지-검지 pinch 거리/중점을 갱신한다."""
        now = time.time()
        st = self.hand_follow_state

        # --- 손 중심: palm landmark들의 픽셀 평균 + depth median ---
        depths = []
        us, vs = [], []
        for li in self._PALM_LANDMARKS:
            u, v = hand[li]
            d = pe.robust_pixel_depth_m(depth_img, u, v, DEPTH_SCALE, patch_radius=3)
            if d is not None and d > 0:
                depths.append(d)
                us.append(u)
                vs.append(v)
        if len(depths) >= 2:
            depth_m = float(np.median(depths))
            u_c, v_c = float(np.mean(us)), float(np.mean(vs))
            st["hand_xyz_m"] = pe.pixel_to_camera_xyz_m(u_c, v_c, depth_m, self.intrinsics)
            st["ts"] = now

        # --- pinch: 엄지 끝(4) - 검지 끝(8) 3D 거리 + 중점 ---
        p_t = None
        p_i = None
        d_t = pe.robust_pixel_depth_m(depth_img, hand[4][0], hand[4][1], DEPTH_SCALE, patch_radius=4)
        d_i = pe.robust_pixel_depth_m(depth_img, hand[8][0], hand[8][1], DEPTH_SCALE, patch_radius=4)
        if d_t is not None:
            p_t = pe.pixel_to_camera_xyz_m(hand[4][0], hand[4][1], d_t, self.intrinsics)
        if d_i is not None:
            p_i = pe.pixel_to_camera_xyz_m(hand[8][0], hand[8][1], d_i, self.intrinsics)
        if p_t is not None and p_i is not None:
            dist = float(np.linalg.norm(p_t - p_i))
            mid = (p_t + p_i) / 2.0
            st["pinch_dist_m"] = dist
            st["pinch_xyz_m"] = mid
            if dist <= PINCH_TARGET_THRESHOLD_M:
                st["pinch_streak"] += 1
                self.pinch_xyz_history.append((now, mid))
            else:
                st["pinch_streak"] = 0
        else:
            st["pinch_dist_m"] = None
            # depth 실패 프레임은 streak을 끊지 않는다 (한두 프레임 튐 허용)

    def follow_hand_until_pinch(self, timeout_sec=180.0):
        """손 전체를 amovel(override)로 끊김 없이 실시간 추종하다가,
        엄지+검지가 PINCH_TARGET_THRESHOLD_M(0.1m) 이내로
        PINCH_CONFIRM_FRAMES 연속 유지되면:
          로봇 정지 -> 정지 상태에서 pinch 중점 정밀 재측정 -> target 반환."""
        self.set_phase("HAND_FOLLOW",
                       "손 추종 중 - 엄지와 검지를 모으면 그 위치가 타겟이 됩니다")
        with self.cam_lock:
            self.hand_follow_state.update(
                ts=0.0, hand_xyz_m=None, pinch_dist_m=None,
                pinch_xyz_m=None, pinch_streak=0)
            self.pinch_xyz_history.clear()
        start = time.time()
        last_cmd_target = None
        following_active = False   # 진행 중인 amovel이 있는지

        def halt():
            """override 추종 모션을 현재 위치로 덮어써서 정지시킨다."""
            cur, _ = self.get_current_posx()
            self.movel(_fl(cur), vel=float(HAND_FOLLOW_VEL_MM_S),
                       acc=float(HAND_FOLLOW_ACC_MM_S2),
                       ref=self.DR_BASE, mod=self.DR_MV_MOD_ABS,
                       ra=self.DR_MV_RA_OVERRIDE)
            self.mwait()

        while True:
            now = time.time()
            if now - start > timeout_sec:
                if following_active:
                    halt()
                raise TaskError("POINTING_NOT_FOUND",
                                f"{timeout_sec}초 내 pinch 제스처를 확인하지 못함")

            with self.cam_lock:
                st = dict(self.hand_follow_state)

            # --- 1) pinch 확정? ---
            if st["pinch_streak"] >= PINCH_CONFIRM_FRAMES and st["pinch_xyz_m"] is not None:
                # pinch_dist_m은 depth가 잠깐 빈 프레임에서 None이 된다 -
                # _update_hand_follow_state()가 그런 프레임에서 streak을 일부러
                # 끊지 않기 때문에(한두 프레임 튐 허용), 확정되는 순간의 값이
                # None일 수 있다. 예전에는 여기서 그대로 포맷하다가
                # TypeError로 태스크 전체가 죽었다.
                dist_txt = (f"{st['pinch_dist_m']:.3f}m" if st["pinch_dist_m"] is not None
                            else "직전 프레임 depth 없음")
                print(f"[PINCH_DETECTED] 거리 {dist_txt} "
                      f"({st['pinch_streak']}프레임 연속) -> 로봇 정지 후 정밀 측정")
                halt()
                following_active = False
                # 정지 상태에서 신선한 pinch 샘플만 다시 수집 (eye-in-hand 오차 제거)
                with self.cam_lock:
                    self.pinch_xyz_history.clear()
                time.sleep(PINCH_SETTLE_COLLECT_SEC)
                t_ref = time.time()
                with self.cam_lock:
                    fresh = [xyz for ts, xyz in self.pinch_xyz_history
                             if ts >= t_ref - PINCH_SETTLE_COLLECT_SEC]
                if fresh:
                    xyz_m = np.median(np.stack(fresh), axis=0)
                    src = f"정지 후 재측정 {len(fresh)}샘플"
                else:
                    xyz_m = st["pinch_xyz_m"]   # 손을 이미 뗐으면 직전 측정값 사용
                    src = "추종 중 마지막 측정값"
                target = np.asarray(self.handeye.transform_to_base(np.asarray(xyz_m) * 1000.0),
                                    dtype=float)
                print(f"[PINCH_CONFIRMED] target(base) = {target.round(1)} mm ({src})")
                return target

            # --- 2) 추종 이동 (amovel override — 멈추지 않고 목표만 갱신) ---
            hand_fresh = st["hand_xyz_m"] is not None and now - st["ts"] <= HAND_LOST_SEC
            if hand_fresh:
                hand_base = np.asarray(
                    self.handeye.transform_to_base(st["hand_xyz_m"] * 1000.0), dtype=float)
                follow = hand_base + np.array([0.0, 0.0, HAND_FOLLOW_ABOVE_MM])
                if np.linalg.norm(follow) <= MAX_REACH_MM and follow[2] >= MIN_SAFE_Z_MM:
                    cur, _ = self.get_current_posx()
                    cur_p = np.array(cur[:3])
                    d_cur = float(np.linalg.norm(follow - cur_p))
                    d_cmd = (float(np.linalg.norm(follow - last_cmd_target))
                             if last_cmd_target is not None else 1e9)
                    if d_cur > HAND_FOLLOW_DEADBAND_MM and d_cmd > HAND_FOLLOW_RETARGET_MM:
                        self.amovel(_fl([*follow, cur[3], cur[4], cur[5]]),
                                    vel=float(HAND_FOLLOW_VEL_MM_S),
                                    acc=float(HAND_FOLLOW_ACC_MM_S2),
                                    ref=self.DR_BASE, mod=self.DR_MV_MOD_ABS,
                                    ra=self.DR_MV_RA_OVERRIDE)
                        last_cmd_target = follow
                        following_active = True
                    dtxt = f"{st['pinch_dist_m']:.2f}m" if st["pinch_dist_m"] is not None else "-"
                    with self.cam_lock:
                        self.status_text = (f"손 추종 중 (거리 {d_cur:.0f}mm, "
                                            f"pinch {dtxt}) - 엄지+검지를 모으세요")
                else:
                    with self.cam_lock:
                        self.status_text = "손 위치가 작업범위 밖 - 추종 보류"
            else:
                with self.cam_lock:
                    self.status_text = "손 탐색 중... (손을 카메라에 보여주세요)"

            time.sleep(HAND_FOLLOW_LOOP_SEC)

    def _build_skill_orientations(self, skill, quats, cur_posx):
        """프레임별 명령 ZYZ (N,3).

        6dof 스킬도 기록 orientation의 "절대값"은 쓰지 않는다 — v2 recorder의
        tool frame이 카메라 축 기준이라 절대값은 카메라 자세다 (그대로
        명령하면 6번 조인트 180도 flip + 거울상 동작, 실기에서 확인된 버그).
        상대 회전만 현재 TCP 자세 위에 얹는다:
            R_cmd(t) = R_rec(t) @ R_rec(0)^-1 @ R_tcp_now
        yaw_only(레거시 v1) 스킬은 현재 자세 고정.
        """
        from scipy.spatial.transform import Rotation
        n = len(quats)
        cur_zyz = np.array([cur_posx[3], cur_posx[4], cur_posx[5]])
        if skill.get("orientation_source") != "6dof":
            return np.tile(cur_zyz, (n, 1))
        R_rec = Rotation.from_quat(np.asarray(quats))
        R_tcp = Rotation.from_euler("ZYZ", cur_zyz, degrees=True)
        R_cmd = R_rec * R_rec[0].inv() * R_tcp
        return R_cmd.as_euler("ZYZ", degrees=True)

    def execute_skill(self, skill, runtime_target_mm=None):
        """canonical skill의 상대 궤적을 runtime target 기준 절대 좌표로
        변환해 segment primitive(movel/movec/movesx)로 실행 (83~84항)."""
        traj = skill["trajectory"]
        rel = np.array([f["position_mm"] for f in traj])
        quats = np.array([f["orientation_xyzw"] for f in traj])
        t = np.array([f["time_sec"] for f in traj])

        if skill.get("target_mode") == "runtime_fingertip":
            if runtime_target_mm is None:
                raise TaskError("EXECUTION_FAILED", "runtime target 필요")
            origin = np.asarray(runtime_target_mm, dtype=float)
            origin[2] += TARGET_Z_OFFSET_MM
        else:
            origin = np.array(skill["reference_point_mm"], dtype=float)

        abs_pos = rel + origin[None, :]

        # 안전 검증
        for i, p in enumerate(abs_pos):
            if np.linalg.norm(p) > MAX_REACH_MM or p[2] < MIN_SAFE_Z_MM:
                raise TaskError("EXECUTION_FAILED",
                                f"waypoint {i} 작업범위 밖: {p.round(1)}")

        cur, _ = self.get_current_posx()
        duration = float(t[-1] - t[0]) * SKILL_TIME_SCALE
        self.set_phase("MOVING", f"스킬 '{skill['skill_id']}' 실행 ({duration:.1f}s)")

        # 프레임별 명령 orientation (상대 회전, 첫 프레임 = 현재 TCP 자세)
        zyz_cmd = self._build_skill_orientations(skill, quats, cur)

        # 진입: 첫 waypoint 위 hover -> 첫 waypoint
        first = abs_pos[0]
        zyz0 = zyz_cmd[0]
        entry_hover = [first[0], first[1],
                       self.clamp_z(first[2] + APPROACH_HEIGHT_MM, "스킬 진입"),
                       *zyz0]
        self.move_and_verify(entry_hover, "스킬 진입 hover")
        self.move_and_verify([first[0], first[1], self.clamp_z(first[2], "스킬 시작"), *zyz0],
                             "스킬 시작점")

        # segment별 실행
        for seg in skill["segments"]:
            s, e = seg["start_idx"], seg["end_idx"]
            seg_dur = max(seg["duration_sec"] * SKILL_TIME_SCALE, 0.2)
            end_p = abs_pos[e]
            zyz_e = zyz_cmd[e]
            label = f"seg{seg['start_idx']}:{seg['type']}({seg.get('label', '')})"

            if seg["type"] == "movel":
                vel = float(min(max(np.linalg.norm(abs_pos[e] - abs_pos[s]) / seg_dur, 10.0), 200.0))
                self.movel(_fl([*end_p, *zyz_e]), vel=vel, acc=float(ACC_MM_S2 * 2),
                           ref=self.DR_BASE, mod=self.DR_MV_MOD_ABS)
                self.mwait()
            elif seg["type"] == "movec":
                via_p = abs_pos[seg["via_idx"]]
                zyz_v = zyz_cmd[seg["via_idx"]]
                self.movec(_fl([*via_p, *zyz_v]), _fl([*end_p, *zyz_e]),
                           vel=float(VEL_MM_S * 2), acc=float(ACC_MM_S2 * 2),
                           ref=self.DR_BASE, mod=self.DR_MV_MOD_ABS)
                self.mwait()
            else:  # spline — dense waypoint를 movesx로 연속 실행
                idxs = np.arange(s, e + 1)
                if len(idxs) > 40:
                    idxs = idxs[np.linspace(0, len(idxs) - 1, 40).astype(int)]
                plist = [self.posx(_fl([*abs_pos[i], *zyz_cmd[i]])) for i in idxs]
                self.movesx(plist, vel=SPLINE_VEL_LIMIT, acc=SPLINE_ACC_LIMIT,
                            time=float(seg_dur), ref=self.DR_BASE, mod=self.DR_MV_MOD_ABS)
                self.mwait()
            print(f"  [완료] {label}")

        # 이탈: 마지막 지점 위로 상승
        last = abs_pos[-1]
        zyz_l = zyz_cmd[-1]
        self.move_and_verify([last[0], last[1],
                              self.clamp_z(last[2] + APPROACH_HEIGHT_MM, "스킬 이탈"),
                              *zyz_l], "스킬 이탈 상승")

    # ------------------------------------------------------------------
    # Task 흐름
    # ------------------------------------------------------------------
    def resolve_skill(self, task, tool):
        entry = self.registry.resolve(task, tool)
        if entry is None:
            self._demo_axis_deg = None
            return None
        skill = self.registry.load(entry["skill_id"])
        print(f"[skill 선택] {entry['skill_id']} ({entry['path']})")

        # 이 스킬을 시연할 때 도구가 놓여 있던 방향 = 도구 자세 정규화의 목표.
        # 스킬마다 다르므로 실행할 스킬이 정해지는 여기서 읽는다.
        axis, spread, n = demo_tool_axis_base_deg(skill)
        if axis is None:
            self._demo_axis_deg = None
            print(f"[시연 방향] 읽지 못함 (표본 {n}개) - "
                  f"grasp_point_base_mm가 없는 구형 시연 파일일 수 있습니다.")
        elif spread > DEMO_AXIS_MAX_SPREAD_DEG:
            self._demo_axis_deg = None
            print(f"[시연 방향] 산포가 커서({spread:.1f}deg > {DEMO_AXIS_MAX_SPREAD_DEG}deg) "
                  f"신뢰하지 않습니다 - 시연 중 도구를 고쳐 쥐었을 수 있습니다.")
        else:
            self._demo_axis_deg = axis
            print(f"[시연 방향] {axis:.1f}deg (베이스 XY, 산포 {spread:.1f}deg, {n}프레임) "
                  f"- 도구를 이 방향으로 세워서 실행합니다.")
        return skill

    def execute_bring(self, tool):
        """망치 가져와 (67, 70항)."""
        skill = self.resolve_skill("bring", tool)  # 없어도 직접 전달로 진행
        self.pick_tool_confirmed(tool)
        if skill is not None:
            try:
                self.execute_skill(skill, runtime_target_mm=None)
            except TaskError as e:
                print(f"[bring skill 실행 실패, 직접 전달로 진행] {e}")
        self.approach_hand_offset()
        self.wait_fist_and_release()
        self.go_home()
        self.set_phase("DONE", f"'{tool}' 전달 완료")

    def execute_motion_task(self, task, tool):
        """망치질/솔질/렌치 조이기·풀기 (86, 88항)."""
        skill = self.resolve_skill(task, tool)
        if skill is None:
            raise TaskError("SKILL_NOT_FOUND", f"task={task}, tool={tool} 스킬 없음")
        self.pick_tool_confirmed(tool)
        # target_mode=absolute 스킬은 시연했던 그 자리를 그대로 재현하므로 런타임
        # 타겟이 필요 없다. 그런 스킬에서까지 pinch를 기다리면 사용자는 아무
        # 영향도 없는 제스처를 하게 된다 (execute_skill이 그 값을 안 쓴다).
        target = None
        if skill.get("target_mode") == "runtime_fingertip":
            # 손 전체를 실시간 추종하다가 엄지+검지 pinch(0.1m)로 지정한 위치에서 수행.
            target = self.follow_hand_until_pinch()
        else:
            print(f"[타겟] 이 스킬은 target_mode={skill.get('target_mode')} - "
                  f"시연했던 위치에서 그대로 실행합니다 (손 지정 단계 없음).")
        self.execute_skill(skill, runtime_target_mm=target)
        self.return_tool()
        self.go_home()
        self.set_phase("DONE", f"{task} 완료")

    def run_task(self, task, tool):
        task = normalize_task(task) or task
        tool = normalize_tool(tool)
        print(f"\n===== TASK: {task} / TOOL: {tool} =====")
        try:
            if task == "bring":
                self.execute_bring(tool)
            elif task in ("hammering", "brushing", "tightening", "loosening"):
                self.execute_motion_task(task, tool)
            else:
                raise TaskError("SKILL_NOT_FOUND", f"지원하지 않는 task: {task}")
        except TaskError as e:
            print(f"\n[TASK 실패] {e}")
            self.set_phase("DONE", f"실패: {e.code}")
            try:
                self.go_home()
            except Exception:
                pass

    def run_voice_loop(self):
        print("\n[음성 모드] Hello Rokey -> 명령 (망치 가져와 / 망치질 해줘 / 솔질 해줘)")
        while True:
            intent = self.wait_intent()
            if intent is None:
                print("[음성] intent 인식 실패 - 다시 시도")
                continue
            print(f"[intent] {intent}")
            self.run_task(intent["task"], intent["tool"])

    def shutdown(self):
        self.cam_running = False
        try:
            self.cam_thread.join(timeout=2.0)
        except Exception:
            pass
        try:
            self.hand_pinch.close()
            self.pipeline.stop()
        except Exception:
            pass
        try:
            self.node.destroy_node()
            if self.voice_node is not None:
                self.voice_node.destroy_node()
            self.rclpy.shutdown()
        except Exception:
            pass


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--task", help="음성 없이 단일 태스크 실행 (bring/hammering/brushing)")
    parser.add_argument("--tool", default="hammer")
    args, _ = parser.parse_known_args()

    ex = None
    try:
        ex = TaskExecutor(use_voice=(args.task is None))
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
