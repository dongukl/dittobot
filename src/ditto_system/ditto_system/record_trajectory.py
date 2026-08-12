"""
record_trajectory.py  (dittobot_demo_v2)

사람이 도구를 이용해 시연한 동작을 6DoF Tool Pose trajectory로 기록한다.

터미널에서 실행하면 파일명 / Task / Tool / Target을 입력받고, 다음 상태
기계로 동작한다:

    WAIT_TOOL -> TOOL_DETECTED -> WAIT_HAND -> HAND_DETECTED
      -> GRASP_STABILIZING -> TOOL_GRASPED -> RECORDING -> (release) 저장

핵심 (기존 대비 바뀐 것):
  1) Tool/Target/Task 하드코딩 제거 — 터미널 입력값을 쓰고 JSON metadata에 저장.
  2) Grounding DINO+SAM으로 tool과 hand를 "동시에" 검출(detect_multi)해서
     도구가 손으로/손이 도구로 잡히는 오검출을 IoU 억제로 걸러낸다.
  3) 파지 판정: MediaPipe 엄지-검지 3D 거리(pinch) + 손이 도구 박스에 충분히
     가까움 + 연속 N프레임 유지.
  4) CoTracker temporal 결과 전체 사용(update_groups_dense) -> 유효 pose
     FPS가 카메라 FPS(30Hz) 수준. (기존: 최신 1점만 사용 -> ~2Hz)
  5) 각 keypoint를 depth로 3D 복원, RANSAC+Kabsch로 tool 6DoF pose
     (position + quaternion) 추정. 실패 프레임은 invalid로 "기록"만 한다.
  6) 파지 지점(엄지-검지 중간)을 tool local 좌표로 저장 — 도구가 움직여도
     T_camera_tool(t) x p_tool_grasp 로 매 프레임 재계산.
  7) 저장 직후 품질 검사(FPS/valid ratio/jump) -> 실패 시 DEMONSTRATION_INVALID.

사용:
    ros2 run ditto_system record_trajectory            # 로봇 연결 (base 좌표 포함)
    ros2 run ditto_system record_trajectory --no-robot # 카메라만 (base 좌표 없이 테스트)

ESC 종료, 'r' 수동 리셋.
"""

import argparse
import json
import os
import queue
import threading
import time
import traceback

import cv2
import numpy as np

from .paths import RAW_DIR, RUNTIME_DIR, ensure_dirs
from .tasks import normalize_task, normalize_tool, tool_prompts
from .recorder import DemoRecorderV2
from .tuning import tunable_float
from . import pose_estimation as pe

DEPTH_SCALE = 0.001

# --- 파지/해제 판정 파라미터 ---
# 엄지-검지 3D 거리. 도구 손잡이가 굵을수록 쥐어도 두 손가락이 덜 붙으므로
# 임계를 키워야 하고, 얇은 도구에서 크게 잡으면 손을 벌린 채로도 "쥠"으로
# 오판한다. 도구마다 달라서 UI 설정 > 모션 튜닝에서 조절할 수 있게 뺐다.
GRASP_PINCH_THRESHOLD_M = tunable_float("GRASP_PINCH_THRESHOLD_M", 0.08)
RELEASE_PINCH_THRESHOLD_M = tunable_float("RELEASE_PINCH_THRESHOLD_M", 0.13)
GRASP_CONFIRM_FRAMES = 5            # 연속 프레임 유지되어야 확정
RELEASE_CONFIRM_FRAMES = 5
# 손이 아예 프레임 밖으로 나가면 pinch 거리를 못 재서(pinch_dist=None) release
# 판정이 영영 안 된다 - 그러면 녹화가 스스로 끝나지 않아 저장도 안 된다.
# 손이 이만큼 연속으로 "안 보이면" 도구를 놓고 손을 뺀 것으로 간주한다.
# (30fps 기준 45프레임 ~= 1.5초. 시연 중 손이 도구/팔에 잠깐 가려지는 것보다는
#  충분히 길게 잡는다.)
RELEASE_HAND_LOST_FRAMES = 45
HAND_NEAR_TOOL_MARGIN_PX = 60       # pinch point가 도구 박스에서 이내여야 파지 후보

CAMERA_FPS = 30

_COORDS_FRAME_PATH = os.path.join(RUNTIME_DIR, "coords_frame.jpg")
_COORDS_FRAME_TMP_PATH = _COORDS_FRAME_PATH + ".tmp"

GROUP_COLORS = {"tool": (0, 255, 0), "grasp_point": (0, 0, 255)}
HAND_COLOR = (255, 128, 0)


def _publish_coords_frame(frame_bgr):
    try:
        ok, buf = cv2.imencode(".jpg", frame_bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with open(_COORDS_FRAME_TMP_PATH, "wb") as f:
                f.write(buf.tobytes())
            os.replace(_COORDS_FRAME_TMP_PATH, _COORDS_FRAME_PATH)
    except OSError as e:
        print(f"[좌표 생성 프레임 기록 오류] {e}")


# ---------------------------------------------------------------------------
# 터미널 메타데이터 입력
# ---------------------------------------------------------------------------
def prompt_metadata():
    print("=" * 60)
    print(" Dittobot 시연 녹화 (dittobot_demo_v2)")
    print("=" * 60)
    name = input("파일명 (예: hammering_wall_01): ").strip()
    while not name:
        name = input("파일명을 입력하세요: ").strip()

    task_in = input("Task (Bring / Hammering / Brushing / Tightening / Loosening): ").strip()
    task = normalize_task(task_in)
    while task is None:
        task_in = input("지원하는 Task가 아닙니다. "
                        "(Bring/Hammering/Brushing/Tightening/Loosening): ").strip()
        task = normalize_task(task_in)

    tool_in = input("Tool (예: hammer, brush): ").strip()
    while not tool_in:
        tool_in = input("Tool을 입력하세요: ").strip()
    tool = normalize_tool(tool_in)

    target = input("Target (예: wall, table, human): ").strip() or "unknown"

    print(f"\n[메타데이터] name={name}  task={task}  tool={tool}  target={target}\n")
    return name, task, tool, target


def exclude_region_from_mask(mask, center_px, radius_px=20):
    """마스크에서 center_px 주변 원형 영역을 제외 — 손가락 근처 keypoint 방지."""
    if mask is None:
        return None
    yy, xx = np.ogrid[: mask.shape[0], : mask.shape[1]]
    dist_sq = (xx - center_px[0]) ** 2 + (yy - center_px[1]) ** 2
    excluded = mask.astype(bool) & (dist_sq > radius_px ** 2)
    return excluded if excluded.any() else mask


def point_near_box(px, py, box, margin):
    x1, y1, x2, y2 = box
    return (x1 - margin) <= px <= (x2 + margin) and (y1 - margin) <= py <= (y2 + margin)


# ---------------------------------------------------------------------------
# 메인
# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--no-robot", action="store_true",
                        help="로봇 연결 없이 카메라 좌표만 기록 (테스트용)")
    args, _ = parser.parse_known_args()

    ensure_dirs()
    name, task, tool, target = prompt_metadata()

    # --- 로봇 (base 좌표 변환용, 녹화 중 로봇은 정지 상태) ---
    T_base_camera = None
    node = None
    if not args.no_robot:
        import rclpy
        import DR_init

        DR_init.__dsr__id = "dsr01"
        DR_init.__dsr__model = "m0609"
        rclpy.init()
        node = rclpy.create_node("record_trajectory", namespace="dsr01")
        DR_init.__dsr__node = node
        from .handeye import handeye
        # 녹화 동안 로봇이 정지해 있으므로 T_base_camera는 한 번만 계산.
        T_base_camera = handeye.get_base2cam()
        print(f"[handeye] T_base_camera 확보 (translation {T_base_camera[:3, 3].round(1)} mm)")
    else:
        print("[모드] --no-robot: 카메라 좌표계만 기록합니다 (tool_pose_base 없음)")

    # --- 카메라/모델 (무거운 import는 여기서) ---
    import pyrealsense2 as rs
    from ament_index_python.packages import get_package_share_directory
    from .tool_detector import GroundedSamDetector
    from .keypoint_tracker import ToolPointTracker
    from .hand_pinch import HandPinchTracker

    # 첫 프레임 검증 + 실패 시 hardware_reset 재시도 (rs_camera.py 참고)
    from .rs_camera import start_pipeline, restart_pipeline
    pipeline, profile = start_pipeline(640, 480, CAMERA_FPS)
    align = rs.align(rs.stream.color)
    # depth를 color 프레임에 align했으므로 역투영 intrinsics도 color 것을
    # 써야 한다 (depth intrinsics를 쓰면 화면 중앙에서 멀수록 좌표가 틀어짐)
    rs_intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    intrinsics = {"fx": rs_intr.fx, "fy": rs_intr.fy, "cx": rs_intr.ppx, "cy": rs_intr.ppy}

    sam_path = os.path.join(get_package_share_directory("ditto_system"), "resource", "mobile_sam.pt")
    detector = GroundedSamDetector(depth_scale=DEPTH_SCALE, sam_model=sam_path)
    point_tracker = ToolPointTracker(trail_length=40)
    hand_pinch = HandPinchTracker(max_num_hands=1)

    prompts = tool_prompts(tool)

    # --- 도구/손 동시 검출 스레드 (WAIT_* 단계에서만) ---
    lock = threading.Lock()
    shared = {"rgb": None, "depth": None, "tool_det": None, "paused": False, "running": True}

    def detection_worker():
        while shared["running"]:
            if shared["paused"]:
                time.sleep(0.02)
                continue
            with lock:
                rgb, depth = shared["rgb"], shared["depth"]
            if rgb is None:
                time.sleep(0.01)
                continue
            try:
                # tool 프롬프트 후보 + "hand"를 같이 검출해서 IoU 억제로
                # 도구/손 이중 라벨 오검출을 걸러낸다. hand 박스 자체는
                # MediaPipe가 더 정확해서 위치용으로는 안 쓴다.
                results = detector.detect_multi(rgb, depth, intrinsics, prompts + ["hand"])
                cands = [results.get(p) for p in prompts]
                cands = [c for c in cands if c is not None]
                det = max(cands, key=lambda r: r["conf"]) if cands else None
            except Exception as e:
                print(f"[검출 오류] {e}")
                det = None
            with lock:
                shared["tool_det"] = det
            time.sleep(0.05)  # 표시/캡처 루프에 CPU 양보 (검출은 어차피 수 Hz)

    threading.Thread(target=detection_worker, daemon=True).start()

    # --- CoTracker 비동기 스레드 (RECORDING 동안) ---
    # CoTracker forward는 step(8)프레임마다 수십~수백 ms가 걸리는데, 이걸
    # 캡처 루프 안에서 동기로 돌리면 그 프레임마다 화면이 얼어붙는다.
    # 프레임은 큐로 넘기고 추론은 전용 스레드에서, 결과(emitted)는 결과 큐로
    # 돌려받아 메인 루프에서 기록한다.
    track_queue: "queue.Queue" = queue.Queue()
    result_queue: "queue.Queue" = queue.Queue()
    tracker_flags = {"running": False}

    def tracker_worker():
        while tracker_flags["running"]:
            try:
                rgb_frame = track_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            if rgb_frame is None:
                break
            try:
                emitted = point_tracker.update_groups_dense(rgb_frame)
            except Exception as e:
                print(f"[tracker 스레드 오류] {e}")
                emitted = []
            if emitted:
                result_queue.put(emitted)

    tracker_thread = None

    def start_tracker_thread():
        nonlocal tracker_thread
        tracker_flags["running"] = True
        while not track_queue.empty():
            track_queue.get_nowait()
        while not result_queue.empty():
            result_queue.get_nowait()
        tracker_thread = threading.Thread(target=tracker_worker, daemon=True)
        tracker_thread.start()

    def stop_tracker_thread(drain_sec=0.0):
        nonlocal tracker_thread
        if tracker_thread is None:
            return
        # drain_sec 동안 큐에 남은 프레임 처리(시연 꼬리 부분 기록)를 기다림
        deadline = time.time() + drain_sec
        while drain_sec > 0 and not track_queue.empty() and time.time() < deadline:
            time.sleep(0.05)
        tracker_flags["running"] = False
        try:
            track_queue.put_nowait(None)
        except queue.Full:
            pass
        tracker_thread.join(timeout=2.0)
        tracker_thread = None

    # --- 상태 ---
    phase = "WAIT_TOOL"
    grasp_pending = 0
    release_pending = 0
    hand_lost_frames = 0
    recorder = None
    estimator = None
    frame_buffer = {}          # frame_index -> (t_sec, depth_image)
    next_frame_index = 0
    record_t0 = None
    grasp_point_tool_m = None
    recorded_valid = 0
    recorded_total = 0

    def reset():
        nonlocal phase, grasp_pending, release_pending, hand_lost_frames, recorder, estimator
        nonlocal frame_buffer, next_frame_index, record_t0, grasp_point_tool_m
        nonlocal recorded_valid, recorded_total
        stop_tracker_thread()
        point_tracker.stop()
        phase = "WAIT_TOOL"
        grasp_pending = 0
        release_pending = 0
        hand_lost_frames = 0
        recorder = None
        estimator = None
        frame_buffer = {}
        next_frame_index = 0
        record_t0 = None
        grasp_point_tool_m = None
        recorded_valid = 0
        recorded_total = 0
        shared["paused"] = False
        print("\n[리셋] WAIT_TOOL로 복귀")

    def process_emitted(emitted, pinch_locked):
        """CoTracker가 새로 확정한 프레임들 -> 3D -> 6DoF -> 기록."""
        nonlocal estimator, grasp_point_tool_m, recorded_valid, recorded_total
        for item in emitted:
            fi = item["frame_index"]
            if fi not in frame_buffer:
                continue
            t_sec, depth_img = frame_buffer.pop(fi)
            g_tool = item["groups"]["tool"]
            g_grasp = item["groups"].get("grasp_point")

            xyz, valid = pe.keypoints_to_camera_xyz(
                g_tool["points"], g_tool["visible"], depth_img, intrinsics, DEPTH_SCALE)
            n_vis = int(g_tool["visible"].sum())
            n_depth = int(valid.sum())
            recorded_total += 1

            if estimator is None:
                estimator = pe.ToolPoseEstimator()
                if not estimator.initialize(xyz, valid):
                    estimator = None
                    recorder.add_invalid_frame(t_sec, n_vis, n_depth)
                    continue
                # grasp point (엄지-검지 중간) -> tool local 좌표. tool frame은
                # 초기 centroid 원점/회전 identity 이므로 단순 차이.
                if g_grasp is not None:
                    gp_xyz, gp_valid = pe.keypoints_to_camera_xyz(
                        g_grasp["points"], g_grasp["visible"], depth_img, intrinsics, DEPTH_SCALE)
                    if gp_valid.any():
                        gp_cam = np.nanmedian(gp_xyz[gp_valid], axis=0)
                        grasp_point_tool_m = gp_cam - estimator.centroid0_m
                        recorder.grasp_point_tool_m = grasp_point_tool_m

            fit = estimator.estimate(xyz, valid)
            if fit is None:
                recorder.add_invalid_frame(t_sec, n_vis, n_depth)
                continue

            T_cam_tool = fit["T_camera_tool"]
            pos_cam_m = T_cam_tool[:3, 3]
            quat_cam = pe.matrix_to_quat_xyzw(T_cam_tool[:3, :3])

            if T_base_camera is not None:
                T_base_tool = pe.transform_pose_camera_to_base(T_cam_tool, T_base_camera)
                pos_base_mm = T_base_tool[:3, 3]
                quat_base = pe.matrix_to_quat_xyzw(T_base_tool[:3, :3])
                if grasp_point_tool_m is not None:
                    # p_camera_grasp(t) = T_camera_tool(t) x p_tool_grasp
                    gp_cam_t = T_cam_tool[:3, :3] @ grasp_point_tool_m + T_cam_tool[:3, 3]
                    gp_base = pe.transform_point_camera_to_base_mm(gp_cam_t, T_base_camera)
                else:
                    gp_base = None
            else:
                pos_base_mm = [0.0, 0.0, 0.0]
                quat_base = [0.0, 0.0, 0.0, 1.0]
                gp_base = None

            recorder.add_frame(
                time_sec=t_sec,
                position_camera_m=pos_cam_m,
                orientation_camera_xyzw=quat_cam,
                position_base_mm=pos_base_mm,
                orientation_base_xyzw=quat_base,
                grasp_point_base_mm=gp_base,
                visible_keypoints=n_vis,
                valid_depth_points=n_depth,
                rigid_fit_rmse_mm=fit["rmse_m"] * 1000.0,
                valid=True,
            )
            recorded_valid += 1

    def finish_recording(reason, drain_sec=None, auto_smooth=True):
        """RECORDING 중이던 내용을 마무리해서 raw JSON으로 저장한다.

        예전에는 이 마무리가 "손을 펴서 release 확정" 경로 안에만 있어서,
        웹 UI의 STOP 버튼(SIGINT)이나 ESC로 끊으면 메모리에 있던 프레임이
        통째로 사라졌다 - 그래서 skills/raw/에 파일이 안 생기고 다음 단계인
        스무딩에서 고를 것이 없었다. 이제 release / STOP / ESC 세 경로 모두
        여기로 들어온다.

        drain_sec/auto_smooth: STOP 경로는 process_manager.ManagedProcess.stop()이
        SIGINT 후 5초 안에 안 끝나면 SIGTERM -> SIGKILL로 올라가므로, 그 안에
        저장까지 끝내야 한다. 그래서 잔여 프레임 대기를 짧게 잡고 자동 스무딩은
        건너뛴다 (스무딩은 UI 2단계에서 그 파일로 다시 돌리면 된다).
        """
        if recorder is None:
            return None
        if not recorder.frames:
            print(f"[저장 안 함] {reason} - 기록된 프레임이 하나도 없습니다.")
            return None

        if drain_sec is None:
            drain_sec = min(15.0, track_queue.qsize() / 10.0 + 2.0)
        print(f"[마무리] {reason} - 잔여 {track_queue.qsize()}프레임 처리 대기 (~{drain_sec:.0f}s)")
        stop_tracker_thread(drain_sec=drain_sec)
        try:
            while True:
                process_emitted(result_queue.get_nowait(), None)
        except queue.Empty:
            pass

        print(f"\n[기록 종료: {reason}] 기록 {recorded_valid}/{recorded_total} 프레임")
        ok, reasons = recorder.validate()
        rep = recorder.quality_report()
        print("-" * 50)
        print(f" Demo: {name}")
        print(f" Stop reason: {reason}")
        print(f" Duration: {rep.get('duration_sec')} sec")
        print(f" Valid Pose: {rep.get('valid_pose_frames')} / {rep.get('total_camera_frames')}")
        print(f" Effective Pose FPS: {rep.get('effective_pose_fps')}")
        print(f" Tracking Valid: {rep.get('tracking_valid_ratio', 0) * 100:.1f} %")
        print(f" Max position jump: {rep.get('max_position_jump_mm')} mm")
        print(f" Max orientation jump: {rep.get('max_orientation_jump_deg')} deg")
        print(f" Rigid fit RMSE(mean): {rep.get('mean_rigid_fit_rmse_mm')} mm")
        print(f" Result: {'PASS' if ok else 'DEMONSTRATION_INVALID'}")
        if not ok:
            for r in reasons:
                print(f"   - {r}")
        print("-" * 50)

        recorder.extras["demonstration_valid"] = ok
        recorder.extras["stop_reason"] = reason
        # 품질 미달이어도 파일 자체는 남긴다 - 무엇이 문제였는지 UI에서 보고
        # 판단할 수 있어야 하고, 저장이 아예 안 되면 원인 파악이 불가능하다.
        path = recorder.save(RAW_DIR)

        if not ok:
            print("[품질 미달] DEMONSTRATION_INVALID - 이 시연으로 Skill을 만들지 말고 "
                  "다시 시연하세요 (파일은 확인용으로 저장했습니다).")
        elif auto_smooth:
            try:
                from . import smooth_trajectory
                smoothed = smooth_trajectory.process(path)
                print(f"[자동 스무딩 완료] {smoothed}")
            except Exception as e:
                print(f"[스무딩 자동 실행 오류] {e}")
        else:
            print("[안내] 자동 스무딩은 건너뛰었습니다 - UI의 '스무딩 Smooth' 단계에서 "
                  f"{os.path.basename(path)}를 선택해 실행하세요.")
        return path

    print("=" * 60)
    print(f" 시연 대기: '{tool}'을(를) 카메라에 보여주고, 엄지+검지로 잡으세요.")
    print(f" pinch < {GRASP_PINCH_THRESHOLD_M}m 쥠 / > {RELEASE_PINCH_THRESHOLD_M}m 놓음")
    print(" ESC 종료, 'r' 리셋")
    print("=" * 60)

    cam_fail_streak = 0
    try:
        while True:
            try:
                frames = pipeline.wait_for_frames(5000)
                cam_fail_streak = 0
            except RuntimeError as e:
                print(f"[프레임 타임아웃, 재시도] {e}")
                cam_fail_streak += 1
                if cam_fail_streak >= 2:
                    print("[카메라 복구] hardware reset 후 파이프라인 재시작 중...")
                    try:
                        pipeline, _ = restart_pipeline(pipeline)
                        cam_fail_streak = 0
                        print("[카메라 복구] 완료 - 프레임 수신 재개")
                    except Exception as re_err:
                        print(f"[카메라 복구 실패] {re_err}")
                continue
            frames = align.process(frames)
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame()
            if not color_frame or not depth_frame:
                continue
            frame = np.asanyarray(color_frame.get_data())
            depth_image = np.asanyarray(depth_frame.get_data())
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            now = time.time()

            hands = hand_pinch.process(rgb)
            hand = hands[0] if hands else None
            pinch_dist = None
            if hand is not None:
                for (x, y) in hand:
                    cv2.circle(frame, (int(x), int(y)), 2, HAND_COLOR, -1)
                pinch_dist = HandPinchTracker.pinch_distance_m(hand, depth_image, intrinsics, DEPTH_SCALE)
                tp, ip = hand[4], hand[8]
                cv2.line(frame, (int(tp[0]), int(tp[1])), (int(ip[0]), int(ip[1])), HAND_COLOR, 2)
            pinch_txt = f"{pinch_dist:.3f}m" if pinch_dist is not None else "N/A"

            if phase in ("WAIT_TOOL", "WAIT_HAND", "GRASP_STABILIZING"):
                with lock:
                    shared["rgb"], shared["depth"] = rgb, depth_image
                    tool_det = shared["tool_det"]

                # 상태기계: 도구 -> 손 -> pinch 안정화
                if tool_det is None:
                    phase = "WAIT_TOOL"
                    grasp_pending = 0
                elif hand is None:
                    phase = "WAIT_HAND"
                    grasp_pending = 0
                else:
                    px, py = HandPinchTracker.pinch_point_px(hand)
                    near = point_near_box(px, py, tool_det["box"], HAND_NEAR_TOOL_MARGIN_PX)
                    pinch_ok = pinch_dist is not None and pinch_dist <= GRASP_PINCH_THRESHOLD_M
                    if pinch_ok and near:
                        phase = "GRASP_STABILIZING"
                        grasp_pending += 1
                    else:
                        phase = "WAIT_HAND"
                        grasp_pending = 0

                if tool_det is not None:
                    x1, y1, x2, y2 = tool_det["box"]
                    cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), GROUP_COLORS["tool"], 2)

                cv2.putText(frame, f"{phase}  pinch:{pinch_txt}  {grasp_pending}/{GRASP_CONFIRM_FRAMES}",
                            (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

                if grasp_pending >= GRASP_CONFIRM_FRAMES:
                    # --- TOOL_GRASPED: 이 순간 동기 재검출로 정확한 seed ---
                    shared["paused"] = True
                    try:
                        fresh = detector.detect(rgb, depth_image, intrinsics, prompts[0])
                    except Exception:
                        fresh = None
                    seed = fresh if fresh is not None else tool_det

                    px, py = HandPinchTracker.pinch_point_px(hand)
                    grasp_box = (px - 20, py - 20, px + 20, py + 20)
                    tool_mask = exclude_region_from_mask(seed.get("mask"), (px, py), radius_px=20)

                    point_tracker.start_groups(
                        rgb,
                        {
                            "tool": (seed["box"], tool_mask),
                            "grasp_point": (grasp_box, None),
                        },
                        # grasp_point는 40x40 박스라 keypoint를 많이 심을 필요가
                        # 없다 — 총 keypoint 수를 줄여 추론 속도 확보.
                        group_num_points={"tool": 24, "grasp_point": 8},
                    )
                    start_tracker_thread()

                    recorder = DemoRecorderV2(name, task, tool, target, camera_fps=CAMERA_FPS)
                    estimator = None
                    frame_buffer = {0: (0.0, depth_image.copy())}
                    next_frame_index = 1
                    record_t0 = now
                    release_pending = 0
                    recorded_valid = 0
                    recorded_total = 0
                    phase = "RECORDING"
                    print(f"\n[TOOL_GRASPED] pinch={pinch_dist:.3f}m -> RECORDING 시작")

            elif phase == "RECORDING":
                t_sec = now - record_t0
                backlog = track_queue.qsize()

                # 적응형 공급: GPU가 30fps를 못 따라와 백로그가 쌓이면
                # 프레임을 절반만 공급한다 (공급된 프레임의 timestamp는 그대로
                # 유지되므로 궤적의 시간 정보는 정확하다 — 유효 pose FPS만
                # 15Hz 수준으로 낮아짐). frame_buffer는 "공급한" 프레임만
                # 기록해서 CoTracker 내부 순번(frame_index)과 1:1을 유지한다.
                camera_tick = int((now - record_t0) * CAMERA_FPS)
                feed = backlog < 30 or (camera_tick % 2 == 0)
                if feed:
                    frame_buffer[next_frame_index] = (t_sec, depth_image.copy())
                    next_frame_index += 1
                    track_queue.put(rgb)

                # 추론은 tracker 스레드가 담당 — 완료된 결과만 논블로킹 회수.
                try:
                    while True:
                        process_emitted(result_queue.get_nowait(), pinch_dist)
                except queue.Empty:
                    pass

                if backlog > 90 and next_frame_index % 30 == 0:
                    print(f"[경고] CoTracker 처리 지연 (백로그 {backlog}프레임). "
                          f"GPU 사용 여부/부하를 확인하세요.")

                # 오래된 버퍼 정리 (추론이 크게 밀렸을 때 메모리 보호)
                if len(frame_buffer) > 300:
                    for k in sorted(frame_buffer)[:len(frame_buffer) - 300]:
                        frame_buffer.pop(k)

                is_release = pinch_dist is not None and pinch_dist >= RELEASE_PINCH_THRESHOLD_M
                release_pending = release_pending + 1 if is_release else 0
                # pinch_dist가 None = 손이 아예 안 보임(프레임 밖/가려짐/깊이 무효).
                # 이 상태에선 위 release 판정이 절대 안 올라가므로 따로 센다.
                hand_lost_frames = 0 if pinch_dist is not None else hand_lost_frames + 1

                cv2.putText(frame,
                            f"RECORDING t={t_sec:.1f}s valid:{recorded_valid}/{recorded_total} "
                            f"backlog:{backlog} release:{release_pending}/{RELEASE_CONFIRM_FRAMES} "
                            f"lost:{hand_lost_frames}/{RELEASE_HAND_LOST_FRAMES}",
                            (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

                if release_pending >= RELEASE_CONFIRM_FRAMES:
                    finish_recording("손 펴짐(release) 확정")
                    reset()
                elif hand_lost_frames >= RELEASE_HAND_LOST_FRAMES:
                    finish_recording(f"손이 {RELEASE_HAND_LOST_FRAMES}프레임 동안 안 보임")
                    reset()

            # 웹 미리보기 JPEG은 매 프레임 쓸 필요 없음 (디스크 IO 절약)
            if next_frame_index % 3 == 0 or phase != "RECORDING":
                _publish_coords_frame(frame)
            cv2.imshow("record_trajectory v2", frame)
            key = cv2.waitKey(1) & 0xFF
            if key == 27:
                if phase == "RECORDING":
                    finish_recording("ESC 정지")
                break
            if key == ord("r"):
                reset()

    except KeyboardInterrupt:
        print("\nKeyboard Interrupt")
        # 웹 UI의 STOP 버튼이 여기로 온다(SIGINT). 5초 뒤엔 SIGTERM/SIGKILL이
        # 따라오므로 잔여 프레임 대기는 짧게, 스무딩은 생략하고 저장만 확실히 한다.
        if phase == "RECORDING":
            try:
                finish_recording("사용자 정지(STOP/Ctrl+C)", drain_sec=1.5, auto_smooth=False)
            except Exception:
                traceback.print_exc()
    except Exception:
        traceback.print_exc()
    finally:
        shared["running"] = False
        stop_tracker_thread()
        hand_pinch.close()
        pipeline.stop()
        cv2.destroyAllWindows()
        if node is not None:
            try:
                import rclpy
                node.destroy_node()
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == "__main__":
    main()
