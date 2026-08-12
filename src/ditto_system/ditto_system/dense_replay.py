"""
dense_replay.py

[Phase 12: Dense Replay Baseline]

LLM / classify / generate 없이, 필터링된 dense 사람 시연 trajectory를
Doosan M0609가 그대로 따라가게 한다. Skill Generation을 신뢰하기 전에
"Tracking -> 3D -> 좌표변환 -> Orientation -> Robot Replay" 체인 자체가
사람 동작을 재현하는지 먼저 증명하는 단계다.

전체 시퀀스 (기본):
  1) 조인트 홈 [0, 0, 90, 0, 90, 0] 이동
  2) 도구 인식 (JSON metadata의 tool로 GroundedSAM 검출) -> 파지 -> 상승
  3) 시연 trajectory를 movesx(spline)로 연속 실행
  4) 도구를 원래 집었던 위치에 내려놓기
  5) 조인트 홈 복귀
  --no-pick 옵션이면 2/4를 생략하고 궤적만 실행한다 (기존 동작).

핵심 설계:
  - 연속 동작: 실측 확인된 movesx(pos_list, vel, acc, time, ref, mod) 사용.
    pos_list 항목은 반드시 DR_common2.posx 타입.
  - TCP 기준: grasp_point_base_mm(t) 궤적 (없으면 tool 중심).
  - Orientation: 기록 절대값이 아니라 "상대 회전"만 현재 TCP 자세 위에
    얹는다: R_cmd(t) = R_rec(t) @ R_rec(0)^-1 @ R_tcp_start.
    (절대값은 카메라 자세라서 그대로 명령하면 6번 조인트 180도 flip.)
  - 손떨림: waypoint 감축 시 prominence(10mm) 이상의 방향 전환 극값만
    보존한다 — 미세 지터 극값까지 waypoint로 만들면 로봇이 잔동작을 한다.
  - 시간: movesx time = 사람 시연 시간 x TIME_SCALE (상대 속도 패턴은
    waypoint 밀도로 유지).
  - 안전: 실행 전 verify(작업범위/z/속도) 통과 못 하면 실행 안 함.

사용:
    ros2 run ditto_system dense_replay <skills/smooth/xxx_smoothed.json> [옵션]
      --time-scale 3.0        사람 시연보다 3배 느리게 (기본 2.0)
      --fixed-orientation     orientation 재현 없이 현재 자세 유지
      --max-waypoints 80      movesx에 넘길 최대 waypoint 수
      --no-pick               도구 파지/반납 없이 궤적만 실행
      --dry-run               로봇 명령 없이 waypoint 검증/출력만
"""

import argparse
import json
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .paths import ensure_dirs
from . import pose_estimation as pe
from .tasks import tool_prompts

# 안전 한계 (verify_trajectory.py와 동일 기준)
MAX_REACH_MM = 900.0
MIN_REACH_MM = 150.0
Z_MIN_MM = 20.0
Z_MAX_MM = 900.0
MAX_LINEAR_SPEED_MM_S = 250.0   # time scaling 이후 기준

DEFAULT_TIME_SCALE = 2.0
DEFAULT_MAX_WAYPOINTS = 80
# movesx에 time을 지정하면 시간 기반으로 움직이지만, vel/acc 상한이 이보다
# 낮으면 상한이 이겨서 strike 같은 빠른 구간이 뭉개질 수 있다 — 상한은
# MAX_LINEAR_SPEED와 일치시키고 실제 속도 프로파일은 time이 결정하게 한다.
SPLINE_VEL_LIMIT = [MAX_LINEAR_SPEED_MM_S, 90.0]   # [mm/s, deg/s]
SPLINE_ACC_LIMIT = [500.0, 180.0]

# waypoint로 보존할 방향 전환 극값의 최소 prominence.
# 이보다 작은 굴곡(손떨림 잔여 지터)은 waypoint를 만들지 않는다.
MIN_EXTREMUM_PROMINENCE_MM = 10.0

# --- 도구 파지 관련 (task_executor / robot_replay 실측값과 동일) ---
DEPTH_SCALE = 0.001
HOME_JOINT_DEG = [0, 0, 90, 0, 90, 0]
ORIENTATION_RX_DEG = 155.69
ORIENTATION_RY_DEG = 179.97
ORIENTATION_RZ_DEG = 156.20
TOOL_AXIS_REFERENCE_DEG = 89.13
Z_GRASP_OFFSET_MM = -35.0
APPROACH_HEIGHT_MM = 80.0
GRIPPER_SETTLE_SEC = 1.0
PICK_VEL_MM_S = 60.0
PICK_ACC_MM_S2 = 60.0
JOINT_VEL_DEG_S = 20.0
JOINT_ACC_DEG_S2 = 20.0
DET_SAMPLES_REQUIRED = 8
DET_MIN_CONF = 0.35
DET_TIMEOUT_SEC = 30.0


# ---------------------------------------------------------------------------
# trajectory 로드 -> (t, pos_mm, quat) — grasp point 우선
# ---------------------------------------------------------------------------
def load_dense(path):
    with open(path) as f:
        data = json.load(f)
    if data.get("format") != "dittobot_demo_v2":
        raise ValueError(
            "dense_replay는 dittobot_demo_v2 형식이 필요합니다. "
            "(v1 레거시는 robot_replay.py를 사용)")
    frames = [f for f in data["frames"] if f["tracking"]["valid"] and f.get("tool_pose_base")]
    if len(frames) < 5:
        raise ValueError(f"유효 프레임 부족: {len(frames)}")
    t = np.array([f["time_sec"] for f in frames])
    use_grasp = all(f.get("grasp_point_base_mm") for f in frames)
    if use_grasp:
        pos = np.array([f["grasp_point_base_mm"] for f in frames])
        print("[TCP 기준] grasp_point_base_mm 궤적 사용 (사람이 잡았던 지점)")
    else:
        pos = np.array([f["tool_pose_base"]["position_mm"] for f in frames])
        print("[TCP 기준] tool 중심 궤적 사용 (grasp point 기록 없음)")
    quat = np.array([f["tool_pose_base"]["orientation_xyzw"] for f in frames])
    quat = pe.ensure_quat_continuity(quat)
    return data, t, pos, quat


# ---------------------------------------------------------------------------
# waypoint 감축 — prominence 이상의 방향 전환 극값만 보존
# (손떨림 수준의 미세 극값까지 전부 waypoint로 만들면 로봇이 잔동작을 한다)
# ---------------------------------------------------------------------------
def decimate_preserving_extrema(t, pos, quat, max_points,
                                prominence=MIN_EXTREMUM_PROMINENCE_MM):
    from .segment_trajectory import extrema_indices
    n = len(t)

    keep = {0, n - 1}
    for ax in range(3):
        for i in extrema_indices(pos[:, ax], prominence):
            keep.add(i)
    n_extrema = len(keep) - 2

    # 남은 예산은 경로를 등간격(arc-length)으로 채움
    budget = max_points - len(keep)
    if budget > 0:
        seg = np.linalg.norm(np.diff(pos, axis=0), axis=1)
        s = np.concatenate([[0], np.cumsum(seg)])
        targets = np.linspace(0, s[-1], budget + 2)[1:-1]
        for tv in targets:
            keep.add(int(np.argmin(np.abs(s - tv))))

    idx = np.array(sorted(keep))
    if len(idx) > max_points:
        sel = np.linspace(0, len(idx) - 1, max_points).astype(int)
        idx = idx[sel]
    print(f"[waypoints] 방향 전환 극값 {n_extrema}개 보존 "
          f"(prominence >= {prominence}mm, 미세 지터 극값 제외)")
    return idx


# ---------------------------------------------------------------------------
# 안전 검증
# ---------------------------------------------------------------------------
def verify_workspace(pos):
    """작업범위/z 위반 — 이건 스케일로 해결이 안 되는 치명적 문제."""
    problems = []
    for i, p in enumerate(pos):
        reach = float(np.linalg.norm(p))
        if reach > MAX_REACH_MM:
            problems.append(f"[{i}] reach {reach:.0f}mm > {MAX_REACH_MM}")
        if reach < MIN_REACH_MM:
            problems.append(f"[{i}] reach {reach:.0f}mm < {MIN_REACH_MM}")
        if not (Z_MIN_MM <= p[2] <= Z_MAX_MM):
            problems.append(f"[{i}] z {p[2]:.0f}mm 범위 밖 ({Z_MIN_MM}~{Z_MAX_MM})")
    return problems


def max_human_speed(t, pos):
    """waypoint 간 사람 시연 속도의 최대값 [mm/s] (time-scale 적용 전)."""
    v_max = 0.0
    for i in range(1, len(pos)):
        dt = t[i] - t[i - 1]
        if dt <= 0:
            continue
        v_max = max(v_max, float(np.linalg.norm(pos[i] - pos[i - 1])) / dt)
    return v_max


def resolve_time_scale(t, pos, requested_scale):
    """속도 위반은 전역 감속으로 해결 가능한 문제다 — 요청 스케일이 부족하면
    MAX_LINEAR_SPEED를 만족하는 최소 스케일로 자동 상향한다 (5% 여유)."""
    v_max = max_human_speed(t, pos)
    required = v_max / MAX_LINEAR_SPEED_MM_S * 1.05
    if requested_scale >= required:
        return requested_scale
    new_scale = float(np.ceil(required * 10) / 10)
    print(f"[자동 감속] 사람 시연 최대 속도 {v_max:.0f}mm/s (strike 구간). "
          f"time-scale {requested_scale} -> {new_scale} 로 상향해 "
          f"{MAX_LINEAR_SPEED_MM_S:.0f}mm/s 제한을 맞춥니다.")
    return new_scale


# ---------------------------------------------------------------------------
# 도구 인식 + 파지 (RealSense + GroundedSAM, 동기 루프)
# ---------------------------------------------------------------------------
class ToolPicker:
    def __init__(self, tool_name, robot_api):
        import os
        import pyrealsense2 as rs
        import cv2
        from ament_index_python.packages import get_package_share_directory
        from .tool_detector import GroundedSamDetector, mask_yaw_deg
        from .handeye import handeye
        from .onrobot import RG

        self.cv2 = cv2
        self.rs = rs
        self.robot = robot_api
        self.prompts = tool_prompts(tool_name)
        self.mask_yaw_deg = mask_yaw_deg
        self.handeye = handeye

        self.gripper = RG("rg2", "192.168.1.1", "502")
        self.gripper.move_gripper(800)

        # 첫 프레임 검증 + 실패 시 hardware_reset 재시도 (rs_camera.py 참고)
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
        self._pick_pose = None   # {"hover_posx", "grasp_posx"}

    def _get_frame(self):
        cam_fail_streak = 0
        while True:
            try:
                frames = self.pipeline.wait_for_frames(5000)
                cam_fail_streak = 0
            except RuntimeError as e:
                print(f"[프레임 타임아웃, 재시도] {e}")
                cam_fail_streak += 1
                if cam_fail_streak >= 2:
                    print("[카메라 복구] hardware reset 후 파이프라인 재시작 중...")
                    try:
                        self.pipeline, _ = self._restart_pipeline(self.pipeline)
                        cam_fail_streak = 0
                        print("[카메라 복구] 완료 - 프레임 수신 재개")
                    except Exception as re_err:
                        print(f"[카메라 복구 실패] {re_err}")
                continue
            frames = self.align.process(frames)
            color = frames.get_color_frame()
            depth = frames.get_depth_frame()
            if color and depth:
                rgb = self.cv2.cvtColor(np.asanyarray(color.get_data()), self.cv2.COLOR_BGR2RGB)
                return rgb, np.asanyarray(depth.get_data())

    def detect_stable(self):
        """DET_SAMPLES_REQUIRED개 검출의 median 위치 + 마지막 mask."""
        print(f"[검출] '{'/'.join(self.prompts)}' 탐색 중 (최대 {DET_TIMEOUT_SEC:.0f}s)...")
        samples, last_mask = [], None
        start = time.time()
        while time.time() - start < DET_TIMEOUT_SEC:
            rgb, depth = self._get_frame()
            try:
                results = self.detector.detect_multi(rgb, depth, self.intrinsics, self.prompts)
                cands = [r for r in results.values() if r is not None and r["conf"] >= DET_MIN_CONF]
            except Exception as e:
                print(f"[검출 오류] {e}")
                cands = []
            if cands:
                det = max(cands, key=lambda r: r["conf"])
                samples.append(det["xyz"])
                last_mask = det.get("mask")
                if len(samples) >= DET_SAMPLES_REQUIRED:
                    xyz_m = np.median(np.array(samples[-DET_SAMPLES_REQUIRED:]), axis=0)
                    print(f"[검출 완료] 카메라 xyz={np.round(xyz_m, 4).tolist()} m "
                          f"(conf {det['conf']:.2f})")
                    return xyz_m, last_mask
            else:
                samples = []
        raise RuntimeError("TOOL_NOT_FOUND: 시간 안에 도구를 찾지 못했습니다.")

    def pick(self):
        """검출 -> 수평이동 -> hover -> 하강 -> 파지 -> 상승. 위치 기억."""
        movel, mwait, get_posx, DR_BASE, MOD = self.robot
        xyz_m, mask = self.detect_stable()

        robot_xyz = self.handeye.transform_to_base(xyz_m * 1000.0)
        grasp_z = robot_xyz[2] + Z_GRASP_OFFSET_MM
        if grasp_z < Z_MIN_MM:
            raise RuntimeError(f"파지 z={grasp_z:.1f}mm < 안전 최소 {Z_MIN_MM}mm")

        rz = ORIENTATION_RZ_DEG
        if mask is not None:
            ang = self.mask_yaw_deg(mask)
            if ang is not None:
                rz += ((ang - TOOL_AXIS_REFERENCE_DEG + 90) % 180) - 90

        cur, _ = get_posx()
        self.gripper.open_gripper()
        horiz = [robot_xyz[0], robot_xyz[1], cur[2], ORIENTATION_RX_DEG, ORIENTATION_RY_DEG, rz]
        hover = [robot_xyz[0], robot_xyz[1], grasp_z + APPROACH_HEIGHT_MM,
                 ORIENTATION_RX_DEG, ORIENTATION_RY_DEG, rz]
        grasp = [robot_xyz[0], robot_xyz[1], grasp_z, ORIENTATION_RX_DEG, ORIENTATION_RY_DEG, rz]

        print(f"[파지] 수평이동 -> hover -> 하강 -> 그리퍼 닫기 (rz={rz:.1f})")
        for posx_vals, label in [(horiz, "수평"), (hover, "hover"), (grasp, "하강")]:
            movel(posx_vals, vel=PICK_VEL_MM_S, acc=PICK_ACC_MM_S2, ref=DR_BASE, mod=MOD)
            mwait()
        self.gripper.close_gripper()
        time.sleep(GRIPPER_SETTLE_SEC)
        self._pick_pose = {"hover": hover, "grasp": grasp}
        movel(hover, vel=PICK_VEL_MM_S, acc=PICK_ACC_MM_S2, ref=DR_BASE, mod=MOD)
        mwait()

    def put_back(self):
        """도구를 원래 집었던 위치에 내려놓는다."""
        if self._pick_pose is None:
            raise RuntimeError("파지 기록이 없습니다.")
        movel, mwait, get_posx, DR_BASE, MOD = self.robot
        print("[반납] 원래 위치 hover -> 하강 -> 그리퍼 열기 -> 상승")
        movel(self._pick_pose["hover"], vel=PICK_VEL_MM_S, acc=PICK_ACC_MM_S2, ref=DR_BASE, mod=MOD)
        mwait()
        movel(self._pick_pose["grasp"], vel=PICK_VEL_MM_S, acc=PICK_ACC_MM_S2, ref=DR_BASE, mod=MOD)
        mwait()
        self.gripper.open_gripper()
        time.sleep(GRIPPER_SETTLE_SEC)
        movel(self._pick_pose["hover"], vel=PICK_VEL_MM_S, acc=PICK_ACC_MM_S2, ref=DR_BASE, mod=MOD)
        mwait()

    def close(self):
        try:
            self.pipeline.stop()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# 실행
# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("path")
    parser.add_argument("--time-scale", type=float, default=DEFAULT_TIME_SCALE)
    parser.add_argument("--fixed-orientation", action="store_true")
    parser.add_argument("--max-waypoints", type=int, default=DEFAULT_MAX_WAYPOINTS)
    parser.add_argument("--no-pick", action="store_true",
                        help="도구 파지/반납 없이 궤적만 실행")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    ensure_dirs()
    data, t, pos, quat = load_dense(args.path)
    tool_name = (data.get("metadata") or {}).get("tool", "hammer")

    idx = decimate_preserving_extrema(t, pos, quat, args.max_waypoints)
    t_w, pos_w, quat_w = t[idx], pos[idx], quat[idx]

    # 속도는 자동 감속으로 해결, 작업범위/z 위반만 치명적 오류로 중단
    time_scale = resolve_time_scale(t_w, pos_w, args.time_scale)
    duration = float(t_w[-1] - t_w[0]) * time_scale

    print(f"[waypoints] dense {len(t)} -> movesx {len(idx)}개 "
          f"(사람 {t[-1]-t[0]:.2f}s -> 로봇 {duration:.2f}s, x{time_scale})")

    problems = verify_workspace(pos_w)
    if problems:
        print(f"[안전 검증 실패] 작업범위 위반 {len(problems)}건 — 실행하지 않습니다:")
        for p in problems[:20]:
            print("  -", p)
        sys.exit(1)
    print("[안전 검증] 통과 (최대 명령 속도 "
          f"{max_human_speed(t_w, pos_w) / time_scale:.0f}mm/s <= {MAX_LINEAR_SPEED_MM_S:.0f})")

    # Orientation: 상대 회전만 재생 (절대값은 카메라 자세 — 파일 상단 주석)
    R_rec = Rotation.from_quat(quat_w)
    R_delta = R_rec * R_rec[0].inv()
    delta_deg = R_delta.magnitude() * 180.0 / np.pi
    print(f"[orientation] 상대 회전 재생 (시연 중 최대 {delta_deg.max():.1f} deg)")

    if args.dry_run:
        print(f"\n[dry-run] tool='{tool_name}' "
              f"{'(파지/반납 생략)' if args.no_pick else '(파지->실행->반납->홈)'}")
        print("[dry-run] 앞 5개 / 뒤 2개 waypoint (delta = TCP 기준 추가 회전량):")
        for i in list(range(min(5, len(idx)))) + list(range(max(0, len(idx) - 2), len(idx))):
            print(f"  t={t_w[i]:6.2f}s  pos={pos_w[i].round(1)}  delta={delta_deg[i]:.1f} deg")
        print("\n[dry-run] 로봇 명령 없이 종료.")
        return

    # ------------------- 로봇 연결 (여기서부터 하드웨어) -------------------
    import rclpy
    import DR_init

    DR_init.__dsr__id = "dsr01"
    DR_init.__dsr__model = "m0609"
    rclpy.init()
    node = rclpy.create_node("dense_replay", namespace="dsr01")
    DR_init.__dsr__node = node

    from DSR_ROBOT2 import (
        movel, movej, movesx, mwait, get_current_posx, DR_BASE, DR_MV_MOD_ABS,
    )
    from DR_common2 import posx

    def go_home():
        print(f"[홈] movej {HOME_JOINT_DEG}")
        movej(HOME_JOINT_DEG, vel=JOINT_VEL_DEG_S, acc=JOINT_ACC_DEG_S2)
        mwait()

    picker = None
    try:
        print("\n" + "=" * 50)
        print(f" Dense Replay: {len(idx)} waypoints, {duration:.1f}s, tool='{tool_name}'")
        if not args.no_pick:
            print(" 시퀀스: 홈 -> 도구 인식/파지 -> 궤적 실행 -> 반납 -> 홈")
        print(" 로봇 주변 안전 확인. 비상정지 버튼 준비.")
        print("=" * 50)
        if sys.stdin.isatty():
            if input("실행하려면 'yes' 입력: ").strip() != "yes":
                print("[취소]")
                return

        # 1) 홈에서 시작
        go_home()

        # 2) 도구 인식 + 파지
        if not args.no_pick:
            picker = ToolPicker(tool_name, (movel, mwait, get_current_posx, DR_BASE, DR_MV_MOD_ABS))
            picker.pick()

        # 3) 궤적 실행 — 파지 후의 실제 TCP 자세 위에 상대 회전을 얹는다
        current, _ = get_current_posx()
        print(f"[현재 posx] {[round(v, 1) for v in current]}")
        if args.fixed_orientation:
            rx, ry, rz = current[3], current[4], current[5]
            posx_list = [posx([*p, rx, ry, rz]) for p in pos_w]
        else:
            R_tcp_start = Rotation.from_euler("ZYZ", current[3:6], degrees=True)
            zyz_cmd = (R_delta * R_tcp_start).as_euler("ZYZ", degrees=True)
            posx_list = [posx([*p, *e]) for p, e in zip(pos_w, zyz_cmd)]

        print("[이동] 시작 waypoint로 movel")
        movel(posx_list[0], vel=PICK_VEL_MM_S, acc=PICK_ACC_MM_S2, ref=DR_BASE, mod=DR_MV_MOD_ABS)
        mwait()

        print(f"[실행] movesx {len(posx_list) - 1} waypoints (time={duration:.1f}s)")
        movesx(posx_list[1:], vel=SPLINE_VEL_LIMIT, acc=SPLINE_ACC_LIMIT,
               time=duration, ref=DR_BASE, mod=DR_MV_MOD_ABS)
        mwait()

        actual, _ = get_current_posx()
        err = float(np.linalg.norm(np.array(actual[:3]) - pos_w[-1]))
        print(f"[궤적 완료] 종점 오차 {err:.1f}mm")

        # 4) 도구 반납
        if picker is not None:
            picker.put_back()

        # 5) 홈 복귀
        go_home()
        print("\n[완료] 전체 시퀀스 종료.")
    finally:
        if picker is not None:
            picker.close()
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
