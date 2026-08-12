"""
recorder.py

시연 기록기 2종:
  - DemoRecorderV2: dittobot_demo_v2 스키마 (6DoF pose + 품질 정보 + 메타데이터).
    record_trajectory.py(v2)가 사용.
  - SkillRecorder: 레거시 v1 (x/y/z/yaw). 하위 호환용으로만 유지.

[v1 버그 수정] 기존 중복 제거 임계값이 `d < 0.005`로 되어 있었는데 주석은
"5 mm"였다. 좌표 단위가 mm이므로 실제로는 0.005mm(=5µm)라 사실상 모든
프레임이 저장되는, 의도와 다른 동작이었다. 5.0(mm)으로 수정.
단, v2에서는 위치 기반 중복 제거를 아예 하지 않는다 — "정지 구간"도 사람
시연의 일부(타이밍 정보)이고, 다운샘플링은 skill 생성 단계에서 별도로 한다.
"""

import json
import math
import os
import time

from .paths import RAW_DIR

DEMO_FORMAT_V2 = "dittobot_demo_v2"


class DemoRecorderV2:
    """6DoF Tool Pose 시연 기록기 (dittobot_demo_v2).

    프레임마다 저장:
      time_sec                     시연 시작(파지 확정) 기준 초
      tool_pose_camera             {position_m, orientation_xyzw}
      tool_pose_base               {position_mm, orientation_xyzw}
      grasp_point_base_mm          도구 local 고정 grasp point의 베이스 좌표
      tracking                     {visible_keypoints, valid_depth_points,
                                    rigid_fit_rmse_mm, valid}
    """

    def __init__(self, name: str, task: str, tool: str, target: str, camera_fps: float = 30.0):
        self.metadata = {"name": name, "task": task, "tool": tool, "target": target}
        self.camera_fps = camera_fps
        self.frames = []
        self.grasp_point_tool_m = None     # 도구 local 좌표 grasp point [m]
        self.extras = {}

    def add_frame(
        self,
        time_sec: float,
        position_camera_m,
        orientation_camera_xyzw,
        position_base_mm,
        orientation_base_xyzw,
        grasp_point_base_mm,
        visible_keypoints: int,
        valid_depth_points: int,
        rigid_fit_rmse_mm,
        valid: bool,
    ):
        self.frames.append({
            "time_sec": round(float(time_sec), 4),
            "tool_pose_camera": {
                "position_m": [round(float(v), 5) for v in position_camera_m],
                "orientation_xyzw": [round(float(v), 6) for v in orientation_camera_xyzw],
            },
            "tool_pose_base": {
                "position_mm": [round(float(v), 3) for v in position_base_mm],
                "orientation_xyzw": [round(float(v), 6) for v in orientation_base_xyzw],
            },
            "grasp_point_base_mm": (
                [round(float(v), 3) for v in grasp_point_base_mm]
                if grasp_point_base_mm is not None else None
            ),
            "tracking": {
                "visible_keypoints": int(visible_keypoints),
                "valid_depth_points": int(valid_depth_points),
                "rigid_fit_rmse_mm": (
                    round(float(rigid_fit_rmse_mm), 3) if rigid_fit_rmse_mm is not None else None
                ),
                "valid": bool(valid),
            },
        })

    def add_invalid_frame(self, time_sec: float, visible_keypoints: int = 0, valid_depth_points: int = 0):
        """추적/깊이/피팅 실패 프레임도 '실패했다'는 사실 자체를 기록한다
        (이전 값 복사로 채우지 않는다 — 품질 통계와 이후 보간 판단에 필요)."""
        self.frames.append({
            "time_sec": round(float(time_sec), 4),
            "tool_pose_camera": None,
            "tool_pose_base": None,
            "grasp_point_base_mm": None,
            "tracking": {
                "visible_keypoints": int(visible_keypoints),
                "valid_depth_points": int(valid_depth_points),
                "rigid_fit_rmse_mm": None,
                "valid": False,
            },
        })

    # ------------------------------------------------------------------
    def quality_report(self) -> dict:
        """녹화 품질 요약 (26항: Recording Quality 검사)."""
        import numpy as np

        total = len(self.frames)
        valid_frames = [f for f in self.frames if f["tracking"]["valid"]]
        n_valid = len(valid_frames)
        report = {
            "total_camera_frames": total,
            "valid_pose_frames": n_valid,
            "tracking_valid_ratio": round(n_valid / total, 4) if total else 0.0,
            "duration_sec": round(self.frames[-1]["time_sec"] - self.frames[0]["time_sec"], 3) if total >= 2 else 0.0,
        }
        if n_valid >= 2:
            t = np.array([f["time_sec"] for f in valid_frames])
            p = np.array([f["tool_pose_base"]["position_mm"] for f in valid_frames])
            q = np.array([f["tool_pose_base"]["orientation_xyzw"] for f in valid_frames])
            dt = np.diff(t)
            dp = np.linalg.norm(np.diff(p, axis=0), axis=1)
            # quaternion 간 각도 [deg]
            dots = np.abs(np.sum(q[1:] * q[:-1], axis=1)).clip(-1, 1)
            dang = np.degrees(2 * np.arccos(dots))
            rmses = [f["tracking"]["rigid_fit_rmse_mm"] for f in valid_frames
                     if f["tracking"]["rigid_fit_rmse_mm"] is not None]
            report.update({
                "effective_pose_fps": round(1.0 / float(np.median(dt)), 2) if np.median(dt) > 0 else 0.0,
                "max_position_jump_mm": round(float(dp.max()), 2),
                "max_orientation_jump_deg": round(float(dang.max()), 2),
                "mean_rigid_fit_rmse_mm": round(float(np.mean(rmses)), 3) if rmses else None,
            })
        return report

    def validate(self, min_fps: float = 15.0, min_valid_ratio: float = 0.7,
                 max_pos_jump_mm: float = 150.0) -> tuple:
        """(pass 여부, 사유 리스트). 실패하면 DEMONSTRATION_INVALID."""
        rep = self.quality_report()
        reasons = []
        if rep["total_camera_frames"] < 10:
            reasons.append(f"frames too few ({rep['total_camera_frames']})")
        if rep.get("effective_pose_fps", 0.0) < min_fps:
            reasons.append(f"effective FPS too low ({rep.get('effective_pose_fps')})")
        if rep["tracking_valid_ratio"] < min_valid_ratio:
            reasons.append(f"tracking valid ratio too low ({rep['tracking_valid_ratio']})")
        if rep.get("max_position_jump_mm", 0.0) > max_pos_jump_mm:
            reasons.append(f"max position jump too large ({rep.get('max_position_jump_mm')}mm)")
        return (len(reasons) == 0, reasons)

    # ------------------------------------------------------------------
    def to_dict(self) -> dict:
        rep = self.quality_report()
        return {
            "format": DEMO_FORMAT_V2,
            "metadata": dict(self.metadata),
            "sampling": {
                "camera_fps": self.camera_fps,
                "effective_pose_fps": rep.get("effective_pose_fps"),
            },
            "quality": rep,
            "grasp_point_tool_m": (
                [round(float(v), 5) for v in self.grasp_point_tool_m]
                if self.grasp_point_tool_m is not None else None
            ),
            **self.extras,
            "frames": self.frames,
        }

    def save(self, output_dir: str = RAW_DIR) -> str:
        os.makedirs(output_dir, exist_ok=True)
        path = os.path.join(output_dir, f"{self.metadata['name']}.json")
        with open(path, "w") as f:
            json.dump(self.to_dict(), f, indent=2)
        print(f"\n[저장] {len(self.frames)} frames -> {path}")
        return path


class SkillRecorder:
    """레거시 v1 기록기 (x/y/z/yaw, mm). 새 코드는 DemoRecorderV2를 쓸 것."""

    def __init__(self):
        self.frames = []
        self.start_time = time.time()
        self.prev = None

    def add_frame(self, pose):
        if self.prev is not None:
            d = math.sqrt(
                (pose["x"] - self.prev["x"]) ** 2 +
                (pose["y"] - self.prev["y"]) ** 2 +
                (pose["z"] - self.prev["z"]) ** 2
            )
            # 좌표가 mm이므로 임계값도 mm (기존 0.005는 5µm였던 버그)
            if d < 5.0:
                return

        frame = {
            "time": round(time.time() - self.start_time, 3),
            "x": round(pose["x"], 4),
            "y": round(pose["y"], 4),
            "z": round(pose["z"], 4),
            "yaw": round(pose["yaw"], 4),
            "gripper": "close" if pose["grip"] < 0.04 else "open",
        }
        self.frames.append(frame)
        self.prev = pose.copy()

    def save(self, filename="hammer.json"):
        os.makedirs(RAW_DIR, exist_ok=True)
        path = os.path.join(RAW_DIR, filename)
        with open(path, "w") as f:
            json.dump({"skill": "hammer", "frames": self.frames}, f, indent=4)
        print(f"\nSaved {len(self.frames)} frames")
        print(path)
