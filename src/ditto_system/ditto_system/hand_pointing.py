"""
hand_pointing.py

[상태] 현재 파이프라인에서 미사용 — 어디에서도 import 하지 않습니다.

왜 남겨 두었나:
포인팅 "포즈"를 판별하는 이 방식은 실전 인식률이 나오지 않았습니다. 손가락을
접었는지 폈는지를 랜드마크 거리 비율로 재는데, 도구를 쥔 손이나 비스듬한
각도에서 중지/약지가 접힌 것으로 오판되는 경우가 잦았습니다. 그래서
task_executor는 포즈 판별을 버리고 **검지 끝을 연속 추적하다가 2초 이상
멈추면 확정**하는 방식(wait_fingertip_still_target)으로 대체했습니다.
task_executor.py 상단에도 같은 취지의 주석이 이 파일을 가리키고 있습니다.

파일을 지우지 않은 이유는 아래 depth 추출부(landmark 8 주변 neighborhood의
median + MAD 이상치 제거)가 재사용 가치가 있고, 시도했다가 접은 접근이라는
기록 자체가 남을 필요가 있어서입니다.

--------------------------------------------------------------------------

Pointing Gesture (검지만 편 자세) 판별 + 안정화 + 검지 끝 3D 좌표.

조건 (79항):
  Index  : extended (TIP이 palm center에서 MCP보다 충분히 멀리)
  Middle : folded
  Ring   : folded
  Pinky  : folded

한 프레임 인식으로 확정하지 않는다 (80항):
  POINTING_DETECTED -> POINTING_STABILIZING -> POINTING_CONFIRMED
  (연속 N프레임 + fingertip 위치 흔들림 허용치 이내)

Target (81~82항): landmark 8 픽셀 -> 주변 neighborhood의 유효 depth
median + MAD 이상치 제거 -> 카메라 XYZ.
"""

import time
from typing import Dict, List, Optional, Tuple

import numpy as np

from . import pose_estimation as pe

_WRIST = 0
_INDEX_MCP, _INDEX_TIP = 5, 8
_FOLD_PAIRS = [(9, 12), (13, 16), (17, 20)]   # (MCP, TIP) 중지/약지/소지

EXTEND_RATIO = 1.25   # index TIP 거리가 MCP 거리의 이 배수 이상이면 "폄"
CURL_RATIO = 0.95     # 다른 손가락 TIP 거리가 MCP 거리의 이 배수 미만이면 "접힘"


def _palm_center(hand):
    idxs = [_WRIST, _INDEX_MCP, 9, 13, 17]
    xs = [hand[i][0] for i in idxs]
    ys = [hand[i][1] for i in idxs]
    return (sum(xs) / len(xs), sum(ys) / len(ys))


def _dist(a, b):
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5


def is_pointing(hand) -> bool:
    """검지만 편 자세인지 (MediaPipe 21 landmark 픽셀 좌표 기준)."""
    pc = _palm_center(hand)
    d_index_tip = _dist(hand[_INDEX_TIP], pc)
    d_index_mcp = _dist(hand[_INDEX_MCP], pc)
    if d_index_mcp <= 1e-6 or d_index_tip < d_index_mcp * EXTEND_RATIO:
        return False
    for mcp, tip in _FOLD_PAIRS:
        if _dist(hand[tip], pc) >= _dist(hand[mcp], pc) * CURL_RATIO:
            return False
    return True


class PointingStabilizer:
    """연속 프레임 안정화. update()에 매 프레임 (hand or None)을 넣으면
    확정 시 fingertip 픽셀 좌표 목록(안정화 구간)을 반환한다."""

    def __init__(self, confirm_frames: int = 10, max_jitter_px: float = 25.0,
                 lost_grace_sec: float = 0.3):
        self.confirm_frames = confirm_frames
        self.max_jitter_px = max_jitter_px
        self.lost_grace_sec = lost_grace_sec
        self.reset()

    def reset(self):
        self._tips: List[Tuple[float, float]] = []
        self._last_seen = None
        self.state = "WAIT_POINTING"

    def update(self, hand) -> Optional[List[Tuple[float, float]]]:
        now = time.time()
        pointing = hand is not None and is_pointing(hand)
        if pointing:
            tip = hand[_INDEX_TIP]
            self._last_seen = now
            if self._tips:
                cx = sum(p[0] for p in self._tips) / len(self._tips)
                cy = sum(p[1] for p in self._tips) / len(self._tips)
                if _dist(tip, (cx, cy)) > self.max_jitter_px:
                    self._tips = []   # 손끝이 크게 움직임 -> 다시 안정화
            self._tips.append(tip)
            self.state = "POINTING_STABILIZING"
            if len(self._tips) >= self.confirm_frames:
                self.state = "POINTING_CONFIRMED"
                return list(self._tips)
        else:
            if self._last_seen is None or (now - self._last_seen) > self.lost_grace_sec:
                self._tips = []
                self.state = "WAIT_POINTING"
        return None

    @property
    def progress(self) -> Tuple[int, int]:
        return len(self._tips), self.confirm_frames


def fingertip_camera_xyz_m(
    tips_px: List[Tuple[float, float]],
    depth_frame: np.ndarray,
    intrinsics: Dict[str, float],
    depth_scale: float,
) -> Optional[np.ndarray]:
    """안정화된 fingertip 픽셀들 -> 카메라 XYZ[m] (프레임별 robust depth의
    median). 유효 depth를 하나도 못 얻으면 None (TARGET_DEPTH_INVALID)."""
    pts = []
    for (u, v) in tips_px:
        d = pe.robust_pixel_depth_m(depth_frame, u, v, depth_scale, patch_radius=4)
        if d is not None and d > 0:
            pts.append(pe.pixel_to_camera_xyz_m(u, v, d, intrinsics))
    if not pts:
        return None
    return np.median(np.stack(pts), axis=0)
