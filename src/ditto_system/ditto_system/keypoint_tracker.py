"""
keypoint_tracker.py

CoTracker3 online 기반 도구 keypoint 추적기.

--------------------------------------------------------------------------
왜 필요한가
--------------------------------------------------------------------------
YOLOE-seg/YOLO는 매 프레임 새로 검출(re-detection)하는 방식이라, 손이 도구를
쥐는 순간 시야 가림(occlusion)이 생기면 그 프레임의 검출이 통째로 실패하고
좌표를 잃는다. 해결책은 파이프라인 구조를 바꾸는 것:

    1) 손이 도구를 쥐기 *전* 마지막 프레임에서 tool_detector로 1번 검출.
    2) 마스크/박스에서 keypoint 여러 개를 샘플링, CoTracker 추적 시작.
    3) 이후 재검출 없이 CoTracker가 keypoint 2D 위치와 visibility를 갱신.

--------------------------------------------------------------------------
[v2 핵심 수정] temporal 정보를 버리지 않는다
--------------------------------------------------------------------------
기존 구현은 CoTracker가 step(보통 8)프레임마다 슬라이딩 윈도우로 추적 결과를
낼 때 pred_tracks[0, -1] — 즉 "가장 최신 프레임 한 장"의 좌표만 취했다.
카메라 30fps 기준으로 유효 pose가 30/8 ≈ 3.75Hz 밖에 안 나오고, 여기에
5mm 중복 제거까지 겹쳐 실측 저장은 ~2Hz였다. Hammering의 strike처럼 0.2초
안에 끝나는 동작은 이 해상도에서 아예 기록되지 않는다.

CoTracker online forward는 매 트리거마다 "지금까지 처리한 모든 프레임"의
track (1, T, N, 2)을 반환한다. 새 API update_groups_dense()는 직전 트리거
이후 새로 확정된 프레임 전부(step개)의 좌표를 frame_index와 함께 돌려준다.
-> 유효 pose FPS = 카메라 FPS (지연만 step 프레임만큼 존재).

기존 start()/update()/update_groups()는 하위 호환 래퍼로 유지한다.

--------------------------------------------------------------------------
설치 / 주의사항
--------------------------------------------------------------------------
    torch.hub.load("facebookresearch/co-tracker", "cotracker3_online")

CoTrackerOnlinePredictor는 is_first_step=True 호출에서 내부 상태만 초기화하고
(None, None)을 반환한다. 공식 online_demo.py 패턴을 정확히 따라야 한다:
  - 첫 트리거(step 프레임 시점): is_first_step=True로 init만 한다. 여기서
    같은 청크로 일반 호출을 바로 이어 부르면 내부 윈도우(step*2)와 청크
    크기(step)가 어긋나 "expanded size (8) must match (16)" shape 오류가
    나고 이후 모든 호출이 죽는다 (실기에서 확인된 버그).
  - 두 번째 트리거(step*2 시점)부터 마지막 step*2 프레임 청크로 일반 호출.
    반환 tracks는 "지금까지 처리한 모든 프레임"을 누적해 담고 있으므로
    첫 결과가 나올 때 frame 0부터의 좌표가 한꺼번에 나온다 — 기록 유실 없음.
"""

from collections import deque
from typing import Dict, List, Optional, Tuple

import numpy as np
import torch


class ToolPointTracker:
    """파지 직전 1회 검출 결과로 초기화되고, 이후 CoTracker로 keypoint를 추적한다."""

    def __init__(
        self,
        device: Optional[str] = None,
        num_query_points: int = 24,
        min_visible_points: int = 3,
        trail_length: int = 15,
    ):
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.num_query_points = num_query_points
        self.min_visible_points = min_visible_points
        self.trail_length = trail_length

        self._model = torch.hub.load("facebookresearch/co-tracker", "cotracker3_online")
        self._model = self._model.to(self.device)
        self._model.eval()

        self._window_frames: List[np.ndarray] = []
        self._queries: Optional[torch.Tensor] = None
        self._active = False
        self._last_result: Optional[Dict[str, object]] = None
        self._frame_index = 0
        self._is_first_call = True
        self._emitted_upto = 0          # 이미 dense 결과로 내보낸 프레임 수
        self._trail: deque = deque(maxlen=trail_length)
        self._group_slices: Dict[str, slice] = {}

    # ------------------------------------------------------------------
    # keypoint 샘플링: 마스크가 있으면 마스크 내부, 없으면 박스 내부 격자
    # ------------------------------------------------------------------
    def _sample_query_points(
        self,
        box: Tuple[float, float, float, float],
        mask: Optional[np.ndarray],
        num_points: Optional[int] = None,
    ) -> np.ndarray:
        n_target = num_points or self.num_query_points
        if mask is not None and mask.any():
            ys, xs = np.nonzero(mask)
            n = min(n_target, len(xs))
            idx = np.linspace(0, len(xs) - 1, num=n).astype(int)
            pts = np.stack([xs[idx], ys[idx]], axis=1).astype(np.float32)
        else:
            x1, y1, x2, y2 = box
            n_side = max(2, int(round(np.sqrt(n_target))))
            gx = np.linspace(x1, x2, n_side)
            gy = np.linspace(y1, y2, n_side)
            grid = np.stack(np.meshgrid(gx, gy), axis=-1).reshape(-1, 2)
            pts = grid[: n_target].astype(np.float32)
        return pts

    def _to_video_chunk(self, frames: List[np.ndarray]) -> torch.Tensor:
        arr = np.stack(frames)  # (T, H, W, 3) RGB uint8
        chunk = torch.from_numpy(arr).permute(0, 3, 1, 2)[None].float()  # (1, T, 3, H, W)
        return chunk.to(self.device)

    # ------------------------------------------------------------------
    # 파지 감지 프레임에서 추적 시작 (여러 그룹을 하나의 세션으로 동시에)
    # ------------------------------------------------------------------
    def start_groups(
        self,
        frame_rgb: np.ndarray,
        groups: Dict[str, Tuple[Tuple[float, float, float, float], Optional[np.ndarray]]],
        group_num_points: Optional[Dict[str, int]] = None,
    ) -> Dict[str, np.ndarray]:
        """groups = {그룹명: (box, mask)}. 반환: {그룹명: 초기 keypoint 좌표(N,2)}.
        이 프레임이 frame_index=0 이다. group_num_points로 그룹별 keypoint
        수를 지정할 수 있다 (예: grasp_point는 작게 — 추론 속도에 영향)."""
        all_pts = []
        self._group_slices = {}
        idx = 0
        for name, (box, mask) in groups.items():
            n_pts = (group_num_points or {}).get(name)
            pts = self._sample_query_points(box, mask, n_pts)
            n = pts.shape[0]
            self._group_slices[name] = slice(idx, idx + n)
            all_pts.append(pts)
            idx += n
        pts_xy = np.concatenate(all_pts, axis=0)

        n_total = pts_xy.shape[0]
        t0 = np.zeros((n_total, 1), dtype=np.float32)
        queries_np = np.concatenate([t0, pts_xy], axis=1)  # (N, 3) = (t, x, y)
        self._queries = torch.from_numpy(queries_np)[None].to(self.device)

        self._window_frames = [frame_rgb]
        self._active = True
        self._frame_index = 0
        self._is_first_call = True
        self._emitted_upto = 0
        self._trail = deque(maxlen=self.trail_length)
        self._trail.append(pts_xy.copy())

        self._last_result = {
            name: {
                "points": pts_xy[sl],
                "visible": np.ones(pts_xy[sl].shape[0], dtype=bool),
                "xyz": None,
                "yaw_deg": None,
                "trail": [pts_xy[sl].copy()],
            }
            for name, sl in self._group_slices.items()
        }
        return {name: pts_xy[sl] for name, sl in self._group_slices.items()}

    def start(
        self,
        frame_rgb: np.ndarray,
        box: Tuple[float, float, float, float],
        mask: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        """단일 그룹(도구만) 추적용 얇은 래퍼. 하위 호환용."""
        return self.start_groups(frame_rgb, {"default": (box, mask)})["default"]

    # ------------------------------------------------------------------
    # [v2] 매 프레임 dense 갱신
    # ------------------------------------------------------------------
    def update_groups_dense(self, frame_rgb: np.ndarray) -> List[Dict[str, object]]:
        """프레임을 버퍼에 추가하고, 모델이 트리거되면 직전 트리거 이후 새로
        확정된 "모든" 프레임의 결과를 반환한다.

        반환: [
          {"frame_index": int,       # start_groups 프레임이 0
           "groups": {그룹명: {"points": (N,2), "visible": (N,)}}},
          ...
        ]
        트리거되지 않은 프레임에서는 [] 반환. (온라인 트래커라 step 프레임의
        지연을 두고 결과가 배치로 나온다 — 좌표 자체는 프레임별로 다 나옴.)
        """
        if not self._active:
            return []

        step = self._model.step  # 보통 window_len // 2
        self._frame_index += 1
        emitted: List[Dict[str, object]] = []

        if self._frame_index % step == 0:
            video_chunk = self._to_video_chunk(self._window_frames[-step * 2:])
            try:
                with torch.inference_mode():
                    # 공식 online_demo.py 패턴: 첫 트리거는 init만 (tracks 없음).
                    # 다음 트리거부터 step*2 청크로 일반 호출 -> 지금까지의
                    # 모든 프레임 tracks가 누적 반환된다.
                    pred_tracks, pred_visibility = self._model(
                        video_chunk, is_first_step=self._is_first_call,
                        queries=self._queries,
                    )
                self._is_first_call = False
                if pred_tracks is not None:
                    tracks = pred_tracks[0].detach().cpu().numpy()          # (T, N, 2)
                    vis = (pred_visibility[0].detach().cpu().numpy() > 0.5)  # (T, N)
                    T = tracks.shape[0]
                    for fi in range(self._emitted_upto, T):
                        emitted.append({
                            "frame_index": fi,
                            "groups": {
                                name: {
                                    "points": tracks[fi, sl],
                                    "visible": vis[fi, sl].reshape(-1),
                                }
                                for name, sl in self._group_slices.items()
                            },
                        })
                    self._emitted_upto = T
                    if emitted:
                        newest = tracks[-1]
                        self._trail.append(newest.copy())
                        self._last_dense = emitted[-1]
            except Exception as e:
                # CoTracker 내부 오류로 시연 전체가 죽지 않도록 방어.
                print(f"[keypoint_tracker] CoTracker 업데이트 실패, 이번 배치 건너뜀: {e}")

        self._window_frames.append(frame_rgb)
        # 메모리 절약: 모델 호출은 항상 마지막 2*step 프레임만 쓴다
        if len(self._window_frames) > step * 4:
            self._window_frames = self._window_frames[-step * 3:]
        return emitted

    # ------------------------------------------------------------------
    # (하위 호환) 매 프레임 갱신 - 최신 프레임 결과만 + 3D 계산
    # ------------------------------------------------------------------
    def update_groups(
        self,
        frame_rgb: np.ndarray,
        depth_frame: np.ndarray,
        intrinsics: Dict[str, float],
        depth_scale: float,
    ) -> Optional[Dict[str, Dict[str, object]]]:
        """기존 코드용: 최신 프레임의 그룹별 {"points","visible","xyz","yaw_deg","trail"}."""
        emitted = self.update_groups_dense(frame_rgb)
        if emitted:
            latest = emitted[-1]
            self._last_result = {
                name: self._group_result(
                    latest["groups"][name]["points"],
                    latest["groups"][name]["visible"],
                    sl, depth_frame, intrinsics, depth_scale,
                )
                for name, sl in self._group_slices.items()
            }
        return self._last_result

    def update(
        self,
        frame_rgb: np.ndarray,
        depth_frame: np.ndarray,
        intrinsics: Dict[str, float],
        depth_scale: float,
    ) -> Optional[Dict[str, object]]:
        """단일 그룹(도구만) 추적용 얇은 래퍼. 하위 호환용."""
        result = self.update_groups(frame_rgb, depth_frame, intrinsics, depth_scale)
        return result["default"] if result is not None else None

    def _group_result(
        self,
        tracks_xy: np.ndarray,
        visible: np.ndarray,
        group_slice: slice,
        depth_frame: np.ndarray,
        intrinsics: Dict[str, float],
        depth_scale: float,
    ) -> Dict[str, object]:
        result = self._compute_xyz(tracks_xy, visible, depth_frame, intrinsics, depth_scale)
        result["trail"] = [snap[group_slice] for snap in self._trail]
        return result

    def _compute_xyz(
        self,
        tracks_xy: np.ndarray,
        visible: np.ndarray,
        depth_frame: np.ndarray,
        intrinsics: Dict[str, float],
        depth_scale: float,
    ) -> Dict[str, object]:
        h, w = depth_frame.shape[:2]
        visible_pts = tracks_xy[visible]

        samples = []
        for x, y in visible_pts:
            xi, yi = int(round(x)), int(round(y))
            if 0 <= xi < w and 0 <= yi < h:
                d = float(depth_frame[yi, xi])
                if d > 0:
                    samples.append((x, y, d))

        yaw_deg = self._estimate_yaw_deg(visible_pts)

        if len(samples) < self.min_visible_points:
            return {"points": tracks_xy, "visible": visible, "xyz": None, "yaw_deg": yaw_deg}

        arr = np.array(samples)
        u = float(np.median(arr[:, 0]))
        v = float(np.median(arr[:, 1]))
        depth_m = float(np.median(arr[:, 2])) * depth_scale

        fx, fy = intrinsics["fx"], intrinsics["fy"]
        cx, cy = intrinsics["cx"], intrinsics["cy"]
        x3 = (u - cx) * depth_m / fx
        y3 = (v - cy) * depth_m / fy

        return {
            "points": tracks_xy,
            "visible": visible,
            "xyz": (x3, y3, depth_m),
            "yaw_deg": yaw_deg,
        }

    @staticmethod
    def _estimate_yaw_deg(visible_pts: np.ndarray) -> Optional[float]:
        """보이는 keypoint 점군의 주축(PCA) 방향 [deg]. 6DoF pose가 실패한
        프레임의 폴백/진단용으로만 쓴다."""
        if visible_pts.shape[0] < 3:
            return None
        centered = visible_pts - visible_pts.mean(axis=0)
        cov = np.cov(centered.T)
        eigvals, eigvecs = np.linalg.eigh(cov)
        principal = eigvecs[:, int(np.argmax(eigvals))]
        return float(np.degrees(np.arctan2(principal[1], principal[0])))

    def stop(self) -> None:
        self._active = False
        self._window_frames = []
        self._queries = None
        self._last_result = None
        self._frame_index = 0
        self._is_first_call = True
        self._emitted_upto = 0
        self._trail = deque(maxlen=self.trail_length)
        self._group_slices = {}

    @property
    def is_active(self) -> bool:
        return self._active
