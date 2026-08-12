"""
pose_estimation.py

CoTracker 2D keypoint + RGB-D depth -> 3D keypoint -> Tool 6DoF pose 추정.

핵심 흐름:
  1) keypoints_to_camera_xyz(): 각 keypoint 픽셀의 depth를 작은 패치
     median + MAD 이상치 제거로 읽어 카메라 좌표 XYZ[m]로 변환.
  2) rigid_transform_ransac(): 초기 프레임 keypoint 점군(P)과 현재 프레임
     점군(Q)의 correspondence로 RANSAC + Kabsch(SVD) rigid transform (R, t)를
     추정. fit RMSE가 크면 그 프레임은 invalid.
  3) Tool frame 정의: 파지 확정 프레임의 keypoint centroid를 원점, 회전은
     identity로 하는 프레임을 "tool frame"으로 삼는다. 즉
     T_camera_tool(0) = [I | centroid_0].
     이후 T_camera_tool(t) = [R_t | R_t @ (-c0) + c0 + t_t] 형태로,
     rigid_transform이 반환한 (R, t)를 centroid 기준으로 재구성한다.

단위 규약 (이 모듈 전체):
  - 카메라 좌표: meter
  - 로봇 베이스 좌표: millimeter
  함수 이름/인자에 _m / _mm 접미사로 명시한다.

Doosan orientation:
  Doosan posx의 (rx, ry, rz)는 ZYZ Euler(도) convention이다. 기존
  handeye.py의 Rotation.from_euler("ZYZ", ...)와 동일하며, 이 모듈의
  zyz_deg <-> quaternion 변환도 같은 convention을 쓴다.
"""

from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.spatial.transform import Rotation


# ---------------------------------------------------------------------------
# depth -> 3D
# ---------------------------------------------------------------------------
def robust_pixel_depth_m(
    depth_frame: np.ndarray,
    u: float,
    v: float,
    depth_scale: float,
    patch_radius: int = 3,
    mad_k: float = 3.0,
) -> Optional[float]:
    """(u,v) 주변 패치의 유효 depth에서 MAD 기반 이상치를 제거한 median[m].
    유효 depth가 없으면 None."""
    h, w = depth_frame.shape[:2]
    ui, vi = int(round(u)), int(round(v))
    if not (0 <= ui < w and 0 <= vi < h):
        return None
    r = patch_radius
    patch = depth_frame[max(0, vi - r): vi + r + 1, max(0, ui - r): ui + r + 1].astype(np.float64)
    valid = patch[np.isfinite(patch) & (patch > 0)]
    if valid.size == 0:
        return None
    med = np.median(valid)
    mad = np.median(np.abs(valid - med))
    if mad > 0:
        valid = valid[np.abs(valid - med) <= mad_k * 1.4826 * mad]
        if valid.size == 0:
            return None
    return float(np.median(valid)) * depth_scale


def pixel_to_camera_xyz_m(
    u: float, v: float, depth_m: float, intrinsics: Dict[str, float]
) -> np.ndarray:
    fx, fy, cx, cy = intrinsics["fx"], intrinsics["fy"], intrinsics["cx"], intrinsics["cy"]
    return np.array([(u - cx) * depth_m / fx, (v - cy) * depth_m / fy, depth_m])


def keypoints_to_camera_xyz(
    points_px: np.ndarray,          # (N, 2)
    visible: np.ndarray,            # (N,) bool
    depth_frame: np.ndarray,
    intrinsics: Dict[str, float],
    depth_scale: float,
) -> Tuple[np.ndarray, np.ndarray]:
    """모든 keypoint의 카메라 XYZ[m] (N,3)와 valid mask (N,)를 반환.
    invisible 이거나 depth를 못 읽은 점은 valid=False (좌표는 NaN)."""
    n = points_px.shape[0]
    xyz = np.full((n, 3), np.nan)
    valid = np.zeros(n, dtype=bool)
    for i in range(n):
        if not visible[i]:
            continue
        d = robust_pixel_depth_m(depth_frame, points_px[i, 0], points_px[i, 1], depth_scale)
        if d is None:
            continue
        xyz[i] = pixel_to_camera_xyz_m(points_px[i, 0], points_px[i, 1], d, intrinsics)
        valid[i] = True
    return xyz, valid


# ---------------------------------------------------------------------------
# Kabsch + RANSAC rigid registration
# ---------------------------------------------------------------------------
def kabsch(P: np.ndarray, Q: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """P(N,3) -> Q(N,3)를 최소자승으로 맞추는 (R, t). Q ~= (R @ P.T).T + t"""
    cp, cq = P.mean(axis=0), Q.mean(axis=0)
    H = (P - cp).T @ (Q - cq)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1.0, 1.0, d])
    R = Vt.T @ D @ U.T
    t = cq - R @ cp
    return R, t


def rigid_transform_ransac(
    P: np.ndarray,                  # (N,3) 초기 keypoint (카메라, m)
    Q: np.ndarray,                  # (N,3) 현재 keypoint (카메라, m)
    valid: np.ndarray,              # (N,) 두 프레임 모두 유효한 점
    inlier_thresh_m: float = 0.015,
    min_points: int = 4,
    max_iters: int = 64,
    rng: Optional[np.random.Generator] = None,
) -> Optional[Dict[str, object]]:
    """RANSAC + Kabsch. 반환 {"R","t","rmse_m","inliers","n_valid"} 또는 None.

    CoTracker가 일부 점을 잘못 추적하거나 depth가 다른 표면으로 튄 점을
    걸러내기 위해 최소 3점 샘플로 모델을 만들고 inlier로 재적합한다."""
    idx = np.nonzero(valid)[0]
    if idx.size < min_points:
        return None
    Pv, Qv = P[idx], Q[idx]

    if rng is None:
        rng = np.random.default_rng(0)

    best_inliers = None
    for _ in range(max_iters):
        sample = rng.choice(idx.size, size=3, replace=False)
        try:
            R, t = kabsch(Pv[sample], Qv[sample])
        except np.linalg.LinAlgError:
            continue
        resid = np.linalg.norm((R @ Pv.T).T + t - Qv, axis=1)
        inliers = resid < inlier_thresh_m
        if best_inliers is None or inliers.sum() > best_inliers.sum():
            best_inliers = inliers

    if best_inliers is None or best_inliers.sum() < min_points:
        return None

    R, t = kabsch(Pv[best_inliers], Qv[best_inliers])
    resid = np.linalg.norm((R @ Pv.T).T + t - Qv, axis=1)
    # 최종 inlier로 한 번 더 정제
    final_inliers = resid < inlier_thresh_m
    if final_inliers.sum() >= min_points:
        R, t = kabsch(Pv[final_inliers], Qv[final_inliers])
        resid = np.linalg.norm((R @ Pv.T).T + t - Qv, axis=1)
        rmse = float(np.sqrt(np.mean(resid[final_inliers] ** 2)))
        n_in = int(final_inliers.sum())
    else:
        rmse = float(np.sqrt(np.mean(resid[best_inliers] ** 2)))
        n_in = int(best_inliers.sum())

    return {"R": R, "t": t, "rmse_m": rmse, "inliers": n_in, "n_valid": int(idx.size)}


# ---------------------------------------------------------------------------
# Tool 6DoF pose (카메라 좌표계)
# ---------------------------------------------------------------------------
class ToolPoseEstimator:
    """파지 확정 시점의 keypoint 3D 점군을 기준으로, 이후 프레임마다
    T_camera_tool(t) (4x4, 카메라 frame, 위치 m)을 추정한다."""

    def __init__(self, inlier_thresh_m: float = 0.015, min_points: int = 4):
        self.inlier_thresh_m = inlier_thresh_m
        self.min_points = min_points
        self._P0: Optional[np.ndarray] = None       # 초기 keypoint 점군 (N,3)
        self._valid0: Optional[np.ndarray] = None
        self._centroid0: Optional[np.ndarray] = None

    @property
    def initialized(self) -> bool:
        return self._P0 is not None

    @property
    def centroid0_m(self) -> Optional[np.ndarray]:
        return self._centroid0

    def initialize(self, xyz0: np.ndarray, valid0: np.ndarray) -> bool:
        """파지 확정 프레임의 keypoint 3D로 tool frame을 정의한다."""
        if valid0.sum() < self.min_points:
            return False
        self._P0 = xyz0.copy()
        self._valid0 = valid0.copy()
        self._centroid0 = xyz0[valid0].mean(axis=0)
        return True

    def estimate(self, xyz_t: np.ndarray, valid_t: np.ndarray) -> Optional[Dict[str, object]]:
        """현재 프레임 keypoint 3D -> {"T_camera_tool"(4x4, m), "rmse_m",
        "inliers", "n_valid"} 또는 None(추정 불가)."""
        if not self.initialized:
            return None
        both = self._valid0 & valid_t
        fit = rigid_transform_ransac(
            self._P0, xyz_t, both,
            inlier_thresh_m=self.inlier_thresh_m, min_points=self.min_points,
        )
        if fit is None:
            return None
        R, t = fit["R"], fit["t"]
        # T_camera_tool(0) = [I | c0] 이므로
        # T_camera_tool(t) = T_delta @ T_camera_tool(0),  T_delta = [R | t]
        T0 = np.eye(4)
        T0[:3, 3] = self._centroid0
        Td = np.eye(4)
        Td[:3, :3] = R
        Td[:3, 3] = t
        T = Td @ T0
        return {
            "T_camera_tool": T,
            "rmse_m": fit["rmse_m"],
            "inliers": fit["inliers"],
            "n_valid": fit["n_valid"],
        }


# ---------------------------------------------------------------------------
# 회전 표현 변환 (Doosan ZYZ <-> quaternion xyzw)
# ---------------------------------------------------------------------------
def matrix_to_quat_xyzw(R_mat: np.ndarray) -> np.ndarray:
    return Rotation.from_matrix(R_mat).as_quat()  # scipy는 xyzw 순서


def quat_xyzw_to_matrix(q: np.ndarray) -> np.ndarray:
    return Rotation.from_quat(np.asarray(q)).as_matrix()


def quat_xyzw_to_zyz_deg(q: np.ndarray) -> np.ndarray:
    """quaternion -> Doosan posx (rx, ry, rz) = ZYZ Euler [deg]."""
    return Rotation.from_quat(np.asarray(q)).as_euler("ZYZ", degrees=True)


def zyz_deg_to_quat_xyzw(rx: float, ry: float, rz: float) -> np.ndarray:
    return Rotation.from_euler("ZYZ", [rx, ry, rz], degrees=True).as_quat()


def zyz_deg_to_matrix(rx: float, ry: float, rz: float) -> np.ndarray:
    return Rotation.from_euler("ZYZ", [rx, ry, rz], degrees=True).as_matrix()


def ensure_quat_continuity(quats: np.ndarray) -> np.ndarray:
    """연속 프레임 quaternion의 부호 뒤집힘(q와 -q는 같은 회전)을 정리해서
    보간/필터링이 가능하게 한다."""
    out = quats.copy()
    for i in range(1, len(out)):
        if np.dot(out[i], out[i - 1]) < 0:
            out[i] = -out[i]
    return out


def average_quats_xyzw(quats: np.ndarray, weights: Optional[np.ndarray] = None) -> np.ndarray:
    """Markley eigen 방식 quaternion 평균 (window smoothing용)."""
    q = np.asarray(quats, dtype=np.float64)
    if weights is None:
        weights = np.ones(len(q))
    A = np.zeros((4, 4))
    for qi, wi in zip(q, weights):
        A += wi * np.outer(qi, qi)
    eigvals, eigvecs = np.linalg.eigh(A)
    avg = eigvecs[:, np.argmax(eigvals)]
    if avg[3] < 0:
        avg = -avg
    return avg / np.linalg.norm(avg)


# ---------------------------------------------------------------------------
# frame 변환 헬퍼
# ---------------------------------------------------------------------------
def transform_pose_camera_to_base(
    T_camera_tool_m: np.ndarray,    # 4x4, translation [m]
    T_base_camera_mm: np.ndarray,   # 4x4, translation [mm]
) -> np.ndarray:
    """카메라 frame tool pose(m) -> 베이스 frame tool pose(mm) 4x4."""
    T_cam = T_camera_tool_m.copy()
    T_cam[:3, 3] *= 1000.0  # m -> mm
    return T_base_camera_mm @ T_cam


def transform_point_camera_to_base_mm(
    p_camera_m: np.ndarray,
    T_base_camera_mm: np.ndarray,
) -> np.ndarray:
    p = np.append(np.asarray(p_camera_m, dtype=np.float64) * 1000.0, 1.0)
    return (T_base_camera_mm @ p)[:3]
