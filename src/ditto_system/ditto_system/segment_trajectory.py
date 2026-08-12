"""
segment_trajectory.py

[Skill Generation v2]  Dense Human Trajectory -> Canonical Skill JSON

원칙 (지시서 54항): "Trajectory를 Primitive에 맞추지 않는다.
                     Primitive를 Trajectory에 맞춘다."

처리:
  1) Segmentation — 방향 반전(축별 prominence 극값), 즉 hammering의
     raise/strike 전환점, brushing의 forward/backward 전환점이 반드시
     세그먼트 경계가 된다. Task 이름으로 고정 세그먼트를 만들지 않는다.
  2) Primitive Fitting — 세그먼트마다:
       movel  : 직선 fitting 최대 편차 < LINE_TOL_MM
       movec  : 3D 원호 fitting residual < ARC_TOL_MM (via point 포함)
       spline : 위 둘 다 오차를 못 맞추면 dense waypoint 유지 (movesx로 실행)
     billing 되는 것은 fitting 오차이지 함수 개수가 아니다 — 모든 구간을
     moveL로 만들지도, 억지로 moveC를 만들지도 않는다.
  3) Reconstruction & Fidelity — 생성된 primitive들을 다시 dense로 샘플링해
     원본과 비교(RMSE / max / path length / reversal 보존). 기준 미달이면
     세그먼트를 세분화하고, 그래도 안 되면 전 구간 spline으로 폴백.
     그래도 실패하면 SKILL_FIDELITY_FAILED로 저장을 거부한다.
  4) Canonical Skill JSON — task/tool/target 메타데이터 + runtime target 기준
     상대(relative) trajectory로 저장. 실행 위치(WHERE)는 runtime에 결정되고
     스킬은 사람이 보여준 움직임(HOW)만 담는다.

LLM은 좌표/속도/모션을 만들지 않는다. (세그먼트 의미 라벨은 휴리스틱으로
붙이고, 필요하면 사람이 검토한다.)

사용:
    ros2 run ditto_system segment_trajectory <skills/smooth/xxx_smoothed.json>
    출력: <SKILLS_ROOT>/canonical/<name>_skill.json + 비교 플롯
"""

import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .paths import CANONICAL_DIR, ensure_dirs
from .smooth_trajectory import load_trajectory, count_reversals, dominant_axis, path_length
from . import pose_estimation as pe

LINE_TOL_MM = 8.0            # 직선 fitting 허용 최대 편차
ARC_TOL_MM = 6.0             # 원호 fitting 허용 RMS residual
MIN_SEGMENT_POINTS = 4
REVERSAL_PROMINENCE_MM = 15.0

FIDELITY_MAX_RMSE_MM = 10.0
FIDELITY_MAX_ERR_MM = 25.0
FIDELITY_PATHLEN_RANGE = (0.85, 1.15)

SKILL_FORMAT = "dittobot_skill_v2"


# ---------------------------------------------------------------------------
# 1) Segmentation
# ---------------------------------------------------------------------------
def extrema_indices(values: np.ndarray, prominence: float) -> list:
    """prominence 이상 되돌아가는 지점(방향 전환 확정 극값)의 인덱스."""
    n = len(values)
    if n < 3:
        return []
    out = []
    direction = 0
    anchor_i = 0
    anchor = values[0]
    for i in range(1, n):
        v = values[i]
        delta = v - anchor
        if direction == 0:
            if abs(delta) >= prominence:
                direction = 1 if delta > 0 else -1
                anchor, anchor_i = v, i
        elif direction == 1:
            if v > anchor:
                anchor, anchor_i = v, i
            elif anchor - v >= prominence:
                out.append(anchor_i)       # 고점 확정
                direction = -1
                anchor, anchor_i = v, i
        else:
            if v < anchor:
                anchor, anchor_i = v, i
            elif v - anchor >= prominence:
                out.append(anchor_i)       # 저점 확정
                direction = 1
                anchor, anchor_i = v, i
    return out


def segment_boundaries(pos: np.ndarray, prominence: float = REVERSAL_PROMINENCE_MM) -> list:
    """세 축의 방향 반전 극값을 모두 경계로 삼는다 (중복/근접 병합)."""
    n = len(pos)
    bounds = {0, n - 1}
    for ax in range(3):
        for i in extrema_indices(pos[:, ax], prominence):
            bounds.add(i)
    ordered = sorted(bounds)
    # 너무 짧은 세그먼트 병합 (경계 자체는 반전점이므로 앞쪽을 우선 보존)
    merged = [ordered[0]]
    for b in ordered[1:]:
        if b - merged[-1] < MIN_SEGMENT_POINTS and b != n - 1:
            continue
        merged.append(b)
    if merged[-1] != n - 1:
        merged.append(n - 1)
    return merged


# ---------------------------------------------------------------------------
# 2) Primitive fitting
# ---------------------------------------------------------------------------
def fit_line(points: np.ndarray):
    """(최대 수직 편차 mm). 직선 = 시작~끝."""
    p0, p1 = points[0], points[-1]
    d = p1 - p0
    L = np.linalg.norm(d)
    if L < 1e-6:
        return float(np.linalg.norm(points - p0, axis=1).max())
    d = d / L
    rel = points - p0
    proj = rel @ d
    perp = rel - np.outer(proj, d)
    return float(np.linalg.norm(perp, axis=1).max())


def fit_arc(points: np.ndarray):
    """3D 원호 fitting. 반환 (rms_residual_mm, radius_mm, via_index) 또는 None."""
    if len(points) < 5:
        return None
    centroid = points.mean(axis=0)
    centered = points - centroid
    _, S, vt = np.linalg.svd(centered)
    if S[1] < 1e-6:
        return None  # 사실상 1차원(직선)
    u, v = vt[0], vt[1]
    plane_dev = np.abs(centered @ vt[2])
    pts2 = np.column_stack([centered @ u, centered @ v])
    x, y = pts2[:, 0], pts2[:, 1]
    A = np.column_stack([2 * x, 2 * y, np.ones_like(x)])
    b = x ** 2 + y ** 2
    try:
        sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    except np.linalg.LinAlgError:
        return None
    a, bb, c = sol
    radius = float(np.sqrt(max(c + a ** 2 + bb ** 2, 0.0)))
    dist = np.sqrt((x - a) ** 2 + (y - bb) ** 2)
    resid_inplane = dist - radius
    rms = float(np.sqrt(np.mean(resid_inplane ** 2 + plane_dev ** 2)))
    via = len(points) // 2
    return rms, radius, via


def sample_line(p0, p1, n=50):
    return np.linspace(0, 1, n)[:, None] * (p1 - p0)[None, :] + p0[None, :]


def sample_arc(p0, pv, p1, n=50):
    """세 점을 지나는 원호를 dense 샘플링 (재구성 검증용)."""
    A = np.stack([p0, pv, p1])
    centroid = A.mean(axis=0)
    centered = A - centroid
    _, _, vt = np.linalg.svd(centered)
    u, v = vt[0], vt[1]
    pts2 = np.column_stack([centered @ u, centered @ v])
    (x1, y1), (x2, y2), (x3, y3) = pts2
    d = 2 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
    if abs(d) < 1e-9:
        return sample_line(p0, p1, n)
    ux = ((x1**2 + y1**2) * (y2 - y3) + (x2**2 + y2**2) * (y3 - y1) + (x3**2 + y3**2) * (y1 - y2)) / d
    uy = ((x1**2 + y1**2) * (x3 - x2) + (x2**2 + y2**2) * (x1 - x3) + (x3**2 + y3**2) * (x2 - x1)) / d
    center2 = np.array([ux, uy])
    r = np.linalg.norm(pts2[0] - center2)
    a0 = np.arctan2(y1 - uy, x1 - ux)
    av = np.arctan2(y2 - uy, x2 - ux)
    a1 = np.arctan2(y3 - uy, x3 - ux)

    def unwrap(a_from, a_to, direction):
        da = (a_to - a_from) % (2 * np.pi)
        return da if direction > 0 else da - 2 * np.pi

    # via를 지나는 방향 선택
    for direction in (1, -1):
        d_v = unwrap(a0, av, direction)
        d_1 = unwrap(a0, a1, direction)
        if direction > 0 and 0 <= d_v <= d_1:
            break
        if direction < 0 and d_1 <= d_v <= 0:
            break
    angles = a0 + np.linspace(0, d_1, n)
    arc2 = center2[None, :] + r * np.column_stack([np.cos(angles), np.sin(angles)])
    return centroid[None, :] + arc2[:, 0:1] * u[None, :] + arc2[:, 1:2] * v[None, :]


def fit_segment(t, pos, quat, s, e):
    """세그먼트 [s..e] -> primitive dict."""
    pts = pos[s:e + 1]
    seg = {
        "start_idx": int(s), "end_idx": int(e),
        "point_count": int(e - s + 1),
        "duration_sec": round(float(t[e] - t[s]), 4),
        "path_length_mm": round(path_length(pts), 1),
    }
    line_dev = fit_line(pts)
    if line_dev <= LINE_TOL_MM:
        seg.update({"type": "movel", "fit_error_mm": round(line_dev, 2)})
        return seg
    arc = fit_arc(pts)
    if arc is not None:
        rms, radius, via = arc
        if rms <= ARC_TOL_MM and radius < 1000.0:
            seg.update({"type": "movec", "fit_error_mm": round(rms, 2),
                        "fit_radius_mm": round(radius, 1),
                        "via_idx": int(s + via)})
            return seg
    seg.update({"type": "spline",
                "fit_error_mm": round(min(line_dev, arc[0] if arc else line_dev), 2)})
    return seg


# ---------------------------------------------------------------------------
# 3) Reconstruction + fidelity
# ---------------------------------------------------------------------------
def reconstruct(segments, pos):
    """세그먼트 primitive들을 dense polyline으로 재구성."""
    parts = []
    for seg in segments:
        s, e = seg["start_idx"], seg["end_idx"]
        if seg["type"] == "movel":
            parts.append(sample_line(pos[s], pos[e]))
        elif seg["type"] == "movec":
            parts.append(sample_arc(pos[s], pos[seg["via_idx"]], pos[e]))
        else:  # spline: 원본 waypoint 유지 (실행도 movesx로 waypoint 그대로)
            parts.append(pos[s:e + 1].astype(float))
    return np.vstack(parts)


def point_to_polyline_dist(p, poly):
    seg = poly[1:] - poly[:-1]
    rel = p[None, :] - poly[:-1]
    seg_len2 = np.sum(seg ** 2, axis=1)
    seg_len2[seg_len2 == 0] = 1e-12
    tt = np.clip(np.sum(rel * seg, axis=1) / seg_len2, 0, 1)
    proj = poly[:-1] + tt[:, None] * seg
    return float(np.min(np.linalg.norm(p[None, :] - proj, axis=1)))


def fidelity_metrics(pos, recon):
    errs = np.array([point_to_polyline_dist(p, recon) for p in pos])
    ax = dominant_axis(pos)
    m = {
        "position_rmse_mm": round(float(np.sqrt(np.mean(errs ** 2))), 3),
        "max_position_error_mm": round(float(errs.max()), 3),
        "path_length_ratio": round(path_length(recon) / max(path_length(pos), 1e-6), 4),
        "reversals_original": count_reversals(pos[:, ax]),
        "reversals_reconstructed": count_reversals(recon[:, ax]),
    }
    m["reversal_preserved"] = m["reversals_original"] == m["reversals_reconstructed"]
    m["pass"] = (
        m["position_rmse_mm"] <= FIDELITY_MAX_RMSE_MM
        and m["max_position_error_mm"] <= FIDELITY_MAX_ERR_MM
        and FIDELITY_PATHLEN_RANGE[0] <= m["path_length_ratio"] <= FIDELITY_PATHLEN_RANGE[1]
        and m["reversal_preserved"]
    )
    return m


# ---------------------------------------------------------------------------
# 세그먼트 의미 라벨 (휴리스틱 — LLM은 좌표를 만들지 않으며, 라벨도 필수 아님)
# ---------------------------------------------------------------------------
def label_segments(segments, pos, task):
    for seg in segments:
        s, e = seg["start_idx"], seg["end_idx"]
        dz = pos[e, 2] - pos[s, 2]
        horiz = np.linalg.norm(pos[e, :2] - pos[s, :2])
        speed = seg["path_length_mm"] / max(seg["duration_sec"], 1e-3)
        if task == "hammering":
            if dz < -REVERSAL_PROMINENCE_MM and speed > 100:
                seg["label"] = "strike"
            elif dz > REVERSAL_PROMINENCE_MM:
                seg["label"] = "raise"
            else:
                seg["label"] = "move"
        elif task == "brushing":
            seg["label"] = "stroke" if horiz > abs(dz) else "reposition"
        elif task in ("tightening", "loosening"):
            # 렌치 돌리기는 볼트 축을 도는 동작이라 본 구간이 원호(movec)로 잡힌다.
            # 직선으로 잡힌 구간은 렌치를 갖다 대거나 빼는 이동이다.
            seg["label"] = "turn" if seg["type"] == "movec" else "reposition"
        else:
            seg["label"] = "transport"
    return segments


# ---------------------------------------------------------------------------
# 메인 처리
# ---------------------------------------------------------------------------
def process(path: str) -> str:
    ensure_dirs()
    data, t, pos, quat, kind = load_trajectory(path)

    from .tasks import normalize_task, normalize_tool_list
    meta = data.get("metadata", {})
    task_raw = meta.get("task") or data.get("skill", "unknown")
    task = normalize_task(task_raw) or task_raw
    # 녹화 때 Tool을 "hammer, brush"처럼 여러 개 입력하면 그대로 리스트로
    # 저장한다 (하나의 스킬을 여러 도구에 공용으로 쓰는 경우 — 예: bring).
    tools = normalize_tool_list(meta.get("tool") or data.get("skill", "unknown"))
    tool = tools if len(tools) > 1 else (tools[0] if tools else "unknown")
    target = meta.get("target", "unknown")
    name = meta.get("name") or os.path.basename(path).replace("_smoothed.json", "").replace(".json", "")

    # --- segmentation -> fitting -> fidelity, 실패 시 세분화 폴백 ---
    prominence = REVERSAL_PROMINENCE_MM
    attempt = 0
    segments = None
    fid = None
    while attempt < 3:
        bounds = segment_boundaries(pos, prominence)
        segments = [fit_segment(t, pos, quat, bounds[i], bounds[i + 1])
                    for i in range(len(bounds) - 1)]
        recon = reconstruct(segments, pos)
        fid = fidelity_metrics(pos, recon)
        if fid["pass"]:
            break
        attempt += 1
        prominence *= 0.6   # 경계를 더 촘촘히
        print(f"[fidelity 미달 -> 세분화 재시도 {attempt}] {fid}")

    if not fid["pass"]:
        # 최후 폴백: 전 구간 spline (dense waypoint 그대로)
        print("[폴백] primitive fitting으로 fidelity를 못 맞춤 -> 전 구간 spline")
        segments = [fit_segment(t, pos, quat, 0, len(pos) - 1)]
        segments[0]["type"] = "spline"
        recon = reconstruct(segments, pos)
        fid = fidelity_metrics(pos, recon)
        if not fid["pass"]:
            print(f"[SKILL_FIDELITY_FAILED] {fid}")
            print("스킬을 저장하지 않습니다. 시연/스무딩 품질을 확인하세요.")
            raise SystemExit(2)

    segments = label_segments(segments, pos, task)

    # --- runtime target 기준 상대 궤적 ---
    # 기준점: 궤적 최저 Z 지점 (hammering 타격점 / brushing 표면 접촉점).
    # bring은 절대 궤적으로 저장한다 (사람 손 위치는 실행 시 따로 탐색).
    ref_idx = int(np.argmin(pos[:, 2]))
    reference_point = pos[ref_idx]
    target_mode = "runtime_fingertip" if task in ("hammering", "brushing") else "absolute"
    rel_pos = pos - reference_point[None, :]

    move_types = [s["type"] for s in segments]
    print(f"\n[세그먼트] {len(segments)}개: "
          + ", ".join(f"{s['type']}({s.get('label','')},{s['point_count']}pt,"
                      f"err {s['fit_error_mm']}mm)" for s in segments))
    print(f"[fidelity] rmse {fid['position_rmse_mm']}mm  max {fid['max_position_error_mm']}mm  "
          f"pathlen x{fid['path_length_ratio']}  reversal "
          f"{fid['reversals_original']}->{fid['reversals_reconstructed']}  PASS")

    skill = {
        "format": SKILL_FORMAT,
        "skill_id": name,
        "task": task,
        "tool": tool,
        "target": target,
        "source_demo": os.path.basename(path),
        "target_mode": target_mode,
        # v2 시연은 실측 6DoF orientation, v1 레거시는 PCA yaw를 z회전으로
        # 승격한 근사값이다. 실행기는 yaw_only 스킬에서 orientation 재현을
        # 시도하면 안 된다 (고정 자세 + yaw만 반영).
        "orientation_source": "6dof" if kind == "v2" else "yaw_only",
        "reference_point_mm": [round(float(v), 3) for v in reference_point],
        "reference_frame_idx": ref_idx,
        "fidelity": fid,
        "segments": [
            {**seg,
             "start_pose": _pose(rel_pos, quat, t, seg["start_idx"]),
             "end_pose": _pose(rel_pos, quat, t, seg["end_idx"]),
             **({"via_pose": _pose(rel_pos, quat, t, seg["via_idx"])}
                if seg.get("via_idx") is not None else {})}
            for seg in segments
        ],
        "trajectory": [
            {"time_sec": round(float(t[i]), 4),
             "position_mm": [round(float(v), 3) for v in rel_pos[i]],
             "orientation_xyzw": [round(float(v), 6) for v in quat[i]]}
            for i in range(len(t))
        ],
    }

    out_path = os.path.join(CANONICAL_DIR, f"{name}_skill.json")
    with open(out_path, "w") as f:
        json.dump(skill, f, indent=2)
    print(f"[저장] {out_path}")

    plot_result(pos, segments, reconstruct(segments, pos),
                os.path.join(CANONICAL_DIR, f"{name}_skill.png"))
    return out_path


def _pose(rel_pos, quat, t, i):
    return {
        "time_sec": round(float(t[i]), 4),
        "position_mm": [round(float(v), 3) for v in rel_pos[i]],
        "orientation_xyzw": [round(float(v), 6) for v in quat[i]],
    }


def plot_result(pos, segments, recon, out_png):
    colors = {"movel": "steelblue", "movec": "darkorange", "spline": "purple"}
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.5))
    for ax_i, (a, b) in enumerate([(0, 1), (0, 2)]):
        axes[ax_i].plot(pos[:, a], pos[:, b], ".", color="lightgray", label="human (dense)")
        axes[ax_i].plot(recon[:, a], recon[:, b], "-", color="black", alpha=0.4, label="reconstructed")
        for seg in segments:
            s, e = seg["start_idx"], seg["end_idx"]
            axes[ax_i].plot(pos[s:e + 1, a], pos[s:e + 1, b], "-",
                            color=colors[seg["type"]], linewidth=2)
        axes[ax_i].set_xlabel("xyz"[a] + " (mm)")
        axes[ax_i].set_ylabel("xyz"[b] + " (mm)")
        axes[ax_i].grid(True, alpha=0.3)
    axes[0].set_title("Top view (XY)")
    axes[1].set_title("Side view (XZ)")
    axes[0].legend(fontsize=8)
    fig.suptitle("Skill segments: movel(blue) / movec(orange) / spline(purple)")
    fig.tight_layout()
    fig.savefig(out_png, dpi=120)
    plt.close(fig)
    print(f"[저장] {out_png}")


def main():
    if len(sys.argv) < 2:
        print("사용법: ros2 run ditto_system segment_trajectory <smoothed json>")
        sys.exit(1)
    process(sys.argv[1])


if __name__ == "__main__":
    main()
